"""Record estimates next to simulator ground truth (FR7).

Usage (started by drone_mission's demo_mission.launch.py):
    ros2 run drone_eval flight_recorder --ros-args -p run_dir:=runs/demo

Writes two logs into `<run_dir>`:

* `flight.csv`: one row every 0.1 s of PX4 time, holding the ground-truth
  position, PX4's own estimate (EKF2), and what the GNSS injector was doing;
* `visual.csv`: one row per camera frame, holding the visual matcher's fix
  for it (if it published one) and the ground truth at the moment the frame
  was taken.

`ros2 run drone_eval report <run_dir>` turns them into metrics and plots.

Ground truth is read here and nowhere else in the stack: it is for evaluation
only and never reaches the estimator or the controller.
"""

import math
from collections import deque
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleLandDetected, VehicleLocalPosition, VehicleStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String

from drone_eval.flight_log import LogWriter, Sample, enu_to_ned
from drone_eval.visual_log import (
    NAN,
    Truth,
    TruthHistory,
    VisualLogWriter,
    VisualSample,
    quaternion_yaw,
    yaw_to_heading_deg,
)

GROUND_TRUTH_TOPIC = "/sim/ground_truth/odometry"
STATUS_TOPIC = f"/fmu/out/vehicle_status_v{VehicleStatus.MESSAGE_VERSION}"
LOCAL_POSITION_TOPIC = (
    f"/fmu/out/vehicle_local_position_v{VehicleLocalPosition.MESSAGE_VERSION}"
)
LAND_DETECTED_TOPIC = "/fmu/out/vehicle_land_detected"
GNSS_MODE_TOPIC = "/gnss_injector/mode"
CAMERA_INFO_TOPIC = "/camera/down/camera_info"
VISUAL_POSE_TOPIC = "/visual_matcher/pose"
SAMPLE_PERIOD_S = 0.1
# A camera frame without a fix this long after it was taken is logged as not
# located (the matcher answers within a frame period).
FIX_WAIT_S = 1.0


def stamp_s(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class FlightRecorder(Node):
    def __init__(self) -> None:
        super().__init__("flight_recorder")
        run_dir = Path(self.declare_parameter("run_dir", "runs/latest").value)
        self._writer = LogWriter(run_dir.resolve())
        self._visual_writer = VisualLogWriter(run_dir.resolve())
        self._history = TruthHistory()
        # Capture times of camera frames still waiting for a fix, oldest first.
        self._frames: deque[float] = deque()
        self._last_located_s = -math.inf
        # Simulation time of takeoff (the clock camera frames are stamped on).
        self._takeoff_stamp_s: float | None = None

        self._truth: tuple[float, float, float] | None = None
        self._status: VehicleStatus | None = None
        self._gnss_mode = "healthy"
        # PX4 time at which the land detector reported takeoff; None on the
        # ground.
        self._takeoff_us: int | None = None
        self._first_us: int | None = None
        self._last_us = 0

        self.create_subscription(
            Odometry, GROUND_TRUTH_TOPIC, self._on_truth, qos_profile_sensor_data
        )
        self.create_subscription(
            VehicleStatus, STATUS_TOPIC, self._on_status, qos_profile_sensor_data
        )
        self.create_subscription(
            VehicleLocalPosition,
            LOCAL_POSITION_TOPIC,
            self._on_local_position,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            VehicleLandDetected,
            LAND_DETECTED_TOPIC,
            self._on_land_detected,
            qos_profile_sensor_data,
        )
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, GNSS_MODE_TOPIC, self._on_gnss_mode, latched)
        self.create_subscription(
            CameraInfo, CAMERA_INFO_TOPIC, self._on_frame, qos_profile_sensor_data
        )
        self.create_subscription(
            PoseWithCovarianceStamped, VISUAL_POSE_TOPIC, self._on_visual_pose, 10
        )
        self.get_logger().info(f"Recording to {self._writer.path}")

    def _on_truth(self, msg: Odometry) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self._truth = enu_to_ned(p.x, p.y, p.z)
        self._history.add(
            Truth(
                stamp_s=stamp_s(msg.header.stamp),
                east=p.x,
                north=p.y,
                height=p.z,
                heading_deg=yaw_to_heading_deg(quaternion_yaw(q.w, q.x, q.y, q.z)),
            )
        )
        self._flush_frames(before_s=stamp_s(msg.header.stamp) - FIX_WAIT_S)

    def _on_status(self, msg: VehicleStatus) -> None:
        self._status = msg

    def _on_land_detected(self, msg: VehicleLandDetected) -> None:
        if msg.landed:
            self._takeoff_us = None
            self._takeoff_stamp_s = None
        elif self._takeoff_us is None:
            self._takeoff_us = msg.timestamp
            self._takeoff_stamp_s = self._history.latest_stamp_s

    def _on_gnss_mode(self, msg: String) -> None:
        self._gnss_mode = msg.data

    def _on_local_position(self, msg: VehicleLocalPosition) -> None:
        """Each estimate from PX4 is a candidate sample; keep one per period."""
        status, truth = self._status, self._truth
        if status is None or truth is None:
            return
        if self._first_us is None:
            self._first_us = msg.timestamp
        elif msg.timestamp - self._last_us < SAMPLE_PERIOD_S * 1e6:
            return
        self._last_us = msg.timestamp

        armed = status.arming_state == VehicleStatus.ARMING_STATE_ARMED
        self._writer.write(
            Sample(
                time_s=(msg.timestamp - self._first_us) * 1e-6,
                flight_time_s=math.nan
                if self._takeoff_us is None
                else (msg.timestamp - self._takeoff_us) * 1e-6,
                truth_n=truth[0],
                truth_e=truth[1],
                truth_d=truth[2],
                est_n=msg.x,
                est_e=msg.y,
                est_d=msg.z,
                est_xy_valid=int(msg.xy_valid),
                est_eph=msg.eph,
                gnss_mode=self._gnss_mode,
                nav_state=status.nav_state,
                armed=int(armed),
            )
        )

    # --- Visual matcher: one row per camera frame ---------------------------
    def _on_frame(self, msg: CameraInfo) -> None:
        frame_s = stamp_s(msg.header.stamp)
        # The fix can overtake the frame's own camera_info on the way here.
        if frame_s > self._last_located_s:
            self._frames.append(frame_s)

    def _on_visual_pose(self, msg: PoseWithCovarianceStamped) -> None:
        """A fix for the frame taken at the message's stamp."""
        frame_s = stamp_s(msg.header.stamp)
        # Frames older than the one located got no fix.
        self._flush_frames(before_s=frame_s)
        if self._frames and self._frames[0] == frame_s:
            self._frames.popleft()
        self._last_located_s = frame_s
        pose = msg.pose.pose
        q = pose.orientation
        self._write_frame(
            frame_s,
            located=1,
            vis_e=pose.position.x,
            vis_n=pose.position.y,
            vis_height=pose.position.z,
            vis_heading_deg=yaw_to_heading_deg(quaternion_yaw(q.w, q.x, q.y, q.z)),
            vis_sigma=math.sqrt(msg.pose.covariance[0]),
        )

    def _flush_frames(self, before_s: float) -> None:
        """Log the frames taken before `before_s` as not located."""
        while self._frames and self._frames[0] < before_s:
            self._write_frame(self._frames.popleft(), located=0)

    def _write_frame(self, frame_s: float, located: int, **fix: float) -> None:
        truth = self._history.at(frame_s)
        if truth is None:
            return  # taken before ground truth started arriving
        takeoff = self._takeoff_stamp_s
        self._visual_writer.write(
            VisualSample(
                stamp_s=frame_s,
                flight_time_s=NAN if takeoff is None else frame_s - takeoff,
                truth_e=truth.east,
                truth_n=truth.north,
                truth_height=truth.height,
                truth_heading_deg=truth.heading_deg,
                located=located,
                vis_e=fix.get("vis_e", NAN),
                vis_n=fix.get("vis_n", NAN),
                vis_height=fix.get("vis_height", NAN),
                vis_heading_deg=fix.get("vis_heading_deg", NAN),
                vis_sigma=fix.get("vis_sigma", NAN),
                gnss_mode=self._gnss_mode,
            )
        )

    def close(self) -> None:
        self._flush_frames(before_s=math.inf)
        self._writer.close()
        self._visual_writer.close()


def main() -> None:
    rclpy.init()
    node = FlightRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.close()


if __name__ == "__main__":
    main()
