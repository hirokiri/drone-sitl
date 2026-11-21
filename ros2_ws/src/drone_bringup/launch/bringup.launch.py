"""Bring up the full Drone SITL stack: simulator + perception + estimation.

Usage:
    ros2 launch drone_bringup bringup.launch.py
    ros2 launch drone_bringup bringup.launch.py headless:=true world:=default.sdf
    ros2 launch drone_bringup bringup.launch.py map:=/path/to/map.fmap

This is the single entry point behind `make run`, so the composition of the
stack grows in one place:

* the simulator slice (Gazebo, PX4 SITL, the uXRCE-DDS agent, the GNSS
  injector and the camera / ground-truth bridge), included from
  sim.launch.py;
* perception: the visual matcher (Rust), which locates the downward camera's
  frames on the feature map and publishes /visual_matcher/pose. It needs the
  map `make map` builds; without one it is left out, with a notice.

Feeding that position into EKF2 as external vision is the next step — see
docs/specs/overview.md, sections "Components" and "Milestones".
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from drone_bringup.sim_config import (
    MAP_ARGUMENT,
    declare_sim_arguments,
    default_map_path,
    sim_argument_names,
)
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def _perception(context):
    world = LaunchConfiguration("world").perform(context)
    given = LaunchConfiguration(MAP_ARGUMENT).perform(context)
    feature_map = (Path(given) if given else default_map_path(world)).resolve()
    if not feature_map.is_file():
        return [
            LogInfo(
                msg=f"Visual matcher not started: no feature map at {feature_map}. "
                "Build it with `make map`."
            )
        ]
    parameters = (
        Path(get_package_share_directory("visual_matcher"))
        / "config"
        / "visual_matcher.yaml"
    )
    return [
        Node(
            package="visual_matcher",
            executable="visual_matcher",
            parameters=[str(parameters), {"map": str(feature_map)}],
            output="screen",
        )
    ]


def generate_launch_description() -> LaunchDescription:
    sim_launch = PathJoinSubstitution(
        [get_package_share_directory("drone_bringup"), "launch", "sim.launch.py"]
    )

    return LaunchDescription(
        [
            # Pass-through simulator arguments (defaults: config/sim.yaml).
            *declare_sim_arguments(),
            # --- Simulation -------------------------------------------------
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(sim_launch),
                launch_arguments={
                    name: LaunchConfiguration(name) for name in sim_argument_names()
                }.items(),
            ),
            # --- Perception (Rust: visual_matcher on perception_common) -----
            OpaqueFunction(function=_perception),
            # --- Estimation (visual pose -> EKF2 external vision) -----------
            LogInfo(msg="Estimation stack not yet integrated (EKF2 fusion pending)."),
        ]
    )
