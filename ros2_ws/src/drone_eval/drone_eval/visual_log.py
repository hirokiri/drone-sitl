"""The visual log: one CSV row per camera frame, the matcher's fix (if any)
next to where the vehicle really was when the frame was taken.

Positions are metres east / north of the world origin, which is also the
origin of the feature map, so no alignment is needed. Ground truth is looked
up at the frame's capture time: the fix arrives a little later, and at 5 m/s
a few tens of milliseconds are a few tens of centimetres.
"""

import bisect
import csv
import math
from collections import deque
from dataclasses import asdict, dataclass, fields
from pathlib import Path

LOG_NAME = "visual.csv"
NAN = math.nan


@dataclass(frozen=True)
class VisualSample:
    stamp_s: float  # capture time of the frame (simulation clock)
    flight_time_s: float  # seconds since takeoff; NaN on the ground
    truth_e: float
    truth_n: float
    truth_height: float
    truth_heading_deg: float  # compass direction of the nose
    located: int  # the matcher published a fix for this frame
    vis_e: float  # the fix; NaN when not located
    vis_n: float
    vis_height: float
    vis_heading_deg: float
    vis_sigma: float  # 1-sigma horizontal accuracy the matcher claims [m]
    gnss_mode: str


FIELDS = [f.name for f in fields(VisualSample)]
_TYPES = {f.name: f.type for f in fields(VisualSample)}


@dataclass(frozen=True)
class Truth:
    stamp_s: float
    east: float
    north: float
    height: float
    heading_deg: float


def yaw_to_heading_deg(yaw_rad: float) -> float:
    """East-north-up yaw (counter-clockwise from east) as a compass heading."""
    return (90.0 - math.degrees(yaw_rad)) % 360.0


def quaternion_yaw(w: float, x: float, y: float, z: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def heading_difference_deg(a: float, b: float) -> float:
    """Signed smallest angle from heading `b` to heading `a`."""
    return (a - b + 180.0) % 360.0 - 180.0


class TruthHistory:
    """The last few seconds of ground truth, to look a past instant up in."""

    def __init__(self, horizon_s: float = 5.0) -> None:
        self._horizon_s = horizon_s
        self._samples: deque[Truth] = deque()

    def add(self, sample: Truth) -> None:
        if self._samples and sample.stamp_s < self._samples[-1].stamp_s:
            self._samples.clear()  # the simulation clock restarted
        self._samples.append(sample)
        while sample.stamp_s - self._samples[0].stamp_s > self._horizon_s:
            self._samples.popleft()

    @property
    def latest_stamp_s(self) -> float | None:
        return self._samples[-1].stamp_s if self._samples else None

    def at(self, stamp_s: float) -> Truth | None:
        """Ground truth at `stamp_s`, interpolated; None outside the history."""
        samples = self._samples
        if not samples or not samples[0].stamp_s <= stamp_s <= samples[-1].stamp_s:
            return None
        index = bisect.bisect_left(samples, stamp_s, key=lambda s: s.stamp_s)
        after = samples[index]
        if index == 0 or after.stamp_s == stamp_s:
            return after
        before = samples[index - 1]
        t = (stamp_s - before.stamp_s) / (after.stamp_s - before.stamp_s)
        turn = heading_difference_deg(after.heading_deg, before.heading_deg)
        return Truth(
            stamp_s=stamp_s,
            east=before.east + t * (after.east - before.east),
            north=before.north + t * (after.north - before.north),
            height=before.height + t * (after.height - before.height),
            heading_deg=(before.heading_deg + t * turn) % 360.0,
        )


class VisualLogWriter:
    """Append samples to `<directory>/visual.csv`, flushed row by row."""

    def __init__(self, directory: Path) -> None:
        directory.mkdir(parents=True, exist_ok=True)
        self.path = directory / LOG_NAME
        self._file = self.path.open("w", newline="")
        self._writer = csv.DictWriter(self._file, fieldnames=FIELDS)
        self._writer.writeheader()

    def write(self, sample: VisualSample) -> None:
        row = asdict(sample)
        for name, value in row.items():
            if isinstance(value, float):
                row[name] = f"{value:.4f}"
        self._writer.writerow(row)
        self._file.flush()

    def close(self) -> None:
        self._file.close()


def read_visual_log(path: Path) -> list[VisualSample]:
    """Read a visual log (the CSV file or the run directory); [] if absent."""
    if path.is_dir():
        path = path / LOG_NAME
    if not path.is_file():
        return []
    with path.open(newline="") as file:
        return [
            VisualSample(**{name: _TYPES[name](row[name]) for name in FIELDS})
            for row in csv.DictReader(file)
        ]
