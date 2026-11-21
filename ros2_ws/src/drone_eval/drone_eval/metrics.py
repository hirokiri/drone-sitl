"""Accuracy metrics of a recorded flight (FR7): estimate vs ground truth."""

import math
from dataclasses import dataclass

from drone_eval.flight_log import Sample
from drone_eval.visual_log import VisualSample, heading_difference_deg

# Samples used to line the two frames up: the vehicle is standing still on
# the ground with GNSS healthy, so estimate and truth describe the same spot.
ALIGNMENT_SAMPLES = 20


@dataclass(frozen=True)
class Errors:
    """Horizontal position error over a set of samples, in metres."""

    samples: int
    rmse_m: float
    max_m: float
    final_m: float


@dataclass(frozen=True)
class Window:
    """A stretch of the flight in which GNSS was not healthy."""

    mode: str
    start_s: float  # flight time
    end_s: float


def frame_offset(samples: list[Sample]) -> tuple[float, float, float]:
    """Constant (north, east, down) to add to estimates to get truth-frame.

    PX4's local frame starts wherever the estimator initialised; the
    simulator's world frame starts at the world origin.
    """
    head = samples[:ALIGNMENT_SAMPLES]
    if not head:
        raise ValueError("the flight log is empty")
    return (
        sum(s.truth_n - s.est_n for s in head) / len(head),
        sum(s.truth_e - s.est_e for s in head) / len(head),
        sum(s.truth_d - s.est_d for s in head) / len(head),
    )


def horizontal_errors(samples: list[Sample]) -> list[float]:
    """Horizontal distance between estimate and truth, per sample."""
    north, east, _ = frame_offset(samples)
    return [
        math.hypot(s.est_n + north - s.truth_n, s.est_e + east - s.truth_e)
        for s in samples
    ]


def summarise(errors: list[float]) -> Errors | None:
    if not errors:
        return None
    return Errors(
        samples=len(errors),
        rmse_m=math.sqrt(sum(e * e for e in errors) / len(errors)),
        max_m=max(errors),
        final_m=errors[-1],
    )


def in_flight(samples: list[Sample]) -> list[Sample]:
    return [s for s in samples if not math.isnan(s.flight_time_s)]


def loss_windows(samples: list[Sample]) -> list[Window]:
    """The in-flight periods during which GNSS was not passed on healthy.

    A loss the vehicle lands in ends, for this purpose, with the flight.
    """
    windows: list[Window] = []
    current: list[Sample] = []
    for sample in [*in_flight(samples), None]:
        mode = sample.gnss_mode if sample is not None else "healthy"
        if current and mode != current[0].gnss_mode:
            windows.append(
                Window(
                    current[0].gnss_mode,
                    current[0].flight_time_s,
                    current[-1].flight_time_s,
                )
            )
            current = []
        if sample is not None and mode != "healthy":
            current.append(sample)
    return windows


def phase_errors(samples: list[Sample]) -> dict[str, Errors | None]:
    """Error statistics in flight: overall, and before / during / after loss."""
    errors = horizontal_errors(samples)
    flying = [
        (s, e)
        for s, e in zip(samples, errors, strict=True)
        if not math.isnan(s.flight_time_s)
    ]
    windows = loss_windows(samples)
    result = {"flight": summarise([e for _, e in flying])}
    if windows:
        start, end = windows[0].start_s, windows[-1].end_s
        result["before_loss"] = summarise(
            [e for s, e in flying if s.flight_time_s < start]
        )
        result["during_loss"] = summarise(
            [e for s, e in flying if start <= s.flight_time_s <= end]
        )
        result["after_loss"] = summarise(
            [e for s, e in flying if s.flight_time_s > end]
        )
    return result


def first_flight_time(samples: list[Sample], condition) -> float | None:
    """Flight time of the first in-flight sample satisfying `condition`."""
    for sample in samples:
        if not math.isnan(sample.flight_time_s) and condition(sample):
            return sample.flight_time_s
    return None


@dataclass(frozen=True)
class VisualErrors:
    """How the visual matcher did over a set of camera frames."""

    frames: int
    located: int
    availability: float  # located / frames
    rmse_m: float
    median_m: float
    p95_m: float
    max_m: float
    heading_rmse_deg: float
    # Share of fixes whose error is within twice the accuracy claimed for them.
    within_2_sigma: float


def visual_error(sample: VisualSample) -> float:
    """Horizontal distance of a fix from where the frame was really taken."""
    return math.hypot(sample.vis_e - sample.truth_e, sample.vis_n - sample.truth_n)


def percentile(sorted_values: list[float], fraction: float) -> float:
    """Linear-interpolated percentile of an ascending list."""
    position = fraction * (len(sorted_values) - 1)
    low = int(position)
    high = min(low + 1, len(sorted_values) - 1)
    weight = position - low
    return sorted_values[low] * (1.0 - weight) + sorted_values[high] * weight


def summarise_visual(samples: list[VisualSample]) -> VisualErrors | None:
    """Availability and accuracy over `samples`; None if there are none."""
    if not samples:
        return None
    fixes = [s for s in samples if s.located]
    errors = sorted(visual_error(s) for s in fixes)
    headings = [
        heading_difference_deg(s.vis_heading_deg, s.truth_heading_deg) for s in fixes
    ]
    nan = math.nan
    return VisualErrors(
        frames=len(samples),
        located=len(fixes),
        availability=len(fixes) / len(samples),
        rmse_m=math.sqrt(sum(e * e for e in errors) / len(errors)) if errors else nan,
        median_m=percentile(errors, 0.5) if errors else nan,
        p95_m=percentile(errors, 0.95) if errors else nan,
        max_m=errors[-1] if errors else nan,
        heading_rmse_deg=math.sqrt(sum(h * h for h in headings) / len(headings))
        if headings
        else nan,
        within_2_sigma=sum(visual_error(s) <= 2.0 * s.vis_sigma for s in fixes)
        / len(fixes)
        if fixes
        else nan,
    )


def visual_phases(
    samples: list[VisualSample], cruise_height_m: float
) -> dict[str, VisualErrors | None]:
    """The matcher's record in flight, and in the part flown at height.

    Close to the ground a frame shows too little of it to be located, so the
    whole flight includes frames that never could be; `cruise` counts the
    frames taken from `cruise_height_m` or above.
    """
    flying = [s for s in samples if not math.isnan(s.flight_time_s)]
    return {
        "flight": summarise_visual(flying),
        "cruise": summarise_visual(
            [s for s in flying if s.truth_height >= cruise_height_m]
        ),
    }
