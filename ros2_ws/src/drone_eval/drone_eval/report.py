"""Turn a recorded flight into accuracy metrics and plots (FR7, FR8).

Usage:
    ros2 run drone_eval report runs/<run>

Reads the logs flight_recorder wrote into `<run>` and writes next to them:

* `report.json`: the horizontal error of PX4's estimate against ground truth
  (overall, and before / during / after the GNSS loss) and, if the visual
  matcher was running, how many camera frames it located and how far its
  fixes were from the truth;
* `report.png`: the flown track and PX4's error over time;
* `visual.png`: the visual matcher's fixes on the track and their error.
"""

import argparse
import json
import math
from dataclasses import asdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")  # no display needed
import matplotlib.pyplot as plt

from drone_eval import metrics
from drone_eval.flight_log import Sample, read_log
from drone_eval.visual_log import VisualSample, read_visual_log

LOSS_COLOUR = "#d9534f"
FIX_COLOUR = "#2ca02c"
# Frames taken from at least this height count as "cruise" in the visual
# matcher's statistics; lower ones often cannot be located at all.
CRUISE_HEIGHT_M = 10.0


def build_report(samples: list[Sample], visual: list[VisualSample] = ()) -> dict:
    """Everything the JSON report holds, as plain data."""
    flying = [s for s in samples if not math.isnan(s.flight_time_s)]
    nav_states = []
    for sample in flying:
        if not nav_states or nav_states[-1]["nav_state"] != sample.nav_state:
            nav_states.append(
                {"flight_time_s": sample.flight_time_s, "nav_state": sample.nav_state}
            )
    return {
        "samples": len(samples),
        "flight_duration_s": flying[-1].flight_time_s if flying else 0.0,
        "gnss_loss": [asdict(w) for w in metrics.loss_windows(samples)],
        "horizontal_error_m": {
            phase: None if errors is None else asdict(errors)
            for phase, errors in metrics.phase_errors(samples).items()
        },
        "estimate_invalid_at_s": metrics.first_flight_time(
            samples, lambda s: not s.est_xy_valid
        ),
        "nav_states": nav_states,
        "visual": {
            phase: None if errors is None else asdict(errors)
            for phase, errors in metrics.visual_phases(
                list(visual), CRUISE_HEIGHT_M
            ).items()
        }
        if visual
        else None,
    }


def plot_visual(visual: list[VisualSample], path: Path, title: str) -> None:
    flying = [s for s in visual if not math.isnan(s.flight_time_s)]
    fixes = [s for s in flying if s.located]
    missed = [s for s in flying if not s.located]

    fig, (track, error) = plt.subplots(1, 2, figsize=(12, 5.2))
    fig.suptitle(title)

    track.plot(
        [s.truth_e for s in flying],
        [s.truth_n for s in flying],
        color="black",
        label="ground truth",
    )
    track.scatter(
        [s.vis_e for s in fixes],
        [s.vis_n for s in fixes],
        color=FIX_COLOUR,
        s=7,
        zorder=3,
        label="visual fix",
    )
    track.set_xlabel("east [m]")
    track.set_ylabel("north [m]")
    track.set_aspect("equal", adjustable="datalim")
    track.grid(True, alpha=0.3)
    track.legend(loc="best")
    track.set_title("Track (top view)")

    error.scatter(
        [s.flight_time_s for s in fixes],
        [metrics.visual_error(s) for s in fixes],
        color=FIX_COLOUR,
        s=7,
        label="error of a fix",
    )
    error.scatter(
        [s.flight_time_s for s in missed],
        [0.0] * len(missed),
        color=LOSS_COLOUR,
        marker="|",
        s=60,
        label="frame not located",
    )
    error.set_xlabel("time since takeoff [s]")
    error.set_ylabel("horizontal error [m]")
    error.set_ylim(bottom=-0.05)
    error.grid(True, alpha=0.3)
    height = error.twinx()
    height.plot(
        [s.flight_time_s for s in flying],
        [s.truth_height for s in flying],
        color="gray",
        linestyle=":",
        label="height above ground",
    )
    height.set_ylabel("height [m]")
    handles = error.get_legend_handles_labels()
    extra = height.get_legend_handles_labels()
    error.legend(handles[0] + extra[0], handles[1] + extra[1], loc="upper center")
    error.set_title("Visual fixes against ground truth")

    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def plot(
    samples: list[Sample], path: Path, title: str, visual: list[VisualSample] = ()
) -> None:
    north, east, _ = metrics.frame_offset(samples)
    errors = metrics.horizontal_errors(samples)
    flying = [
        (s, e)
        for s, e in zip(samples, errors, strict=True)
        if not math.isnan(s.flight_time_s)
    ]
    windows = metrics.loss_windows(samples)

    fig, (track, error) = plt.subplots(1, 2, figsize=(12, 5.2))
    fig.suptitle(title)

    track.plot(
        [s.truth_e for s, _ in flying],
        [s.truth_n for s, _ in flying],
        color="black",
        label="ground truth",
    )
    track.plot(
        [s.est_e + east for s, _ in flying],
        [s.est_n + north for s, _ in flying],
        color="#1f77b4",
        linestyle="--",
        label="PX4 estimate (EKF2)",
    )
    lost = [s for s, _ in flying if s.gnss_mode != "healthy"]
    if lost:
        track.scatter(
            [s.truth_e for s in lost],
            [s.truth_n for s in lost],
            color=LOSS_COLOUR,
            s=6,
            zorder=3,
            label="ground truth, GNSS lost",
        )
    track.set_xlabel("east [m]")
    track.set_ylabel("north [m]")
    track.set_aspect("equal", adjustable="datalim")
    track.grid(True, alpha=0.3)
    track.legend(loc="best")
    track.set_title("Track (top view)")

    times = [s.flight_time_s for s, _ in flying]
    error.plot(
        times, [e for _, e in flying], color="#1f77b4", label="PX4 estimate error"
    )
    fixes = [s for s in visual if s.located and not math.isnan(s.flight_time_s)]
    if fixes:
        # Not fused into PX4's estimate: shown for comparison.
        error.scatter(
            [s.flight_time_s for s in fixes],
            [metrics.visual_error(s) for s in fixes],
            color=FIX_COLOUR,
            s=5,
            zorder=3,
            label="visual fix error",
        )
    error.plot(
        times,
        [s.est_eph for s, _ in flying],
        color="gray",
        linestyle=":",
        label="PX4's own accuracy estimate (eph)",
    )
    for index, window in enumerate(windows):
        error.axvspan(
            window.start_s,
            window.end_s,
            color=LOSS_COLOUR,
            alpha=0.15,
            label=f"GNSS {window.mode}" if index == 0 else None,
        )
    invalid_at = metrics.first_flight_time(samples, lambda s: not s.est_xy_valid)
    if invalid_at is not None:
        error.axvline(
            invalid_at,
            color=LOSS_COLOUR,
            linestyle="--",
            label="PX4 declares its position invalid",
        )
    error.set_xlabel("time since takeoff [s]")
    error.set_ylabel("horizontal error [m]")
    error.set_ylim(bottom=0.0)
    error.grid(True, alpha=0.3)
    error.legend(loc="best")
    error.set_title("Horizontal position error")

    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def describe(report: dict) -> str:
    lines = [f"flight: {report['flight_duration_s']:.0f} s"]
    for window in report["gnss_loss"]:
        lines.append(
            f"GNSS {window['mode']}: {window['start_s']:.1f} s to "
            f"{window['end_s']:.1f} s after takeoff"
        )
    for phase, errors in report["horizontal_error_m"].items():
        if errors is not None:
            lines.append(
                f"horizontal error, {phase.replace('_', ' ')}: "
                f"RMSE {errors['rmse_m']:.2f} m, max {errors['max_m']:.2f} m, "
                f"final {errors['final_m']:.2f} m"
            )
    if report["estimate_invalid_at_s"] is not None:
        lines.append(
            "PX4 declared its position invalid "
            f"{report['estimate_invalid_at_s']:.1f} s after takeoff"
        )
    names = {"flight": "whole flight", "cruise": f"above {CRUISE_HEIGHT_M:g} m"}
    for phase, errors in (report.get("visual") or {}).items():
        if errors is None:
            continue
        line = (
            f"visual fixes, {names[phase]}: {errors['located']} of "
            f"{errors['frames']} frames ({errors['availability']:.0%})"
        )
        if errors["located"]:
            line += (
                f", error RMSE {errors['rmse_m']:.2f} m, "
                f"median {errors['median_m']:.2f} m, 95 % {errors['p95_m']:.2f} m, "
                f"max {errors['max_m']:.2f} m, heading RMSE "
                f"{errors['heading_rmse_deg']:.2f} deg"
            )
        lines.append(line)
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("run_dir", type=Path, help="directory holding flight.csv")
    args = parser.parse_args()

    samples = read_log(args.run_dir)
    visual = read_visual_log(args.run_dir)
    report = build_report(samples, visual)
    name = args.run_dir.resolve().name
    written = [args.run_dir / "report.json", args.run_dir / "report.png"]
    written[0].write_text(json.dumps(report, indent=2) + "\n")
    plot(samples, written[1], title=name, visual=visual)
    if visual:
        written.append(args.run_dir / "visual.png")
        plot_visual(visual, written[-1], title=f"{name}: visual map-matching")
    print(describe(report))
    print("wrote " + ", ".join(str(path) for path in written))


if __name__ == "__main__":
    main()
