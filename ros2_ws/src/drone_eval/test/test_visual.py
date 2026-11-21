"""Unit tests for the visual log and the matcher's accuracy metrics."""

import math

import pytest
from drone_eval.report import build_report, describe, plot_visual
from drone_eval.visual_log import (
    Truth,
    TruthHistory,
    VisualLogWriter,
    VisualSample,
    heading_difference_deg,
    quaternion_yaw,
    read_visual_log,
    yaw_to_heading_deg,
)

from drone_eval import metrics

NAN = math.nan


def _frame(i: int, error_e: float | None, height: float = 20.0) -> VisualSample:
    """Frame `i` of a flight east at 0.5 m per frame, airborne from i = 10."""
    located = error_e is not None
    truth_e = 0.5 * i
    return VisualSample(
        stamp_s=100.0 + 0.1 * i,
        flight_time_s=0.1 * (i - 10) if i >= 10 else NAN,
        truth_e=truth_e,
        truth_n=3.0,
        truth_height=height if i >= 10 else 0.0,
        truth_heading_deg=90.0,
        located=int(located),
        vis_e=truth_e + error_e if located else NAN,
        vis_n=3.0 if located else NAN,
        vis_height=height if located else NAN,
        vis_heading_deg=91.0 if located else NAN,
        vis_sigma=0.3 if located else NAN,
        gnss_mode="healthy",
    )


def _flight() -> list[VisualSample]:
    """On the ground, a climb the matcher cannot see from, then the cruise."""
    samples = [_frame(i, None) for i in range(10)]
    samples += [_frame(i, None, height=4.0) for i in range(10, 20)]
    samples += [_frame(i, 0.2 if i % 2 else -0.4) for i in range(20, 60)]
    samples[30] = _frame(30, None)  # one frame missed at height
    return samples


def test_headings():
    assert yaw_to_heading_deg(0.0) == pytest.approx(90.0)  # facing east
    assert yaw_to_heading_deg(math.pi / 2) == pytest.approx(0.0)  # facing north
    assert yaw_to_heading_deg(-math.pi / 2) == pytest.approx(180.0)
    assert heading_difference_deg(359.0, 1.0) == pytest.approx(-2.0)
    assert heading_difference_deg(10.0, 350.0) == pytest.approx(20.0)
    half = math.sqrt(0.5)
    assert quaternion_yaw(half, 0.0, 0.0, half) == pytest.approx(math.pi / 2)


def test_truth_is_interpolated_at_the_capture_time():
    history = TruthHistory()
    history.add(Truth(10.0, east=0.0, north=0.0, height=20.0, heading_deg=350.0))
    history.add(Truth(10.2, east=1.0, north=-2.0, height=20.0, heading_deg=10.0))
    truth = history.at(10.05)
    assert (truth.east, truth.north) == pytest.approx((0.25, -0.5))
    assert truth.heading_deg == pytest.approx(355.0)
    assert history.at(10.2).east == 1.0
    assert history.at(9.9) is None and history.at(10.3) is None
    assert history.latest_stamp_s == 10.2


def test_truth_history_forgets_and_restarts():
    history = TruthHistory(horizon_s=1.0)
    for i in range(30):
        history.add(Truth(i * 0.1, float(i), 0.0, 0.0, 0.0))
    assert history.at(0.5) is None
    assert history.at(2.5).east == pytest.approx(25.0)
    history.add(Truth(0.0, 99.0, 0.0, 0.0, 0.0))  # the simulator restarted
    assert history.at(2.5) is None and history.at(0.0).east == 99.0


def test_visual_log_round_trips(tmp_path):
    writer = VisualLogWriter(tmp_path)
    for sample in _flight():
        writer.write(sample)
    writer.close()
    read = read_visual_log(tmp_path)
    assert len(read) == 60
    assert not read[5].located and math.isnan(read[5].vis_e)
    assert read[21].located and read[21].vis_e == pytest.approx(10.7)
    assert read_visual_log(tmp_path / "missing") == []


def test_availability_and_accuracy():
    phases = metrics.visual_phases(_flight(), cruise_height_m=10.0)
    flight, cruise = phases["flight"], phases["cruise"]
    assert (flight.frames, flight.located) == (50, 39)
    assert (cruise.frames, cruise.located) == (40, 39)
    assert cruise.availability == pytest.approx(39 / 40)
    assert cruise.max_m == pytest.approx(0.4)
    assert cruise.median_m == pytest.approx(0.2)
    assert cruise.rmse_m == pytest.approx(math.sqrt((19 * 0.16 + 20 * 0.04) / 39))
    assert cruise.heading_rmse_deg == pytest.approx(1.0)
    # 0.2 m errors are within 2 sigma (0.6 m); so are the 0.4 m ones.
    assert cruise.within_2_sigma == pytest.approx(1.0)


def test_no_fix_at_all():
    samples = [_frame(i, None) for i in range(10, 30)]
    summary = metrics.summarise_visual(samples)
    assert summary.located == 0 and summary.availability == 0.0
    assert math.isnan(summary.rmse_m)
    assert metrics.summarise_visual([]) is None


def test_percentile():
    values = [1.0, 2.0, 3.0, 4.0, 5.0]
    assert metrics.percentile(values, 0.5) == 3.0
    assert metrics.percentile(values, 0.95) == pytest.approx(4.8)
    assert metrics.percentile([7.0], 0.95) == 7.0


def test_report_includes_the_visual_matcher(tmp_path):
    from test_metrics import _flight as flight_log

    report = build_report(flight_log(), _flight())
    assert report["visual"]["cruise"]["located"] == 39
    assert "above 10 m: 39 of 40 frames (98%)" in describe(report)
    assert build_report(flight_log())["visual"] is None
    plot_visual(_flight(), tmp_path / "visual.png", title="test")
    assert (tmp_path / "visual.png").stat().st_size > 0
