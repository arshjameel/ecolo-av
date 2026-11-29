"""straight_metrics: the straight tour's scores, on made-up drives."""

import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import pytest  # noqa: E402
import straight_metrics as s  # noqa: E402

EAST = (0.0, 0.0, 0.0)


def track(sideways, metres=30.0, step=0.1, still=1.0):
    """Truth along x at 1 m/s, still for `still` s first; y = sideways(x), yaw its slope."""
    out = [(t * 0.1, 0.0, sideways(0.0), 0.0) for t in range(int(still * 10))]
    t0 = still
    n = int(metres / step)
    for i in range(n + 1):
        x = i * step
        slope = (sideways(x + 1e-3) - sideways(x)) / 1e-3
        out.append((t0 + x, x, sideways(x), math.atan(slope)))
    return out


def test_a_car_on_the_line_scores_nothing():
    row = s.scores(track(lambda x: 0.0), [(t, 0.0) for t in range(40)], EAST)
    assert row['start_offset_m'] == pytest.approx(0.0)
    assert row['swing_side_m'] == pytest.approx(0.0)
    assert row['swing_heading_deg'] == pytest.approx(0.0)
    assert row['wander_rms_m'] == pytest.approx(0.0)
    assert row['straight_steer_rate'] == pytest.approx(0.0)
    assert math.isnan(row['recovery_overshoot_m'])      # it started on the line


def test_the_start_swing_counts_only_the_first_five_metres():
    # A swing of 0.5 m left at 2.5 m, back on the line by 5 m; then 1 m off at 20 m.
    def side(x):
        if x <= 5.0:
            return 0.5 * math.sin(math.pi * x / 5.0)
        return 1.0 * math.sin(math.pi * (x - 15.0) / 10.0) if 15.0 <= x <= 25.0 else 0.0
    row = s.scores(track(side), [], EAST)
    assert row['swing_side_m'] == pytest.approx(0.5, abs=0.01)
    # The slope at the start: atan(0.5 pi / 5) = 17.4 deg.
    assert row['swing_heading_deg'] == pytest.approx(17.4, abs=0.5)
    assert row['wander_max_m'] == pytest.approx(1.0, abs=0.01)
    assert math.isnan(row['straight_steer_rate'])     # no steering samples


def test_sideways_is_left_positive_and_follows_the_line_heading():
    # A line north through (5, 5): a car at (4, 6) facing north-west is 1 m left of it.
    [(t, along, side, heading)] = s.along_line([(0.0, 4.0, 6.0, math.radians(135.0))],
                                               (5.0, 5.0, math.pi / 2))
    assert along == pytest.approx(1.0)
    assert side == pytest.approx(1.0)
    assert math.degrees(heading) == pytest.approx(45.0)


def test_the_wander_starts_after_ten_metres():
    row = s.scores(track(lambda x: 0.3 if x > 10.0 else 0.0), [], EAST)
    assert row['wander_rms_m'] == pytest.approx(0.3)
    assert row['wander_max_m'] == pytest.approx(0.3)
    assert row['swing_side_m'] == pytest.approx(0.0)


def test_the_steering_rate_from_moving_off():
    # Still for 1 s with the wheel turning fast (not counted), then 0.1 rad/s steady.
    steering = [(0.0, 0.0), (0.5, 0.5), (1.0, 0.0)] + [(1.0 + k, 0.1 * k) for k in range(1, 5)]
    row = s.scores(track(lambda x: 0.0), steering, EAST)
    assert row['straight_steer_rate'] == pytest.approx(0.1)


def test_a_recovery_from_one_metre_off():
    # Starts 1 m left, crosses 0.2 m to the right at 6 m, inside 0.25 m from 8 m on.
    def side(x):
        if x < 6.0:
            return 1.0 - 1.2 * x / 6.0
        return -0.2 + 0.2 * min(1.0, (x - 6.0) / 2.0)
    row = s.scores(track(side), [], EAST)
    assert row['start_offset_m'] == pytest.approx(1.0)
    assert row['swing_side_m'] == pytest.approx(1.0, abs=0.03)   # from moving off: 0.1 m on
    assert row['recovery_overshoot_m'] == pytest.approx(0.2, abs=0.01)
    # |y| <= 0.25 from x = 0.75 * 6 / 1.2 ... it last left the band at x = 3.75 m.
    assert row['recovery_settle_m'] == pytest.approx(3.8, abs=0.15)


def test_a_car_that_never_moves():
    row = s.scores([(t, 0.0, 0.5, 0.0) for t in range(10)], [], EAST)
    assert row['start_offset_m'] == pytest.approx(0.5)
    assert math.isnan(row['swing_side_m'])
    assert math.isnan(s.scores([], [], EAST)['swing_side_m'])


def test_mean_and_worst_skip_missing_numbers():
    a = dict.fromkeys(s.KEYS, 1.0)
    b = {k: math.nan for k in s.KEYS}
    b['swing_side_m'] = 3.0
    assert s.mean_row([a, b, None])['swing_side_m'] == pytest.approx(2.0)
    assert s.mean_row([a, b])['wander_rms_m'] == pytest.approx(1.0)
    assert s.worst_row([a, b])['swing_side_m'] == pytest.approx(3.0)
    assert math.isnan(s.mean_row([b])['wander_rms_m'])
