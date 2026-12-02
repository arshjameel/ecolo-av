"""lane_keep: the holds' light lane keeper, alone and on the pretend car."""

from dataclasses import replace
import math

from aav_actuator_tests import lane_keep as lk
from aav_actuator_tests import procedures as pr
from aav_actuator_tests import reports
from aav_sim_models.actuator_model import ActuatorConfig
import fake_car
import pytest

EAST = (0.0, 0.0, 0.0)


def test_on_the_line_it_steers_straight():
    assert lk.steer((5.0, 0.0, 0.0), EAST) == 0.0


def test_left_of_the_line_it_steers_right_and_back():
    assert lk.steer((5.0, 0.2, 0.0), EAST) == pytest.approx(-lk.CROSS_GAIN * 0.2)
    assert lk.steer((5.0, -0.2, 0.0), EAST) == pytest.approx(lk.CROSS_GAIN * 0.2)
    # Heading left of the line: steer right.
    assert lk.steer((5.0, 0.0, 0.05), EAST) == pytest.approx(-lk.HEADING_GAIN * 0.05)


def test_it_never_steers_past_its_limit():
    assert lk.steer((0.0, 5.0, 0.0), EAST) == pytest.approx(-lk.LIMIT)
    assert lk.steer((0.0, -5.0, -1.0), EAST) == pytest.approx(lk.LIMIT)


def test_the_line_s_own_heading_counts():
    # A line north through (2, 3); a car 0.5 m east of it (to its right), facing north.
    side, heading = lk.offsets((2.5, 10.0, math.pi / 2), (2.0, 3.0, math.pi / 2))
    assert side == pytest.approx(-0.5)
    assert heading == pytest.approx(0.0)
    assert lk.steer((2.5, 10.0, math.pi / 2), (2.0, 3.0, math.pi / 2)) > 0.0


def test_no_pose_or_no_line_is_open_loop():
    assert lk.steer(None, EAST) == 0.0
    assert lk.steer((1.0, 1.0, 0.0), None) == 0.0
    assert lk.steer((float('nan'), 1.0, 0.0), EAST) == 0.0


def test_only_the_holds_keep_the_line():
    settings = pr.Settings(cap=3.0)
    hold = pr.plan('hold', settings).steps
    assert all(s.keep_line for s in hold if s.speed)
    assert not any(s.keep_line for s in pr.plan('straight', settings).steps)


def furthest_off(rows, phases):
    return max(abs(r['y']) for r in rows if r['phase'].startswith(phases))


def test_a_hold_with_a_wander_stays_in_its_lane():
    # Wheels 2 deg off their straight: open loop, the hold's ~90 m would leave a 6 m road.
    cfg = replace(ActuatorConfig(), steer_offset=math.radians(2.0))
    steps = pr.plan('hold', pr.Settings(cap=3.0)).steps
    rows, runner = fake_car.drive(steps, cfg=cfg)
    assert not [d.step.phase for d in runner.done if d.timed_out]
    assert furthest_off(rows, ('hold', 'speed up')) < 1.0
    # Open loop, as before (no keeper), it would be metres off.
    loose = [replace(s, keep_line=False) for s in steps]
    rows_open, _ = fake_car.drive(loose, cfg=cfg)
    assert furthest_off(rows_open, ('hold', 'speed up')) > 3.0
    # The speed, which is what the hold judges, is held as well as before.
    kept, loose_holds = reports.holds(rows), reports.holds(rows_open)
    assert len(kept) == len(loose_holds) == 2
    for a, b in zip(kept, loose_holds):
        assert a.mean == pytest.approx(b.mean, abs=0.01)
        assert a.wander == pytest.approx(b.wander, abs=0.02)


def test_the_straight_still_measures_the_drift_open_loop():
    cfg = replace(ActuatorConfig(), steer_offset=0.01)
    rows, _ = fake_car.drive(pr.plan('straight', pr.Settings(cap=3.0)).steps, cfg=cfg)
    assert all(r['cmd_steer'] == 0.0 for r in rows)
