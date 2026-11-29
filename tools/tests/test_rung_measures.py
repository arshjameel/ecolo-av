"""The numbers behind rungs 2 to 4 (tools/rung_measures.py), on a pretend car: no ROS."""
from dataclasses import replace
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, os.path.join(ROOT, 'ros', 'drivers', 'aav_actuator_tests', 'test'))

import conftest  # noqa: E402,F401  (the actuator tests' source tree: ego, the car model)
from aav_actuator_tests import procedures as pr  # noqa: E402,I100
from aav_description.car_model import ActuatorConfig  # noqa: E402
import fake_car  # noqa: E402
import rung_measures as rm  # noqa: E402

SETTINGS = pr.Settings(cap=3.0)
META = {'wheelbase': 1.561, 'max_steering': 0.5, 'vehicle_yaml': {}}


def run(test, settings=SETTINGS):
    rows, _ = fake_car.drive(pr.plan(test, settings).steps)
    return rows


def test_the_model_that_drove_the_car_predicts_it():
    check = rm.model_check(run('brake'), META, 'brake', cfg=ActuatorConfig())
    assert not check.why and check.top > 2.5
    assert check.share < 0.10, check.share
    assert [s.phase for s in check.stops] == ['brake from 1', 'brake from 2', 'brake from 3']
    assert all(s.measured > 0 and s.passed for s in check.stops), check.stops
    assert [round(s.speed) for s in check.stops] == [1, 2, 3]
    assert check.passed


def test_a_model_with_the_wrong_numbers_fails():
    weak = rm.model_check(run('brake'), META, 'brake',
                          cfg=replace(ActuatorConfig(), max_brake=0.8))
    # Fed the same brake demand, the weak model never stands still: no stop passes.
    assert weak.stops and not any(s.passed for s in weak.stops)
    assert not math.isfinite(weak.stops[0].model) and not weak.passed
    slow = rm.model_check(run('brake'), META, 'brake',
                          cfg=replace(ActuatorConfig(), throttle_lag=1.5, max_accel=0.5))
    assert slow.share > rm.SPEED_SHARE and not slow.speed_ok and not slow.passed


def test_a_run_with_no_log_has_no_numbers():
    check = rm.model_check([], META, 'speed-up')
    assert check.why and not check.passed and not math.isfinite(check.share)


def held(wobble):
    """Return a hold run whose speed is the speed asked, give or take `wobble` m/s."""
    rows = run('hold')
    for i, r in enumerate(rows):
        if r['phase'].startswith('hold '):
            r['speed'] = r['cmd_speed'] + wobble * math.sin(i / 20.0)
    return rows


def test_a_steady_hold_passes_and_its_first_seconds_are_left_out():
    rows = held(0.05)
    for r in rows:      # a jump in the first 5 s of each hold is not judged
        if r['phase'].startswith('hold ') and r['t'] < 1.0 + min(
                q['t'] for q in rows if q['phase'] == r['phase']):
            r['speed'] += 0.5
    found = rm.hold_check(rows)
    assert [h.asked for h in found] == [1.0, 2.0]
    assert all(24.0 < h.seconds < 25.1 for h in found)
    assert all(abs(h.wander - 0.05) < 0.005 for h in found), found
    assert rm.hold_passed(found)
    assert not rm.hold_passed([])


def test_a_wandering_hold_fails():
    found = rm.hold_check(held(0.15))
    assert all(h.wander > rm.WANDER for h in found)
    assert not rm.hold_passed(found)


def test_the_hold_test_holds_1_then_2_under_the_cap_only():
    steps = pr.TESTS['hold'].build(SETTINGS)
    holds = [s for s in steps if s.phase.startswith(pr.HOLD_PHASE)]
    assert [(s.speed, s.value) for s in holds] == [(1.0, 30.0), (2.0, 30.0)]
    slow = pr.TESTS['hold'].build(pr.Settings(cap=1.0))     # the real car's cap
    assert [s.speed for s in slow if s.phase.startswith(pr.HOLD_PHASE)] == [1.0]


def test_a_straight_drive_has_no_drift_and_a_bent_one_does():
    rows = run('straight')
    straight = rm.drift_check(rows)
    assert straight.end.along > 9.5 and abs(straight.end.across) < 0.01
    assert straight.passed and len(straight.along) == len(straight.side)
    for r in rows:      # the same drive, 5 cm to the left for every metre along
        r['y'] = r['y'] + 0.05 * r['x']
    bent = rm.drift_check(rows)
    assert 0.4 < bent.end.across < 0.6 and not bent.passed
    none = rm.drift_check([{'t': 0.0, 'phase': 'stop', 'x': 0, 'y': 0, 'yaw': 0}])
    assert none.why == 'the straight never ran' and not none.passed


def test_a_drive_on_its_plan_passes_and_one_beside_it_does_not():
    plan = [(float(x), 0.0) for x in range(0, 21)]
    poses = [(0.1 * i, 0.1 * i, 0.05) for i in range(200)]
    nav = rm.navigate_check(poses, [(0.0, plan)], (20.0, 0.0, 0.0), True)
    assert abs(nav.mean - 0.05) < 1e-9 and nav.passed
    assert len(nav.gaps) == len(poses) and abs(nav.driven - 19.9) < 1e-6
    beside = rm.navigate_check([(t, x, 0.5) for t, x, _ in poses], [(0.0, plan)],
                               (20.0, 0.0, 0.0), True)
    assert abs(beside.mean - 0.5) < 1e-9 and not beside.passed
    lost = rm.navigate_check(poses, [(0.0, plan)], (20.0, 0.0, 0.0), False)
    assert not lost.passed, 'not reached: a fail, however close to the plan'
    assert rm.navigate_check([], [], (0, 0, 0), True).why


def test_rung_4_uses_the_open_simulator_only_on_a_route_it_knows():
    use, why = rm.pick_route('campus', (-195.0, -90.0))
    assert use and 'EDC' in why
    use, why = rm.pick_route('campus', (-100.0, -90.0))
    assert not use and 'drove it away' in why
    assert not rm.pick_route('empty', (0.0, 0.0))[0]
    assert not rm.pick_route('test_lot', None)[0]
    assert rm.OWN_WORLD in rm.ROUTES


def test_rung_4_has_a_route_on_the_dry_runs_road_clear_of_the_stop_sign():
    use, why = rm.pick_route('road', (-15.0, 0.3))
    assert use and 'road' in why
    assert not rm.pick_route('road', (-180.0, 0.0))[0], 'far from the start: not used'
    road = rm.ROUTES['road']
    (sx, sy), (gx, gy, _) = road['start'], road['goal']
    # road.sdf: the stop sign at (25, -2); its stop line at x = 25 (road.lanes.yaml).
    assert sy == gy == 0.0 and sx < gx < 25.0 - 5.0, 'down the lane, short of the sign'


def test_every_rung_4_start_in_the_ladder_is_its_routes_start():
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
    import ladder
    navigate = ladder.find(ladder.load_rungs(), 'navigate')
    for world, start in navigate['start'].items():
        assert (start['x'], start['y']) == rm.ROUTES[world]['start'], world
