"""Rung 7's numbers (tools/people_measures.py) and its answer (rung_ground's `things`)."""
import json
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import people_measures as pm  # noqa: E402
import rung_ground  # noqa: E402


def drive(speeds, x0=0.0, dt=0.1, t0=0.0):
    """Return a car truth along x at these speeds: [[t, x, y, yaw, v], ...]."""
    out, x = [], x0
    for k, v in enumerate(speeds):
        out.append([t0 + k * dt, x, 0.0, 0.0, v])
        x += v * dt
    return out


def case(name, speeds, start=(10.0, -4.0), velocity=(0.0, 0.0), walks=0.0, off=0.1,
         states=None, reached=True):
    track = drive(speeds)
    things = []
    for t, *_ in track[::1]:
        x, y = pm.truth_at({'start': start, 'velocity': velocity, 'placed': 0.0,
                            'walks': walks}, t)
        fx, fy = pm.truth_at({'start': start, 'velocity': velocity, 'placed': 0.0,
                              'walks': walks}, t + 1.0)
        things.append([t, [[1, 'unknown', x + off, y, [[1.0, fx, fy, 0.3]]],
                           [2, 'unknown', 50.0, 50.0, []]]])
    end = track[-1][1]
    return {'case': name, 'start': list(start), 'velocity': list(velocity), 'placed': 0.0,
            'walks': walks, 'size': 0.5, 'front': 1.8, 'width': 1.0, 'goal': [end, 0.0],
            'reached': reached, 'track': track, 'things': things,
            'states': states or [[0.0, 'DRIVE', '-', 0.0, math.inf]]}


def test_the_truth_stands_until_it_walks():
    c = {'start': [1.0, 2.0], 'velocity': [0.5, -1.0], 'placed': 0.0, 'walks': 2.0}
    assert pm.truth_at(c, 1.0) == (1.0, 2.0)
    assert pm.truth_at(c, 4.0) == (2.0, 0.0)


def test_found_followed_and_the_place_one_second_on():
    tr = pm.tracking(case('parallel', [1.0] * 50, velocity=(-1.2, 0.0)))
    assert tr.found and abs(tr.found_after) < 1e-9
    assert tr.follows and abs(tr.mean - 0.1) < 1e-9
    assert tr.ahead_n == 50 and tr.ahead_mean < 1e-9 and tr.ahead_inside == 1.0


def test_a_standstill_short_of_the_goal_is_a_false_stop_and_slowing_is_not():
    slowed = case('parallel', [1.0] * 20 + [0.4] * 20 + [1.0] * 20, velocity=(-1.2, 0.0))
    assert pm.stops(slowed) == [] and pm.judge(slowed).passed
    stood = case('parallel', [1.0] * 20 + [0.0] * 20 + [1.0] * 60, velocity=(-1.2, 0.0))
    found = pm.stops(stood)
    assert len(found) == 1 and abs(found[0][1] - 2.0) < 0.11
    v = pm.judge(stood)
    assert not v.passed and 'no false stop' in v.words


def test_the_box_fails_on_a_stop_reason_of_its_own():
    states = [[0.0, 'DRIVE', '-', 0.0, math.inf], [1.0, 'APPROACH', 'person', 0.5, 2.0]]
    v = pm.judge(case('box', [1.0] * 50, start=(15.0, -3.5), states=states))
    assert not v.passed and 'APPROACH(person)' in v.words


def test_the_crossing_walker_is_judged_on_the_gap_ahead_of_the_bumper():
    # The walker crosses at x = 12 from y = -4 at 1 m/s; the car stops at x = 8.
    speeds = [1.0] * 60 + [0.0] * 60 + [1.0] * 40
    c = case('crossing', speeds, start=(12.0, -4.0), velocity=(0.0, 1.0), walks=3.0)
    clear = pm.clearance(c)
    assert math.isfinite(clear) and clear > pm.CLEAR
    assert pm.judge(c).passed
    # Driven straight on, it would have hit them.
    hit = case('crossing', [1.0] * 200, start=(12.0, -4.0), velocity=(0.0, 1.0), walks=6.0)
    assert pm.clearance(hit) < pm.CLEAR and not pm.judge(hit).passed


def test_the_rung_answer_reads_a_run_folder(tmp_path):
    cases = [case('box', [1.0] * 50, start=(15.0, -3.5)),
             case('parallel', [1.0] * 50, velocity=(-1.2, 0.0)),
             case('crossing', [1.0] * 60 + [0.0] * 60 + [1.0] * 40, start=(12.0, -4.0),
                  velocity=(0.0, 1.0), walks=3.0)]
    (tmp_path / 'people.json').write_text(json.dumps(cases))
    steps = [{'step': c['case'], 'number': '7', 'status': 'PASS', 'detail': ''}
             for c in cases]
    out = rung_ground.build('things', str(tmp_path), steps, True)
    assert out['verdict']['state'] == 'PASS', out['verdict']
    assert [g['id'] for g in out['graphs']] == ['box', 'parallel', 'crossing']
    assert all(g['t'] and g['measured'] for g in out['graphs'])
    empty = rung_ground.build('things', str(tmp_path / 'none'), steps, True)
    assert empty['verdict']['state'] == 'NOT FINISHED'


def test_standing_at_the_roads_own_stop_line_is_no_false_stop():
    states = [[0.0, 'DRIVE', '-', 0.0, math.inf], [1.5, 'APPROACH', 'stop_line', 0.3, 1.0],
              [4.5, 'GO', 'stop_line', 0.3, math.inf]]
    c = case('parallel', [1.0] * 20 + [0.0] * 25 + [1.0] * 60, velocity=(-1.2, 0.0),
             states=states)
    assert pm.stops(c) == [] and pm.judge(c).passed
    c['states'][1][2] = 'person'
    assert len(pm.stops(c)) == 1
