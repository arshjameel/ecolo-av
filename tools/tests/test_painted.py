"""Rung 5's painted road (tools/painted.py): the costs, the shapes, the judge, the picture."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import painted as pt  # noqa: E402
import proving_ground as pg  # noqa: E402
import pytest  # noqa: E402
import rung_answer as ra  # noqa: E402
import rung_ground as rg  # noqa: E402
import yaml  # noqa: E402

P = pt.load()
B = pt.body()


def s_curve(speed=2.0, stop_at=None, stay_left=False):
    """Make a drive round the two cars: (t, x, y, yaw) every 0.1 s, base_link."""
    def y_at(x):
        def ease(a, b, ya, yb):
            k = (x - a) / (b - a)
            return ya + (yb - ya) * (1 - math.cos(math.pi * k)) / 2
        if x < 108:
            return -1.0
        if x < 114:
            return ease(108, 114, -1.0, 1.2)
        if x < 124 or stay_left and x < 160:
            return 1.2
        if x < 131:
            return ease(124, 131, 1.2, -1.0)
        return -1.0
    out, t, x = [], 0.0, P.start[0]
    while x <= P.goal[0]:
        if stop_at is not None and stop_at <= x < stop_at + 0.01:
            for _ in range(30):            # 3 s standing
                out.append((round(t, 3), x, y_at(x), 0.0))
                t += 0.1
            stop_at = None
        dy = y_at(x + 0.05) - y_at(x - 0.05)
        out.append((round(t, 3), x, y_at(x), math.atan2(dy, 0.1)))
        t += 0.1
        x += speed * 0.1
    return out


def test_the_description_is_rung_5s_start_and_goal():
    rungs = yaml.safe_load((pt.ROOT / 'tools' / 'ladder' / 'rungs.yaml').read_text())['rungs']
    rung = next(r for r in rungs if r['id'] == 'painted')
    start = rung['start']['proving_ground']
    assert (start['x'], start['y'], start['yaw']) == P.start
    assert rung['built'] and rung['needs'] == ['navigate']
    assert pg.STATIONS['painted']['goal'] == P.goal


def test_one_car_in_each_lane_spaced_for_the_turning_circle():
    right, left = P.cars
    assert right.y < 0 < left.y and right.x < left.x
    vehicle = yaml.safe_load(pt.VEHICLE.read_text())['vehicle']
    radius = 1.25 * vehicle['wheelbase'] / math.tan(vehicle['max_steering_angle'])
    # Across 1.8 m in two arcs, then the car's own length either side (painted.yaml).
    half = math.acos(1 - 0.9 / radius)
    need = (-B.rear + pt.CLEAR) + 2 * radius * math.sin(half) + (B.front + pt.CLEAR)
    assert left.rear - right.front >= 2 * need * 0.95
    # Neither car can be passed on its kerb side: under the car's width is left there.
    assert P.kerb[0] - (abs(right.y) + right.width / 2) < 2 * B.half_width


def test_the_costs_keep_right_and_wall_the_kerbs_and_cars():
    assert pt.cost(P, 100, P.lane_centre) == 0
    assert pt.cost(P, 100, 0.0) == P.centre_line
    assert pt.cost(P, 100, -0.75) == P.centre_line // 2
    assert pt.cost(P, 100, 1.5) == P.left_half
    assert pt.cost(P, 100, -3.2) == pt.LETHAL and pt.cost(P, 100, 3.2) == pt.LETHAL
    assert pt.cost(P, 120, -1.5) == pt.LETHAL and pt.cost(P, 140, 1.5) == pt.LETHAL
    assert pt.cost(P, 80, 3.2) == 0, 'only the stretch is painted'
    # The left half dearer than the right everywhere across.
    for k in range(1, 12):
        y = 0.25 * k
        if y < P.kerb[0]:
            assert pt.cost(P, 100, y) > pt.cost(P, 100, -y)


def test_the_grid_is_the_stretch_kerb_to_kerb():
    g = pt.grid(P)
    assert (g.width, g.height) == (320, 28) and len(g.costs) == g.width * g.height
    assert g.origin == (90.0, -3.5)
    # Each car's cells: 4.4 x 1.8 m in 0.25 m cells, its centres inside: 18 x 7 or so.
    lethal = sum(1 for c in g.costs if c == pt.LETHAL)
    kerbs = 2 * 2 * g.width
    assert 2 * 16 * 7 <= lethal - kerbs <= 2 * 18 * 8


def test_clearance_to_a_car_and_the_kerbs():
    right = P.cars[0]
    # Beside the right-lane car, 1 m left of its side.
    c = pt.clearances(P, (right.x - 1.0, right.y + right.width / 2 + 1.0 + B.half_width, 0.0),
                      B)
    assert c['right_car'] == pytest.approx(1.0)
    # Right behind it, nose 0.5 m short.
    c = pt.clearances(P, (right.rear - 0.5 - B.front, right.y, 0.0), B)
    assert c['right_car'] == pytest.approx(0.5)
    assert c['right kerb'] == pytest.approx(P.kerb[0] - abs(right.y) - B.half_width)
    assert pt.clearances(P, (right.x, right.y, 0.0), B)['right_car'] == 0.0


def test_the_s_curve_passes():
    v = pt.judge(P, s_curve(), True, B)
    assert v.passed, v.words
    assert min(v.nearest.values()) >= pt.CLEAR
    assert v.left_share < 0.02


def test_a_stop_on_the_way_fails_and_one_at_the_goal_does_not():
    v = pt.judge(P, s_curve(stop_at=126.0), True, B)
    assert not v.passed and len(v.stops) == 1 and 'stop' in v.words
    track = s_curve()
    end = track[-1]
    track += [(end[0] + 0.1 * k, end[1], end[2], end[3]) for k in range(1, 40)]
    assert pt.judge(P, track, True, B).passed


def test_staying_left_fails_keep_right():
    v = pt.judge(P, s_curve(stay_left=True), True, B)
    assert not v.right and not v.passed and 'MORE than' in v.words


def test_touching_and_not_reaching_fail():
    straight = [(0.1 * k, P.start[0] + 0.2 * k, -1.5, 0.0) for k in range(300)]
    v = pt.judge(P, straight, True, B)
    assert not v.clear and v.nearest['right_car'] == 0.0
    assert not pt.judge(P, s_curve(), False, B).passed
    assert pt.judge(P, [], True, B).why


def test_where_it_runs():
    assert pt.pick('proving_ground', P.start[:2], P)[0]
    assert not pt.pick('proving_ground', (0.0, 0.0), P)[0]
    assert not pt.pick('road', P.start[:2], P)[0]
    assert not pt.pick('proving_ground', None, P)[0]
    assert pt.pick('proving_ground', (0.0, 0.0), P, anywhere=True)[0], '--show: anywhere'
    assert not pt.pick('road', None, P, anywhere=True)[0]


def test_the_picture_in_the_docs_is_the_description():
    path = pt.ROOT / 'docs' / 'img' / 'rung5-painted.svg'
    assert path.read_text() == pt.picture(P), (
        'run: pixi run python3 tools/painted.py --svg docs/img/rung5-painted.svg')


def test_the_world_draws_the_painted_cars_for_the_eye_only():
    sdf, _, solids = pg.build()
    for car in P.cars:
        assert f'painted_{car.name}' in sdf
        assert not [s for s in solids if s[0].startswith('painted_')]
    block = sdf[sdf.index('<model name="painted_right_car">'):]
    block = block[:block.index('</model>')]
    assert f'<visibility_flags>{pg.EYES_ONLY}</visibility_flags>' in block
    assert '<collision' not in block


def test_the_answer_and_its_graphs(tmp_path):
    track = s_curve()
    plan = [(x, y) for _, x, y, _ in track[::10]]
    (tmp_path / 'drive.yaml').write_text(yaml.safe_dump(
        {'poses': [list(q) for q in track], 'plans': [[0.0, [list(q) for q in plan]]],
         'reached': True}))
    steps = [{'step': 'painted', 'number': '5', 'status': 'PASS', 'detail': ''}]
    a = rg.build('painted', str(tmp_path), steps, True)
    assert a['verdict']['state'] == 'PASS', a['verdict']
    path, room = a['graphs']
    assert len(path['shapes']) == 5 and not path.get('missing')
    assert room['rows'][0][1].endswith('m')
    picture = ra.svg(path)
    assert picture.count('<polygon') == 5
    no_step = rg.build('painted', str(tmp_path), [], True)
    assert no_step['verdict']['state'] == 'NOT FINISHED'
