"""The proving ground (tools/proving_ground.py): current in git, its stations, room round them."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import proving_ground as pg  # noqa: E402
import pytest  # noqa: E402
import rung_measures as rm  # noqa: E402
import rung_things  # noqa: E402
import yaml  # noqa: E402

ROOT = pg.ROOT
RUNGS = yaml.safe_load((ROOT / 'tools' / 'ladder' / 'rungs.yaml').read_text())['rungs']
BODY = yaml.safe_load((ROOT / 'ros' / 'bringup' / 'aav_description' / 'config' /
                       'vehicle.yaml').read_text())['vehicle']['body']
FRONT = BODY['length'] - BODY['rear_overhang']
# tools/sim_check.py PEOPLE: (model, m ahead of the bumper, m left, along, across, goal).
CROSSING_AHEAD, WALKER_SIDE, PARALLEL_AHEAD = 20.0, -4.0, 22.0


@pytest.fixture(scope='module')
def built():
    return pg.build()


def test_the_world_in_git_is_what_the_tool_makes(built):
    sdf, files, _ = built
    assert pg.differences(sdf, files) == [], 'run: pixi run python3 tools/proving_ground.py'


def test_each_rungs_start_is_its_station():
    for rung in RUNGS:
        start = (rung.get('start') or {}).get('proving_ground')
        if rung['id'] not in pg.STATIONS:
            assert start is None, rung['id']
            continue
        station = pg.STATIONS[rung['id']]
        assert (start['x'], start['y'], start['yaw']) == station['start'], rung['id']
        assert start['jacks'] == station['jacks'], rung['id']
    route = rm.ROUTES['proving_ground']
    assert route['start'] == pg.STATIONS['navigate']['start'][:2]
    assert route['goal'] == pg.STATIONS['navigate']['goal']


def test_the_crossing_walker_steps_out_onto_the_crosswalk():
    x = pg.STATIONS['things']['start'][0] + FRONT + CROSSING_AHEAD
    assert abs(x - pg.CROSSWALK_X) < pg.CROSSWALK_WIDTH / 2


def test_rung_7_uses_the_open_simulator_only_on_the_proving_ground():
    assert rung_things.attach_plan('SIM', 'proving_ground')[0] == 'open'
    assert rung_things.attach_plan('SIM', 'road')[0] == 'own'
    assert rung_things.attach_plan('UNKNOWN', '')[0] == 'own'
    assert rung_things.attach_plan('REAL', '')[0] == 'refuse'


def near(solids, x, y, room):
    """Return the solid things whose box comes within `room` m of (x, y)."""
    return [name for name, sx, sy, hx, hy in solids
            if max(abs(x - sx) - hx, 0.0) ** 2 + max(abs(y - sy) - hy, 0.0) ** 2 < room ** 2]


def test_nothing_solid_in_the_lane_or_the_walkers_paths(built):
    _, _, solids = built
    # The lane, the length of every station: the car's half width and a metre more.
    lane = 0.5 * BODY['width'] + 1.0
    for x in range(int(pg.PAD_X) - 5, int(pg.PAINTED_END) + 10):
        assert near(solids, x, 0.0, lane) == [], x
    # Rung 7: the crossing walker's line across the road and on, the parallel walker's way.
    start = pg.STATIONS['things']['start'][0]
    for y in range(-5, 20):
        assert near(solids, pg.CROSSWALK_X, y, pg.CLEAR) == [], y
    for x in range(int(start) - 10, int(start + FRONT + PARALLEL_AHEAD) + 2):
        assert near(solids, x, WALKER_SIDE, 2.5) == [], x
    # Rung 4: the straight line from its start to its goal, with the car's room.
    (sx, sy, _), (gx, gy, _) = pg.STATIONS['navigate']['start'], pg.STATIONS['navigate']['goal']
    for k in range(21):
        x, y = sx + (gx - sx) * k / 20, sy + (gy - sy) * k / 20
        assert near(solids, x, y, 3.0) == [], (x, y)


def test_the_straight_has_a_post_every_5_m_and_a_number_every_10(built):
    sdf, files, _ = built
    steps = round((pg.STRAIGHT_END - pg.PAD_X) / pg.POST_EVERY)
    assert all(f'post_n_{k}"' in sdf and f'post_s_{k}"' in sdf for k in range(1, steps + 1))
    numbers = [n for n in files if n.startswith('textures/metres_')]
    assert len(numbers) == steps // 2
    assert 'textures/metres_180.png' in files


def test_the_grass_trees_and_roofs_are_named_for_the_cameras(built):
    sdf, files, _ = built
    assert '<visual name="grass">' in sdf, 'lawn.rs grows blades on a shape named grass'
    assert '<visual name="leaves">' in sdf and 'meshes/leaves.obj' in files, \
        "Christmas's lights find the crowns in a leaves mesh"
    assert '<visual name="roof">' in sdf, 'snow on the roofs'
    assert 'name="ravensim::sensors"' in sdf


def test_the_lot_and_crosswalk_are_on_the_empty_map():
    # The empty map (aav_navigation maps/empty.yaml): 200 m square round the origin.
    x0, x1, y0, y1 = pg.LOT
    assert -100 < x0 < x1 < 100 and -100 < y0 < y1 < 100
    assert -100 < pg.CROSSWALK_X < 100
    assert math.hypot(*pg.STATIONS['navigate']['goal'][:2]) < 100
