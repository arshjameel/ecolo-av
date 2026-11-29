"""Putting the open simulator's car at a rung's start (tools/sim_place.py): no ROS."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import ladder  # noqa: E402
import sim_place  # noqa: E402


def test_each_built_ground_rung_has_a_start_in_the_dry_runs_world():
    import dry_run
    world = next(a.split(':=')[1] for a in dry_run.SIM_ARGS if a.startswith('world:='))
    starts = {r['id']: sim_place.start_for(r, world) for r in ladder.load_rungs()
              if ladder.built(r)}
    assert starts['stands']['jacks'] == 'up', 'rung 1 on stands'
    assert all(starts[r]['jacks'] == 'down' for r in ('speed', 'straight', 'navigate'))
    # Rungs 1 to 3 start where the dry run puts the car, so the first needs no move.
    start_x = float(next(a.split(':=')[1] for a in dry_run.SIM_ARGS
                         if a.startswith('start_x:=')))
    assert starts['stands']['x'] == starts['straight']['x'] == start_x


def test_the_straight_has_room_on_the_plane_and_never_reaches_the_stop_sign():
    straight = sim_place.start_for(ladder.find(ladder.load_rungs(), 'straight'), 'road')
    # road.sdf: a 400 m plane (x up to 200); the stop sign at (25, -2), off the lane.
    room = 200.0 - straight['x']
    assert room > 169.0 + 10.0, 'rung 3 may drive 169 m at up to 3 m/s'
    assert straight['y'] == 0.0, 'down the middle: 2 m from the sign even passing it'


def test_a_world_without_a_start_leaves_the_car():
    stands = ladder.find(ladder.load_rungs(), 'stands')
    assert sim_place.start_for(stands, 'campus') is None
    assert sim_place.start_for({'number': '9'}, 'road') is None


def test_the_car_is_moved_only_when_it_is_off_its_start():
    start = {'x': -180.0, 'y': 0.0, 'yaw': 0.0, 'jacks': 'down'}
    assert not sim_place.needs_move((-179.6, 0.2, 0.05), start)
    assert sim_place.needs_move((-150.0, 0.0, 0.0), start)
    assert sim_place.needs_move((-180.0, 0.0, 0.3), start), 'turned'
    assert sim_place.needs_move(None, start), 'not heard: put it there'
    metres, radians = sim_place.off_by((-180.0, 0.0, 2 * math.pi - 0.01), start)
    assert metres == 0.0 and radians < 0.02, 'the heading wraps'


def test_a_yaw_from_a_quaternion_and_the_words():
    assert abs(sim_place.yaw_of((0.0, 0.0, math.sin(0.4), math.cos(0.4))) - 0.8) < 1e-9
    said = sim_place.words({'code': 0, 'said': ['a', 'b']})
    assert said == 'Placed: a; b'
    assert sim_place.words({'code': 2, 'said': ['no']}).startswith('REFUSED')


def test_without_sim_nothing_is_asked(capsys):
    assert sim_place.main(['--rung', 'stands', '--json']) == sim_place.NOT_A_SIM
    assert '--sim is needed' in capsys.readouterr().out
