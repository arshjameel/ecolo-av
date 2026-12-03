"""The campus's roads as a Lanelet2 map (tools/campus_lanelet.py)."""

import math
from pathlib import Path
import sys
from xml.etree import ElementTree

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
campus_lanelet = pytest.importorskip('campus_lanelet')


def roads():
    """Return a T: a one-way road east with 2 lanes, then a two-way road north."""
    return [
        {'points': [[0, 0], [50, 0]], 'width': 7.0, 'oneway': True, 'name': 'East'},
        {'points': [[50, 0], [50, 40]], 'width': 7.0, 'oneway': False, 'name': 'North'},
    ]


def test_lane_counts_follow_the_width():
    assert campus_lanelet.lane_counts(7.0, True) == (2, 0)
    assert campus_lanelet.lane_counts(7.0, False) == (1, 1)
    assert campus_lanelet.lane_counts(10.5, False) == (2, 1)
    assert campus_lanelet.lane_counts(3.5, False) == (1, 1)


def test_an_offset_line_keeps_its_distance():
    line = campus_lanelet.offset([(0, 0), (10, 0), (10, 10)], 1.0)
    assert line[0] == pytest.approx((0, 1))
    assert line[-1] == pytest.approx((9, 10))
    assert line[1] == pytest.approx((9, 1))     # the corner, mitred


def test_each_lane_is_a_lanelet_and_the_ends_are_joined():
    osm, report = campus_lanelet.build(roads())
    assert report['lanes'] == 4              # 2 east, 1 north, 1 south
    # Both east lanes go on north. North's top is a dead end: it turns round onto south.
    # South can't go on east against the one way: it turns round onto north too.
    assert report['joins'] == 4


def test_the_file_is_lanelet2_osm():
    osm, _ = campus_lanelet.build(roads())
    root = ElementTree.fromstring(campus_lanelet.to_xml(osm, (45.386, -75.696)))
    lanelets = [r for r in root.iter('relation')
                if any(t.get('v') == 'lanelet' for t in r.iter('tag'))]
    assert len(lanelets) == 8                # 4 lanes and 4 joins
    node = root.find('node')
    assert math.isfinite(float(node.get('lat'))) and node.find('tag').get('k') == 'local_x'


def test_roads_are_cut_where_another_road_crosses_them_mid_way():
    """Two streets crossing in the middle of both: four roads, joined at the crossing."""
    graph = campus_lanelet.campus_graph
    d = 0.0001                       # about 11 m of latitude
    nodes = {'w': (45.386, -75.696 - 2 * d), 'm': (45.386, -75.696),
             'e': (45.386, -75.696 + 2 * d), 's': (45.386 - d, -75.696),
             'n': (45.386 + d, -75.696), 'x': (45.386 + 2 * d, -75.696)}
    ways = {'1': ({'highway': 'service'}, ['w', 'm', 'e']),
            '2': ({'highway': 'service', 'oneway': '-1'}, ['s', 'm', 'n', 'x'])}
    osm_data = graph.Osm(nodes, ways, [])
    roads = campus_lanelet.roads_from_osm(osm_data, ('service',), (45.386, -75.696))
    assert len(roads) == 4                   # each street cut at m; n is only on way 2
    one_way = [r for r in roads if r['oneway']]
    assert len(one_way) == 2
    # oneway=-1: driven against the way's order, so from x down to s.
    assert one_way[0]['points'][0][1] > one_way[0]['points'][-1][1]
    _, report = campus_lanelet.build(roads)
    assert report['joins'] > 0


def test_a_stop_sign_binds_the_road_end_it_is_near():
    line = [(0, 0), (50, 0), (100, 0)]
    assert campus_lanelet.stop_ends(line, [2]) == {'stop_at_end': True}
    assert campus_lanelet.stop_ends(line, [0]) == {'stop_at_start': True}
    assert campus_lanelet.stop_ends(line, [1]) == {}      # 50 m from both: too far
    assert campus_lanelet.stop_ends(line, []) == {}


def test_a_stop_line_is_painted_across_the_lanes_that_stop_up_to_the_line():
    """The world's white bar (campus_world.py): its far edge on the Lanelet2 stop line."""
    t = roads()
    t[0]['stop_at_end'] = True      # one way, east: the whole road stops before x = 50
    t[1]['stop_at_start'] = True    # two way: heading south, its right half stops before y = 0
    east, south = campus_lanelet.stop_bars(t)
    # Set back from the junction by half the road met (7 m wide) and STOP_MARGIN.
    back = 3.5 + campus_lanelet.STOP_MARGIN
    xs = sorted({round(x, 6) for x, _ in east})
    ys = sorted({round(y, 6) for _, y in east})
    assert xs == [50.0 - back - campus_lanelet.STOP_BAR, 50.0 - back] and ys == [-3.5, 3.5]
    # Heading south, the right is west: x from 46.5 to 50, y from the line up the bar's depth.
    assert sorted({round(x, 6) for x, _ in south}) == [46.5, 50.0]
    assert sorted({round(y, 6) for _, y in south}) == [back, back + campus_lanelet.STOP_BAR]
    assert campus_lanelet.stop_bars(roads()) == []


def test_a_stop_line_stands_before_the_road_it_meets_not_in_it():
    t = roads()
    assert campus_lanelet.setbacks(t) == [(4.5, 0.0), (0.0, 4.5)]
    # A dead end has no road to stay out of; a short road keeps half a metre.
    short = [{'points': [[0, 0], [2, 0]], 'width': 7.0, 'oneway': True},
             {'points': [[2, 0], [2, 9]], 'width': 20.0, 'oneway': True}]
    assert campus_lanelet.setbacks(short)[0] == (1.5, 0.0)


def test_each_stop_has_a_sign_beside_the_road_facing_the_traffic():
    t = roads()
    t[0]['stop_at_end'] = True
    (stop,) = campus_lanelet.stop_signs(t)
    assert (stop['x'], stop['y']) == pytest.approx((45.5, 0.0))
    assert stop['heading'] == pytest.approx(0.0)            # the traffic drives east
    x, y, yaw = stop['sign']
    # Right of the traffic (south), SIGN_OUT beyond the kerb, at the line, facing west.
    assert (x, y) == pytest.approx((45.5, -3.5 - campus_lanelet.SIGN_OUT))
    assert abs(yaw) == pytest.approx(math.pi)
    assert stop['road'] == 'East'
    # A one-way road's start binds nobody: no sign there for traffic that never comes.
    t[0]['stop_at_start'] = True
    assert len(campus_lanelet.stop_signs(t)) == 1


def test_back_along_walks_back_over_corners():
    p, h = campus_lanelet.back_along([(0, 0), (10, 0), (10, 10)], 12.0)
    assert p == pytest.approx((8.0, 0.0)) and h == pytest.approx(0.0)
    p, h = campus_lanelet.back_along([(0, 0), (10, 0), (10, 10)], 0.0)
    assert p == pytest.approx((10.0, 10.0)) and h == pytest.approx(math.pi / 2)


def test_a_stop_sign_gives_each_lane_ending_there_a_stop_line_and_a_rule():
    """The T, a stop sign at the one-way road's end: both its lanes stop there."""
    t = roads()
    t[0]['stop_at_end'] = True
    osm, report = campus_lanelet.build(t)
    assert report['stops'] == 2
    root = ElementTree.fromstring(campus_lanelet.to_xml(osm, (45.386, -75.696)))
    ways = {w.get('id'): {t.get('k'): t.get('v') for t in w.iter('tag')}
            for w in root.iter('way')}
    rules = [r for r in root.iter('relation')
             if any(t.get('v') == 'traffic_sign' for t in r.iter('tag'))]
    for rule in rules:
        roles = {m.get('role'): m.get('ref') for m in rule.iter('member')}
        assert ways[roles['ref_line']]['type'] == 'stop_line'
        assert ways[roles['refers']] == {'type': 'traffic_sign', 'subtype': 'stop'}
    bound = [r for r in root.iter('relation')
             if any(m.get('role') == 'regulatory_element' for m in r.iter('member'))]
    assert len(bound) == 2                   # the two east lanes, not the north road's


def test_a_line_is_trimmed_at_either_end():
    """Trim cuts metres off each end, or keeps a line too short whole."""
    line = [(0, 0), (10, 0), (10, 10)]
    assert campus_lanelet.trim(line, 2.0, 3.0) == [(2.0, 0.0), (10, 0), (10.0, 7.0)]
    assert campus_lanelet.trim(line, 0.0, 0.0) == line
    assert campus_lanelet.trim(line, 15.0, 15.0) == line       # too short: kept whole


def test_lanes_stop_short_of_a_junction_but_not_of_a_dead_end():
    """
    set_back: a lane stops short of a junction by the stop line's setback (2 Dec).

    The helper's first version (1 Dec) cut a fixed 6 m; the stop line stands half the road
    met and STOP_MARGIN back (4.5 m here), and a lane must reach its line, so the lanes now
    end there: the line at the lane's end, and the lane outside the road it meets.
    """
    assert campus_lanelet.set_back(roads()) == [(4.5, 0.0), (0.0, 4.5)]
    osm, _ = campus_lanelet.build(roads())
    where = {n: (x, y) for n, x, y in osm.nodes}
    ways = {w: nodes for w, nodes, _ in osm.ways}
    east = [where[n] for n in ways[osm.ways[0][0]]]           # the east road's right edge
    assert east[0] == pytest.approx((0.0, -3.5))              # the west end: a dead end
    assert east[-1] == pytest.approx((45.5, -3.5))
    # A short road gives up at most a third of itself at each end (6 m: 2 m each).
    short = [{'points': [[0, 0], [6, 0]], 'width': 7.0, 'oneway': True},
             {'points': [[6, 0], [6, 6]], 'width': 7.0, 'oneway': True},
             {'points': [[-6, 0], [0, 0]], 'width': 7.0, 'oneway': True}]
    assert campus_lanelet.set_back(short)[0] == pytest.approx((2.0, 2.0))


def test_a_lane_reaches_its_stop_line():
    """Each stop line lies across its lane's end, never beyond it (the car stops in the lane)."""
    t = roads()
    t[0]['stop_at_end'] = True
    osm, _ = campus_lanelet.build(t)
    where = {n: (x, y) for n, x, y in osm.nodes}
    kind = {w: tags['type'] for w, _, tags in osm.ways}
    ways = {w: nodes for w, nodes, _ in osm.ways}
    lines = [[where[n] for n in ways[w]] for w in ways if kind[w] == 'stop_line']
    assert len(lines) == 2
    ends = {tuple(round(c, 6) for c in where[nodes[-1]])
            for w, nodes in ways.items() if kind[w] == 'line_thin'}
    for line in lines:
        for p in line:
            assert tuple(round(c, 6) for c in p) in ends
    # The same place as the painted line (stop_signs, which campus_world.py paints).
    (stop,) = campus_lanelet.stop_signs(t)
    assert (stop['x'], stop['y']) == pytest.approx((45.5, 0.0))


def test_a_bezier_leaves_and_arrives_along_the_headings():
    """A join curve starts and ends on its lanes, along them, its points about 1 m apart."""
    curve = campus_lanelet.bezier((0, 0), 0.0, (6, 6), math.pi / 2)
    assert curve[0] == pytest.approx((0, 0)) and curve[-1] == pytest.approx((6, 6))
    assert campus_lanelet.heading(curve[0], curve[1]) == pytest.approx(0.0, abs=0.2)
    assert campus_lanelet.heading(curve[-2], curve[-1]) == pytest.approx(math.pi / 2, abs=0.2)
    gaps = [math.dist(a, b) for a, b in zip(curve, curve[1:])]
    assert max(gaps) <= 1.5 * campus_lanelet.JOIN_SPACING


def test_no_join_steps_backwards():
    """
    Each join's bounds go on the way the lane coming in went (1 Dec).

    Until then the lanes ran to the junction and the join was one straight step from one
    lane's end to the next's start: on a turn that step pointed backwards, and the route
    level's line looped there.
    """
    osm, _ = campus_lanelet.build(roads())
    where = {n: (x, y) for n, x, y in osm.nodes}
    ways = {w: nodes for w, nodes, _ in osm.ways}
    joins = [members for _, members, tags in osm.relations if tags.get('turn') == 'yes']
    assert joins
    for members in joins:
        for _, role, ref in members:
            points = [where[n] for n in ways[ref]]
            assert len(points) >= 3, 'a curve, not one step'
            steps = [campus_lanelet.heading(a, b) for a, b in zip(points, points[1:])]
            for h0, h1 in zip(steps, steps[1:]):
                assert abs(math.remainder(h1 - h0, math.tau)) < math.radians(60), role


R = 3.572       # m: the planner's radius today (vehicle.yaml: full lock x 1.25)


def crossroads():
    """Two two-way 7 m roads crossing at the origin, 50 m arms, a stop sign on each arm."""
    arms = [(50, 0), (0, 50), (-50, 0), (0, -50)]
    return [{'points': [[x, y], [0, 0]], 'width': 7.0, 'oneway': False, 'name': f'arm{k}',
             'stop_at_end': True} for k, (x, y) in enumerate(arms)]


def lanelets_of(osm):
    """Each join's, lane's and turn-round's (left points, right points), from the map."""
    where = {n: (x, y) for n, x, y in osm.nodes}
    ways = {w: [where[n] for n in nodes] for w, nodes, _ in osm.ways}
    out = {'join': [], 'lane': [], 'turn_round': []}
    for _, members, tags in osm.relations:
        if tags.get('type') != 'lanelet':
            continue
        roles = {role: ref for _, role, ref in members if role in ('left', 'right')}
        left, right = ways[roles['left']], ways[roles['right']]
        # A dead end's turn-round shares the road's middle line at both its ends.
        kind = ('lane' if tags.get('turn') != 'yes' else
                'turn_round' if math.dist(left[0], left[-1]) < 0.1 else 'join')
        out[kind].append((left, right))
    return out


def middle(left, right):
    """Return the middle of each pair, as lanelet-map takes it of lines drawn in pairs."""
    return [((a[0] + b[0]) / 2, (a[1] + b[1]) / 2) for a, b in zip(left, right)]


def turns(line):
    """Return (metres, radians) at each inner point of a line."""
    return [((math.dist(a, b) + math.dist(b, c)) / 2.0,
             abs(math.remainder(campus_lanelet.heading(b, c) - campus_lanelet.heading(a, b),
                                math.tau)))
            for a, b, c in zip(line, line[1:], line[2:])]


def test_a_right_turn_between_stop_lines_has_no_room_at_the_cars_radius():
    """
    Between 4.5 m setbacks a right turn has room for a 2.75 m radius (2 Dec).

    turn_join swings onto the lane at the car's radius instead, landing past its start;
    a left turn has room (6.25 m), and lands by it.
    """
    pieces, past = campus_lanelet.turn_join((-4.5, -1.75), 0.0, (-1.75, -4.5), -math.pi / 2, R)
    assert past == pytest.approx(4.15, abs=0.05)
    assert all(abs(k) <= 1.0 / R + 1e-9 for _, k in pieces)
    x, y, h = campus_lanelet.run_pieces((-4.5, -1.75), 0.0, pieces, math.inf)
    assert (x, y) == pytest.approx((-1.75, -4.5 - past), abs=1e-6)
    assert math.remainder(h + math.pi / 2, math.tau) == pytest.approx(0.0, abs=1e-6)
    pieces, past = campus_lanelet.turn_join((-4.5, -1.75), 0.0, (1.75, 4.5), math.pi / 2, R)
    assert past == 0.0
    assert max(abs(k) for _, k in pieces) == pytest.approx(1.0 / 6.25)   # the widest
    x, y, _ = campus_lanelet.run_pieces((-4.5, -1.75), 0.0, pieces, math.inf)
    assert (x, y) == pytest.approx((1.75, 4.5), abs=1e-6)


def test_a_join_straight_on_or_across_lanes_lands_on_its_lane():
    pieces, past = campus_lanelet.turn_join((0, 0), 0.0, (9, 0), 0.0, R)
    assert past == 0.0 and pieces == [(9.0, 0.0)]
    # A lane to the left, 3.5 m over in 12 m: an S, wider than the car turns.
    pieces, past = campus_lanelet.turn_join((0, 0), 0.0, (12, 3.5), 0.0, R)
    assert past == 0.0 and all(abs(k) <= 1.0 / R for _, k in pieces)
    x, y, h = campus_lanelet.run_pieces((0, 0), 0.0, pieces, math.inf)
    assert (x, y, h) == pytest.approx((12, 3.5, 0.0), abs=1e-6)


def test_every_join_at_a_crossroads_turns_within_the_cars_radius():
    """
    The joins' middles turn no tighter than R (2 Dec), as lanelet-map reads them.

    The right turns need more room than the 4.5 m to the stop line: the lanes out of the
    junction start later (`started_later`), never the lanes into it.
    """
    osm, report = campus_lanelet.build(crossroads(), R)
    assert report['joins'] == 16 and report['turn_rounds'] == 4     # the arms' far ends
    assert report['tighter'] == 0 and report['bezier'] == 0
    assert report['started_later'] == 4
    joins = lanelets_of(osm)['join']
    assert len(joins) == 12
    for left, right in joins:
        assert len(left) == len(right)          # in pairs
        for metres, turn in turns(middle(left, right)):
            assert turn / metres <= 1.02 / R, (left[0], left[-1])


def test_join_bounds_never_cross_and_have_no_kink():
    """Each pair a lane apart, left on the left; no step of a bound turns sharply."""
    osm, _ = campus_lanelet.build(crossroads(), R)
    for left, right in lanelets_of(osm)['join']:
        for k, (a, b) in enumerate(zip(left, right)):
            assert math.dist(a, b) == pytest.approx(3.5, abs=0.05)
            j = min(k, len(left) - 2)
            ahead = campus_lanelet.heading(left[j], left[j + 1])
            across = campus_lanelet.heading(b, a)          # right to left
            square = math.remainder(across - ahead, math.tau)
            assert square == pytest.approx(math.pi / 2, abs=0.2)
        for line in (left, right):
            assert all(turn < math.radians(25) for _, turn in turns(line))


def test_joins_leave_and_reach_the_lanes_along_them():
    """A join's first and last steps run the way its lanes run there: no heading kink."""
    osm, _ = campus_lanelet.build(crossroads(), R)
    parts = lanelets_of(osm)
    ends = {}
    for left, right in parts['lane']:
        line = middle(left, right)
        ends[tuple(round(c, 3) for c in line[0])] = campus_lanelet.heading(*line[:2])
        ends[tuple(round(c, 3) for c in line[-1])] = campus_lanelet.heading(*line[-2:])
    for left, right in parts['join']:
        line = middle(left, right)
        for point, step in ((line[0], line[:2]), (line[-1], line[-2:])):
            lane = ends[tuple(round(c, 3) for c in point)]
            assert abs(math.remainder(campus_lanelet.heading(*step) - lane, math.tau)) < 0.15


def test_at_a_crossroads_the_stop_lines_stay_on_the_lane_ends():
    """The lanes into the junction end on their stop lines, 4.5 m back, as before 2 Dec."""
    osm, report = campus_lanelet.build(crossroads(), R)
    assert report['stops'] == 4
    where = {n: (x, y) for n, x, y in osm.nodes}
    kind = {w: tags['type'] for w, _, tags in osm.ways}
    ways = {w: nodes for w, nodes, _ in osm.ways}
    ends = {tuple(round(c, 6) for c in where[nodes[-1]])
            for w, nodes in ways.items() if kind[w] == 'line_thin'}
    lines = [[where[n] for n in ways[w]] for w in ways if kind[w] == 'stop_line']
    assert len(lines) == 4
    for line in lines:
        for p in line:
            assert tuple(round(c, 6) for c in p) in ends
            assert max(abs(p[0]), abs(p[1])) == pytest.approx(4.5)
    assert [(s['x'], s['y']) for s in campus_lanelet.stop_signs(crossroads())] == \
        pytest.approx([(4.5, 1.75), (-1.75, 4.5), (-4.5, -1.75), (1.75, -4.5)])


def test_with_no_room_on_a_short_road_a_join_turns_tighter_but_still_lands():
    """A road too short to start later: the widest smaller radius that lands, counted."""
    t = crossroads()
    t[3]['points'] = [[0, -6], [0, 0]]        # the south arm 6 m: a third, 2 m, cut
    _, report = campus_lanelet.build(t, R)
    assert report['tighter'] > 0 and report['bezier'] == 0
