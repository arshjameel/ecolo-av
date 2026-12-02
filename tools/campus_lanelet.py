"""
The campus's roads as a Lanelet2 map (.osm), for lanelet-map. No ROS.

TODO 175, step 6: the route level's map, on the same roads the street router drives
(campus_site.yaml's kinds, campus_graph.drivable), cut at every junction. Each road
becomes one lanelet per lane, its
lines offset from the road's centre line (3.5 m lanes: a one-way road all one way, a
two-way road half each way). Where road ends meet (within JOIN m), each lane stops short
of the meeting point, and a lanelet with virtual lines curves from each lane coming in to
each lane going out, except a U-turn or a turn sharper than MAX_TURN; at a dead end, a
lane turns round onto its road's other way (a Bezier on each bound: the car turns round
there in several moves).
The joins turn no tighter than the car (2 Dec, `turn_join`): circle arcs and straights,
the widest that fits, never under the planner's radius (`turn_radius`, vehicle.yaml), its
bounds that middle moved out half a lane each side, the points in pairs across. Where the
lane after a junction starts too soon for that (a right turn between stop lines 4.5 m
back has room for 2.75 m), it starts later (`build`); the lane before keeps its end, on its
stop line. Only where the road after is too short does a join turn tighter (counted:
`tighter`).
(Until 1 Dec the lanes ran to the meeting point and the joins were straight: on a turn
they stepped backwards, and the route level's line looped there.)
A stop sign (OpenStreetMap's highway=stop on the road, within STOP_REACH m of a road
end) gives each lane ending there a stop line and a traffic_sign rule. The line is set
back from the junction (the road end, in the middle of the road crossed) by half the widest
road met there and STOP_MARGIN, so the car stops before the road it meets, not in it; the
sign stands SIGN_OUT m beyond the right kerb at the line, facing the traffic
(`stop_signs`: campus_world.py places Ravensim's stop_sign there, and writes the lines into
lanes.yaml's `stops`, which the behaviour planner reads).

One setback for both (2 Dec): a lane stops short of a junction by the same distance as a
stop line would stand there (`setbacks`: half the widest road met and STOP_MARGIN), but
never more than a third of its road (`set_back`). So
- a lane with a stop sign ends on its stop line (on a short road it runs on past it):
  the lane always reaches its line, and the car stops inside the lane, where the world
  paints the bar and lanes.yaml's stops put it;
- every lane ends outside the roads it meets (the margin past their edge), so the curved
  join runs forward through the junction, not back from inside it.
Points carry local_x, local_y (lanelet-map reads them) and lat/lon
(other Lanelet2 readers).

    pixi run python3 tools/campus_lanelet.py [maps/campus/campus.osm]

pixi run campus calls it. (c) OpenStreetMap contributors, ODbL.
"""

from dataclasses import dataclass, field
import math
from pathlib import Path
import sys
from xml.etree import ElementTree
from xml.sax.saxutils import quoteattr


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros' / 'sim' / 'aav_carla'))
sys.path.insert(0, str(ROOT / 'ros' / 'drivers' / 'aav_routes'))
sys.path.insert(0, str(ROOT / 'ros' / 'bringup' / 'aav_description'))
from aav_carla.frames import enu_to_geodetic, geodetic_to_enu  # noqa: E402, I100
from aav_description import vehicle  # noqa: E402, I100
from aav_routes import campus_graph  # noqa: E402, I100

SITE = ROOT / 'ros' / 'drivers' / 'aav_routes' / 'config' / 'campus_site.yaml'
VEHICLE = ROOT / 'ros' / 'bringup' / 'aav_description' / 'config' / 'vehicle.yaml'

LANE = 3.5                  # m: one lane's width
JOIN = 0.5                  # m: road ends this close meet
MAX_TURN = math.radians(150.0)   # rad: sharper is a U-turn, never joined
STOP_REACH = 30.0           # m: a stop sign this near a road's end stops the lanes ending there
STOP_BAR = 0.4              # m: a painted stop line's depth, along the road
STOP_MARGIN = 1.0           # m: the stop line this far before the edge of the road met
SIGN_OUT = 1.0              # m: the sign's post this far beyond the right kerb
JOIN_SPACING = 1.0          # m between a curved join's points
JOIN_PULL = 0.4             # a dead end's turn-round: its Bezier handles, a share of the gap
MIN_JOIN_RADIUS = 1.0       # m: no join turns tighter, even with no room (else a Bezier)
MIN_LANE = 1.0              # m: a lane started later to make room for a join keeps this much
LATER_ROUNDS = 4            # times build moves lanes' starts until every join lands
LANDED = 0.02               # m: a join landing this little past its lane's start has landed


@dataclass
class Osm:
    """The map being written: nodes, ways and relations, each with its own id."""

    nodes: list = field(default_factory=list)       # (id, x, y)
    ways: list = field(default_factory=list)        # (id, [node ids], tags)
    relations: list = field(default_factory=list)   # (id, [(kind, role, ref)], tags)
    next_id: int = 1

    def new_id(self) -> int:
        self.next_id += 1
        return self.next_id - 1

    def points(self, points) -> list:
        """Add a node at each point; return their ids."""
        ids = []
        for x, y in points:
            ids.append(self.new_id())
            self.nodes.append((ids[-1], x, y))
        return ids

    def line(self, points, kind='line_thin', subtype='solid', nodes=None) -> tuple:
        """Add a way through points (new nodes unless given); return (way id, node ids)."""
        if nodes is None:
            nodes = self.points(points)
        way = self.new_id()
        self.ways.append((way, list(nodes), {'type': kind, 'subtype': subtype}))
        return way, nodes

    def lanelet(self, left, right, tags) -> int:
        rel = self.new_id()
        self.relations.append((rel, [('way', 'left', left), ('way', 'right', right)],
                               {'type': 'lanelet', 'subtype': 'road', **tags}))
        return rel


def offset(points, d):
    """Return the line moved d m to its left (negative: right), mitred at each corner."""
    out = []
    for i, (x, y) in enumerate(points):
        a = points[max(i - 1, 0)]
        b = points[min(i + 1, len(points) - 1)]
        heading = math.atan2(b[1] - a[1], b[0] - a[0])
        nx, ny = -math.sin(heading), math.cos(heading)
        # Keep the lane's width at a corner (up to twice, at very sharp ones).
        if 0 < i < len(points) - 1:
            h1 = math.atan2(y - a[1], x - a[0])
            h2 = math.atan2(b[1] - y, b[0] - x)
            half = abs(math.remainder(h2 - h1, math.tau)) / 2.0
            scale = min(1.0 / max(math.cos(half), 1e-9), 2.0)
        else:
            scale = 1.0
        out.append((x + nx * d * scale, y + ny * d * scale))
    return out


def back_along(points, d):
    """Return the point d m before a line's end, along it, and the heading there (rad)."""
    left = d
    for k in range(len(points) - 1, 0, -1):
        a, b = points[k - 1], points[k]
        length = math.dist(a, b)
        if length >= left or k == 1:
            t = 1.0 - min(left / length, 1.0) if length > 0 else 1.0
            return (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t), heading(a, b)
        left -= length
    return tuple(points[-1]), 0.0


def setbacks(roads) -> list:
    """
    Return, for each road, how far before its (end, start) a stop line stands, m.

    Half the widest other road meeting there, and STOP_MARGIN; no road there (a dead end):
    0. Never more than the road's length less half a metre.
    """
    ends = {}
    for i, road in enumerate(roads):
        pts = road['points']
        for p in (pts[0], pts[-1]):
            ends.setdefault((round(p[0], 2), round(p[1], 2)), []).append(i)

    def back(i, p, length):
        met = [float(roads[j]['width']) for j in ends.get((round(p[0], 2), round(p[1], 2)), [])
               if j != i]
        d = max(met) / 2.0 + STOP_MARGIN if met else 0.0
        return max(0.0, min(d, length - 0.5))

    out = []
    for i, road in enumerate(roads):
        pts = road['points']
        length = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
        out.append((back(i, pts[-1], length), back(i, pts[0], length)))
    return out


def trim(points, start: float, end: float) -> list:
    """Return the line without its first `start` m and its last `end` m."""
    along = [0.0]
    for a, b in zip(points, points[1:]):
        along.append(along[-1] + math.dist(a, b))
    total = along[-1]
    if start <= 0 and end <= 0 or total <= start + end:
        return [tuple(p) for p in points]

    def at(s):
        for k in range(1, len(points)):
            if along[k] >= s:
                span = along[k] - along[k - 1]
                t = (s - along[k - 1]) / span if span > 0 else 0.0
                (ax, ay), (bx, by) = points[k - 1], points[k]
                return (ax + t * (bx - ax), ay + t * (by - ay))
        return tuple(points[-1])

    lo, hi = start, total - end
    inner = [tuple(p) for p, s in zip(points, along) if lo < s < hi]
    return [at(lo)] + inner + [at(hi)]


def set_back(roads) -> list:
    """
    Return, for each road, how far its lanes stop short of its (end, start), m.

    The stop line's setback (`setbacks`: half the widest road met and STOP_MARGIN), so a
    lane with a stop sign ends on its line, and every lane ends outside the roads it meets
    (the join curves forward through the junction). At most a third of the road, so a
    short road keeps its middle: there the lane runs past its stop line, never short of it.
    Dead ends: 0.
    """
    out = []
    for road, (end, start) in zip(roads, setbacks(roads)):
        pts = road['points']
        third = sum(math.dist(a, b) for a, b in zip(pts, pts[1:])) / 3.0
        out.append((min(end, third), min(start, third)))
    return out


def run_pieces(p0, h0, pieces, s):
    """
    Return the pose (x, y, heading) s m along pieces driven from p0 heading h0.

    pieces: (length m, curvature 1/m) each, in turn: 0 a straight, + a left arc.
    """
    x, y, h = p0[0], p0[1], h0
    for length, k in pieces:
        d = min(max(s, 0.0), length)
        if abs(k) < 1e-12:
            x, y = x + d * math.cos(h), y + d * math.sin(h)
        else:
            x += (math.sin(h + k * d) - math.sin(h)) / k
            y -= (math.cos(h + k * d) - math.cos(h)) / k
            h += k * d
        s -= length
        if s <= 0:
            break
    return x, y, h


def _fillet(x0, y0, a, radius, cap):
    """
    Return a straight, one arc, a straight: from (x0, y0) heading a onto y = 0 heading 0.

    That is (pieces, where on the line it lands: x) for the widest arc from `radius` to
    `cap` that lands by x = 0; if none does, the one landing nearest; None if the arc
    can't start where the car is (the line too near to turn onto at `radius`).
    """
    s, c = math.sin(a), math.cos(a)
    if abs(s) < 1e-6:
        return None
    turn = -1.0 if a > 0 else 1.0           # back toward heading 0

    def before(rho):
        """Return the straight before the arc: the arc of rho then ends on the line."""
        return (turn * rho * (1.0 - c) - y0) / s

    def land(rho):
        return x0 + before(rho) * c - turn * rho * s

    # Both are linear in rho: the best is at an end of [radius, cap] or where one crosses 0.
    rhos = {radius, cap}
    for f in (before, land):
        slope = f(1.0) - f(0.0)
        if abs(slope) > 1e-12 and radius < -f(0.0) / slope < cap:
            rhos.add(-f(0.0) / slope)
    starts = [r for r in rhos if before(r) >= -1e-9]
    if not starts:
        return None
    reach = [r for r in starts if land(r) <= 1e-9]
    rho = max(reach) if reach else min(starts, key=land)
    return [(max(before(rho), 0.0), 0.0), (abs(a) * rho, turn / rho)], land(rho)


def _s_curve(x0, y0, a, rho):
    """
    Return two arcs of rho, one each way: from (x0, y0) heading a onto y = 0 heading 0.

    That is (pieces, where it lands: x) for the shorter way that exists, the first arc
    under three quarters of a circle and the second under half, or None.
    """
    best = None
    for side in (1.0, -1.0):        # the first arc's way: + left
        cos_b = (y0 / (rho * side) + math.cos(a) + 1.0) / 2.0
        if abs(cos_b) > 1.0:
            continue
        b = side * math.acos(cos_b)        # the heading between the arcs
        first = (side * (b - a)) % math.tau
        second = side * b
        if first >= 1.5 * math.pi or second >= math.pi:
            continue
        pieces = [(first * rho, side / rho), (second * rho, -side / rho)]
        x, _, _ = run_pieces((x0, y0), a, pieces, math.inf)
        if best is None or first + second < best[2]:
            best = (pieces, x, first + second)
    return None if best is None else best[:2]


def turn_join(p0, h0, q, hq, radius, cap=None):
    """
    Return a join onto a lane never turning tighter than `radius` m, and where it lands.

    From p0 heading h0 onto the lane through q heading hq: (pieces, metres past q it
    lands), or None. pieces: (length m, curvature 1/m) driven from p0 (`run_pieces`).
    Of these, the widest that reaches the lane by q, then a straight on to q (landing 0):
    - a straight, one arc, a straight (a fillet, its radius up to `cap`);
    - two arcs, one each way (an S, or a turn that swings past the lane and back onto it).
    If none reaches the lane by q (a right turn between 4.5 m setbacks has room for a
    2.75 m radius), the one landing nearest past q, and how far past: the lane after the
    junction then starts that much later (`build`), never the one before, whose end is
    its stop line.
    """
    cap = cap or 16.0 * radius
    dx, dy = p0[0] - q[0], p0[1] - q[1]           # into the lane's frame: q at 0, heading 0
    c, s = math.cos(hq), math.sin(hq)
    x0, y0 = dx * c + dy * s, -dx * s + dy * c
    a = math.remainder(h0 - hq, math.tau)
    if abs(a) < 1e-6 and abs(y0) < 1e-3:
        return [(max(-x0, 0.0), 0.0)], max(x0, 0.0)
    found = []                                    # (pieces, landing, radius)
    fillet = _fillet(x0, y0, a, radius, cap)
    if fillet:
        found.append((*fillet, 1.0 / abs(fillet[0][1][1])))
    rho = cap
    while True:                 # the widest S that lands by q, or the one at `radius`
        s_curve = _s_curve(x0, y0, a, rho)
        done = rho <= radius or bool(s_curve) and s_curve[1] <= 1e-9
        if s_curve and done:
            found.append((*s_curve, rho))
        if done:
            break
        rho = max(rho / 1.25, radius)
    reach = [f for f in found if f[1] <= 1e-9]
    if reach:
        pieces, land, _ = max(reach, key=lambda f: f[2])
        return pieces + [(-land, 0.0)], 0.0
    if not found:
        return None
    pieces, land, _ = min(found, key=lambda f: f[1])
    return pieces, land


def turn_radius() -> float:
    """Return the radius the joins turn at, m: the planner's (vehicle.yaml, full lock x 1.25)."""
    return vehicle.plan_turning_radius(vehicle.load(VEHICLE)['vehicle'])


def bezier(p0, h0, p3, h3) -> list:
    """Return a cubic Bezier from p0 heading h0 to p3 heading h3, about JOIN_SPACING apart."""
    gap = math.dist(p0, p3)
    pull = JOIN_PULL * gap
    p1 = (p0[0] + pull * math.cos(h0), p0[1] + pull * math.sin(h0))
    p2 = (p3[0] - pull * math.cos(h3), p3[1] - pull * math.sin(h3))
    n = max(2, math.ceil(gap / JOIN_SPACING))
    out = []
    for k in range(n + 1):
        t = k / n
        u = 1.0 - t
        out.append(tuple(u ** 3 * a + 3 * u * u * t * b + 3 * u * t * t * c + t ** 3 * d
                         for a, b, c, d in zip(p0, p1, p2, p3)))
    return out


def lane_counts(width: float, oneway: bool) -> tuple[int, int]:
    """Return (lanes along the road's direction, lanes against it)."""
    lanes = max(1, round(width / LANE))
    if oneway:
        return lanes, 0
    return max(1, lanes - lanes // 2), max(1, lanes // 2)


@dataclass
class Lane:
    """One lane of a road, as driven: its lanelet and the nodes its lines start and end on."""

    road: int
    forward: bool
    lanelet: int
    start: tuple        # (left node, right node)
    end: tuple
    heading_in: float   # rad: the heading at its start
    heading_out: float  # rad: the heading at its end


def heading(a, b) -> float:
    return math.atan2(b[1] - a[1], b[0] - a[0])


def road_lanes(osm: Osm, index: int, road: dict, setback=(0.0, 0.0),
               cut=(0.0, 0.0), later=(0.0, 0.0)) -> list[Lane]:
    """
    Add one road's lanes; return them.

    setback: the stop lines' (end, start), m; cut: how far the lanes stop short of the
    (end, start), m (`set_back`: never more than setback, so a lane reaches its line);
    later: how much later than that the lanes (forward, back) start after a junction, m
    (`build`: room for the joins into them to land at the car's radius).
    """
    points = [tuple(p) for p in road['points']]
    ahead, back = lane_counts(float(road['width']), bool(road['oneway']))
    width = float(road['width'])
    tags = {'one_way': 'yes', 'location': 'urban', 'name': str(road.get('name') or '')}
    lanes = []
    for forward, count in ((True, ahead), (False, back)):
        if count == 0:
            continue
        line = points if forward else points[::-1]
        # The lanes stop short of a junction at the far end (and the near end, as driven).
        # At the far end each line is cut along itself, as back_along measures the stop
        # line, so a lane cut by its stop line's setback ends on that line exactly, round a
        # bend too. At the near end (no stop line) the road's line is cut, then moved
        # sideways (2 Dec): the lane's first points lie square across it, as a join
        # arrives, and its lines have their points in pairs across it (lanelet-map takes
        # the middle of each pair).
        near, far = (cut[1], cut[0]) if forward else (cut[0], cut[1])
        near += later[0] if forward else later[1]
        short = trim(line, near, far)
        started = trim(line, near, 0.0)
        # This direction's lanes lie from its right edge to the road's middle (or, one
        # way, across the whole road): the k-th line from the right edge, offset to the left.
        right_edge = -width / 2.0
        lane = (width / 2.0 if not road['oneway'] else width) / count
        lines = []
        for k in range(count + 1):
            # The edges (and a two-way road's middle) solid; between lanes, dashed.
            lines.append(osm.line(trim(offset(started, right_edge + k * lane), 0.0, far),
                                  subtype='solid' if k in (0, count) else 'dashed'))
        # A stop sign where this direction's lanes end: OSM's road end, or its start.
        stop = road.get('stop_at_end' if forward else 'stop_at_start', False)
        stop_back = setback[0] if forward else setback[1]
        for k in range(count):
            (right, rn), (left, ln) = lines[k], lines[k + 1]
            rel = osm.lanelet(left, right, tags)
            if stop:
                # Measured on the road as drawn, as stop_signs does: the painted line's place.
                ends = [back_along(offset(line, right_edge + j * lane), stop_back)[0]
                        for j in (k, k + 1)]
                sign = back_along(offset(line, right_edge - SIGN_OUT), stop_back)[0]
                add_stop(osm, rel, ends, sign)
            lanes.append(Lane(index, forward, rel, (ln[0], rn[0]), (ln[-1], rn[-1]),
                              heading(short[0], short[1]), heading(short[-2], short[-1])))
    return lanes


def add_stop(osm: Osm, lanelet: int, ends, sign_at) -> int:
    """Give a lanelet a stop line (ends: right, left) and a stop sign's rule; return the rule."""
    stop_line, _ = osm.line(ends, 'stop_line', '')
    sign, _ = osm.line([sign_at, (sign_at[0], sign_at[1] + 0.75)], 'traffic_sign', 'stop')
    rule = osm.new_id()
    osm.relations.append((rule, [('way', 'refers', sign), ('way', 'ref_line', stop_line)],
                          {'type': 'regulatory_element', 'subtype': 'traffic_sign'}))
    for rel, members, _ in osm.relations:
        if rel == lanelet:
            members.append(('relation', 'regulatory_element', rule))
    return rule


def join_pairs(roads: list, lanes: list[Lane]) -> list:
    """
    Return (a, b) for each lane a ending at a meeting point and each lane b starting there.

    roads: as drawn, before set_back (their ends are the meeting points). Not a U-turn or
    a turn sharper than MAX_TURN; at a dead end, a onto its road's other way.
    """
    def end_point(lane, at_end):
        """Return where the lane's road ends (at_end) or starts, on its centre line."""
        pts = roads[lane.road]['points']
        return tuple(pts[-1] if at_end == lane.forward else pts[0])

    def drawn_heading(lane, at_end):
        """Return the lane's heading at its road's end (at_end) or start, as drawn."""
        pts = roads[lane.road]['points']
        line = pts if lane.forward else pts[::-1]
        return heading(line[-2], line[-1]) if at_end else heading(line[0], line[1])

    pairs = []
    for a in lanes:
        here = end_point(a, True)
        onward = [b for b in lanes if b.road != a.road
                  and math.dist(here, end_point(b, False)) <= JOIN
                  and abs(math.remainder(drawn_heading(b, False) - drawn_heading(a, True),
                                         math.tau)) <= MAX_TURN]
        if not onward:
            # A dead end: turn round onto the same road's other way, if it has one.
            onward = [b for b in lanes if b.road == a.road and b.forward != a.forward]
        pairs.extend((a, b) for b in onward)
    return pairs


def _middle(osm_where, nodes):
    (lx, ly), (rx, ry) = osm_where[nodes[0]], osm_where[nodes[1]]
    return ((lx + rx) / 2.0, (ly + ry) / 2.0), math.dist((lx, ly), (rx, ry)) / 2.0


def landings(osm: Osm, pairs: list, radius: float) -> dict:
    """
    Return how far past its start each lane's joins land at `radius` (`turn_join`), m.

    Keyed (road, forward); only lanes some join lands past. Dead ends' turn-rounds left
    out: the car turns round there in several moves.
    """
    where = {n: (x, y) for n, x, y in osm.nodes}
    out = {}
    for a, b in pairs:
        if a.road == b.road:
            continue
        found = turn_join(_middle(where, a.end)[0], a.heading_out,
                          _middle(where, b.start)[0], b.heading_in, radius)
        if found and found[1] > 1e-6:
            key = (b.road, b.forward)
            out[key] = max(out.get(key, 0.0), found[1])
    return out


def join_curve(p0, h0, q, hq, radius):
    """
    Return the pieces of a join from p0 heading h0 that end on q heading hq, and its radius.

    At `radius` if it lands by q (`turn_join`); if not (no room left on a short road), the
    widest smaller radius that does, down to MIN_JOIN_RADIUS; else None.
    """
    def lands(rho):
        found = turn_join(p0, h0, q, hq, rho)
        return found[0] if found and found[1] <= LANDED else None

    pieces = lands(radius)
    if pieces:
        return pieces, radius
    if not lands(MIN_JOIN_RADIUS):
        return None
    low, high = MIN_JOIN_RADIUS, radius        # lands at low, not at high: halve between
    for _ in range(12):
        mid = (low + high) / 2.0
        low, high = (mid, high) if lands(mid) else (low, mid)
    return lands(low), low


def join(osm: Osm, roads: list, lanes: list[Lane], radius: float = None) -> dict:
    """
    Join each lane ending at a meeting point to each lane starting there.

    Return how many: `joins`, of them `turn_rounds` (dead ends), `tighter` (no room on a
    short road: a smaller radius) and `bezier` (no room even at MIN_JOIN_RADIUS).

    roads: as drawn, before set_back (their ends are the meeting points). Each join's
    middle is `join_curve`'s (arcs no tighter than `radius`, from the lane's end along it
    onto the next lane along it), its bounds that middle moved out by half the lane each
    side: the same number of points on both, each pair across the lane, so the bounds
    never cross and the kerb side has no kink. A dead end's turn-round, a Bezier.
    """
    radius = radius or turn_radius()
    where = {n: (x, y) for n, x, y in osm.nodes}

    def bezier_bound(n0, h0, n3, h3):
        """Add a virtual line curving from node n0 to node n3; return its id."""
        mids = osm.points(bezier(where[n0], h0, where[n3], h3)[1:-1])
        way, _ = osm.line(None, 'virtual', '', nodes=[n0, *mids, n3])
        return way

    def arc_bounds(a, b, pieces):
        """Add the two bounds of a join along pieces; return their ids (left, right)."""
        (p0, w0), (_, w1) = _middle(where, a.end), _middle(where, b.start)
        total = sum(length for length, _ in pieces)
        n = max(2, math.ceil(total / JOIN_SPACING))
        poses = [run_pieces(p0, a.heading_out, pieces, total * k / n) for k in range(n + 1)]
        ways = []
        for side, first, last in ((1.0, a.end[0], b.start[0]), (-1.0, a.end[1], b.start[1])):
            mids = [(x - side * (w0 + (w1 - w0) * k / n) * math.sin(h),
                     y + side * (w0 + (w1 - w0) * k / n) * math.cos(h))
                    for k, (x, y, h) in enumerate(poses)][1:-1]
            way, _ = osm.line(None, 'virtual', '', nodes=[first, *osm.points(mids), last])
            ways.append(way)
        return ways

    pairs = join_pairs(roads, lanes)
    count = {'joins': len(pairs), 'turn_rounds': 0, 'tighter': 0, 'bezier': 0}
    for a, b in pairs:
        curve = None
        if a.road == b.road:
            count['turn_rounds'] += 1
        else:
            curve = join_curve(_middle(where, a.end)[0], a.heading_out,
                               _middle(where, b.start)[0], b.heading_in, radius)
            count['bezier' if curve is None else 'tighter'] += curve is None or curve[1] < radius
        if curve:
            left, right = arc_bounds(a, b, curve[0])
        else:
            left = bezier_bound(a.end[0], a.heading_out, b.start[0], b.heading_in)
            right = bezier_bound(a.end[1], a.heading_out, b.start[1], b.heading_in)
        osm.lanelet(left, right, {'one_way': 'yes', 'location': 'urban', 'turn': 'yes'})
    return count


def build(roads: list, radius: float = None) -> tuple[Osm, dict]:
    """
    Return the map of all the roads, and a report.

    The lanes end on their stop lines' setback (`set_back`); where a join can't land on
    the next lane by its start at `radius` (the car's: `turn_radius`), that lane starts
    later, by as much as the join needs (`landings`), keeping MIN_LANE m of it.
    """
    radius = radius or turn_radius()
    backs, cuts = setbacks(roads), set_back(roads)

    def room(i, forward):
        """How much later a lane may start: the road less both cuts and MIN_LANE, m."""
        pts = roads[i]['points']
        length = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
        return max(0.0, length - sum(cuts[i]) - MIN_LANE)

    later = {}
    for rounds in range(LATER_ROUNDS + 1):
        osm = Osm()
        lanes = [lane for i, road in enumerate(roads)
                 for lane in road_lanes(osm, i, road, backs[i], cuts[i],
                                        (later.get((i, True), 0.0), later.get((i, False), 0.0)))]
        if rounds == LATER_ROUNDS:
            break
        grow = {key: min(later.get(key, 0.0) + more, room(*key))
                for key, more in landings(osm, join_pairs(roads, lanes), radius).items()}
        grow = {key: m for key, m in grow.items() if m > later.get(key, 0.0) + LANDED / 2.0}
        if not grow:
            break
        later.update(grow)
    joins = join(osm, roads, lanes, radius)
    stops = sum(1 for _, _, tags in osm.relations if tags.get('subtype') == 'traffic_sign')
    started_later = sum(1 for m in later.values() if m > 0)
    return osm, {'roads': len(roads), 'lanes': len(lanes), **joins, 'stops': stops,
                 'started_later': started_later}


def to_xml(osm: Osm, datum) -> str:
    """Return the map as Lanelet2 .osm text; lat/lon from local x, y round the datum."""
    lat0, lon0 = datum
    out = ["<?xml version='1.0' encoding='UTF-8'?>", "<osm version='0.6' generator='aav'>"]
    for n, x, y in osm.nodes:
        lat, lon, _ = enu_to_geodetic(lat0, lon0, 0.0, x, y, 0.0)
        out.append(f"  <node id='{n}' visible='true' version='1' lat='{lat:.9f}' "
                   f"lon='{lon:.9f}'><tag k='local_x' v='{x:.3f}'/>"
                   f"<tag k='local_y' v='{y:.3f}'/></node>")
    for w, nodes, tags in osm.ways:
        nds = ''.join(f"<nd ref='{n}'/>" for n in nodes)
        tg = ''.join(f'<tag k={quoteattr(k)} v={quoteattr(v)}/>' for k, v in tags.items() if v)
        out.append(f"  <way id='{w}' visible='true' version='1'>{nds}{tg}</way>")
    for r, members, tags in osm.relations:
        ms = ''.join(f"<member type='{k}' role='{role}' ref='{ref}'/>"
                     for k, role, ref in members)
        tg = ''.join(f'<tag k={quoteattr(k)} v={quoteattr(v)}/>' for k, v in tags.items() if v)
        out.append(f"  <relation id='{r}' visible='true' version='1'>{ms}{tg}</relation>")
    out.append('</osm>')
    return '\n'.join(out) + '\n'


def roads_from_osm(osm, kinds, datum, oneway=True, stops=frozenset()) -> list:
    """
    Return the roads the car may use (campus_graph.drivable: the router's own) as roads.

    Each way is cut at every node another drivable way shares (a junction, even mid-way),
    turned to run along its one-way direction, and put east and north of the datum. Its
    width: the `lanes` tag x LANE, else one lane each way (one lane, one way).
    stops: the ids of the stop signs' nodes (highway=stop); one on a road within
    STOP_REACH m of its end, and nearer it than the start, sets stop_at_end (and the
    same for its start: stop_at_start).
    """
    lat0, lon0 = datum
    ways = [(tags, [r for r in refs if r in osm.nodes]) for tags, refs in osm.ways.values()
            if campus_graph.drivable(tags, kinds)]
    uses = {}
    for _, refs in ways:
        for k, r in enumerate(refs):
            ends = k in (0, len(refs) - 1)
            uses[r] = uses.get(r, 0) + (2 if ends else 1)

    def xy(ref):
        east, north, _ = geodetic_to_enu(lat0, lon0, 0.0, *osm.nodes[ref], 0.0)
        return [round(east, 2), round(north, 2)]

    roads = []
    for tags, refs in ways:
        direction = campus_graph.one_way(tags) if oneway else 0
        if direction < 0:
            refs = refs[::-1]
        try:
            lanes = max(1, int(tags.get('lanes', '0')))
        except ValueError:
            lanes = 0
        width = (lanes or (1 if direction else 2)) * LANE
        piece = refs[:1]
        for r in refs[1:]:
            piece.append(r)
            if uses.get(r, 0) > 1 and r != refs[-1] or r == refs[-1]:
                if len(piece) > 1:
                    points = [xy(p) for p in piece]
                    road = {'points': points, 'width': width,
                            'oneway': direction != 0, 'name': tags.get('name', ''),
                            'kind': tags.get('highway', '')}
                    road.update(stop_ends(points, [k for k, p in enumerate(piece) if p in stops]))
                    roads.append(road)
                piece = [r]
    return roads


def stop_ends(points, at) -> dict:
    """
    Return which ends of a road a stop sign binds: {'stop_at_end': True} and so on.

    points: the road's centre line; at: the indexes of its stop-sign points. A sign binds
    the end it is nearer along the road, if within STOP_REACH m of it.
    """
    along = [0.0]
    for a, b in zip(points, points[1:]):
        along.append(along[-1] + math.dist(a, b))
    out = {}
    for k in at:
        to_end, to_start = along[-1] - along[k], along[k]
        if to_end <= to_start and to_end <= STOP_REACH:
            out['stop_at_end'] = True
        elif to_start < to_end and to_start <= STOP_REACH:
            out['stop_at_start'] = True
    return out


def stop_bars(roads) -> list:
    """
    Return each stop line as a white bar to paint (campus_world.py): four corners, m.

    The bar lies across the lanes that stop (a two-way road's right half, a one-way road's
    whole width), STOP_BAR m deep, its far edge on the Lanelet2 stop line: where the
    behaviour planner stops the front bumper, so the pictures show the same place.
    """
    return stop_bars_of(stop_signs(roads))


def stop_bars_of(stops) -> list:
    """Return stop_bars for stop_signs' answer."""
    bars = []
    for stop in stops:
        (rx, ry), (lx, ly), h = stop['right'], stop['left'], stop['heading']
        dx, dy = math.cos(h) * STOP_BAR, math.sin(h) * STOP_BAR
        bars.append([(rx - dx, ry - dy), (rx, ry), (lx, ly), (lx - dx, ly - dy)])
    return bars


def stop_signs(roads) -> list:
    """
    Return each stop sign and its line, one for each road end that stops, as dicts.

    | Key | What |
    |---|---|
    | `x`, `y` | the stop line's middle across the lanes that stop |
    | `heading` | the way the traffic that stops there drives (rad) |
    | `right`, `left` | the line's two ends (the right kerb, the stopping lanes' left edge) |
    | `sign` | (x, y, yaw): its foot, SIGN_OUT m past the right kerb, facing the traffic |
    | `road` | the road's name |
    """
    out = []
    for road, (back_end, back_start) in zip(roads, setbacks(roads)):
        points = [tuple(p) for p in road['points']]
        width = float(road['width'])
        across = width if road['oneway'] else width / 2.0
        for line, key, back in ((points, 'stop_at_end', back_end),
                                (points[::-1], 'stop_at_start', back_start)):
            # A one-way road's start binds no one: nobody drives it that way.
            if not road.get(key) or len(line) < 2 or (road['oneway'] and key == 'stop_at_start'):
                continue
            right, h = back_along(offset(line, -width / 2.0), back)
            left, _ = back_along(offset(line, -width / 2.0 + across), back)
            sign, _ = back_along(offset(line, -width / 2.0 - SIGN_OUT), back)
            out.append({'x': (right[0] + left[0]) / 2.0, 'y': (right[1] + left[1]) / 2.0,
                        'heading': h, 'right': right, 'left': left,
                        'sign': (sign[0], sign[1], math.remainder(h + math.pi, math.tau)),
                        'road': str(road.get('name') or '')})
    return out


def site_roads(datum, site: Path = SITE) -> list:
    """Return the site's drivable roads, with their stop signs, as write() reads them."""
    info = campus_graph.read_site(site)
    osm_data = campus_graph.read_osm(ROOT / info.osm)
    return roads_from_osm(osm_data, info.roads, datum, info.oneway,
                          stop_nodes(ROOT / info.osm))


def site_stop_bars(datum, site: Path = SITE) -> list:
    """Return stop_bars for the site's roads, as write() reads them."""
    return stop_bars(site_roads(datum, site))


def stop_nodes(path: Path) -> frozenset:
    """Return the ids of the stop signs' nodes (highway=stop) in an .osm file."""
    return frozenset(n.get('id') for n in ElementTree.parse(path).getroot().iter('node')
                     if any(t.get('k') == 'highway' and t.get('v') == 'stop'
                            for t in n.iter('tag')))


def write(out: Path, datum, site: Path = SITE) -> dict:
    """Write the site's drivable roads as a Lanelet2 map at out; return the report."""
    info = campus_graph.read_site(site)
    osm_data = campus_graph.read_osm(ROOT / info.osm)
    osm, report = build(roads_from_osm(osm_data, info.roads, datum, info.oneway,
                                       stop_nodes(ROOT / info.osm)))
    out.write_text(to_xml(osm, datum))
    return report


def main():
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / 'maps/campus/campus.osm'
    print(f'{out}: {write(out, campus_graph.read_site(SITE).datum)}')


if __name__ == '__main__':
    main()
