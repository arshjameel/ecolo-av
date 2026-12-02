#!/usr/bin/env python3
"""
Rung 5's hand-painted costmap: the description, the costs, the shapes, the judge. No ROS.

    pixi run python3 tools/painted.py --svg docs/img/rung5-painted.svg   the picture
    pixi run python3 tools/painted.py                                    the numbers

The description is tools/ladder/painted.yaml (Ben, 29 Nov): a stretch of the proving
ground's road with lethal kerbs on both edges, the left half dearer than the right, and two
parked cars painted lethal, one in each lane, so the car drives an S round them.

| Function | Gives |
|---|---|
| `load()` | the description as a `Painting` |
| `cost(p, x, y)` | the cost painted at a point (Nav2's 0-254: 254 lethal, else soft) |
| `grid(p)` | every cell of it: what tools/rung_painted.py sends the costmap node |
| `outline(pose)` | the car's body on the ground (vehicle.yaml's body) |
| `clearances(p, pose)` | metres from the body to each car and each kerb |
| `judge(p, poses, reached)` | rung 5's verdict on a drive, by the pass marks below |
| `read(folder)` | a run's poses, plans and answer (its drive.yaml) |
| `picture(p)` | an SVG of the painted road (the docs, the report page) |

The pass marks, fixed before any run (docs/proving-it.md, rung 5):

  reached    the navigator says it reached the goal
  clear      the body never comes within CLEAR (0.3 m) of a painted car or kerb
  no stop    after it first moves, never stands (under STILL_SPEED for STILL_FOR s) more
             than NEAR_GOAL from the goal
  right      outside each right-lane car's passing zone (its rear - 12 m to its front + 8
             m, base_link's x), the body's centre is left of the centre line for at most
             LEFT_SHARE of the metres driven

Tested in tools/tests/test_painted.py.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import math
from pathlib import Path
import sys
from typing import Dict, List, Optional, Sequence, Tuple

import yaml

ROOT = Path(__file__).resolve().parent.parent
DESCRIPTION = ROOT / 'tools' / 'ladder' / 'painted.yaml'
VEHICLE = ROOT / 'ros' / 'bringup' / 'aav_description' / 'config' / 'vehicle.yaml'

LETHAL = 254
CLEAR = 0.3          # m: the least room between the body and a painted car or kerb
STILL_SPEED = 0.1    # m/s: under this, the car stands
STILL_FOR = 1.0      # s: standing this long is a stop
NEAR_GOAL = 2.0      # m: a stop this near the goal is the arrival
LEFT_SHARE = 0.10    # of the metres driven outside the passing zones
ZONE = (-12.0, 8.0)  # m before a right-lane car's rear, after its front: passing it


@dataclass(frozen=True)
class Car:
    """A parked car painted lethal: its middle, size (m)."""

    name: str
    x: float
    y: float
    length: float
    width: float

    @property
    def corners(self) -> List[Tuple[float, float]]:
        hl, hw = self.length / 2, self.width / 2
        return [(self.x - hl, self.y - hw), (self.x + hl, self.y - hw),
                (self.x + hl, self.y + hw), (self.x - hl, self.y + hw)]

    @property
    def rear(self) -> float:
        return self.x - self.length / 2

    @property
    def front(self) -> float:
        return self.x + self.length / 2


@dataclass(frozen=True)
class Painting:
    """The description (tools/ladder/painted.yaml)."""

    resolution: float
    stretch: Tuple[float, float]
    kerb: Tuple[float, float]
    lane_centre: float
    centre_line: int
    left_half: int
    cars: Tuple[Car, ...]
    start: Tuple[float, float, float]
    goal: Tuple[float, float, float]


@dataclass(frozen=True)
class Body:
    """The car's body in base_link: m ahead of the rear axle (front, rear) and its half width."""

    front: float
    rear: float
    half_width: float


def load(path=DESCRIPTION) -> Painting:
    with open(path) as f:
        d = yaml.safe_load(f)
    keep = d['keep_right']
    return Painting(
        resolution=float(d['resolution']), stretch=tuple(map(float, d['stretch'])),
        kerb=tuple(map(float, d['kerb'])), lane_centre=float(keep['lane_centre']),
        centre_line=int(keep['centre_line']), left_half=int(keep['left_half']),
        cars=tuple(Car(c['name'], float(c['x']), float(c['y']), float(c['length']),
                       float(c['width'])) for c in d['cars']),
        start=tuple(map(float, d['start'])), goal=tuple(map(float, d['goal'])))


def body(path=VEHICLE) -> Body:
    """Read the body from vehicle.yaml: the outline the judge measures from."""
    with open(path) as f:
        b = yaml.safe_load(f)['vehicle']['body']
    return Body(b['length'] - b['rear_overhang'], -b['rear_overhang'], b['width'] / 2)


# --- the costs ---------------------------------------------------------------------------


def inside(car: Car, x: float, y: float) -> bool:
    return abs(x - car.x) <= car.length / 2 and abs(y - car.y) <= car.width / 2


def cost(p: Painting, x: float, y: float) -> int:
    """Return the cost painted at (x, y): lethal on a kerb or a car, else the keep-right ramp."""
    if not p.stretch[0] <= x <= p.stretch[1]:
        return 0
    if p.kerb[0] <= abs(y) <= p.kerb[1] or any(inside(c, x, y) for c in p.cars):
        return LETHAL
    if abs(y) > p.kerb[1]:
        return 0
    if y > 0:
        return p.left_half
    if y <= p.lane_centre:
        return 0
    return int(round(p.centre_line * (y - p.lane_centre) / (0 - p.lane_centre)))


@dataclass(frozen=True)
class Grid:
    """The painted cells, as nav2_msgs/Costmap holds them: row by row from the corner."""

    origin: Tuple[float, float]
    resolution: float
    width: int
    height: int
    costs: bytes


def grid(p: Painting) -> Grid:
    """Return every painted cell, each the cost at its centre: the stretch, kerb to kerb."""
    r = p.resolution
    x0, x1 = p.stretch
    y0 = -p.kerb[1]
    width = int(round((x1 - x0) / r))
    height = int(round(2 * p.kerb[1] / r))
    costs = bytes(cost(p, x0 + (i + 0.5) * r, y0 + (j + 0.5) * r)
                  for j in range(height) for i in range(width))
    return Grid((x0, y0), r, width, height, costs)


# --- the shapes the judge measures --------------------------------------------------------


def outline(pose: Tuple[float, float, float], b: Body) -> List[Tuple[float, float]]:
    """Return the body's four corners on the ground at pose (x, y, yaw of base_link)."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * ax - s * ay, y + s * ax + c * ay)
            for ax, ay in ((b.front, -b.half_width), (b.front, b.half_width),
                           (b.rear, b.half_width), (b.rear, -b.half_width))]


def _segment_distance(p, a, b) -> float:
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = dx * dx + dy * dy
    t = 0.0 if n < 1e-12 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / n))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def _overlap(a, b) -> bool:
    """Do two convex polygons overlap? (separating axes: each edge's normal)."""
    for poly in (a, b):
        for i, p in enumerate(poly):
            q = poly[(i + 1) % len(poly)]
            nx, ny = q[1] - p[1], p[0] - q[0]
            pa = [nx * x + ny * y for x, y in a]
            pb = [nx * x + ny * y for x, y in b]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


def gap(a, b) -> float:
    """Return the metres between two convex polygons, 0 when they touch."""
    if _overlap(a, b):
        return 0.0
    return min(min(_segment_distance(p, q[i], q[(i + 1) % len(q)])
                   for p in s for i in range(len(q))) for s, q in ((a, b), (b, a)))


def clearances(p: Painting, pose, b: Body) -> Dict[str, float]:
    """Return the metres from the body at pose to each painted car and kerb (0: touching)."""
    corners = outline(pose, b)
    out = {c.name: gap(corners, c.corners) for c in p.cars}
    out['left kerb'] = max(0.0, p.kerb[0] - max(y for _, y in corners))
    out['right kerb'] = max(0.0, p.kerb[0] + min(y for _, y in corners))
    return out


def centre_y(pose, b: Body) -> float:
    """Return the body's middle's y (base_link is under the rear axle, not the middle)."""
    x, y, yaw = pose
    return y + math.sin(yaw) * (b.front + b.rear) / 2


def zones(p: Painting) -> List[Tuple[float, float]]:
    """List where the car passes each right-lane car: base_link x from, to (m)."""
    return [(c.rear + ZONE[0], c.front + ZONE[1]) for c in p.cars if c.y < 0]


# --- the judge ----------------------------------------------------------------------------


@dataclass
class Verdict:
    """A drive judged: each pass mark, its numbers, and the words."""

    reached: bool = False
    nearest: Dict[str, float] = field(default_factory=dict)   # m: each car and kerb
    along: List[float] = field(default_factory=list)          # m: x of each pose
    least: List[float] = field(default_factory=list)          # m: the nearest of all, each pose
    stops: List[Tuple[float, float]] = field(default_factory=list)   # (t from start s, x m)
    left_share: float = math.nan     # of the metres outside the zones
    outside: float = 0.0             # m driven outside the zones
    driven: float = 0.0              # m
    end_off: float = math.nan        # m from the goal at the end
    why: str = ''

    @property
    def clear(self) -> bool:
        return bool(self.nearest) and min(self.nearest.values()) >= CLEAR

    @property
    def right(self) -> bool:
        return math.isfinite(self.left_share) and self.left_share <= LEFT_SHARE

    @property
    def passed(self) -> bool:
        return not self.why and self.reached and self.clear and not self.stops and self.right

    @property
    def words(self) -> str:
        if self.why:
            return self.why
        worst = min(self.nearest, key=self.nearest.get)
        return '; '.join([
            'reached the goal' if self.reached else 'did NOT reach the goal',
            f'nearest a painted thing {self.nearest[worst]:.2f} m ({worst}; '
            f"{'at least' if self.clear else 'UNDER'} {CLEAR:g} m)",
            'no stop on the way' if not self.stops else
            f'{len(self.stops)} stop(s) on the way (first at x = {self.stops[0][1]:.1f} m)',
            f'left of the centre line {100 * self.left_share:.0f} % of {self.outside:.0f} m '
            f"outside the passing zone ({'at most' if self.right else 'MORE than'} "
            f'{100 * LEFT_SHARE:g} %)',
            f'{self.driven:.1f} m driven'])


def judge(p: Painting, poses: Sequence[Tuple[float, float, float, float]], reached: bool,
          b: Optional[Body] = None) -> Verdict:
    """Judge a drive: poses [(t s, x, y m, yaw rad)], the simulator's truth."""
    b = b or body()
    v = Verdict(reached=bool(reached))
    if len(poses) < 2:
        v.why = 'no track: the car was never heard'
        return v
    names = [c.name for c in p.cars] + ['left kerb', 'right kerb']
    v.nearest = {n: math.inf for n in names}
    for t, x, y, yaw in poses:
        c = clearances(p, (x, y, yaw), b)
        for n in names:
            v.nearest[n] = min(v.nearest[n], c[n])
        v.along.append(x)
        v.least.append(min(c.values()))
    gx, gy, _ = p.goal
    v.end_off = math.hypot(poses[-1][1] - gx, poses[-1][2] - gy)
    # Stops: standing STILL_FOR s or more after first moving, away from the goal.
    moved, still_since, left = False, None, 0.0
    t0 = poses[0][0]
    passing = zones(p)
    for (ta, xa, ya, _), (tb, xb, yb, wb) in zip(poses, poses[1:]):
        dt = tb - ta
        if dt <= 0:
            continue
        step = math.hypot(xb - xa, yb - ya)
        speed = step / dt
        if speed >= 3 * STILL_SPEED:
            moved = True
        far = math.hypot(xb - gx, yb - gy) > NEAR_GOAL
        if moved and speed < STILL_SPEED and far:
            still_since = ta if still_since is None else still_since
            counted = v.stops and v.stops[-1][0] == still_since - t0
            if tb - still_since >= STILL_FOR and not counted:
                v.stops.append((still_since - t0, xb))
        else:
            still_since = None
        v.driven += step
        # Left of the centre line, outside the zones, by metres driven.
        if not any(z0 <= xb <= z1 for z0, z1 in passing):
            v.outside += step
            if centre_y((xb, yb, wb), b) > 0:
                left += step
    v.left_share = left / v.outside if v.outside > 0 else math.nan
    return v


def read(folder) -> Tuple[List[Tuple[float, ...]], List, bool]:
    """Return (poses, plans, reached) of a run's drive.yaml (tools/rung_painted.py)."""
    with open(Path(folder) / 'drive.yaml') as f:
        d = yaml.safe_load(f) or {}
    return ([tuple(q) for q in d.get('poses', [])],
            [(t, [tuple(q) for q in pts]) for t, pts in d.get('plans', [])],
            bool(d.get('reached', False)))


# --- where it runs ------------------------------------------------------------------------

WORLD = 'proving_ground'     # the only world with the painted road
NEAR_START = 8.0             # m: an open simulator's car this near the start is used


def pick(world: str, here: Optional[Tuple[float, float]], p: Optional[Painting] = None,
         anywhere: bool = False):
    """
    Decide whether rung 5 may drive the open simulator's car: (use it, why in words).

    world: its `world` parameter; here: where its car is (x, y), or None (not heard);
    anywhere: only to paint (--show), so where the car stands does not matter.
    """
    p = p or load()
    if world != WORLD:
        said = f'is {world}' if world else 'did not say'
        return False, (f"the open simulator's world {said}: the painted road is in "
                       f'{WORLD} only; running in our own')
    if anywhere:
        return True, 'using the open simulator: painting its road, nothing drives'

    if here is None:
        return False, "the open simulator's car was not heard; running in our own"
    off = math.hypot(here[0] - p.start[0], here[1] - p.start[1])
    if off > NEAR_START:
        return False, (f"the open simulator's car is {off:.0f} m from the painted road's "
                       f'start (more than {NEAR_START:g} m); running in our own')
    return True, ('using the open simulator: the painted road, round a car on the right, '
                  'then one on the left')


# --- the picture --------------------------------------------------------------------------


def colour(c: int) -> str:
    if c >= LETHAL:
        return '#9b1c1c'
    shade = int(round(250 - 130 * c / 120))
    return f'rgb(250,{shade},{max(shade - 40, 0)})'


ACROSS = 3.0    # the picture draws the road this many times wider than it is long


def picture(p: Painting, path: Sequence[Tuple[float, float]] = (), scale: float = 11.0) -> str:
    """
    Return the painted road as an SVG: the costs, the cars, the start and goal, a path.

    Across the road is drawn ACROSS times its length's scale: 7 m of road beside 80 m
    would be a thin line.
    """
    x0, x1 = p.stretch
    top = p.kerb[1] + 0.5
    margin, legend = 30, 56
    w = int((x1 - x0) * scale) + 2 * margin
    h = int(2 * top * scale * ACROSS) + 2 * margin + legend

    def px(x):
        return margin + (x - x0) * scale

    def py(y):
        return margin + (top - y) * scale * ACROSS

    g = grid(p)
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" '
           f'height="{h}" font-family="system-ui, sans-serif" font-size="13" '
           'shape-rendering="crispEdges">',
           f'<rect width="{w}" height="{h}" fill="#fcfcfb"/>']
    # One rectangle a run of equal cells in a row: small and exact.
    for j in range(g.height):
        y = g.origin[1] + j * g.resolution
        i = 0
        while i < g.width:
            c = g.costs[j * g.width + i]
            k = i
            while k < g.width and g.costs[j * g.width + k] == c:
                k += 1
            if c:
                xa = g.origin[0] + i * g.resolution
                out.append(f'<rect x="{px(xa):.1f}" y="{py(y + g.resolution):.1f}" '
                           f'width="{(k - i) * g.resolution * scale:.1f}" '
                           f'height="{g.resolution * scale * ACROSS:.1f}" fill="{colour(c)}"/>')
            i = k
    out.append(f'<line x1="{px(x0)}" x2="{px(x1)}" y1="{py(0)}" y2="{py(0)}" stroke="#52514e" '
               'stroke-dasharray="8 6"/>')
    for c in p.cars:
        out.append(f'<text x="{px(c.x):.1f}" y="{py(c.y) + 4:.1f}" text-anchor="middle" '
                   f'fill="#ffffff">{c.name.replace("_", " ")}</text>')
    if path:
        pts = ' '.join(f'{px(x):.1f},{py(y):.1f}' for x, y in path)
        out.append(f'<polyline fill="none" stroke="#2a78d6" stroke-width="2.5" points="{pts}"/>')
    for (x, y, _), word in ((p.start, 'start'), (p.goal, 'goal')):
        out.append(f'<circle cx="{px(x):.1f}" cy="{py(y):.1f}" r="5" fill="#0b0b0b"/>'
                   f'<text x="{px(x):.1f}" y="{py(y) - 9:.1f}" text-anchor="middle" '
                   f'fill="#0b0b0b">{word}</text>')
    for x in range(int(x0), int(x1) + 1, 10):
        out.append(f'<text x="{px(x):.1f}" y="{py(-top) + 16:.1f}" text-anchor="middle" '
                   f'fill="#52514e">{x}</text>')
    ly = h - legend + 14
    out.append(f'<text x="{margin}" y="{ly}" fill="#0b0b0b">x (m) along the road; across '
               f'it drawn {ACROSS:g} times wider.</text>')
    out.append(f'<text x="{margin}" y="{ly + 18}" fill="#0b0b0b">Dark red: lethal (kerbs, '
               f'cars). Orange: soft, added (left half {p.left_half}, centre line '
               f'{p.centre_line}, right lane 0).</text>')
    out.append('</svg>')
    return '\n'.join(out) + '\n'


def main(argv=None):
    a = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    a.add_argument('--svg', help='write the picture of the painted road here')
    args = a.parse_args(argv)
    p = load()
    if args.svg:
        Path(args.svg).write_text(picture(p))
        print(f'Wrote {args.svg}')
        return 0
    g = grid(p)
    lethal = sum(1 for c in g.costs if c == LETHAL)
    print(f'{g.width} x {g.height} cells of {g.resolution} m from {g.origin}: '
          f'{lethal} lethal, {sum(1 for c in g.costs if 0 < c < LETHAL)} soft')
    for c in p.cars:
        print(f'{c.name}: x {c.rear:.1f} to {c.front:.1f}, y {c.y - c.width / 2:.1f} to '
              f'{c.y + c.width / 2:.1f}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
