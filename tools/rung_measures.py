#!/usr/bin/env python3
"""
The numbers behind rungs 2, 3 and 4 of the test ladder, from one run's own files. No ROS.

    rung 2 (speed)     model_check()    each speed-up and brake run through the car model
                                        (vehicle.yaml's numbers): the model's speed against
                                        the measured, and each stop's distance, both ways
    rung 3 (straight)  hold_check(),    each speed held (test 4.27, reports.holds), and the
                       drift_check()    straight's drift to the side (test 4.7, an.drift)
    rung 4 (navigate)  navigate_check() the drive's path against the plan in force: metres
                                        off it, as tools/scorecard.py scores every drive

Every pass mark here is fixed before a run (docs/proving-it.md, the rules of evidence):

  rung 2   in every run the model's speed is within 10 % (rms, of the run's top
           speed), and every stop within 0.2 m of the model's: the hallway's rule
           (hallway.SPEED_TOLERANCE, STOP_TOLERANCE)
  rung 3   every hold wanders under 0.1 m/s from the asked speed after its first 5 s
           (reports.HOLD_WANDER, HOLD_SETTLE); the straight drifts under 0.2 m to the
           side in 10 m
  rung 4   the navigator says it reached the goal, and the car's mean distance off the
           plan in force is under 0.3 m (the worst is shown, not judged)

The model is the one the stack and Ravensim share (aav_description car_model), fed what
the run asked of the pedals (hallway.replay). Nothing is fitted here: this asks whether
vehicle.yaml's numbers already predict the car. Tested in tools/tests/test_rung_measures.py.
"""
from __future__ import annotations

import csv
from dataclasses import dataclass, field
import math
import os
import sys
from typing import Dict, List, Optional, Sequence, Tuple

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for path in (os.path.join(ROOT, 'tools'),
             os.path.join(ROOT, 'ros', 'drivers', 'aav_actuator_tests'),
             os.path.join(ROOT, 'ros', 'bringup', 'aav_description')):
    if path not in sys.path:
        sys.path.insert(0, path)

from aav_actuator_tests import analysis as an  # noqa: E402
from aav_actuator_tests import hallway, reports  # noqa: E402
import drive_metrics as dm  # noqa: E402
import scorecard as sc  # noqa: E402

NAN = float('nan')
SPEED_SHARE = hallway.SPEED_TOLERANCE     # 0.10 of the run's top speed (rms)
STOP_GAP = hallway.STOP_TOLERANCE         # 0.2 m
WANDER = reports.HOLD_WANDER              # 0.1 m/s
SETTLE = reports.HOLD_SETTLE              # 5 s
DRIFT = 0.2                               # m to the side in DRIFT_OVER m
DRIFT_OVER = 10.0                         # m
OFF_PLAN = 0.3                            # m: the mean off the plan in force


def finite(*values) -> bool:
    return all(isinstance(v, (int, float)) and math.isfinite(v) for v in values)


# --- reading a run ---------------------------------------------------------------------


def read_run(folder: str) -> Tuple[List[Dict], Dict]:
    """Return (rows, meta) of one actuator_test run folder (log.csv, meta.yaml)."""
    import yaml
    with open(os.path.join(folder, 'log.csv'), newline='') as f:
        rows = reports.parse_rows(list(csv.DictReader(f)))
    meta = {}
    if os.path.isfile(os.path.join(folder, 'meta.yaml')):
        with open(os.path.join(folder, 'meta.yaml')) as f:
            meta = yaml.safe_load(f) or {}
    return rows, meta


def as_pass(rows: Sequence[Dict], meta: Dict, kind: str) -> hallway.Pass:
    """Return a run as the hallway's Pass: its rows, its vehicle.yaml, the speed fused."""
    p = hallway.Pass(kind, kind, 'there', list(rows), dict(meta),
                     reports.context_from_meta(meta))
    p.still = hallway.stand_still(p)
    p.fused = hallway.fuse_pass(p, hallway.fusion.slope_from([]))
    return p


# --- rung 2: the car model against the run ----------------------------------------------


@dataclass(frozen=True)
class Stop:
    """One stop: asked at `start` s, from `speed` m/s; the metres to stand still."""

    phase: str
    start: float
    speed: float       # m/s, measured, when the stop was asked
    measured: float    # m
    model: float       # m

    @property
    def gap(self) -> float:
        return self.model - self.measured

    @property
    def passed(self) -> bool:
        return finite(self.gap) and abs(self.gap) <= STOP_GAP


@dataclass
class ModelCheck:
    """One run through the car model: the two speeds over time, the error, the stops."""

    test: str
    t: List[float] = field(default_factory=list)
    measured: List[float] = field(default_factory=list)
    model: List[float] = field(default_factory=list)
    rms: float = NAN           # m/s
    top: float = NAN           # m/s, measured
    stops: List[Stop] = field(default_factory=list)
    how: str = ''              # what fed the model
    why: str = ''              # why there are no numbers, or ''

    @property
    def share(self) -> float:
        return self.rms / self.top if finite(self.rms, self.top) and self.top > 0 else NAN

    @property
    def speed_ok(self) -> bool:
        return finite(self.share) and self.share <= SPEED_SHARE

    @property
    def passed(self) -> bool:
        return not self.why and self.speed_ok and all(s.passed for s in self.stops)


def stop_phases(rows: Sequence[Dict]) -> List[Tuple[str, float]]:
    """Return (phase, start) for each stop the run asked for: 'brake from <v>' and 'stop'."""
    return [(name, float(rs[0]['t'])) for name, rs in reports.phases(rows)
            if name.startswith('brake from ') or name == 'stop']


def model_check(rows: Sequence[Dict], meta: Dict, test: str, cfg=None) -> ModelCheck:
    """
    Feed a run's pedal demands through the car model; compare its speed and each stop.

    cfg: the car model's numbers; None: the run's own vehicle.yaml (meta.yaml), the
    numbers the stack ran with. The speed error is the hallway's (hallway.compare): rms
    over the moving samples, as a share of the run's top speed.
    """
    out = ModelCheck(test)
    if not rows:
        out.why = 'the run kept no log'
        return out
    p = as_pass(rows, meta, test)
    cfg = cfg or hallway.car_config(p.ctx.current)
    trace = hallway.replay(p, cfg)
    if trace is None or not p.fused or not p.fused.t:
        out.why = 'the log has no speed to compare'
        return out
    out.how = trace.how
    out.t = list(trace.t)
    out.model = list(trace.speed)
    out.measured = [hallway.fusion.held_at(p.fused.t, p.fused.speed, ti) for ti in trace.t]
    score = hallway.compare(p, trace)
    if score is None:
        out.why = 'the car never moved'
        return out
    out.rms, out.top = score.rms, score.top
    for phase, start in stop_phases(rows):
        speed = hallway.fusion.held_at(p.fused.t, p.fused.speed, start)
        out.stops.append(Stop(phase, start, abs(speed),
                              hallway.stop_distance(p.fused.t, p.fused.speed, start),
                              hallway.stop_distance(trace.t, trace.speed, start)))
    return out


# --- rung 3: a speed held, a straight line ---------------------------------------------


def hold_check(rows: Sequence[Dict]) -> List[reports.Hold]:
    """Return each speed held (test 4.27): the most it wandered, after its first 5 s."""
    return reports.holds(rows, SETTLE)


def hold_passed(found: Sequence[reports.Hold]) -> bool:
    return bool(found) and all(finite(h.wander) and h.wander < WANDER for h in found)


@dataclass
class Straight:
    """The straight (test 4.7): the side offset along the start heading, and at its end."""

    along: List[float] = field(default_factory=list)    # m, along the start heading
    side: List[float] = field(default_factory=list)     # m, + left of it
    end: Optional[an.Drift] = None
    why: str = ''

    @property
    def allowed(self) -> float:
        """Return the drift allowed for the distance driven: 0.2 m in 10 m."""
        return DRIFT * (self.end.along / DRIFT_OVER) if self.end else NAN

    @property
    def passed(self) -> bool:
        return (self.end is not None and self.end.along >= 0.9 * DRIFT_OVER
                and abs(self.end.across) < self.allowed)


def drift_check(rows: Sequence[Dict]) -> Straight:
    """Return the straight's drift: each pose in the frame of its first (the local EKF)."""
    out = Straight()
    runs = [rs for name, rs in reports.phases(rows) if name == 'straight']
    if not runs:
        out.why = 'the straight never ran'
        return out
    rs = runs[-1]
    pts = [(x, y, w) for x, y, w in zip(reports.col(rs, 'x'), reports.col(rs, 'y'),
                                        reports.col(rs, 'yaw')) if finite(x, y, w)]
    if len(pts) < 2:
        out.why = 'no pose from /localization/odom/local in the straight'
        return out
    x0, y0, w0 = pts[0]
    c, s = math.cos(w0), math.sin(w0)
    for x, y, _ in pts:
        out.along.append(c * (x - x0) + s * (y - y0))
        out.side.append(-s * (x - x0) + c * (y - y0))
    out.end = an.drift([p[0] for p in pts], [p[1] for p in pts], [p[2] for p in pts])
    return out


# --- rung 4: the path driven over the plan ----------------------------------------------


@dataclass
class Navigate:
    """A drive from A to B: where the car went, the plans, how far off them it was."""

    poses: List[Tuple[float, float, float]] = field(default_factory=list)   # (t, x, y)
    plans: List[Tuple[float, List[Tuple[float, float]]]] = field(default_factory=list)
    gaps: List[Tuple[float, float]] = field(default_factory=list)   # (t, m off the plan)
    mean: float = NAN
    worst: float = NAN
    reached: bool = False
    goal: Tuple[float, float, float] = (NAN, NAN, NAN)
    end_off: float = NAN       # m from the goal where the car stopped
    driven: float = NAN        # m
    why: str = ''

    @property
    def passed(self) -> bool:
        return self.reached and finite(self.mean) and self.mean < OFF_PLAN


def navigate_check(poses, plans, goal, reached) -> Navigate:
    """
    Score a drive: metres off the plan in force at each pose (scorecard.off_plan's sum).

    poses: [(t, x, y)], the sim's truth; plans: [(t, [(x, y)...])], each /plan as it came.
    """
    out = Navigate(list(poses), [(t, list(p)) for t, p in plans], goal=tuple(goal),
                   reached=bool(reached))
    if len(out.poses) < 2:
        out.why = 'no track: the car was never heard'
        return out
    drive = sc.Drive(poses=out.poses, plans=out.plans)
    out.mean, out.worst = sc.off_plan(drive)
    series = sc.Series(out.plans)
    for t, x, y in out.poses:
        plan = series.at(t)
        if plan and len(plan[1]) >= 2:
            out.gaps.append((t, dm.path_distance((x, y), plan[1])))
    if not out.gaps:
        out.why = 'no plan came while the car drove'
    out.driven = sc.distance(out.poses)
    _, x, y = out.poses[-1]
    if finite(*goal[:2]):
        out.end_off = math.hypot(x - goal[0], y - goal[1])
    return out


# Where rung 4 drives, by world: the car's start and the goal (x m, y m, heading rad), the
# map frame. test_lot: measure controllers' first leg, a left turn (tools/controller_compare
# TOURS['lot']). campus: from the lot outside the Engineering Design Center (spot:=edc,
# where pixi run virtualcar starts) down the lane 50 m to the south-west, the drive that
# reached its goal on 28 Nov (~/aav-tests/2026-11-28-campus-drive-edc).
ROUTES = {
    # The dry run's world (road.sdf): 30 m east down its lane, from the plane onto the
    # road's start (x = -20) and on; the goal 10 m short of the stop sign's line (25 m),
    # the sign itself 2 m right of the lane, off the path.
    'road': {'start': (-15.0, 0.0), 'goal': (15.0, 0.0, 0.0),
             'what': 'the road: 30 m east down its lane, 10 m short of the stop sign'},
    # The proving ground's lot (tools/proving_ground.py STATIONS, the dry run's world since
    # 29 Nov): test_lot's left turn, 15 m on and 15 m to the left, the parked cars beyond.
    'proving_ground': {'start': (66.0, 14.0), 'goal': (81.0, 29.0, math.pi / 2),
                       'what': "the proving ground's lot: a left turn, 15 m on and 15 m to "
                               'the left'},
    'test_lot': {'start': (0.0, 0.0), 'goal': (15.0, 15.0, math.pi / 2),
                 'what': 'the test lot: a left turn, 15 m on and 15 m to the left'},
    'campus': {'start': (-196.0, -91.0), 'goal': (-221.0, -118.0, -math.pi / 2),
               'what': 'the campus: out of the lot outside the EDC, about 50 m'},
}
OWN_WORLD = 'test_lot'     # the world rung 4 starts when no simulator it can use is open
NEAR_START = 8.0           # m: an open simulator's car this near its world's start is used


def pick_route(world: str, here: Optional[Tuple[float, float]]) -> Tuple[bool, str]:
    """
    Decide whether rung 4 may drive the open simulator's car: (use it, why in words).

    world: its `world` parameter; here: where its car is (x, y), or None (not heard).
    It must be a world rung 4 has a route in, the car near that route's start (an
    earlier test may have driven it away; nobody puts it back).
    """
    if world not in ROUTES:
        said = f'is {world}' if world else 'did not say'
        return False, (f"the open simulator's world {said}: rung 4 has no route there "
                       f'({", ".join(ROUTES)}); running in our own ({OWN_WORLD})')
    if here is None:
        return False, "the open simulator's car was not heard; running in our own"
    sx, sy = ROUTES[world]['start']
    off = math.hypot(here[0] - sx, here[1] - sy)
    if off > NEAR_START:
        return False, (f"the open simulator's car is {off:.0f} m from the route's start "
                       f'(more than {NEAR_START:g} m: an earlier test drove it away); '
                       f'running in our own ({OWN_WORLD})')
    return True, f"using the open simulator: {ROUTES[world]['what']}"


def read_navigate(folder: str) -> Navigate:
    """Read a rung-4 run's files (tools/rung_navigate.py) and score them."""
    import yaml
    with open(os.path.join(folder, 'drive.yaml')) as f:
        drive = yaml.safe_load(f) or {}
    poses = [tuple(p) for p in drive.get('poses', [])]
    plans = [(t, [tuple(q) for q in pts]) for t, pts in drive.get('plans', [])]
    return navigate_check(poses, plans, drive.get('goal', (NAN, NAN, NAN)),
                          drive.get('reached', False))
