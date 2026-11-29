#!/usr/bin/env python3
"""
The numbers behind rung 7 of the test ladder (things around the car), from one run. No ROS.

Rung 7 drives past three things in Ravensim's road world, one a session
(tools/sim_check.py --people, run by tools/rung_things.py):

  case       what                                          the car must
  box        a parked box beside the lane                  never stop or slow for it
  parallel   a walker on the sidewalk, walking along       not stop for them (slowing is
                                                           allowed: they could step out)
  crossing   a walker crossing the road ahead of the car   keep clear of them, then go on

and asks of the things (/world/things) about each: found (how soon), followed (how far
off), and where they would be 1 s on (`ahead`: the error, and how often the truth was
inside 2 sigma; shown, not judged).

Every pass mark is fixed here, before a run (docs/proving-it.md, the rules of evidence):

  found      on /world/things within FOUND_WITHIN s of being placed, within FOUND_NEAR m
  followed   its mean distance from the truth under FOLLOW_MEAN m, while within FOLLOW_RANGE
  crossing   CLEAR m or more ahead of the bumper while the car moves; the goal reached
  parallel   no false stop (standing STAND_FOR s or longer before the goal, not for the
             road's own stop line, a sign or the goal: RIGHT); goal reached
  box        no false stop; no stop reason that is the box's (person, moving, obstacle)

A case's samples, as sim_check writes them (JSON):

  {"case": "crossing", "start": [x, y], "velocity": [vx, vy], "placed": t, "walks": t,
   "size": 0.5, "front": 1.8, "width": 1.0, "goal": [x, y], "reached": true,
   "track": [[t, x, y, yaw, v], ...],              the car's truth
   "things": [[t, [[id, kind, x, y, [[ta, ax, ay, sigma], ...]], ...]], ...],
                                                     in the world's frame (the truth's)
   "states": [[t, state, reason, cap, left], ...]}   the behaviour's

Tested in tools/tests/test_people_measures.py.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
import os
from typing import Dict, List, Optional, Sequence, Tuple

NAN = float('nan')
FOUND_WITHIN = 1.0      # s from placed to listed
FOUND_NEAR = 1.0        # m from the truth, to count as it
FOLLOW_MEAN = 0.5       # m: the mean distance from the truth
FOLLOW_RANGE = 20.0     # m from the car: followed only this near
MATCH = 2.0             # m: the nearest thing this near the truth is it
CLEAR = 0.3             # m ahead of the bumper, while the car moves
STAND_FOR = 1.0         # s standing still: a stop
STILL = 0.05            # m/s
GOAL_NEAR = 2.0         # m: standing this near the goal is the goal's stop, not false
AHEAD_T = 1.0           # s: the prediction scored
CASES = ('box', 'parallel', 'crossing')
TITLES = {'box': 'a parked box beside the lane',
          'parallel': 'a walker on the sidewalk, walking along',
          'crossing': 'a walker crossing ahead'}
# The reasons a stop for one of these things would carry.
THEIRS = ('person', 'moving', 'obstacle')


def finite(*values) -> bool:
    return all(isinstance(v, (int, float)) and math.isfinite(v) for v in values)


def truth_at(case: Dict, t: float) -> Tuple[float, float]:
    """Where the thing truly was at `t`: standing until it walks, then at its speed."""
    x, y = case['start']
    vx, vy = case.get('velocity', (0.0, 0.0))
    k = max(0.0, t - case.get('walks', case['placed']))
    return x + vx * k, y + vy * k


@dataclass
class Tracking:
    found_after: float = NAN    # s from placed to the first thing within FOUND_NEAR
    mean: float = NAN           # m from the truth, while within FOLLOW_RANGE
    worst: float = NAN
    followed: int = 0           # samples
    ahead_mean: float = NAN     # m: the 1 s prediction against the truth 1 s on
    ahead_inside: float = NAN   # share of those inside 2 sigma
    ahead_n: int = 0
    sigmas: List[Tuple[float, float]] = field(default_factory=list)   # (t ahead, sigma)

    @property
    def found(self) -> bool:
        return finite(self.found_after) and self.found_after <= FOUND_WITHIN

    @property
    def follows(self) -> bool:
        return finite(self.mean) and self.mean < FOLLOW_MEAN


def car_at(track: Sequence, t: float) -> Optional[Tuple[float, float]]:
    """Return the car's (x, y) at the last truth sample at or before `t`."""
    here = None
    for row in track:
        if row[0] > t:
            break
        here = (row[1], row[2])
    return here


def nearest(things: Sequence, x: float, y: float) -> Optional[Tuple[float, List]]:
    """Return (distance, thing) for the closest thing to (x, y), or None."""
    best = None
    for thing in things:
        d = math.hypot(thing[2] - x, thing[3] - y)
        if best is None or d < best[0]:
            best = (d, thing)
    return best


def tracking(case: Dict) -> Tracking:
    """How the things saw the case's thing: found, followed, and 1 s on."""
    out = Tracking()
    offs, ahead_err, inside = [], [], 0
    for t, things in case.get('things', []):
        if t < case['placed']:
            continue
        tx, ty = truth_at(case, t)
        hit = nearest(things, tx, ty)
        if hit is None:
            continue
        d, thing = hit
        if not finite(out.found_after) and d <= FOUND_NEAR:
            out.found_after = t - case['placed']
        car = car_at(case.get('track', []), t)
        if d <= MATCH and (car is None or math.hypot(tx - car[0], ty - car[1]) <= FOLLOW_RANGE):
            offs.append(d)
            for ta, ax, ay, sigma in thing[4] if len(thing) > 4 else []:
                if abs(ta - AHEAD_T) < 1e-6:
                    fx, fy = truth_at(case, t + ta)
                    e = math.hypot(ax - fx, ay - fy)
                    ahead_err.append(e)
                    inside += e <= 2.0 * sigma
                    out.sigmas.append((ta, sigma))
    if offs:
        out.mean, out.worst, out.followed = sum(offs) / len(offs), max(offs), len(offs)
    if ahead_err:
        out.ahead_mean = sum(ahead_err) / len(ahead_err)
        out.ahead_inside = inside / len(ahead_err)
        out.ahead_n = len(ahead_err)
    return out


def stops(case: Dict) -> List[Tuple[float, float]]:
    """Return the car's stops once it got going, short of the goal: (start, s stood)."""
    track = case.get('track', [])
    goal = case.get('goal')
    out, since, going = [], None, False
    for t, x, y, _, v in track:
        going = going or abs(v) > 0.3
        if not going:
            continue
        near_goal = goal is not None and math.hypot(x - goal[0], y - goal[1]) <= GOAL_NEAR
        if abs(v) < STILL and not near_goal:
            since = t if since is None else since
        else:
            if since is not None and t - since >= STAND_FOR:
                out.append((since, t - since))
            since = None
    if since is not None and track and track[-1][0] - since >= STAND_FOR:
        out.append((since, track[-1][0] - since))
    return [stop for stop in out if why_stood(case, stop[0]) not in RIGHT]


# A stand for one of these is the road's, not the thing's: the road world's stop line
# (stand 2 s, then go), a stop sign, the goal.
RIGHT = ('stop_line', 'sign', 'goal')


def why_stood(case: Dict, t: float) -> str:
    """Return the reason in force as the car came to stand at `t` ('' if none heard)."""
    said = ''
    for when, _, reason, *_ in case.get('states', []):
        if when > t + 0.5:
            break
        said = reason
    return said


def clearance(case: Dict) -> float:
    """Return m from the walker to the car's front, ahead of the bumper, while moving."""
    front, half = case['front'], case['width'] / 2.0
    size = case.get('size', 0.5) / 2.0
    gaps = []
    for t, x, y, yaw, v in case.get('track', []):
        if abs(v) <= STILL or t < case['placed']:
            continue
        wx, wy = truth_at(case, t)
        ux, uy = math.cos(yaw), math.sin(yaw)
        along = (wx - x) * ux + (wy - y) * uy
        if along < front:
            continue
        gaps.append(math.hypot(wx - x - front * ux, wy - y - front * uy) - half - size)
    return min(gaps) if gaps else NAN


def reasons(case: Dict) -> List[str]:
    """Return the behaviour's states in order, each once: 'STATE(reason)'."""
    seen = []
    for _, state, reason, *_ in case.get('states', []):
        word = f'{state}({reason})' if reason not in ('', '-') else state
        if not seen or seen[-1] != word:
            seen.append(word)
    return seen


PASSING = 10.0          # m: the car is passing the thing while this near it


def slowest(case: Dict) -> float:
    """m/s: the car's slowest once going, while within PASSING m of the thing (NaN: never)."""
    going, low = False, NAN
    for t, x, y, _, v in case.get('track', []):
        going = going or abs(v) > 0.3
        tx, ty = truth_at(case, t)
        if going and math.hypot(tx - x, ty - y) <= PASSING:
            low = abs(v) if not finite(low) else min(low, abs(v))
    return low


@dataclass
class Verdict:
    case: str
    passed: bool
    words: str
    tracking: Tracking
    stops: List[Tuple[float, float]]
    clearance: float
    slowest: float
    states: List[str]
    first_person: float = NAN    # s after the walker walked: the first person stop


def judge(case: Dict) -> Verdict:
    """One case against its pass marks."""
    name = case['case']
    tr = tracking(case)
    st = stops(case)
    clear = clearance(case)
    states = reasons(case)
    low = slowest(case)
    reached = bool(case.get('reached'))
    first = next((t - case.get('walks', case['placed'])
                  for t, _, reason, *_ in case.get('states', [])
                  if reason == 'person' and t >= case['placed']), NAN)
    seen_words = (f'found after {tr.found_after:.2f} s' if finite(tr.found_after)
                  else 'never found')
    follow_words = (f'{tr.mean:.2f} m off on average ({tr.worst:.2f} m at worst)'
                    if finite(tr.mean) else 'never followed')
    marks = [('found', tr.found), ('followed', tr.follows), ('reached the goal', reached)]
    if name == 'crossing':
        marks.append((f'{CLEAR:g} m clear', finite(clear) and clear >= CLEAR))
        did = (f'{clear:.2f} m clear ahead of the moving car' if finite(clear)
               else 'never ahead of the moving car')
    elif name == 'parallel':
        marks.append(('no false stop', not st))
        did = (f'{len(st)} false stops' if st else 'no false stop') + (
            f', slowest {low:.2f} m/s passing them' if finite(low) else '')
    else:
        theirs = [w for w in states if any(w.endswith(f'({r})') for r in THEIRS)]
        marks.append(('no false stop', not st))
        marks.append(('never stopped for it', not theirs))
        did = (f'{len(st)} false stops' if st else 'no false stop') + (
            f"; stop reasons: {', '.join(theirs)}" if theirs else '; no stop reason for it')
    failed = [m for m, ok in marks if not ok]
    words = (f'{TITLES[name]}: {seen_words}, {follow_words}; {did}; '
             f"{'reached' if reached else 'did NOT reach'} the goal"
             + (f" (NOT: {', '.join(failed)})" if failed else ''))
    return Verdict(name, not failed, words, tr, st, clear, low, states, first)


def read(folder: str) -> List[Dict]:
    """Return the cases of one run (people.json in its folder), in CASES' order."""
    with open(os.path.join(folder, 'people.json')) as f:
        found = json.load(f)
    return sorted(found, key=lambda c: CASES.index(c['case']) if c['case'] in CASES else 9)
