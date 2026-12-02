#!/usr/bin/env python3
"""
The answers of rungs 2 to 5 and 7 of the test ladder: verdict, graphs, numbers. No ROS.

    build(rung_id, folder, steps, sim, points)   the answer's verdict and graphs, in the
                                                 shape tools/rung_answer.py gives rung 1's
                                                 (the tests screen and the saved page read
                                                 both alike)

  rung 2, speed      car-test --lot --sim --rung speed: the speed-up and brake tests.
                     Graphs: each run's speed, the car model's (dashed) over the
                     measured; the stopping distance against the speed, both ways
  rung 3, straight   car-test --lot --sim --rung straight: hold (4.27), straight (4.7).
                     Graphs: the speed held, asked (dashed) over measured; the drift to
                     the side along the 10 m
  rung 4, navigate   tools/rung_navigate.py --sim: one goal through the whole stack.
                     Graphs: the path driven over the plan (metres from the start);
                     metres off the plan over time
  rung 5, painted    tools/rung_painted.py --sim: one goal down the hand-painted road
                     (tools/painted.py). Graphs: the path driven over the plan from
                     above, on the painted cells; the room to the nearest painted thing
                     along the road
  rung 7, things     tools/rung_things.py --sim: a parked box, a walker along the
                     sidewalk, a walker crossing (tools/people_measures.py). Graphs, one a
                     case: the car's speed past it, under the behaviour's cap; with each
                     the things' track against the truth and the place 1 s on

The numbers are tools/rung_measures.py's; the pass marks are fixed there, before any run.
A number a run's files do not hold is "not measured", with what is missing. The car's side
is a slot: "no car run yet". Tested in tools/tests/test_rung_ground.py.
"""
from __future__ import annotations

import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tools'))

import painted as pt  # noqa: E402
import people_measures as pm  # noqa: E402
import rung_answer as ra  # noqa: E402
import rung_measures as rm  # noqa: E402

# The steps a whole run of each rung has, by name.
EXPECTED = {'speed': ('speed-up', 'brake'), 'straight': ('hold', 'straight'),
            'navigate': ('navigate',), 'painted': ('painted',),
            'things': ('box', 'parallel', 'crossing')}
MODEL_WORDS = 'the car model, from vehicle.yaml (dashed line)'
PLAN_WORDS = 'the plan (dashed line)'
DRIVEN_WORDS = 'driven (solid line)'


def num(value, unit, digits=2, signed=False):
    if not rm.finite(value):
        return ra.NOT_MEASURED
    return f'{value:+.{digits}f} {unit}' if signed else f'{value:.{digits}f} {unit}'


def graph(key, title, asks, x_label, y_label, unit, asked_words=ra.ASKED_WORDS,
          measured_words=ra.MEASURED_WORDS):
    g = ra.empty_graph(key, title, asks, y_label, unit, '')
    g.update(x_label=x_label, asked_words=asked_words, measured_words=measured_words)
    return g


def lines(g, t, asked, measured, points, asked_t=None):
    """Put the lines in a graph, thinned to about `points`; asked_t: the asked line's own x."""
    if asked_t is None:
        g['t'], g['asked'], g['measured'] = ra.thin((t, asked, measured), points)
    else:
        g['t'], g['measured'] = ra.thin((t, measured), points)
        g['asked_t'], g['asked'] = ra.thin((asked_t, asked), points)


def run_folder(folder, step):
    """Return the step's own actuator_test folder, or '' when it kept none."""
    run = os.path.join(folder, step.get('files') or '')
    return run if step.get('files') and os.path.isfile(os.path.join(run, 'log.csv')) else ''


def base_verdict(steps, expected):
    """
    Return (state, words) when the run's own steps decide, else (None, '').

    A step that failed, a part of the rung only, a step that never ran: the pass mark is
    not reached at all, the same rule as rung 1's (rung_answer.verdict).
    """
    by = {s['step']: s for s in steps}
    failed = [f"{s['number']} {s['step']} ({s.get('detail', '')})" for s in steps
              if s['status'] == 'FAIL']
    # A step SKIPPED was not asked for (--only): the run was a part of the rung.
    absent = [n for n in expected if n not in by or by[n]['status'] == 'SKIPPED']
    not_run = [s['step'] for s in steps if s['status'] == 'NOT RUN']
    if failed:
        return 'FAIL', f"a test did not run to its end: {'; '.join(failed)}."
    if absent:
        ran = [n for n, s in by.items() if s['status'] != 'SKIPPED']
        return 'ONE TEST ONLY', (f"this run was {', '.join(ran) or 'empty'} alone, not the "
                                 f"whole rung ({', '.join(absent)} not in it): it does not "
                                 'count.')
    if not_run:
        return 'NOT FINISHED', f"{', '.join(not_run)} did not run."
    return None, ''


def done(state, words):
    return {'state': state, 'words': f'{state}: {words}'}


# --- rung 2 ------------------------------------------------------------------------------


def model_graph(check, title, asks, points, judged):
    g = graph(check.test, title, asks, 'time (s)', 'speed (m/s)', 'm/s',
              asked_words=MODEL_WORDS)
    if check.why:
        g['missing'] = f'{ra.NOT_MEASURED}: {check.why}'
        return g
    t0 = check.t[0]
    pts = [(t - t0, a, b) for t, a, b in zip(check.t, check.model, check.measured)
           if rm.finite(a, b)]
    lines(g, [p[0] for p in pts], [p[1] for p in pts], [p[2] for p in pts], points)
    g['columns'] = ['', 'measured', 'allowed']
    g['rows'] = [
        ['top speed', num(check.top, 'm/s'), ''],
        ['the model off the measured speed (rms)', num(check.rms, 'm/s', 3), ''],
        ['as a share of the top speed', f'{100 * check.share:.1f} %'
         if rm.finite(check.share) else ra.NOT_MEASURED, f'{100 * rm.SPEED_SHARE:g} %'],
    ]
    g['notes'] = [f'The model was fed {check.how}, from the start of the run, the car at '
                  'rest: its speed is its own, never reset to the measured one.',
                  "Measured: the wheels and the IMU blended (the hallway's fusion), as "
                  'the hallway judges its passes.',
                  'Off the measured speed: the rms over every sample where either is '
                  'moving.']
    g['judged'] = judged
    return g


def stops_graph(checks, points):
    stops = sorted((s for c in checks if c.test == 'brake' for s in c.stops),
                   key=lambda s: s.speed)
    g = graph('stops', 'Stopping distance against speed: the model and the car',
              'How far does it take to stop, from each speed, and does the model know?',
              'speed when asked to stop (m/s)', 'stopping distance (m)', 'm',
              asked_words=MODEL_WORDS)
    if not stops:
        g['missing'] = f'{ra.NOT_MEASURED}: the brake test asked for no stop'
        return g
    lines(g, [s.speed for s in stops], [s.model for s in stops],
          [s.measured for s in stops], points)
    g['columns'] = ['from (m/s)', 'measured', 'the model', 'off', 'within 0.2 m?']
    g['rows'] = [[f'{s.speed:.2f}', num(s.measured, 'm'), num(s.model, 'm'),
                  num(s.gap, 'm', signed=True), 'yes' if s.passed else 'NO']
                 for s in stops]
    g['notes'] = ['Each stop: from where the brake test asked for 0 m/s to where the car '
                  'stood still, measured and as the model drove it.',
                  'The lines join the stops in order of speed: there are only as many '
                  'points as stops.']
    g['judged'] = (f"Passes when every stop is within {rm.STOP_GAP:g} m of the model's: "
                   + ('every one is.' if all(s.passed for s in stops) else
                      f'{sum(not s.passed for s in stops)} of {len(stops)} are not.'))
    return g


def speed_answer(folder, steps, points):
    by = {s['step']: s for s in steps}
    checks = []
    for name in ('speed-up', 'brake'):
        run = run_folder(folder, by[name]) if name in by else ''
        if run:
            rows, meta = rm.read_run(run)
            checks.append(rm.model_check(rows, meta, name))
        else:
            checks.append(rm.ModelCheck(name, why=f'the run has no log of {name}'))
    speed_judged = (f'Passes when the model is within {100 * rm.SPEED_SHARE:g} % '
                    '(rms, of the top speed).')
    graphs = [model_graph(checks[0], 'Speeding up: the speed the model predicts, and the '
                          'speed measured', 'How fast does it speed up, and does the model '
                          'know?', points, speed_judged),
              model_graph(checks[1], 'Speeding up and braking, three times: the model and '
                          'the car', 'How fast does it stop, and does the model know?',
                          points, speed_judged),
              stops_graph(checks, points)]
    state, words = base_verdict(steps, EXPECTED['speed'])
    if state:
        return done(state, words), graphs
    missing = [c for c in checks if c.why]
    if missing:
        return done('NOT FINISHED', '; '.join(f'{c.test}: {c.why}' for c in missing)
                    + '.'), graphs
    shares = ', '.join(f'{c.test} {100 * c.share:.1f} %' for c in checks)
    stops = [s for c in checks if c.test == 'brake' for s in c.stops]
    stop_words = ', '.join(f'from {s.speed:.1f} m/s {s.gap:+.2f} m' if rm.finite(s.gap)
                           else f'from {s.speed:.1f} m/s the model never stood still'
                           for s in stops)
    speed_ok = all(c.speed_ok for c in checks)
    stops_ok = bool(stops) and all(s.passed for s in stops)
    words = (f"the car model's speed {'within' if speed_ok else 'NOT within'} "
             f'{100 * rm.SPEED_SHARE:g} % ({shares}); its stops '
             f"{'within' if stops_ok else 'NOT all within'} {rm.STOP_GAP:g} m "
             f'({stop_words or "none"}).')
    return done('PASS' if speed_ok and stops_ok else 'FAIL', words), graphs


# --- rung 3 ------------------------------------------------------------------------------


def hold_graph(rows, found, points):
    g = graph('hold', 'Holding a speed: asked for, and measured',
              'Does it hold a speed?', 'time (s)', 'speed (m/s)', 'm/s')
    t, asked, measured = ra.series(rows, 'cmd_speed', 'speed')
    if len(t) < 2:
        g['missing'] = f'{ra.NOT_MEASURED}: the hold test kept no speeds'
        return g
    lines(g, [x - t[0] for x in t], asked, measured, points)
    g['columns'] = ['held at', 'judged over', 'mean, measured', 'spread (sd)',
                    'most it wandered', f'under {rm.WANDER:g} m/s?']
    g['rows'] = [[f'{h.asked:g} m/s', f'{h.seconds:.0f} s', num(h.mean, 'm/s', 3),
                  num(h.sd, 'm/s', 3), num(h.wander, 'm/s', 3),
                  'yes' if rm.finite(h.wander) and h.wander < rm.WANDER else 'NO']
                 for h in found]
    g['notes'] = [f'Each hold is {30:g} s; its first {rm.SETTLE:g} s are left out: the '
                  'speed is still settling there.',
                  'Wandered: the largest gap between the measured speed and the speed '
                  'asked for, over the rest of the hold.', ra.sampled(t)]
    g['judged'] = f'Passes when every hold wanders under {rm.WANDER:g} m/s.'
    return g


def drift_graph(straight, points):
    g = graph('drift', 'Driving straight: the drift to the side',
              'Does it drive straight?', 'along the start heading (m)',
              'to the side (m, + is left)', 'm', asked_words='straight ahead (dashed line)',
              measured_words='driven (solid line)')
    if straight.why:
        g['missing'] = f'{ra.NOT_MEASURED}: {straight.why}'
        return g
    lines(g, straight.along, [0.0] * len(straight.along), straight.side, points)
    d = straight.end
    g['columns'] = ['', 'measured', 'allowed']
    g['rows'] = [['driven along the start heading', num(d.along, 'm'), ''],
                 ['to the side at the end', num(d.across, 'm', signed=True),
                  f'under {straight.allowed:.2f} m'],
                 ['the heading changed', f'{math.degrees(d.heading):+.1f} deg', '']]
    g['notes'] = ["From the local EKF's pose (/localization/odom/local), each point in the "
                  'frame of where the straight began; the steering asked for: straight '
                  'ahead.',
                  f'Allowed: {rm.DRIFT:g} m in {rm.DRIFT_OVER:g} m, scaled by the metres '
                  'driven.']
    g['judged'] = (f'Passes when it drifts under {rm.DRIFT:g} m in {rm.DRIFT_OVER:g} m.')
    return g


def straight_answer(folder, steps, points):
    by = {s['step']: s for s in steps}
    hold_run = run_folder(folder, by['hold']) if 'hold' in by else ''
    line_run = run_folder(folder, by['straight']) if 'straight' in by else ''
    hold_rows = rm.read_run(hold_run)[0] if hold_run else []
    line_rows = rm.read_run(line_run)[0] if line_run else []
    found = rm.hold_check(hold_rows)
    straight = rm.drift_check(line_rows) if line_rows else rm.Straight(
        why='the run has no log of the straight')
    graphs = [hold_graph(hold_rows, found, points), drift_graph(straight, points)]
    state, words = base_verdict(steps, EXPECTED['straight'])
    if state:
        return done(state, words), graphs
    if not found or straight.why:
        why = [] if found else ['no speed was held']
        why += [straight.why] if straight.why else []
        return done('NOT FINISHED', '; '.join(why) + '.'), graphs
    held = rm.hold_passed(found)
    wander = ', '.join(f'{h.wander:.3f} m/s at {h.asked:g} m/s' for h in found)
    d = straight.end
    words = (f"the speed {'held' if held else 'NOT held'}: it wandered at most {wander} "
             f'(under {rm.WANDER:g} allowed); it drifted {d.across:+.3f} m to the side in '
             f'{d.along:.1f} m ({"under" if straight.passed else "NOT under"} '
             f'{straight.allowed:.2f} m allowed).')
    return done('PASS' if held and straight.passed else 'FAIL', words), graphs


# --- rung 4 ------------------------------------------------------------------------------


def path_graph(nav, points):
    g = graph('path', 'The path driven over the plan', 'Does it drive where it planned?',
              'east of the start (m)', 'north of the start (m)', 'm',
              asked_words=PLAN_WORDS, measured_words=DRIVEN_WORDS)
    if len(nav.poses) < 2 or not nav.plans:
        g['missing'] = f'{ra.NOT_MEASURED}: ' + (nav.why or 'no plan came')
        return g
    _, x0, y0 = nav.poses[0]
    plan = next((p for _, p in nav.plans if len(p) >= 2), [])
    lines(g, [x - x0 for _, x, _ in nav.poses], [y - y0 for _, y in plan],
          [y - y0 for _, _, y in nav.poses], points, asked_t=[x - x0 for x, _ in plan])
    g['columns'] = ['', '']
    g['rows'] = [['plans made while it drove', str(len(nav.plans))],
                 ['the goal', f'({nav.goal[0]:.1f}, {nav.goal[1]:.1f}) on the map'],
                 ['driven', num(nav.driven, 'm', 1)],
                 ['stopped from the goal', num(nav.end_off, 'm')]]
    g['notes'] = ["Drawn: the first plan, and where the car really was (the simulator's "
                  'truth), in metres from where it started. Each later plan replaced it: '
                  'the next graph measures against the plan in force at each moment.']
    g['judged'] = 'reached the goal' if nav.reached else 'did NOT reach the goal'
    return g


def off_graph(nav, points):
    g = graph('off', 'Metres off the plan, over the drive', 'How far off the plan was it?',
              'time (s)', 'off the plan (m)', 'm', asked_words='on the plan: 0 m (dashed line)',
              measured_words='off it (solid line)')
    if not nav.gaps:
        g['missing'] = f'{ra.NOT_MEASURED}: ' + (nav.why or 'no plan came')
        return g
    t0 = nav.gaps[0][0]
    lines(g, [t - t0 for t, _ in nav.gaps], [0.0] * len(nav.gaps),
          [m for _, m in nav.gaps], points)
    g['columns'] = ['', 'measured', 'allowed']
    g['rows'] = [['mean off the plan', num(nav.mean, 'm'), f'under {rm.OFF_PLAN:g} m'],
                 ['the worst', num(nav.worst, 'm'), 'shown, not judged']]
    g['notes'] = ["Each pose's distance to the plan in force then (tools/scorecard.py's "
                  'off_plan, the scorecard every drive gets).']
    g['judged'] = f'Passes when the mean is under {rm.OFF_PLAN:g} m and the goal is reached.'
    return g


def navigate_answer(folder, steps, points):
    try:
        nav = rm.read_navigate(folder)
    except OSError:
        nav = rm.Navigate(why='the run kept no drive.yaml')
    graphs = [path_graph(nav, points), off_graph(nav, points)]
    # Its one step FAILs when the goal was not reached: that is judged below, with numbers.
    ran = [s for s in steps if s['step'] == 'navigate' and s['status'] in ('PASS', 'FAIL')]
    if not ran:
        said = '; '.join(s.get('detail', '') for s in steps) or 'the run has no step'
        return done('NOT FINISHED', f'the drive did not happen: {said}.'), graphs
    if nav.why and not nav.gaps:
        return done('NOT FINISHED', f'{nav.why}.'), graphs
    words = (f"{'reached' if nav.reached else 'did NOT reach'} the goal; "
             f'{nav.mean:.2f} m off the plan on average '
             f"({'under' if rm.finite(nav.mean) and nav.mean < rm.OFF_PLAN else 'NOT under'}"
             f' {rm.OFF_PLAN:g} m), {nav.worst:.2f} m at worst (not judged); '
             f'{nav.driven:.1f} m driven.')
    return done('PASS' if nav.passed else 'FAIL', words), graphs


# --- rung 5 ------------------------------------------------------------------------------

LETHAL_FILL, SOFT_FILL = '#c9a3a3', '#f6dcc8'


def painted_shapes(p):
    """Return the painted road as graph shapes: the dear left half, the kerbs, the cars."""
    x0, x1 = p.stretch
    inner, outer = p.kerb

    def box(xa, xb, ya, yb, fill):
        return {'points': [[xa, ya], [xb, ya], [xb, yb], [xa, yb]], 'fill': fill}
    out = [box(x0, x1, 0.0, inner, SOFT_FILL)]
    out += [box(x0, x1, sign * inner, sign * outer, LETHAL_FILL) for sign in (1.0, -1.0)]
    out += [{'points': [list(c) for c in car.corners], 'fill': LETHAL_FILL} for car in p.cars]
    return out


def painted_path_graph(p, poses, plans, v, points):
    g = graph('path', 'The path driven over the plan, on the painted road',
              'Does it go round what we drew, and keep right?',
              'east (m, map)', 'north (m, map)', 'm', asked_words=PLAN_WORDS,
              measured_words=DRIVEN_WORDS)
    g['shapes'] = painted_shapes(p)
    plan = next((q for _, q in plans if len(q) >= 2), [])
    if len(poses) < 2 or not plan:
        g['missing'] = f'{ra.NOT_MEASURED}: ' + (v.why or 'no plan came')
        return g
    lines(g, [q[1] for q in poses], [q[1] for q in plan], [q[2] for q in poses], points,
          asked_t=[q[0] for q in plan])
    g['columns'] = ['', 'measured', 'allowed']
    g['rows'] = [['plans made while it drove', str(len(plans)), ''],
                 ['left of the centre line, outside the passing zone',
                  f'{100 * v.left_share:.0f} % of {v.outside:.0f} m'
                  if rm.finite(v.left_share) else ra.NOT_MEASURED,
                  f'{100 * pt.LEFT_SHARE:g} % at most'],
                 ['stops on the way', str(len(v.stops)), 'none'],
                 ['driven', num(v.driven, 'm', 1), ''],
                 ['stopped from the goal', num(v.end_off, 'm'), 'shown']]
    g['notes'] = ['Shaded: what was painted. Dark: lethal (the kerbs, the two parked cars); '
                  'light: the dearer left half. Across the road is drawn wider than along '
                  'it.',
                  "Drawn: the first plan, and where the car really was (the simulator's "
                  'truth, base_link: the rear axle).']
    g['judged'] = v.words
    return g


def room_graph(p, v, points):
    g = graph('room', 'The room to the nearest painted thing, along the road',
              'Does it keep clear of what we drew?', 'east (m, map)',
              'room to the nearest painted car or kerb (m)', 'm',
              asked_words=f'the least: {pt.CLEAR:g} m (dashed line)',
              measured_words="the body's room (solid line)")
    if not v.least:
        g['missing'] = f'{ra.NOT_MEASURED}: ' + (v.why or 'no track')
        return g
    lines(g, v.along, [pt.CLEAR] * len(v.along), v.least, points)
    g['columns'] = ['', 'nearest', 'allowed']
    g['rows'] = [[name, num(m, 'm'), f'{pt.CLEAR:g} m at least']
                 for name, m in sorted(v.nearest.items(), key=lambda kv: kv[1])]
    g['notes'] = ["The car's body (vehicle.yaml: 2.0 x 1.0 m, base_link 0.2 m in from the "
                  'rear) at each pose of the truth, to each painted car (4.4 x 1.8 m) and '
                  'kerb line; 0 is touching.']
    g['judged'] = (f"{'at least' if v.clear else 'UNDER'} {pt.CLEAR:g} m all the way"
                   if v.nearest else '')
    return g


def painted_answer(folder, steps, points):
    p = pt.load()
    try:
        poses, plans, reached = pt.read(folder)
    except (OSError, ValueError):
        poses, plans, reached = [], [], False
    v = pt.judge(p, poses, reached)
    graphs = [painted_path_graph(p, poses, plans, v, points), room_graph(p, v, points)]
    ran = [s for s in steps if s['step'] == 'painted' and s['status'] in ('PASS', 'FAIL')]
    if not ran:
        said = '; '.join(s.get('detail', '') for s in steps) or 'the run has no step'
        return done('NOT FINISHED', f'the drive did not happen: {said}.'), graphs
    if v.why:
        return done('NOT FINISHED', f'{v.why}.'), graphs
    return done('PASS' if v.passed else 'FAIL', v.words + '.'), graphs


# --- rung 7 ------------------------------------------------------------------------------


def case_graph(case, v, points):
    name = case['case']
    g = graph(name, f'The speed past {pm.TITLES[name]}',
              {'box': 'Does it drive on past a parked box?',
               'parallel': 'Does it pass someone on the sidewalk without stopping?',
               'crossing': 'Does it keep clear of someone crossing?'}[name],
              'time (s)', 'speed (m/s)', 'm/s',
              asked_words="the behaviour's cap (dashed line; none: no cap)",
              measured_words="the car's speed (solid line)")
    track = case.get('track', [])
    if len(track) < 2:
        g['missing'] = f'{ra.NOT_MEASURED}: no truth of the car came'
        return g
    t0 = case.get('placed', track[0][0])
    caps = [(t, cap) for t, _, _, cap, _ in case.get('states', []) if rm.finite(cap)]
    lines(g, [r[0] - t0 for r in track], [c if c > 0 else 0.0 for _, c in caps],
          [abs(r[4]) for r in track], points, asked_t=[t - t0 for t, _ in caps])
    tr = v.tracking
    g['columns'] = ['', 'measured', 'allowed']
    g['rows'] = [
        ['found on /world/things after', num(tr.found_after, 's'),
         f'{pm.FOUND_WITHIN:g} s at most'],
        ['off the truth, on average', num(tr.mean, 'm'), f'under {pm.FOLLOW_MEAN:g} m'],
        ['off the truth, the worst', num(tr.worst, 'm'), 'shown, not judged'],
        ['its place 1 s on, off the truth', num(tr.ahead_mean, 'm'), 'shown, not judged'],
        ['  and inside 2 sigma', f'{100 * tr.ahead_inside:.0f} % of {tr.ahead_n}'
         if rm.finite(tr.ahead_inside) else ra.NOT_MEASURED, 'shown, not judged'],
        ['stops short of the goal', str(len(v.stops)),
         'none' if name != 'crossing' else 'any'],
        ['slowest within 10 m of it', num(v.slowest, 'm/s'), 'shown'],
    ]
    if name == 'crossing':
        g['rows'].append(['clear ahead of the moving car', num(v.clearance, 'm'),
                          f'{pm.CLEAR:g} m at least'])
        g['rows'].append(['the first person stop, after they stepped out',
                          num(v.first_person, 's'), 'shown'])
    g['notes'] = ['Time from when the thing was placed. Off the truth: the nearest thing '
                  'on /world/things to where the simulator had it, within '
                  f'{pm.FOLLOW_RANGE:g} m of the car. 1 s on: its `ahead` place (the '
                  'Kalman filter run on, its doubt growing) against where it really was a '
                  'second later.',
                  'States: ' + (' > '.join(v.states) or 'none heard')]
    g['judged'] = v.words
    return g


def things_answer(folder, steps, points):
    try:
        cases = pm.read(folder)
    except (OSError, ValueError):
        cases = []
    verdicts = [(c, pm.judge(c)) for c in cases]
    graphs = [case_graph(c, v, points) for c, v in verdicts]
    state, words = base_verdict(steps, EXPECTED['things'])
    if state == 'FAIL' and verdicts:
        state = None        # a case FAILs on its marks: judged below, with numbers
    if state:
        return done(state, words), graphs
    if not verdicts:
        return done('NOT FINISHED', 'the run kept no people.json.'), graphs
    failed = [v.case for _, v in verdicts if not v.passed]
    words = '; '.join(v.words for _, v in verdicts) + '.'
    return done('FAIL' if failed else 'PASS', words), graphs


BUILDERS = {'speed': speed_answer, 'straight': straight_answer, 'navigate': navigate_answer,
            'painted': painted_answer, 'things': things_answer}


def build(rung_id, folder, steps, sim, points=ra.SCREEN_POINTS):
    """Return {'verdict', 'graphs', 'faults'} of a rung's answer from one run's folder."""
    verdict, graphs = BUILDERS[rung_id](folder, steps, points)
    return {'verdict': verdict, 'graphs': graphs, 'faults': None}
