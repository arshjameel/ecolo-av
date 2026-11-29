#!/usr/bin/env python3
"""
Rung 7 of the test ladder in the simulator: things around the car, moving ones too.

    pixi run tools/ros.sh --local python3 tools/rung_things.py --sim [--attach] [--speed 2]

    --sim       always: this runs in a simulator only. It never drives the car
    --attach    use the Ravensim open on this computer if it is the proving ground
                (pixi run dry-run, ladder all --sim): the three cases at its crosswalk,
                the car put back at rung 7's start before each (tools/sim_place.py), so
                they are seen. Any other world, or none open: our own, as without it
    --speed     the car's top speed in Ravensim, m/s (sim_speed:=; default 2): fast enough
                that a person's reachable circle matters
    --out DIR   where the run's folder goes (default ~/aav-tests, or $AAV_TESTS_DIR)

Three runs of our own Ravensim road world, the default stack with the behaviour reading the
things, one thing each (tools/sim_check.py --people-only, its own ROS domain: AAV_SIM_DOMAIN
or a free one, this computer only, stopped by process group). With --attach in the open
proving ground, the same three cases one after another in it, on its ROS domain:

  box        a parked 1 m box 3.5 m right of the lane, 15 m ahead: never stopped for
  parallel   a walker 4 m right, walking towards the car at 1.2 m/s: no false stop
  crossing   a walker crossing from 4 m right at 1 m/s as the car comes: kept clear of

and the things' tracks against the simulator's truth: found, followed, and their place 1 s
on. The pass marks are tools/people_measures.py's, fixed before any run.

The run's folder, <time>-things-sim/ (read by tools/ladder.py and tools/rung_answer.py):
report.yaml (a step a case: PASS or FAIL), people.json (every case's samples), run.log,
sim-check.log (sim_check's table) and its launch logs.

Subscribes and calls nothing itself: sim_check does (its docstring).

Exit: 0 every case passed; 5 one did not; 1 refused or never came up; 130 Ctrl-C.
"""
import argparse
import datetime
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tools'))

import people_measures as pm  # noqa: E402
import yaml  # noqa: E402

# The worlds whose open simulator rung 7 may use: a crosswalk at rung 7's start
# (tools/ladder/rungs.yaml start:, tools/proving_ground.py).
ATTACH_WORLDS = ('proving_ground',)


def attach_plan(kind, world):
    """
    Decide where rung 7 runs with --attach: ('open', why), ('own', why) or ('refuse', why).

    kind: what /system/source said here (SIM, REAL, BENCH, REPLAY, UNKNOWN = nobody);
    world: the open simulator's world ('' when it would not say).
    """
    if kind == 'UNKNOWN':
        return 'own', 'no simulator heard on this computer: running in our own (road world)'
    if kind != 'SIM':
        return 'refuse', (f'--attach, but /system/source says {kind}: not a simulator. '
                          'Nothing was started and nothing moved')
    if world not in ATTACH_WORLDS:
        said = f'is {world}' if world else 'did not say'
        return 'own', (f"the open simulator's world {said}, with no crosswalk for rung 7 "
                       f'({", ".join(ATTACH_WORLDS)}): running in our own (road world); '
                       'the open one is left as it was')
    return 'open', (f"using the open simulator ({world}): the three cases at its crosswalk, "
                    "the car put at rung 7's start before each")


def heard_here():
    """Return (what /system/source says here, the open simulator's world): car_test's."""
    sys.path.insert(0, os.path.join(ROOT, 'ros', 'drivers', 'aav_actuator_tests'))
    from aav_actuator_tests import car_test as ct
    from aav_actuator_tests.car_test_node import heard_source, simulator_world
    import rclpy
    kind = heard_source().value
    rclpy.try_shutdown()
    return kind, ct.world_name(simulator_world()) if kind == 'SIM' else ''


def write(folder, started, where, steps):
    counts = {s: sum(1 for x in steps if x['status'] == s)
              for s in ('PASS', 'FAIL', 'SKIPPED', 'NOT RUN')}
    with open(os.path.join(folder, 'report.yaml'), 'w') as f:
        yaml.safe_dump({'started': started, 'where': where, 'counts': counts,
                        'steps': steps}, f, sort_keys=False)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('--sim', action='store_true', help='in a simulator (required)')
    p.add_argument('--attach', action='store_true',
                   help='use the open simulator if it is the proving ground')
    p.add_argument('--speed', type=float, default=2.0, help='the top speed, m/s')
    p.add_argument('--out', help='the folder for the run (default ~/aav-tests)')
    args = p.parse_args(argv)
    if not args.sim:
        p.error('--sim: rung 7 runs in a simulator only (docs/proving-it.md, rung 7)')
    now = datetime.datetime.now()
    base = os.path.expanduser(args.out or os.environ.get('AAV_TESTS_DIR', '~/aav-tests'))
    folder = os.path.join(base, now.strftime('%Y-%m-%d-%H%M%S') + '-things-sim')
    os.makedirs(folder, exist_ok=True)
    started = now.strftime('%Y-%m-%d %H:%M:%S')
    where = (f'our own Ravensim, the road world, the default stack, sim_speed {args.speed:g} '
             'm/s, a run a case (this computer only)')
    people = os.path.join(folder, 'people.json')
    command = [sys.executable, os.path.join(ROOT, 'tools', 'sim_check.py'), '--people-only',
               '--no-cameras', '--people-out', people, '--with', f'sim_speed:={args.speed:g}']
    env = dict(os.environ, AAV_SIM_LOG=os.path.join(folder, 'sim-launch.log'))
    if args.attach:
        choice, why = attach_plan(*heard_here())
        print(why, flush=True)
        if choice == 'refuse':
            write(folder, started, 'refused', [{'step': 'people', 'number': '7',
                                                'status': 'NOT RUN', 'detail': why,
                                                'files': ''}])
            return 1
        if choice == 'open':
            domain = os.environ.get('ROS_DOMAIN_ID', '0')
            where = (f'the Ravensim open on this computer (the proving ground, ROS domain '
                     f'{domain}): the three cases at its crosswalk, one after another')
            command.append('--attach')
            env['AAV_SIM_DOMAIN'] = domain
    with open(os.path.join(folder, 'run.log'), 'w') as log:
        log.write(f'rung 7: {where}\n{" ".join(command)}\n')
        log.flush()
        print(f'rung 7: {where}. Report folder: {folder}', flush=True)
        try:
            with open(os.path.join(folder, 'sim-check.log'), 'w') as out:
                proc = subprocess.Popen(command, cwd=ROOT, env=env, stdout=subprocess.PIPE,
                                        stderr=subprocess.STDOUT, text=True)
                for line in proc.stdout:
                    print(line, end='', flush=True)
                    out.write(line)
                code = proc.wait()
        except KeyboardInterrupt:
            proc.wait()
            write(folder, started, where, [{'step': 'people', 'number': '7',
                                            'status': 'NOT RUN', 'detail': 'Ctrl-C',
                                            'files': ''}])
            return 130
        cases = pm.read(folder) if os.path.isfile(people) else []
        steps = []
        for name in pm.CASES:
            case = next((c for c in cases if c['case'] == name), None)
            if case is None:
                steps.append({'step': name, 'number': '7', 'status': 'NOT RUN',
                              'detail': f'no samples (sim_check exit {code}: see '
                                        'sim-check.log)', 'files': ''})
                continue
            v = pm.judge(case)
            steps.append({'step': name, 'number': '7', 'status': 'PASS' if v.passed else 'FAIL',
                          'detail': v.words, 'files': ''})
        write(folder, started, where, steps)
        for s in steps:
            line = f"{s['status']}: {s['step']}: {s['detail']}"
            print(line, flush=True)
            log.write(line + '\n')
    print(f'Saved in {folder}')
    if not cases:
        return 1
    return 0 if all(s['status'] == 'PASS' for s in steps) else 5


if __name__ == '__main__':
    sys.exit(main())
