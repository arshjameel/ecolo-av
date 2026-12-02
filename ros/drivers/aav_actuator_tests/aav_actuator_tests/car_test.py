"""
car-test: phase A (--stands) and phase B (--hallway) of docs/testing-plan.md. No ROS here.

    pixi run car-test --stands                       the real car, wheels off the ground
    pixi run car-test --stands --sim --no-manual     Ravensim as the stand-in (its own,
                                                     this computer only)
    pixi run car-test --hallway                      phase B: the transfer functions, in a
                                                     measured hallway (TODO 248)
    pixi run car-test --hallway --sim --no-manual    the same in Ravensim, a pretend hallway
    pixi run car-test --analyse <session>            a hallway session's report again

car_test_node.py runs the steps; this module holds what they are and how each is judged:

| Part | Where |
|---|---|
| The steps, in order; who does each on the car and in the sim | STEPS, Step, Manner |
| Which steps run (--only, --sim, --no-manual) | plan() |
| The command line (--stands required, --ground refused) | parse() |
| An actuator_test run: its arguments, its exit code as a result | tool_args(), tool_result() |
| The steering's vehicle.yaml lines, from its summary.txt | yaml_lines_of() |
| Does the watchdog name a sensor; a sensor fault's limit | named(), named_inputs(), limit_for() |
| A fault's result: who said why, how fast it stood still | judge_fault(), judge_heartbeat_car() |
| The report: the table, report.md | Result, table(), markdown() |
| The hallway: its passes, both ways, repeated (hallway.py fits) | hall_passes(), hall_args() |

Every rule errs towards stopping: any FAIL ends the run (the steps after it: NOT RUN).
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import datetime
import enum
import os
import re
from typing import Iterable, List, Mapping, Optional, Sequence, Tuple

from aav_actuator_tests import procedures as pr

STILL_FOR = 0.3          # s under analysis.STOPPED: the car stands still
WATCHDOG_MARGIN = 1.0    # s after an input's max_age for the watchdog to say it
STILL_AFTER = 3.0        # s from the word (or the fault) to standing still
# s from the heartbeat stopping to standing still (sim: the backend's 0.2 s timeout, then
# the brake from the roll)
HEARTBEAT_LIMIT = 2.0
ESTOP_LIMIT = 2.0        # s from the e-stop to standing still
MANUAL_WAIT = 60.0       # s for a person's fault to show, once asked
# s the car must stay braked, still asked to roll, after the Orin's link is back (the
# ESP32's latch)
LATCH_HOLD = 2.0
ROLL = 0.2               # m/s: the slow roll each fault starts from (within the stands' cap)


class Status(enum.Enum):
    PASS = 'PASS'
    FAIL = 'FAIL'
    SKIPPED = 'SKIPPED'
    NOT_RUN = 'NOT RUN'


class How(enum.Enum):
    TOOL = 'tool'      # an actuator_test run, as a child process (its own report folder)
    FAULT = 'fault'    # a fault on purpose, from the runner itself


class Manner(enum.Enum):
    AUTO = 'auto'      # the runner does it
    MANUAL = 'manual'  # a person does it, when asked (skipped with --no-manual)
    NONE = 'none'      # not here (SKIPPED, with why)


@dataclass(frozen=True)
class Step:
    name: str          # for --only
    number: str        # in docs/testing-plan.md, A2
    title: str
    how: How
    passes: str        # passes when
    car: Manner
    sim: Manner
    args: Tuple[str, ...] = ()   # TOOL: actuator_test's arguments (--stands, --sim added)
    sensor: str = ''   # FAULT on a sensor: its sensor_watchdog input, and Ravensim's fault
    ask: str = ''      # MANUAL on the car: what the person does
    why_not: str = ''  # NONE: why not here


STEPS: Tuple[Step, ...] = (
    Step('preflight', '1', 'the preflight (actuator-test preflight --stands)', How.TOOL,
         'every line PASS', Manner.AUTO, Manner.AUTO, ('preflight',)),
    Step('sensors', '2', 'every sensor at its documented rate (preflight --no-drive)',
         How.TOOL, 'each at its rate (preflight.SENSORS)', Manner.AUTO, Manner.AUTO,
         ('preflight', '--no-drive')),
    Step('steer-sweep', '3a', 'steering sweep (3.10)', How.TOOL,
         'its vehicle.yaml lines printed', Manner.AUTO, Manner.AUTO, ('steer-sweep',)),
    Step('steer-rate', '3b', 'steering rate (3.11)', How.TOOL,
         'its vehicle.yaml lines printed', Manner.AUTO, Manner.AUTO, ('steer-rate',)),
    Step('steer-centre', '3c', 'steering centre (3.12)', How.TOOL,
         'its vehicle.yaml lines printed', Manner.AUTO, Manner.AUTO, ('steer-centre',)),
    Step('wheel-steps', '4', 'throttle on free wheels (3.14)', How.TOOL,
         'the wheel speed follows the steps', Manner.AUTO, Manner.AUTO, ('wheel-steps',)),
    Step('heartbeat', '5a', 'the Orin is lost: its heartbeat to the ESP32 stops', How.FAULT,
         'the ESP32 brakes and holds, on its own', Manner.MANUAL, Manner.AUTO,
         ask="pull the network cable between the Orin and the Motor Pi (the Orin's "
             'commands and heartbeat stop; the Pi keeps sending, the counter frozen)'),
    Step('gps', '5b', 'the GPS is lost', How.FAULT,
         'the sensor watchdog says why within its limit', Manner.MANUAL, Manner.AUTO,
         sensor='gps', ask="unplug the GPS's USB cable (or stop its driver)"),
    Step('imu', '5c', 'the IMU is lost', How.FAULT,
         'the sensor watchdog says why within its limit', Manner.MANUAL, Manner.AUTO,
         sensor='imu', ask="unplug the IMU's USB cable (or stop its driver)"),
    Step('camera', '5d', 'the front camera is lost', How.FAULT,
         'the sensor watchdog says why within its limit', Manner.MANUAL, Manner.AUTO,
         sensor='camera', ask="unplug the front left camera's cable (or stop its stream)"),
    Step('lidar', '5e', 'the lidar is lost', How.FAULT,
         'the sensor watchdog says why within its limit', Manner.MANUAL, Manner.AUTO,
         sensor='lidar', ask="unplug the lidar's network cable"),
    Step('pi-link', '5f', "a Pi is lost: the camera Pi's link", How.FAULT,
         'the car stops and something says why', Manner.MANUAL, Manner.NONE,
         ask="pull the camera Pi's network cable",
         why_not='no Pi in Ravensim: on the car only'),
    Step('cable', '5g', 'a cable pulled', How.FAULT,
         'the same as the software fault: it stops, and something says why',
         Manner.MANUAL, Manner.NONE,
         ask='pull one cable, as the hardware lead chooses (say which in the notes)',
         why_not='no cables in Ravensim: on the car only'),
    Step('estop', '5h', 'the e-stop', How.FAULT, 'everything stops', Manner.MANUAL,
         Manner.AUTO, ask='press the e-stop (the Kar-Tech button)'),
)
NAMES = tuple(s.name for s in STEPS)
GROUPS = {
    'steering': ('steer-sweep', 'steer-rate', 'steer-centre'),
    'faults': tuple(s.name for s in STEPS if s.how is How.FAULT),
}


def manner(step: Step, sim: bool) -> Manner:
    return step.sim if sim else step.car


def expand(only: Iterable[str]) -> List[str]:
    """Return the step names --only asks for: names and groups (steering, faults)."""
    out: List[str] = []
    for word in only:
        for name in GROUPS.get(word, (word,)):
            if name not in out:
                out.append(name)
    return out


def plan(only: Sequence[str], sim: bool, no_manual: bool
         ) -> List[Tuple[Step, Optional[str]]]:
    """
    Return every step in order, each with why it is skipped (None: it runs).

    The order is STEPS' whatever --only's order: the e-stop stays last, as it latches.
    """
    wanted = set(expand(only)) if only else set(NAMES)
    out: List[Tuple[Step, Optional[str]]] = []
    for step in STEPS:
        m = manner(step, sim)
        if step.name not in wanted:
            why = 'not asked for (--only)'
        elif m is Manner.NONE:
            why = step.why_not
        elif m is Manner.MANUAL and no_manual:
            why = '--no-manual: it needs a person'
        else:
            why = None
        out.append((step, why))
    return out


def parse(argv: Sequence[str]) -> argparse.Namespace:
    p = argparse.ArgumentParser(
        prog='car-test',
        description='Phase A of docs/testing-plan.md on stands (--stands): the preflight, '
                    'every sensor, the steering, throttle on free wheels, faults on purpose; '
                    'phase B in a hallway (--hallway): speed-up, coast, brake, steer, the '
                    'IMU with the wheels, the transfer functions with error bars. One report.')
    p.add_argument('--stands', action='store_true',
                   help='phase A: the wheels are off the ground')
    p.add_argument('--hallway', action='store_true',
                   help='phase B: on the ground, in a measured, cleared hallway')
    p.add_argument('--lot', action='store_true',
                   help="the lot's simulator twin: the stage-4 tests at up to "
                        f'{LOT_SPEED:g} m/s, one session, one report. --sim only: on the '
                        'real car the lot is by hand for now')
    p.add_argument('--rung', choices=tuple(GROUND_RUNGS),
                   help='--lot --sim: only the tests of one rung of the ladder on the ground '
                        '(speed: speed-up, brake; straight: hold, straight), into '
                        '<time>-<rung>-sim (tools/ladder.py runs it)')
    p.add_argument('--ground', action='store_true',
                   help='reserved for the open lot: refused for now')
    p.add_argument('--length', type=float,
                   help='--hallway: m, measured, start line to the far wall (asked if not '
                        f'given; --sim: {SIM_LENGTH:g})')
    p.add_argument('--margin', type=float, default=HALL_MARGIN,
                   help=f'--hallway: m left over at the far end (default {HALL_MARGIN:g})')
    p.add_argument('--repeats', type=int, default=3,
                   help='--hallway: each kind of pass this many times (default 3)')
    p.add_argument('--kinds', nargs='+', default=list(HALL_KINDS), metavar='KIND',
                   help=f'--hallway: which passes ({", ".join(HALL_KINDS)})')
    p.add_argument('--one-way', action='store_true',
                   help="--hallway: don't turn the car round between passes (the slope "
                        "then can't be told from the IMU's offset)")
    p.add_argument('--sim-actuators', default='',
                   help="--hallway --sim: the simulated car's own numbers, "
                        '"throttle_lag=0.3,drag=0.2" (the fits must find them; the drivers '
                        'still read vehicle.yaml)')
    p.add_argument('--wheel-noise', type=float, default=0.0,
                   help='--sim: m/s of noise on each simulated wheel speed')
    p.add_argument('--wheel-slip', type=float, default=0.0,
                   help='--sim: the simulated wheels read this share too far')
    p.add_argument('--analyse', metavar='SESSION',
                   help='a hallway session folder: its report again, from its files (no ROS)')
    p.add_argument('--sim', action='store_true',
                   help='start Ravensim as the stand-in (this computer only) and test it')
    p.add_argument('--attach', action='store_true',
                   help='--sim: use the Ravensim already running on this computer (one '
                        'you can watch: pixi run dry-run, pixi run sim) instead of starting '
                        'one; none running: start one, as --sim alone does')
    p.add_argument('--only', nargs='+', default=[], metavar='STEP',
                   help=f'only these steps ({", ".join(NAMES)}; or the groups '
                        f'{", ".join(GROUPS)})')
    p.add_argument('--no-manual', action='store_true',
                   help='skip the steps that need a person (listed as SKIPPED)')
    p.add_argument('--out', help='the folder for reports (default ~/aav-tests, or '
                                 '$AAV_TESTS_DIR)')
    args = p.parse_args(argv)
    if args.analyse:
        return args
    if args.ground:
        p.error('--ground (the open lot) is refused for now: phase A on stands, then phase B '
                'in the hallway (--hallway), first (docs/testing-plan.md)')
    if args.attach and not args.sim:
        p.error('--attach is for --sim only: it uses a Ravensim running on this computer. '
                'The real car needs no --attach, and is never attached to by this flag')
    if args.attach and (args.sim_actuators or args.wheel_noise or args.wheel_slip):
        p.error('--attach uses the simulator as it runs: --sim-actuators, --wheel-noise and '
                '--wheel-slip are for a Ravensim this command starts (drop --attach)')
    if args.rung and not args.lot:
        p.error('--rung is for --lot --sim: a rung of the ladder on the ground')
    if args.stands + args.hallway + args.lot != 1:
        p.error('add --stands (phase A, wheels off the ground), --hallway (phase B, in a '
                "measured hallway) or --lot --sim (the lot's simulator twin): one of them")
    if args.lot:
        if not args.sim:
            p.error("--lot is the simulator's twin only (add --sim): on the real car the "
                    'lot is by hand for now, one test at a time (docs/actuator-tests.md, '
                    '"On the car"), capped at 1 m/s')
        if args.sim_actuators or args.wheel_noise or args.wheel_slip:
            p.error('--sim-actuators, --wheel-noise and --wheel-slip are for --hallway')
        if args.rung:
            mine = GROUND_RUNGS[args.rung]
            outside = [w for w in args.only if w not in mine]
            if outside:
                p.error(f'--only: {", ".join(outside)} is not in rung {args.rung} '
                        f'({", ".join(mine)})')
            args.only = list(args.only or mine)
        unknown = [w for w in args.only if w not in LOT_NAMES]
        if unknown:
            p.error(f'--only: no lot test {", ".join(unknown)} (pick from '
                    f'{", ".join(LOT_NAMES)})')
        return args
    if args.hallway:
        if args.only:
            p.error('--only is for --stands and --lot; --hallway takes --kinds')
        bad = [k for k in args.kinds if k not in HALL_KINDS]
        if bad:
            p.error(f'--kinds: no {", ".join(bad)} (pick from {", ".join(HALL_KINDS)})')
        if args.repeats < 1:
            p.error('--repeats must be at least 1')
        if args.length is not None and not args.length > 0:
            p.error('--length must be above 0 m')
        if not args.sim and (args.sim_actuators or args.wheel_noise or args.wheel_slip):
            p.error('--sim-actuators, --wheel-noise and --wheel-slip are for --sim only')
        if args.sim_actuators:
            try:
                sim_overrides(args.sim_actuators)
            except ValueError as e:
                p.error(f'--sim-actuators: {e}')
        if args.sim and args.length is None:
            args.length = SIM_LENGTH
        return args
    unknown = [w for w in args.only if w not in NAMES and w not in GROUPS]
    if unknown:
        p.error(f'--only: no step {", ".join(unknown)} (pick from {", ".join(NAMES)}, or '
                f'{", ".join(GROUPS)})')
    return args


def report_folder(base: Optional[str], sim: bool, now: datetime.datetime,
                  phase: str = 'stands') -> str:
    """Return the run's folder: <base>/<time>-<stands|hallway|lot>[-sim] (not made here)."""
    base = os.path.expanduser(base or os.environ.get('AAV_TESTS_DIR', '~/aav-tests'))
    return os.path.join(base, now.strftime('%Y-%m-%d-%H%M%S') + f'-{phase}'
                        + ('-sim' if sim else ''))


# --- --sim --attach: the simulator somebody is watching ------------------------------

class Attach(enum.Enum):
    ATTACH = 'attach'    # a Ravensim runs on this computer: use it
    OWN = 'own'          # nothing heard: start our own, as --sim alone does
    REFUSE = 'refuse'    # something that is not a simulator: nothing starts


def attach_choice(kind: str) -> Tuple[Attach, str]:
    """
    Decide what --sim --attach does, from what /system/source said on this computer.

    kind: safety.Kind's value (SIM, REAL, BENCH, REPLAY, UNKNOWN = nobody announced).
    Only SIM is attached to. Anything REAL refuses, even beside a simulator (safety.
    source_kind already makes that REAL): a test meant for a simulator never reaches a car.
    """
    if kind == 'SIM':
        return Attach.ATTACH, ('a Ravensim is running on this computer (/system/source '
                               'says SIM): using it, not starting one')
    if kind == 'UNKNOWN':
        return Attach.OWN, ('no simulator heard on this computer (nothing on '
                            '/system/source): starting our own')
    return Attach.REFUSE, (f'--sim --attach, but /system/source says {kind}: not a '
                           'simulator. Nothing was started and nothing moved')


def estop_locked(statuses: Iterable[Tuple[str, Mapping[str, str]]]) -> Optional[bool]:
    """
    Read twist_mux's e-stop lock from one /diagnostics message; None if it isn't twist_mux's.

    statuses: (name, {key: value}) per DiagnosticStatus. twist_mux says, once a second,
    "lock locks.estop" = " locked (listening to /safety/estop ...)" or " free (...)": the
    only place a program started after an e-stop can learn it (/safety/estop is sent a
    few times and its senders go away). The same reading as aav_language's safety.py.
    """
    for name, values in statuses:
        if 'twist mux' not in name.lower() and 'twist_mux' not in name.lower():
            continue
        for key, value in values.items():
            if key.startswith('lock ') and key.split('.')[-1] == 'estop':
                return value.strip().startswith('locked')
    return None


# Where pixi run dry-run says which process group is its simulator's (tools/dry_run.py):
# a folder a ROS domain, so two simulators on one computer (each its own domain) never
# overwrite each other's note.
DRY_RUN_DIR = '/tmp/aav-dry-run'


def dry_run_dir(env: Mapping[str, str]) -> str:
    """Return the dry run's folder for this ROS domain: /tmp/aav-dry-run/domain-<id>."""
    return os.path.join(DRY_RUN_DIR, f"domain-{env.get('ROS_DOMAIN_ID') or '0'}")


def attached_launch(env: Mapping[str, str], state_dir: Optional[str] = None
                    ) -> Tuple[str, Optional[int]]:
    """
    Return (the launch's log, its process group) of the simulator --attach found, if told.

    From the one who started it: AAV_SIM_LAUNCH_LOG and AAV_SIM_LAUNCH_PGID (pixi run
    dry-run gives them to the ladder window), else the dry run's own note in `state_dir`
    (default: dry_run_dir(env); sim-launch.pgid beside sim-launch.log), for a test typed
    in another terminal. Not told: ('', None), and no process of that simulator is ever
    signalled.
    """
    state_dir = state_dir or dry_run_dir(env)
    log, group = env.get('AAV_SIM_LAUNCH_LOG', ''), env.get('AAV_SIM_LAUNCH_PGID', '')
    if not (log and group):
        log = os.path.join(state_dir, 'sim-launch.log')
        try:
            with open(os.path.join(state_dir, 'sim-launch.pgid')) as f:
                group = f.read().strip()
        except OSError:
            return '', None
    try:
        return log, int(group)
    except ValueError:
        return '', None


# What an attached simulator must show before a step; the wait is short: it is up already.
ATTACH_WAIT = 30.0      # s


def not_ready(missing: Sequence[str], gate: Optional[str], estop: bool = False) -> str:
    """Say why an attached simulator can't be tested yet, and what a person does about it."""
    parts = []
    if missing:
        parts.append('not heard: ' + ', '.join(missing))
    if gate is not None and not gate.startswith('OPEN'):
        parts.append(f'the output gate says "{gate}", not OPEN: pixi run clear gate --sim')
    if estop:
        parts.append("its e-stop is set (an earlier test, the stands test's last step, "
                     'leaves it set): pixi run clear estop --sim')
    if estop or (gate is not None and not gate.startswith('OPEN')):
        parts.append('as on the car, a person clears a stop; no test does')
    return ('the simulator running here is not ready (' + '; '.join(parts) + ')'
            if parts else 'the simulator running here is not ready')


# --- phase B, the hallway ------------------------------------------------------------

HALL_KINDS = ('coast', 'speed-up', 'brake', 'steer')   # coast first: its drag goes in the rest
HALL_MARGIN = 3.0       # m (safety.HALL_MARGIN)
SIM_LENGTH = 15.0       # m: Ravensim's pretend hallway
# The overrides the simulated car may take: the car model's actuator numbers.
SIM_KEYS = ('max_accel', 'throttle_lag', 'throttle_dead_time', 'max_brake', 'brake_lag',
            'brake_dead_time', 'drag', 'steer_rate', 'steer_lag', 'steer_dead_time',
            'steer_offset', 'steer_deadband', 'throttle_deadband')


def sim_overrides(text: str) -> Mapping[str, float]:
    """Parse --sim-actuators: 'name=value' pairs, by commas or spaces; names in SIM_KEYS."""
    out = {}
    for part in text.replace(',', ' ').split():
        name, eq, value = part.partition('=')
        if not eq:
            raise ValueError(f'not name=value: {part!r}')
        if name not in SIM_KEYS:
            raise ValueError(f'no actuator number {name!r} (pick from {", ".join(SIM_KEYS)})')
        try:
            out[name] = float(value)
        except ValueError:
            raise ValueError(f'{name}: not a number: {value!r}') from None
        if out[name] < 0:
            raise ValueError(f'{name} must not be negative')
    return out


@dataclass(frozen=True)
class HallPass:
    number: int        # 1, 2, ...
    kind: str          # coast, speed-up, brake, steer
    direction: str     # there, back

    @property
    def test(self) -> str:
        return f'hall-{self.kind}'

    @property
    def folder(self) -> str:
        return f'{self.number:02d}-{self.test}-{self.direction}'


def hall_passes(kinds: Sequence[str], repeats: int, both_ways: bool) -> List[HallPass]:
    """
    Return the passes in order: every kind (coast first), `repeats` times over.

    Both ways: the car faces 'there', then 'back' (turned round), then 'there'...: each
    pass starts where the last ended, and the IMU's offsets facing each way give the slope.
    """
    order = [k for k in HALL_KINDS if k in kinds]
    out = []
    for r in range(repeats):
        for k in order:
            n = len(out)
            out.append(HallPass(n + 1, k, 'back' if both_ways and n % 2 else 'there'))
    return out


def hall_args(p: HallPass, length: float, margin: float, sim: bool, out: str) -> List[str]:
    """actuator_test's arguments for one hallway pass."""
    args = [p.test, '--hallway', f'{length:g}', '--margin', f'{margin:g}', '--direction',
            p.direction, '--out', out]
    return args + (['--sim'] if sim else [])


def sim_launch_args(overrides: Mapping[str, float], wheel_noise: float,
                    wheel_slip: float) -> Tuple[str, ...]:
    """sim.launch.py's arguments for a pretend hallway: flat, empty, room behind and ahead."""
    actuators = ','.join(f'{k}={v:g}' for k, v in overrides.items())
    # Every pass starts where the last stopped, and in the sim nobody turns the car round:
    # start far back on the empty world's 400 m plane.
    # No numbers given: no actuators:= at all (launch refuses an empty one, 20 Nov: the
    # plain sim hallway never started).
    own = (f'actuators:={actuators}',) if actuators else ()
    return ('world:=empty', 'nav:=false', 'cameras:=false',
            'lidar:=false', 'radar:=false', 'start_x:=-180') + own + (
            f'wheel_noise:={wheel_noise:g}', f'wheel_slip:={wheel_slip:g}')


# --- the lot's simulator twin (the ladder's rung 5) ------------------------------------

LOT_SPEED = 3.0         # m/s: the cap for the session (sim.launch.py sim_speed:=3)
# Every stage-4 test that is not a hallway pass, in docs/tests.md's order: from the tests'
# own list, so a new one joins the session.
LOT_STEPS: Tuple[Step, ...] = tuple(
    Step(t.name, t.number, t.title, How.TOOL, 'it runs to the end and makes its report',
         Manner.NONE, Manner.AUTO, (t.name,), why_not='the simulator only, for now')
    for t in sorted((t for t in pr.TESTS.values() if t.stage == 4 and not t.hallway),
                    key=lambda t: tuple(int(n) for n in t.number.split('.'))))
LOT_NAMES = tuple(s.name for s in LOT_STEPS)


# The ladder's rungs on the ground (tools/ladder/rungs.yaml): a lot session of a few of its
# tests, into its own folder, <time>-<rung>-sim, which the ladder reads.
GROUND_RUNGS = {'speed': ('speed-up', 'brake'), 'straight': ('hold', 'straight')}
# The worlds with room ahead for a rung on the ground: up to about 250 m driven forward,
# flat, nothing in the way (the campus has buildings round its lots). The proving ground
# (29 Nov): its straight, posts every 5 m beside it, the lane clear for 215 m.
ROOMY_WORLDS = ('empty', 'road', 'proving_ground')
# The pretend lot is the car as it is wired (TODO 308; decided 29 Nov: the speed loop on the
# Motor Pi, the ESP32 open loop): the car's own legacy_uart_bridge with its pi loop, writing
# its frames to the ESP32 stand-in. Without it the plain simulator's car runs the spine's
# speed loop stand-in, which no car runs, and a hold judged that loop, not the car's.
CAR_LOOP = 'pi'          # legacy_uart_bridge's speed_loop.mode
LOT_CAR = ('esp32:=true', f'esp32_loop:={CAR_LOOP}')


def world_name(world: str) -> str:
    """
    Return a simulator's world by its name: '.../worlds/road.sdf' and 'road' are 'road'.

    Ravensim's `world` parameter may be a world's name or its file's whole path.
    """
    return os.path.splitext(os.path.basename(world.strip()))[0]


def attach_world(world: str, loop: str) -> Tuple[bool, str]:
    """
    Decide whether a rung on the ground may use the simulator that is open.

    world: the open simulator's `world` parameter ('' when it would not say). loop: its
    legacy_uart_bridge's speed_loop.mode ('' with no bridge: the plain simulator's car).
    Only a roomy world wired as the car (LOT_CAR) will do. False: run in our own simulator
    instead (its own ROS domain: the open one is left alone).
    """
    own = ('running in our own simulator (the empty world, wired as the car, its own ROS '
           'domain, no picture). The open one is left as it was')
    if world not in ROOMY_WORLDS:
        said = f'is {world}' if world else 'did not say'
        return False, (f"the open simulator's world {said}: not one with room ahead for "
                       f'this rung ({", ".join(ROOMY_WORLDS)}); {own}')
    if loop != CAR_LOOP:
        has = (f"its Motor Pi bridge's speed loop is {loop}" if loop
               else 'it has no Motor Pi bridge (no esp32:=true), so its car runs the '
               "spine's speed loop stand-in")
        return False, (f"the open simulator's world is {world}, but {has}, not the car's "
                       f'{CAR_LOOP} loop; {own}')
    return True, (f"the open simulator's world is {world}, wired as the car (the "
                  f'{CAR_LOOP} loop on the Motor Pi bridge): room ahead, using it')


def lot_plan(only: Sequence[str], rung: str = '') -> List[Tuple[Step, Optional[str]]]:
    """
    Return every lot step in order, each with why it is skipped (None: it runs).

    rung: a rung on the ground (GROUND_RUNGS): only its steps are in the plan at all.
    """
    wanted = set(only) if only else set(LOT_NAMES)
    among = GROUND_RUNGS[rung] if rung else LOT_NAMES
    return [(s, None if s.name in wanted else 'not asked for (--only)') for s in LOT_STEPS
            if s.name in among]


def lot_args(step: Step, out: str) -> List[str]:
    """Return actuator_test's arguments for a lot step: --sim always, on the ground."""
    return [*step.args, '--sim', '--max-speed', f'{LOT_SPEED:g}', '--out', out]


def lot_launch_args() -> Tuple[str, ...]:
    """sim.launch.py's arguments for a pretend lot: flat, empty, LOT_SPEED, the car as wired."""
    return ('world:=empty', 'nav:=false', 'cameras:=false', 'lidar:=false',
            'radar:=false', 'start_x:=-180', f'sim_speed:={LOT_SPEED:g}') + LOT_CAR


def lot_result(code: int, yaml: str) -> Tuple[Status, str]:
    """Judge a lot step: it passes when its test ran to the end; say what it gave."""
    if code != 0:
        return Status.FAIL, TOOL_CODES.get(code, f'exit code {code}')
    keys = [ln.split(':', 1)[0].strip() for ln in yaml.splitlines()
            if ln.startswith('  ') and ':' in ln]
    gave = f'vehicle.yaml lines: {", ".join(keys)}' if keys else 'no vehicle.yaml lines'
    return Status.PASS, f'ran to the end; {gave}'


# --- the tool steps ------------------------------------------------------------------

TOOL_CODES = {
    1: 'REFUSED: nothing moved (its output says why)',
    2: 'a wrong command line',
    3: 'ABORTED: a safety rule stopped it (its output says which)',
    4: 'an error in the test (its output has the trace)',
    5: 'a check FAILED (its table says which)',
    6: 'NOT STOPPED within 5 s: it set the e-stop',
}


# Sensors Ravensim doesn't have: its preflight steps skip them (--skip), and say so.
# /vehicle/battery is live on the bench only (docs/interfaces.yaml).
SIM_SKIP = ('battery',)


def tool_args(step: Step, sim: bool, out: str) -> List[str]:
    """Return actuator_test's arguments for a TOOL step: always --stands; --sim's own."""
    args = [*step.args, '--stands', '--out', out]
    if sim:
        args.append('--sim')
        if step.args[:1] == ('preflight',):
            # The runner's Ravensim is on stands (SIM_ARGS on_stands:=true), as the car.
            args += ['--skip', *SIM_SKIP, '--on-jacks']
    return args


def tool_result(code: int, yaml: str = '', wheels: Optional[Tuple[bool, str]] = None,
                needs_yaml: bool = False) -> Tuple[Status, str]:
    """
    Turn an actuator_test run's exit code (and what it gave) into a result.

    yaml: its vehicle.yaml lines; needs_yaml: a steering test, which passes only with
    them. wheels: (follows, detail) for wheel-steps.
    """
    if code != 0:
        return Status.FAIL, TOOL_CODES.get(code, f'exit code {code}')
    if wheels is not None:
        follows, detail = wheels
        return (Status.PASS if follows else Status.FAIL), detail
    if needs_yaml:
        if not yaml.strip():
            return Status.FAIL, 'ran to the end, but no vehicle.yaml lines: the data ' \
                                "couldn't resolve them (its summary says why)"
        keys = [ln.split(':', 1)[0].strip() for ln in yaml.splitlines()
                if ln.startswith('  ') and ':' in ln]
        return Status.PASS, f'vehicle.yaml lines: {", ".join(keys)}'
    return Status.PASS, 'every line PASS (WARN and SKIP lines: its table)'


def yaml_lines_of(summary: str) -> str:
    """Return the vehicle.yaml lines a test printed into its summary.txt ('' if none)."""
    lines = summary.splitlines()
    for i, line in enumerate(lines):
        if line.startswith('# Paste into'):
            return '\n'.join(lines[i:]).strip()
    return ''


def only_folder(parent: str) -> Optional[str]:
    """Return the one run folder actuator_test made in `parent`, or None."""
    if not os.path.isdir(parent):
        return None
    found = sorted(d for d in os.listdir(parent) if os.path.isdir(os.path.join(parent, d)))
    return os.path.join(parent, found[-1]) if found else None


# --- the fault steps -----------------------------------------------------------------


def named_inputs(state: Optional[str]) -> List[str]:
    """
    Return the inputs a sensor_watchdog state line names as not OK, those that stop first.

    "STOP: gps STALE (nothing for 2.1 s (more than 2 s)); imu NAN (x)" -> ['gps', 'imu']
    (watchdog-core's summary(); "STOP - ..." as interfaces.yaml once wrote it, too).
    "OK" -> [].
    """
    head = re.match(r'(STOP|WARN)(: | - )', state or '')
    if not head:
        return []
    body = state[head.end():]
    return re.findall(r'(?:^|[,;]\s*)([a-z][a-z0-9_]*) [A-Z]{2,}', body)


def named(state: Optional[str], name: str) -> bool:
    """Whether the watchdog's line says STOP, naming this input."""
    return bool(state) and state.startswith('STOP') and name in named_inputs(state)


def limit_for(sensor: str, inputs: Mapping[str, Mapping]) -> Optional[float]:
    """Return how soon the watchdog must name this input (its max_age + margin), or None."""
    entry = inputs.get(sensor)
    if not entry or 'max_age' not in entry:
        return None
    return float(entry['max_age']) + WATCHDOG_MARGIN


@dataclass(frozen=True)
class Seen:
    """What happened after a fault went on, in s from `since` (None: never)."""

    since: str               # what the clock starts from, in words
    said: Optional[float]    # s until something said why
    by: str                  # who said it, in words ('' for nobody)
    still: Optional[float]   # s until the car stood still
    note: str = ''


def judge_fault(seen: Seen, said_limit: Optional[float], still_limit: float,
                need_word: bool = True) -> Tuple[Status, str]:
    """
    Judge one fault.

    need_word: something must say why within said_limit (None: any time), and the car be
    still within still_limit of that word; else still within still_limit of `since`.
    """
    said_ok = seen.said is not None and (said_limit is None or seen.said <= said_limit)
    if seen.said is None:
        said = f'nothing said why after {seen.since}'
    else:
        said = f'{seen.by} said why {seen.said:.2f} s after {seen.since}' + (
            f' (limit {said_limit:g} s)' if need_word and said_limit is not None else '')
    start = seen.said if need_word and seen.said is not None else 0.0
    if seen.still is None:
        still, still_ok = 'NEVER still', False
    else:
        took = seen.still - start
        still_ok = took <= still_limit
        still = (f'still {seen.still:.2f} s after {seen.since}, {took:.2f} s after the word '
                 f'(limit {still_limit:g} s)' if need_word else
                 f'still {seen.still:.2f} s after {seen.since} (limit {still_limit:g} s)')
    ok = still_ok and (said_ok or not need_word)
    parts = ([said] if need_word or seen.said is not None else []) + [still] + (
        [seen.note] if seen.note else [])
    return (Status.PASS if ok else Status.FAIL), '; '.join(parts)


def judge_heartbeat_car(stopped: Optional[float], top_after: Optional[float],
                        armed: Optional[bool], faults: Optional[int],
                        cmd_timeout_bit: int = 1) -> Tuple[Status, str]:
    """
    Judge the Orin's link pulled on the car: did the ESP32 brake on its own, and hold.

    stopped: s from the person's word to standing still (None: never seen). top_after: the
    top speed while the runner still asked to roll for LATCH_HOLD s after the link came
    back (None: no speed then). armed, faults: /vehicle/status after (None: not heard;
    the uplink is off).
    """
    parts = []
    if stopped is not None:
        parts.append(f'still {stopped:.2f} s after the link was pulled')
    else:
        parts.append("the speed wasn't seen still while the link was out")
    held = top_after is not None and top_after < 0.05
    if top_after is None:
        parts.append('no speed after the link came back')
    else:
        parts.append(f'link back, still asked to roll for {LATCH_HOLD:g} s: top '
                     f'{top_after:.2f} m/s ({"held: the ESP32 latched" if held else "NOT held"})')
    if armed is None:
        parts.append('no /vehicle/status (uplink off): the latch only from the speed')
    else:
        timeout = bool((faults or 0) & cmd_timeout_bit)
        parts.append(f'/vehicle/status: armed {armed}, CMD_TIMEOUT {timeout}')
        held = held and (not armed or timeout)
    return (Status.PASS if held else Status.FAIL), '; '.join(parts)


# --- the report ----------------------------------------------------------------------


@dataclass(frozen=True)
class Result:
    step: Step
    status: Status
    detail: str
    files: str = ''    # where its own files are, relative to the report folder


def failed(results: Sequence[Result]) -> bool:
    return any(r.status is Status.FAIL for r in results)


def incomplete(results: Sequence[Result]) -> bool:
    """
    Return whether a step never ran (refused, or after a stop): no pass, though none failed.

    A step SKIPPED on purpose (--no-manual, --only) is not this.
    """
    return not results or any(r.status is Status.NOT_RUN for r in results)


def counts(results: Sequence[Result]) -> Mapping[str, int]:
    return {s.value: sum(r.status is s for r in results) for s in Status}


# How each session's verdict names itself, and what a failure means for the car.
PHASES = {'car-test --stands': ('phase A', ' The car stays on stands'),
          'car-test --lot': ("the lot's simulator twin", '')}


def verdict(results: Sequence[Result], title: str = 'car-test --stands') -> str:
    c = counts(results)
    phase, stays = PHASES[title]
    if c['FAIL']:
        return (f'{phase.upper()} FAILED: {c["FAIL"]} step{"s" if c["FAIL"] != 1 else ""} '
                f'failed.{stays}')
    if c['SKIPPED'] or c['NOT RUN']:
        return (f'NO STEP FAILED, but {c["SKIPPED"] + c["NOT RUN"]} did not run: {phase} is '
                'not passed until every step has')
    return f'{phase.upper()} PASSED: every step PASS'


def table(results: Sequence[Result], title: str = 'car-test --stands') -> str:
    """Return the final table, for the terminal: one line per step."""
    width = max((len(r.step.name) for r in results), default=4)
    body = [f'  {r.status.value:<8} {r.step.number:<3} {r.step.name:<{width}}  {r.detail}'
            for r in results]
    return '\n'.join([title, '=' * len(title)] + body + ['', verdict(results, title)])


def cell(text: str) -> str:
    return text.replace('|', '\\|').replace('\n', ' ')


def markdown(results: Sequence[Result], where: str, started: str, yaml: Mapping[str, str],
             notes: Sequence[str] = (), title: str = 'car-test --stands') -> str:
    """report.md: the summary for people (docs are for a dyslexic reader: short, a table)."""
    out = [f'# {title}', '',
           f'- **When:** {started}', f'- **Where:** {where}',
           f'- **Result:** {verdict(results, title)}', '',
           '## The steps', '',
           '| # | Step | Result | What happened | Passes when | Files |',
           '|---|---|---|---|---|---|']
    for r in results:
        files = f'`{r.files}`' if r.files else ''
        out.append(f'| {r.step.number} | {cell(r.step.title)} | **{r.status.value}** | '
                   f'{cell(r.detail)} | {cell(r.step.passes)} | {files} |')
    if yaml:
        out += ['', '## Lines for vehicle.yaml', '',
                'Printed by the tests. Check them; this tool never writes the file.', '']
        for name, lines in yaml.items():
            out += [f'### {name}', '', '```yaml', lines, '```', '']
    if notes:
        out += ['', '## Notes', ''] + [f'- {n}' for n in notes]
    return '\n'.join(out).rstrip() + '\n'
