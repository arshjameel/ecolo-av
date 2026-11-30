#!/usr/bin/env python3
"""
Rung 4 of the test ladder in the simulator: the whole stack drives from A to B.

Nothing is in the way. The ROS part; its numbers are tools/rung_measures.py (no ROS, tested).

    pixi run tools/ros.sh --local python3 tools/rung_navigate.py --sim [--attach]

    --sim       always: this runs in a simulator only. It never drives the car
    --attach    use the Ravensim open on this computer (pixi run dry-run, pixi run
                virtualcar) if its world has a route (rung_measures.ROUTES: the road,
                the campus from the EDC, the test lot) and its car is near the route's
                start (ladder all --sim puts it there: tools/sim_place.py); else start
                our own, as without it
    --out DIR   where the run's folder goes (default ~/aav-tests, or $AAV_TESTS_DIR)

Our own simulator: sim.launch.py world:=test_lot (the default stack, stack:=ours), on its
own ROS domain (AAV_SIM_DOMAIN, or a free one), this computer only, in its own process
group: stopped by group (SIGINT, then SIGTERM) at the end, and on Ctrl-C.

It waits for the sensor watchdog to let the car drive, sends one goal to the navigator
(/navigate_to_pose), and records where the car really was (/vehicle/sim/truth) and every
plan (/plan) until the navigator answers or the time runs out. Nothing else is sent: no
clearing of locks, no e-stop. An e-stop left set (rung 1's last step does that) refuses
the run, as on the car: pixi run clear estop --sim.

The run's folder, <time>-navigate-sim/ (read by tools/ladder.py and tools/rung_answer.py):
report.yaml (one step, `navigate`: PASS when the navigator said it reached the goal),
drive.yaml (the world, the goal, the poses, the plans, the notes), run.log, and with our
own simulator sim-launch.log.

Subscribes: /system/source (aav_interfaces/DataSource, latched, --attach only, through
car_test_node.heard_source), /vehicle/sim/truth (nav_msgs/Odometry), /plan
(nav_msgs/Path), /safety/sensor_watchdog/lock (std_msgs/Bool), /diagnostics
(diagnostic_msgs/DiagnosticArray: twist_mux's e-stop lock). Calls: /navigate_to_pose
(nav2_msgs/NavigateToPose, our navigator); the parameter `world` of /simulator. Publishes
nothing.

Exit: 0 reached the goal; 5 did not; 1 refused or never came up; 130 Ctrl-C.
"""
import argparse
import datetime
import math
import os
import signal
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tools'))
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'

import rung_measures as rm  # noqa: E402
import yaml  # noqa: E402

UP_TIME = 300.0      # s (wall) for our own simulator and navigation to come up
READY_TIME = 60.0    # s (wall) for the sensor watchdog to let the car drive
DRIVE_TIME = 180.0   # s (simulator's clock) for the drive
WALL_FACTOR = 3.0    # the drive's wall-clock limit: this many times DRIVE_TIME
POSE_EVERY = 0.1     # s between the saved poses
STOP_GRACE = 30.0    # s after SIGINT before SIGTERM, then as long again before SIGKILL


class Out:
    """Print a line and keep it in run.log."""

    def __init__(self, path):
        self.f = open(path, 'w')

    def say(self, text=''):
        print(text, flush=True)
        self.f.write(text + '\n')
        self.f.flush()


def start_own(folder, say, world=rm.OWN_WORLD, extra=()):
    """
    Start our own Ravensim (the test lot) in its own process group; return the Popen.

    world, extra: another world and more launch arguments (rung 5's: the proving ground,
    the car at its start).
    """
    from aav_io_mux.domains import free_domain
    domain = os.environ.get('AAV_SIM_DOMAIN') or str(free_domain())
    os.environ['ROS_DOMAIN_ID'] = domain
    # Plain pictures, no season: the same pictures whatever the date (29 Nov).
    command = ['ros2', 'launch', 'aav_bringup', 'sim.launch.py', f'world:={world}',
               'graphics:=simple', 'season:=none', *extra]
    say(f'Starting our own simulator on ROS domain {domain} (this computer only): '
        + ' '.join(command))
    log = open(os.path.join(folder, 'sim-launch.log'), 'w')
    return subprocess.Popen(command, cwd=ROOT, env=dict(os.environ), stdout=log,
                            stderr=subprocess.STDOUT, start_new_session=True)


def group_alive(pgid):
    out = subprocess.run(['ps', '-ax', '-o', 'pgid=,stat='], capture_output=True,
                         text=True).stdout
    return any(f[0] == str(pgid) and not f[1].startswith('Z')
               for f in (line.split() for line in out.splitlines()) if len(f) == 2)


def stop_own(launch, say):
    """Stop our own simulator by its process group: SIGINT, then SIGTERM, then SIGKILL."""
    for sig, wait in ((signal.SIGINT, STOP_GRACE), (signal.SIGTERM, STOP_GRACE),
                      (signal.SIGKILL, 10.0)):
        try:
            os.killpg(launch.pid, sig)
        except (ProcessLookupError, PermissionError):
            pass
        end = time.monotonic() + wait
        while time.monotonic() < end:
            launch.poll()
            if not group_alive(launch.pid):
                say('Our simulator has stopped: nothing of it is left running.')
                return
            time.sleep(0.5)
    say(f'Our simulator (process group {launch.pid}) did not stop: see ps.')


def make_node(own_sigint=False):
    """
    Return the recorder node: the truth, the plans, the locks, the navigator's client.

    own_sigint: leave Ctrl-C to Python (KeyboardInterrupt), not rclpy's handler, which
    ends the node's context at once: rung 5 still has to take its painting away.
    """
    from diagnostic_msgs.msg import DiagnosticArray
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import Odometry, Path
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from std_msgs.msg import Bool
    sys.path.insert(0, os.path.join(ROOT, 'ros', 'drivers', 'aav_actuator_tests'))
    from aav_actuator_tests import car_test as ct

    class Recorder(Node):
        def __init__(self):
            super().__init__('rung_navigate', parameter_overrides=[
                Parameter('use_sim_time', value=True)])
            self.here = None          # (t, x, y)
            self.poses, self.plans = [], []
            self.recording = False
            self.lock = None
            self.estop = None
            self.create_subscription(Odometry, '/vehicle/sim/truth', self.on_truth, 10)
            self.create_subscription(Path, '/plan', self.on_plan, 10)
            self.create_subscription(Bool, '/safety/sensor_watchdog/lock',
                                     lambda m: setattr(self, 'lock', bool(m.data)), 10)
            self.create_subscription(DiagnosticArray, '/diagnostics', self.on_diagnostics,
                                     10)
            self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
            self.goal_type = NavigateToPose.Goal

        def on_truth(self, msg):
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            p = msg.pose.pose.position
            self.here = (t, p.x, p.y)
            if self.recording and (not self.poses or t - self.poses[-1][0] >= POSE_EVERY):
                self.poses.append((round(t, 3), round(p.x, 3), round(p.y, 3)))

        def on_plan(self, msg):
            if self.recording and self.here:
                self.plans.append((round(self.here[0], 3),
                                   [(round(s.pose.position.x, 3), round(s.pose.position.y, 3))
                                    for s in msg.poses]))

        def on_diagnostics(self, msg):
            said = ct.estop_locked([(s.name, {kv.key: kv.value for kv in s.values})
                                    for s in msg.status])
            if said is not None:
                self.estop = said

        def spin_for(self, seconds, until=None):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.05)
                if until is not None and until():
                    return True
            return until is None

        def wait(self, future, seconds):
            self.spin_for(seconds, future.done)
            return future.result() if future.done() else None

    if own_sigint:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    else:
        rclpy.init()
    return Recorder()


def drive(rec, goal, say, notes):
    """Send the goal and record until the navigator answers; return True if reached."""
    from action_msgs.msg import GoalStatus
    x, y, yaw = goal
    request = rec.goal_type()
    request.pose.header.frame_id = 'map'
    request.pose.pose.position.x, request.pose.pose.position.y = x, y
    request.pose.pose.orientation.z = math.sin(yaw / 2.0)
    request.pose.pose.orientation.w = math.cos(yaw / 2.0)
    rec.recording = True
    handle = None
    end = time.monotonic() + 60.0     # the navigator may answer before it takes goals
    while handle is None or not handle.accepted:
        handle = rec.wait(rec.nav.send_goal_async(request), 10.0)
        if handle is not None and handle.accepted:
            break
        if time.monotonic() > end:
            notes.append('the navigator refused the goal for 60 s')
            return False
        rec.spin_for(2.0)
    say(f'Goal sent: ({x:.1f}, {y:.1f}), heading {math.degrees(yaw):.0f} deg. Driving ...')
    result = handle.get_result_async()
    start = rec.here[0] if rec.here else 0.0
    wall_end = time.monotonic() + WALL_FACTOR * DRIVE_TIME
    try:
        while not result.done() and time.monotonic() < wall_end and (
                rec.here is None or rec.here[0] - start < DRIVE_TIME):
            rec.spin_for(0.5)
    except KeyboardInterrupt:
        rec.wait(handle.cancel_goal_async(), 5.0)
        raise
    rec.recording = False
    if not result.done():
        rec.wait(handle.cancel_goal_async(), 5.0)
        notes.append(f"not there in {DRIVE_TIME:.0f} s of the simulator's clock: cancelled")
        return False
    done = result.result()
    if done.status != GoalStatus.STATUS_SUCCEEDED:
        why = getattr(done.result, 'error_msg', '') or f'status {done.status}'
        notes.append(f'the navigator gave up: {why}')
        return False
    return True


def write(folder, started, where, status, detail, drive_info):
    with open(os.path.join(folder, 'drive.yaml'), 'w') as f:
        yaml.safe_dump(drive_info, f, sort_keys=False, default_flow_style=None)
    counts = {s: int(status == s) for s in ('PASS', 'FAIL', 'SKIPPED', 'NOT RUN')}
    with open(os.path.join(folder, 'report.yaml'), 'w') as f:
        yaml.safe_dump({'started': started, 'where': where, 'counts': counts,
                        'steps': [{'step': 'navigate', 'number': '4', 'status': status,
                                   'detail': detail, 'files': ''}]}, f, sort_keys=False)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('--sim', action='store_true', help='in a simulator (required)')
    p.add_argument('--attach', action='store_true',
                   help='use the Ravensim open on this computer, if it has a route')
    p.add_argument('--out', help='the folder for the run (default ~/aav-tests)')
    args = p.parse_args(argv)
    if not args.sim:
        p.error('--sim: rung 4 runs in a simulator only. On the car a person drives it: '
                'docs/proving-it.md, rung 4')
    now = datetime.datetime.now()
    base = os.path.expanduser(args.out or os.environ.get('AAV_TESTS_DIR', '~/aav-tests'))
    folder = os.path.join(base, now.strftime('%Y-%m-%d-%H%M%S') + '-navigate-sim')
    os.makedirs(folder, exist_ok=True)
    out = Out(os.path.join(folder, 'run.log'))
    say = out.say
    started = now.strftime('%Y-%m-%d %H:%M:%S')
    notes, world, use_open = [], '', False
    if args.attach:
        sys.path.insert(0, os.path.join(ROOT, 'ros', 'drivers', 'aav_actuator_tests'))
        from aav_actuator_tests import car_test as ct
        from aav_actuator_tests.car_test_node import heard_source, simulator_world
        kind = heard_source()
        choice, why = ct.attach_choice(kind.value)
        say(why)
        if choice is ct.Attach.REFUSE:
            write(folder, started, 'refused', 'NOT RUN', why, {'notes': [why]})
            say('REFUSED: nothing moved')
            return 1
        if choice is ct.Attach.ATTACH:
            world = ct.world_name(simulator_world())
            use_open = True
    launch, rec = None, None
    code, status, detail = 1, 'NOT RUN', ''
    drive_info = {'world': world, 'goal': None, 'start': None, 'reached': False,
                  'poses': [], 'plans': [], 'notes': notes}
    try:
        if use_open:
            rec = make_node()
            rec.spin_for(10.0, lambda: rec.here is not None)
            here = rec.here[1:] if rec.here else None
            use_open, why = rm.pick_route(world, here)
            say(why)
            notes.append(why)
            if not use_open:
                rec.destroy_node()
                import rclpy
                rclpy.try_shutdown()
                rec, world = None, ''
        if not use_open:
            world = rm.OWN_WORLD
            launch = start_own(folder, say)
            rec = make_node()
            say(f'Waiting for it: the car, then the navigator (up to {UP_TIME:.0f} s) ...')
            up = rec.spin_for(UP_TIME, lambda: rec.here is not None)
            if not (up and rec.spin_for(UP_TIME, rec.nav.server_is_ready)):
                detail = 'our simulator never came up: see sim-launch.log'
                say(detail)
                return 1
        where = (f'the Ravensim already open on this computer ({world}, ROS domain '
                 f"{os.environ.get('ROS_DOMAIN_ID', '0')})" if launch is None else
                 f'our own Ravensim, the {world} world, the default stack (ROS domain '
                 f"{os.environ.get('ROS_DOMAIN_ID')}, this computer only)")
        say(f'rung 4: {where}. Report folder: {folder}')
        route = rm.ROUTES[world]
        goal = route['goal']
        drive_info.update(world=world, goal=list(goal), where=where,
                          route=route['what'])
        if not rec.nav.wait_for_server(timeout_sec=30.0):
            detail = ('no navigator (/navigate_to_pose) in the open simulator: start it '
                      'with navigation (pixi run virtualcar, or pixi run dry-run nav:=true)')
            say(f'REFUSED: {detail}')
            return 1
        say('=== Ready to drive: the e-stop, the sensor watchdog ===')
        rec.spin_for(5.0, lambda: rec.estop is not None)
        if rec.estop:
            detail = ("its e-stop is set (rung 1's last step leaves it set, as on the car): "
                      'pixi run clear estop --sim, then run again')
            say(f'REFUSED: {detail}')
            return 1
        if not rec.spin_for(READY_TIME, lambda: rec.lock is False):
            notes.append(f'the sensor watchdog still held the car after {READY_TIME:.0f} s '
                         '(not cleared: a person clears a latch)')
        rec.spin_for(3.0)
        drive_info['start'] = list(rec.here[1:]) if rec.here else None
        say(f"=== Navigate: {route['what']} ===")
        reached = drive(rec, goal, say, notes)
        drive_info.update(reached=reached, poses=[list(p) for p in rec.poses],
                          plans=[[t, [list(q) for q in pts]] for t, pts in rec.plans])
        scored = rm.navigate_check(rec.poses, rec.plans, goal, reached)
        detail = (f"{'reached the goal' if reached else 'did NOT reach the goal'}; "
                  f'{scored.driven:.1f} m driven; off the plan: mean {scored.mean:.2f} m, '
                  f'worst {scored.worst:.2f} m; stopped {scored.end_off:.2f} m from the goal'
                  + (f"; {'; '.join(notes)}" if notes else ''))
        status, code = ('PASS', 0) if reached else ('FAIL', 5)
        say(f'{status}: {detail}')
    except KeyboardInterrupt:
        status, code, detail = 'FAIL', 130, 'Ctrl-C'
        say('Ctrl-C: stopping')
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if not detail:
            detail = 'it ended before the drive'
        write(folder, started, drive_info.get('where', 'not started'), status, detail,
              drive_info)
        if rec is not None:
            rec.destroy_node()
            import rclpy
            rclpy.try_shutdown()
        if launch is not None:
            stop_own(launch, say)
        say(f'Saved in {folder}')
    return code


if __name__ == '__main__':
    sys.exit(main())
