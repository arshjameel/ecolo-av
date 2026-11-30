#!/usr/bin/env python3
"""
Rung 5 of the test ladder in the simulator: round what we drew (a hand-painted costmap).

The ROS part; its numbers are tools/painted.py (no ROS, tested).

    pixi run tools/ros.sh --local python3 tools/rung_painted.py --sim [--attach] [--show]

    --sim       always: this runs in a simulator only. It never drives the car
    --attach    use the Ravensim open on this computer if it is the proving ground and its
                car is at the painted road's start (the ladder puts it there:
                tools/sim_place.py); else start our own, as without it
    --show      paint the road and hold it there until Ctrl-C: nothing drives (to look at
                it in the developer window); taken away at the end. With --attach, the
                open proving ground wherever its car is
    --launch    more name:=value for our own simulator (map_correction:=slow), several
                allowed; never sent to an open one
    --out DIR   where the run's folder goes (default ~/aav-tests, or $AAV_TESTS_DIR)

The painting is tools/ladder/painted.yaml's road (Ben, 29 Nov): lethal kerbs both sides,
the left half dearer than the right, a parked car in the right lane (x = 120) and one in
the left lane (x = 140). It goes to the costmap node as one nav2_msgs/Costmap, latched;
the run waits until both costmaps say it is in (their status' `painted`), drives, and
sends an empty one at the end to take it away. Nothing else is painted, cleared or set.

Our own simulator: sim.launch.py world:=proving_ground, the car at the painted road's
start (the default stack, stack:=ours), on its own ROS domain (AAV_SIM_DOMAIN, or a free
one), this computer only, in its own process group, stopped by group at the end.

It sends one goal to the navigator (/navigate_to_pose: the right lane past the second
car) and records the simulator's truth (with heading: the body's outline is judged) and
every plan (/plan) until the navigator answers or the time runs out.

The run's folder, <time>-painted-sim/ (--show: <time>-painted-show/) (read by tools/ladder.py and tools/rung_answer.py):
report.yaml (one step, `painted`: PASS when every pass mark held), drive.yaml (the world,
the painting's file, the goal, the poses as t, x, y, yaw, the plans, the notes), run.log,
and with our own simulator sim-launch.log.

Subscribes: /system/source (latched, --attach only), /vehicle/sim/truth
(nav_msgs/Odometry), /plan (nav_msgs/Path), /safety/sensor_watchdog/lock (std_msgs/Bool),
/diagnostics (twist_mux's e-stop lock), /drivers/nav/costmap/status
(diagnostic_msgs/DiagnosticStatus). Publishes: /drivers/nav/costmap/painted
(nav2_msgs/Costmap, reliable, transient local). Calls: /navigate_to_pose; the parameter
`world` of /simulator.

Exit: 0 passed; 5 did not; 1 refused or never came up; 130 Ctrl-C.
"""
import argparse
import datetime
import math
import os
import signal
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tools'))
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'

import painted as pt  # noqa: E402
import rung_navigate as rn  # noqa: E402
import yaml  # noqa: E402

TOPIC = '/drivers/nav/costmap/painted'
STATUS = '/drivers/nav/costmap/status'
PAINT_WAIT = 30.0    # s (wall) for both costmaps to say the painting is in
SETTLE = 3.0         # s (wall) after that: the global costmap's next publish (1 Hz)


def costmap_msg(g, stamp=None):
    """Return the painting as nav2_msgs/Costmap, map frame; g None: the empty one."""
    from nav2_msgs.msg import Costmap
    msg = Costmap()
    msg.header.frame_id = 'map'
    if stamp is not None:
        msg.header.stamp = stamp
    if g is None:
        return msg
    msg.metadata.resolution = float(g.resolution)
    msg.metadata.size_x, msg.metadata.size_y = g.width, g.height
    msg.metadata.origin.position.x, msg.metadata.origin.position.y = g.origin
    msg.metadata.origin.orientation.w = 1.0
    msg.data = list(g.costs)
    return msg


def add_painting(rec):
    """Give the recorder the painting's publisher, the costmaps' word on it, the yaw."""
    from diagnostic_msgs.msg import DiagnosticStatus
    from nav2_msgs.msg import Costmap
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    rec.paint = rec.create_publisher(Costmap, TOPIC, latched)
    rec.painted_said = {}         # costmap name -> its status' painted value
    rec.track = []                # (t, x, y, yaw)

    def on_status(msg: DiagnosticStatus):
        values = {kv.key: kv.value for kv in msg.values}
        if 'painted' in values:
            rec.painted_said[values.get('costmap', msg.name)] = values['painted']

    def on_truth(msg: Odometry):
        if not rec.recording:
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if rec.track and t - rec.track[-1][0] < rn.POSE_EVERY:
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        rec.track.append((round(t, 3), round(p.x, 3), round(p.y, 3), round(yaw, 4)))

    rec.create_subscription(DiagnosticStatus, STATUS, on_status, 10)
    rec.create_subscription(Odometry, '/vehicle/sim/truth', on_truth, 10)


def paint(rec, say, on=True):
    """Send the painting (or the empty one); wait for both costmaps to say so. True: said."""
    g = pt.grid(pt.load()) if on else None
    rec.painted_said.clear()
    rec.paint.publish(costmap_msg(g))

    def heard():
        said = rec.painted_said
        if not said:
            return False
        return all((v != 'none') == on for v in said.values()) and len(said) >= 2
    ok = rec.spin_for(PAINT_WAIT, heard)
    words = ', '.join(f'{k}: {v}' for k, v in sorted(rec.painted_said.items()))
    say(f"{'Painted' if on else 'Taken away'}: {words or 'no costmap said'}")
    if ok and on:
        rec.spin_for(SETTLE)
    return ok


def write(folder, started, where, status, detail, info):
    with open(os.path.join(folder, 'drive.yaml'), 'w') as f:
        yaml.safe_dump(info, f, sort_keys=False, default_flow_style=None)
    counts = {s: int(status == s) for s in ('PASS', 'FAIL', 'SKIPPED', 'NOT RUN')}
    with open(os.path.join(folder, 'report.yaml'), 'w') as f:
        yaml.safe_dump({'started': started, 'where': where, 'counts': counts,
                        'steps': [{'step': 'painted', 'number': '5', 'status': status,
                                   'detail': detail, 'files': ''}]}, f, sort_keys=False)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('--sim', action='store_true', help='in a simulator (required)')
    p.add_argument('--attach', action='store_true',
                   help='use the open proving ground, if its car is at the start')
    p.add_argument('--show', action='store_true', help='paint and hold until Ctrl-C')
    p.add_argument('--launch', action='append', default=[],
                   help='name:=value for our own simulator')
    p.add_argument('--out', help='the folder for the run (default ~/aav-tests)')
    args = p.parse_args(argv)
    if not args.sim:
        p.error('--sim: rung 5 runs in a simulator only (docs/proving-it.md, rung 5)')
    painting = pt.load()
    now = datetime.datetime.now()
    base = os.path.expanduser(args.out or os.environ.get('AAV_TESTS_DIR', '~/aav-tests'))
    # --show is not a run of the rung: its folder is not one the ladder reads as one.
    tail = '-painted-show' if args.show else '-painted-sim'
    folder = os.path.join(base, now.strftime('%Y-%m-%d-%H%M%S') + tail)
    os.makedirs(folder, exist_ok=True)
    out = rn.Out(os.path.join(folder, 'run.log'))
    say = out.say
    started = now.strftime('%Y-%m-%d %H:%M:%S')
    notes, world, use_open = [], '', False
    info = {'world': '', 'painting': os.path.relpath(pt.DESCRIPTION, ROOT),
            'goal': list(painting.goal), 'start': None, 'reached': False, 'poses': [],
            'plans': [], 'launch': args.launch, 'notes': notes}
    if args.attach:
        sys.path.insert(0, os.path.join(ROOT, 'ros', 'drivers', 'aav_actuator_tests'))
        from aav_actuator_tests import car_test as ct
        from aav_actuator_tests.car_test_node import heard_source, simulator_world
        choice, why = ct.attach_choice(heard_source().value)
        say(why)
        if choice is ct.Attach.REFUSE:
            write(folder, started, 'refused', 'NOT RUN', why, info)
            say('REFUSED: nothing moved')
            return 1
        if choice is ct.Attach.ATTACH:
            world, use_open = ct.world_name(simulator_world()), True
    launch, rec = None, None
    code, status, detail, shown = 1, 'NOT RUN', '', False
    try:
        if use_open:
            rec = rn.make_node(own_sigint=True)
            rec.spin_for(10.0, lambda: rec.here is not None)
            use_open, why = pt.pick(world, rec.here[1:] if rec.here else None, painting,
                                    anywhere=args.show)
            say(why)
            notes.append(why)
            if use_open and args.launch:
                notes.append(f"--launch {' '.join(args.launch)} not sent: the open "
                             'simulator runs as it was started')
            if not use_open:
                rec.destroy_node()
                import rclpy
                rclpy.try_shutdown()
                rec = None
        if not use_open:
            world = pt.WORLD
            x, y, yaw = painting.start
            launch = rn.start_own(folder, say, world=world, extra=(
                f'start_x:={x:g}', f'start_y:={y:g}', f'start_yaw:={yaw:g}', *args.launch))
            rec = rn.make_node(own_sigint=True)
            say(f'Waiting for it: the car, then the navigator (up to {rn.UP_TIME:.0f} s) ...')
            up = rec.spin_for(rn.UP_TIME, lambda: rec.here is not None)
            if not (up and rec.spin_for(rn.UP_TIME, rec.nav.server_is_ready)):
                detail = 'our simulator never came up: see sim-launch.log'
                say(detail)
                return 1
        add_painting(rec)
        domain = os.environ.get('ROS_DOMAIN_ID', '0')
        where = (f'the Ravensim already open on this computer ({world}, ROS domain {domain})'
                 if launch is None else
                 f'our own Ravensim, the {world} world, the default stack'
                 + (f" with {' '.join(args.launch)}" if args.launch else '')
                 + f' (ROS domain {domain}, this computer only)')
        info.update(world=world, where=where)
        say(f'rung 5: {where}. Report folder: {folder}')
        if not rec.nav.wait_for_server(timeout_sec=30.0):
            detail = ('no navigator (/navigate_to_pose) in the open simulator: start it '
                      'with navigation (pixi run dry-run)')
            say(f'REFUSED: {detail}')
            return 1
        rec.spin_for(5.0, lambda: rec.estop is not None)
        if rec.estop and not args.show:
            detail = ("its e-stop is set (rung 1's last step leaves it set, as on the car): "
                      'pixi run clear estop --sim, then run again')
            say(f'REFUSED: {detail}')
            return 1
        say('=== Painting the road: kerbs, keep right, two parked cars ===')
        shown = True
        if not paint(rec, say):
            detail = ('the costmaps never said the painting was in '
                      f'({PAINT_WAIT:.0f} s): is this the costmap with a painted layer?')
            say(f'NOT RUN: {detail}')
            return 1
        if args.show:
            say('Painted. Ctrl-C takes it away.')
            while True:
                rec.spin_for(1.0)
        if not rec.spin_for(rn.READY_TIME, lambda: rec.lock is False):
            notes.append(f'the sensor watchdog still held the car after {rn.READY_TIME:.0f} '
                         's (not cleared: a person clears a latch)')
        rec.spin_for(2.0)
        info['start'] = list(rec.here[1:]) if rec.here else None
        say('=== Navigate: round the car on the right, then the one on the left ===')
        reached = rn.drive(rec, painting.goal, say, notes)
        info.update(reached=reached, poses=[list(q) for q in rec.track],
                    plans=[[t, [list(q) for q in pts]] for t, pts in rec.plans])
        v = pt.judge(painting, rec.track, reached)
        detail = v.words + (f"; {'; '.join(notes)}" if notes else '')
        status, code = ('PASS', 0) if v.passed else ('FAIL', 5)
        say(f'{status}: {detail}')
    except KeyboardInterrupt:
        if args.show:
            status, code, detail = 'NOT RUN', 0, 'shown only (--show): nothing drove'
        else:
            status, code, detail = 'FAIL', 130, 'Ctrl-C'
            say('Ctrl-C: stopping')
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if rec is not None and shown:
            try:
                paint(rec, say, on=False)
            except Exception as e:   # the context gone: it stays painted until a restart
                say(f'The painting could NOT be taken away ({e}): the costmap keeps it '
                    'until it restarts')
        if not detail:
            detail = 'it ended before the drive'
        write(folder, started, info.get('where', 'not started'), status, detail, info)
        if rec is not None:
            rec.destroy_node()
            import rclpy
            rclpy.try_shutdown()
        if launch is not None:
            rn.stop_own(launch, say)
        say(f'Saved in {folder}')
    return code


if __name__ == '__main__':
    sys.exit(main())
