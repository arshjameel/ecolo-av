#!/usr/bin/env python3
"""
Put the open Ravensim's car at a rung's start, before the rung runs (Ben, 28 Nov).

    pixi run tools/ros.sh --local python3 tools/sim_place.py --sim --rung straight
    ... --json          one line of JSON instead of words
    ... --ready 300     first wait (up to 300 s) for the stack: the output gate OPEN and
                        the sensor watchdog letting the car drive (a simulator just opened)

One simulator serves every rung of `ladder all --sim`, so each rung puts the car at its
own start first: tools/ladder/rungs.yaml's `start:`, by the simulator's world (a world
the rung has no start in: the car is left where it is). With the car more than
NEAR m or TURNED rad off that start:

  1. the jacks down first if the rung is on the ground (Ravensim refuses while moving)
  2. /vehicle/sim/set_entity_state: the car at the start, standing still
  3. /ekf_global/set_pose: the map pose there too. The GPS jumped with the car, and the
     global EKF refuses a fix 10 sigma off for minutes (ekf_global.yaml)
  4. the two latches the jump itself set, cleared as the person who moved the car would:
     the sensor watchdog's GPS jump and the geofence's JUMP (pixi run clear watchdog,
     geofence). Only once the global pose agrees with the truth within AGREE m; each
     node still refuses while its cause remains, and says why
  5. the jacks up if the rung is on stands

It is for the simulator only, and runs through tools/ros.sh --local: it refuses unless
--sim is given and every announcement on /system/source says SIM (tools/jacks.py's
rule). It never clears the e-stop or the output gate: the ladder's own session does the
e-stop (ladder.CLEAR_ESTOP), a person the rest.

Subscribes  /system/source        aav_interfaces/DataSource, latched
            /vehicle/sim/truth    nav_msgs/Odometry: where the car really is
            /vehicle/sim/jacks    std_msgs/Bool, latched
            /localization/odom/global   nav_msgs/Odometry: where the stack thinks it is
            /safety/output_mux/state    std_msgs/String, --ready: OPEN
            /safety/sensor_watchdog/lock   std_msgs/Bool, --ready: false
Calls       /vehicle/sim/set_entity_state  simulation_interfaces/SetEntityState
            /vehicle/sim/set_jacks         std_srvs/SetBool
            /ekf_global/set_pose           robot_localization/SetPose
            /safety/sensor_watchdog/clear, /safety/geofence/clear   std_srvs/Trigger
            the parameter `world` of /simulator

Exit codes: 0 placed (or nothing to do), 2 not a simulator, 3 the simulator or a node
refused (its words printed).
"""
import argparse
import json
import math
import os
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tools'))

NEAR = 1.0        # m: a car this near its start is left there
TURNED = 0.1      # rad
AGREE = 1.0       # m: the global pose this near the truth before a latch is cleared
SETTLE = 20.0     # s for the truth, the pose and the latches to follow
OK, NOT_A_SIM, REFUSED = 0, 2, 3


def start_for(rung, world):
    """Return the rung's start in that world, {x, y, yaw, jacks}, or None (none there)."""
    start = (rung.get('start') or {}).get(world)
    if start is None:
        return None
    return {'x': float(start['x']), 'y': float(start['y']),
            'yaw': float(start.get('yaw', 0.0)), 'jacks': start.get('jacks', 'down')}


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def off_by(here, start):
    """Return (metres, radians) between where the car is (x, y, yaw) and the start."""
    return (math.hypot(here[0] - start['x'], here[1] - start['y']),
            abs(wrap(here[2] - start['yaw'])))


def needs_move(here, start):
    """Return True when the car is not at the start (here None: not heard, so move)."""
    if here is None:
        return True
    metres, radians = off_by(here, start)
    return metres > NEAR or radians > TURNED


def yaw_of(q):
    """Return the yaw of a quaternion (x, y, z, w)."""
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def words(answer):
    """Return the answer as a person reads it."""
    head = {OK: 'Placed', NOT_A_SIM: 'REFUSED', REFUSED: 'NOT PLACED'}[answer['code']]
    return f"{head}: {'; '.join(answer['said'])}"


def simulator_world():
    """Return the open Ravensim's world (its /simulator `world` parameter), or ''."""
    try:
        said = subprocess.run(['ros2', 'param', 'get', '/simulator', 'world'],
                              capture_output=True, text=True, timeout=20.0).stdout
    except (OSError, subprocess.TimeoutExpired):
        return ''
    if 'value is' not in said:
        return ''
    return os.path.splitext(os.path.basename(said.split('value is:', 1)[-1].strip()))[0]


def place(rung, wait=5.0, ready=0.0):
    """Talk to the simulator; return {'code', 'said': [lines], 'world', 'start'}."""
    import jacks as jacks_tool
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool, String
    from aav_interfaces.msg import DataSource

    said = []
    answer = {'code': OK, 'said': said, 'world': '', 'start': None}
    rclpy.init()
    node = rclpy.create_node('sim_place', parameter_overrides=[
        Parameter('use_sim_time', value=True)])
    seen = {}
    try:
        latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sources = {}
        node.create_subscription(
            DataSource, '/system/source',
            lambda m: sources.update({m.announcer: [s.source for s in m.sensors]}), latched)
        node.create_subscription(Bool, '/vehicle/sim/jacks',
                                 lambda m: seen.update(stands=bool(m.data)), latched)

        def pose(key):
            def on(m):
                p, q = m.pose.pose.position, m.pose.pose.orientation
                seen[key] = (p.x, p.y, yaw_of((q.x, q.y, q.z, q.w)))
            return on

        node.create_subscription(String, '/safety/output_mux/state',
                                 lambda m: seen.update(gate=m.data), 10)
        node.create_subscription(Bool, '/safety/sensor_watchdog/lock',
                                 lambda m: seen.update(held=bool(m.data)), 10)
        node.create_subscription(Odometry, '/vehicle/sim/truth', pose('truth'), 10)
        node.create_subscription(Odometry, '/localization/odom/global', pose('global'), 10)

        def spin(seconds, done=lambda: False):
            end = time.monotonic() + seconds
            while time.monotonic() < end and not done():
                rclpy.spin_once(node, timeout_sec=0.05)
            return done()

        spin(wait, lambda: bool(sources) and 'truth' in seen)
        spin(0.5)      # the other announcers: one REAL among them is enough to refuse
        why = jacks_tool.why_not(True, sources)
        if why:
            said.append(why)
            answer['code'] = NOT_A_SIM
            return answer
        if ready > 0:
            up = spin(ready, lambda: str(seen.get('gate', '')).startswith('OPEN')
                      and seen.get('held') is False)
            said.append(('the stack is ready: the output gate OPEN, the sensor watchdog '
                         'lets the car drive') if up else
                        (f'after {ready:g} s the stack is not ready (the gate: '
                         f"{seen.get('gate', 'not heard')}; the watchdog holds the car: "
                         f"{seen.get('held', 'not heard')}); placing it anyway"))
        world = simulator_world()
        answer['world'] = world
        start = start_for(rung, world)
        answer['start'] = start
        if start is None:
            said.append(f"rung {rung['number']} has no start in the world {world or '?'}: "
                        'the car is left where it is')
            return answer

        def call(srv_type, name, request, what):
            return service_call(node, spin, wait, srv_type, name, request, what)

        def set_jacks(up):
            from std_srvs.srv import SetBool
            result, why = call(SetBool, '/vehicle/sim/set_jacks', SetBool.Request(data=up),
                               'the jacks')
            if result is None or not result.success:
                said.append(why or f'the jacks: {result.message}')
                answer['code'] = REFUSED
                return False
            said.append(f"jacks {'up' if up else 'down'}: {result.message}")
            spin(1.0, lambda: seen.get('stands') == up)
            return True

        want_up = start['jacks'] == 'up'
        if seen.get('stands') and not want_up and not set_jacks(False):
            return answer
        here = seen.get('truth')
        if needs_move(here, start):
            if not move(node, start, call, spin, seen, said):
                answer['code'] = REFUSED
                return answer
        else:
            metres, radians = off_by(here, start)
            said.append(f'already at the start ({metres:.1f} m, {math.degrees(radians):.0f} '
                        'deg off): not moved')
        if want_up != bool(seen.get('stands')) and not set_jacks(want_up):
            return answer
        return answer
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def service_call(node, spin, wait, srv_type, name, request, what):
    """Call a service once, spinning `node` up to `wait` s; return (result or None, why)."""
    client = node.create_client(srv_type, name)
    try:
        if not client.wait_for_service(timeout_sec=wait):
            return None, f'{what}: no {name}'
        future = client.call_async(request)
        spin(wait, future.done)
        if not future.done():
            return None, f'{what}: {name} did not answer in {wait:g} s'
        return future.result(), ''
    finally:
        node.destroy_client(client)


def move(node, start, call, spin, seen, said):
    """
    Do steps 2 to 4: the car, the global pose, the jump's latches; True when done.

    seen: {'truth': (x, y, yaw), 'global': (x, y, yaw)}, kept current by the node's own
    subscriptions while spin() runs (controller_compare.py's straight tour uses it too).
    """
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from robot_localization.srv import SetPose
    from simulation_interfaces.msg import Result
    from simulation_interfaces.srv import SetEntityState
    from std_srvs.srv import Trigger
    x, y, yaw = start['x'], start['y'], start['yaw']
    request = SetEntityState.Request(entity='aav')
    request.state.header.frame_id = 'map'
    request.state.pose.position.x, request.state.pose.position.y = x, y
    request.state.pose.orientation.z = math.sin(yaw / 2.0)
    request.state.pose.orientation.w = math.cos(yaw / 2.0)
    result, why = call(SetEntityState, '/vehicle/sim/set_entity_state', request, 'the car')
    if result is None or result.result.result != Result.RESULT_OK:
        said.append(why or f'the car: {result.result.error_message}')
        return False
    seen.pop('truth', None)
    if not spin(SETTLE, lambda: 'truth' in seen and not needs_move(seen['truth'], start)):
        said.append('the car was not seen at its start after the simulator said yes')
        return False
    said.append(f'the car put at ({x:g}, {y:g}), heading {math.degrees(yaw):.0f} deg, '
                'standing still')
    fix = PoseWithCovarianceStamped()
    fix.header.frame_id = 'map'
    fix.header.stamp = node.get_clock().now().to_msg()
    fix.pose.pose = request.state.pose
    for i, v in ((0, 0.05), (7, 0.05), (14, 1e-6), (21, 1e-6), (28, 1e-6), (35, 0.01)):
        fix.pose.covariance[i] = v
    result, why = call(SetPose, '/ekf_global/set_pose', SetPose.Request(pose=fix),
                       'the global pose')
    if result is None:
        said.append(why)
        return False

    def agrees():
        got = seen.get('global')
        return got is not None and off_by(got, start)[0] <= AGREE

    seen.pop('global', None)
    if not spin(SETTLE, agrees):
        said.append(f'the global pose did not come within {AGREE:g} m of the start')
        return False
    said.append('the global pose set there (/ekf_global/set_pose)')
    spin(3.0)    # the next GPS fixes land, and the jump's latches are set
    for name, what in (('/safety/sensor_watchdog/clear', 'the sensor watchdog'),
                       ('/safety/geofence/clear', 'the geofence')):
        result, why = call(Trigger, name, Trigger.Request(), what)
        if result is None:
            said.append(f'{why} (not running here: nothing to clear)')
        else:
            said.append(f"{what} cleared after the move: {result.message or 'ok'}"
                        if result.success else f'{what} kept its latch: {result.message}')
    return True


def main(argv=None):
    p = argparse.ArgumentParser(prog='sim_place.py', description=__doc__.split('\n\n')[0])
    p.add_argument('--sim', action='store_true', help='required: the simulator only')
    p.add_argument('--rung', required=True, help='the rung (id or number) whose start')
    p.add_argument('--json', action='store_true', help='one line of JSON')
    p.add_argument('--ready', type=float, default=0.0, metavar='S',
                   help='first wait up to S s for the gate OPEN and the watchdog free')
    args = p.parse_args(argv)
    if not args.sim:
        answer = {'code': NOT_A_SIM, 'said': ['--sim is needed: this is for Ravensim only'],
                  'world': '', 'start': None}
    else:
        import ladder
        rung = ladder.find(ladder.load_rungs(), args.rung)
        if rung is None:
            p.error(f'no rung {args.rung}')
        answer = place(rung, ready=args.ready)
    print(json.dumps(answer) if args.json else words(answer), flush=True)
    return answer['code']


if __name__ == '__main__':
    sys.exit(main())
