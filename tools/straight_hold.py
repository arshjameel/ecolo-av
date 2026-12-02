#!/usr/bin/env python3
"""
The follower on a held straight line, in Ravensim (Ben, 29 Nov: "stable straight lines").

    pixi run tools/ros.sh --local python3 tools/straight_hold.py --speed 3
    ... --speed 1 --tracker mppi_lag --launch mppi_lag_line:=true --out /tmp/hold

No planner, no navigator, no replans: one straight path, along y = LINE_Y on the proving
ground's road from x = -95 to 10, is sent straight to the follower (`/follow_path`), so
what the car does is the follower's alone. The car is put standing still on the line
first (sim_place.py's move). It starts Ravensim headless itself (`world:=proving_ground
stack:=best`, as `measure controllers` does), on this computer only, and stops it by its
process group.

Each row of `<out>/hold-<speed>.csv`, at the truth's rate:

| Column | What |
|---|---|
| t, x, y, yaw | the truth |
| gx, gy | the global EKF |
| cross_follower, heading_follower | the follower's own cross-track and heading (odom) |
| steer_asked | the follower's steering (status) |
| steer_ego | ego's steering command (`/ego/actuator_cmd`) |
| steer_measured | the simulated wheels (`/vehicle/steering`) |
| map_gap | the follower's held map -> odom against the newest, at the car |

It prints the side offset of the truth at x = -85, -75, ... and its RMS and worst after
the first 10 m (straight_metrics' window).

Subscribes  as controller_compare.Recorder, and /vehicle/steering (ActuatorState)
Calls       /follow_path (nav2_msgs/FollowPath); sim_place's services
"""
import argparse
import csv
import math
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tools'))

from aav_interfaces.msg import ActuatorState  # noqa: E402
import controller_compare as cc  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from nav2_msgs.action import FollowPath  # noqa: E402
from nav_msgs.msg import Path  # noqa: E402
import rclpy  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402

START_X, END_X, LINE_Y = -95.0, 10.0, 0.0
STEP = 0.25          # m between the path's poses, as the lattice's
MARKS = [-85.0 + 10.0 * k for k in range(10)]


def straight_path(stamp, y=LINE_Y):
    """Return the held plan: map frame, east along y, a pose every STEP m."""
    path = Path()
    path.header.frame_id = 'map'
    path.header.stamp = stamp
    n = int(round((END_X - START_X) / STEP))
    for i in range(n + 1):
        p = PoseStamped()
        p.header = path.header
        p.pose.position.x = START_X + i * STEP
        p.pose.position.y = y
        p.pose.orientation.w = 1.0
        path.poses.append(p)
    return path


class Holder(cc.Recorder):
    """controller_compare's recorder, and the measured wheels and the follower's view."""

    def __init__(self):
        super().__init__()
        self.rows = []
        self.status = {}
        self.ego = self.measured = math.nan
        self.create_subscription(ActuatorState, '/vehicle/steering', self.on_measured, 10)
        self.follow = ActionClient(self, FollowPath, '/follow_path')

    def on_measured(self, msg):
        self.measured = msg.measured

    def on_steering(self, msg):
        super().on_steering(msg)
        self.ego = msg.drive.steering_angle

    def on_loop(self, msg):
        super().on_loop(msg)
        self.status = {kv.key: kv.value for kv in msg.values}

    def on_truth(self, msg):
        super().on_truth(msg)
        if not self.recording:
            return
        p = msg.pose.pose.position
        g = self.glob.pose.pose.position if self.glob else None

        def number(key):
            try:
                return float(self.status[key])
            except (KeyError, ValueError):
                return math.nan

        self.rows.append({
            't': cc.seconds(msg.header.stamp), 'x': p.x, 'y': p.y,
            'yaw': cc.yaw_of(msg.pose.pose.orientation),
            'gx': g.x if g else math.nan, 'gy': g.y if g else math.nan,
            'cross_follower': number('cross_track_m'),
            'heading_follower': number('heading_error_rad'),
            'steer_asked': number('steer_rad'), 'steer_ego': self.ego,
            'steer_measured': self.measured, 'map_gap': number('map_gap_m')})


def summary(rows):
    """Return the truth's side offset at each mark, and its RMS and worst after 10 m."""
    at = {}
    for m in MARKS:
        row = next((r for r in rows if r['x'] >= m), None)
        at[m] = row['y'] - LINE_Y if row else math.nan
    kept = [r['y'] - LINE_Y for r in rows if START_X + 10.0 < r['x'] < END_X - 5.0]
    rms = math.sqrt(sum(y * y for y in kept) / len(kept)) if kept else math.nan
    worst = max((abs(y) for y in kept), default=math.nan)
    return at, rms, worst


def mean(values):
    v = [x for x in values if not math.isnan(x)]
    return sum(v) / len(v) if v else math.nan


def hold(rec, speed, runs, out):
    """Drive the held line `runs` times; write each run's rows; return the summaries."""
    results = []
    for run in range(1, runs + 1):
        print(f'   {cc.place_car(rec, START_X, LINE_Y, 0.0)}', flush=True)
        rec.spin_for(3.0)
        for note in cc.ready(rec):
            print(f'   {note}', flush=True)
        rec.rows, rec.status = [], {}
        rec.start()
        goal = FollowPath.Goal()
        goal.path = straight_path(rec.get_clock().now().to_msg())
        sent = rec.follow.send_goal_async(goal)
        rec.wait(sent, 10.0)
        handle = sent.result()
        if handle is None or not handle.accepted:
            print('   the follower refused the path', flush=True)
            results.append(None)
            continue
        done = handle.get_result_async()
        rec.spin_for(30.0 + 2.0 * (END_X - START_X) / speed, done.done)
        rec.recording = False
        name = os.path.join(out, f'hold-{speed:g}-{run}.csv')
        with open(name, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rec.rows[0]) if rec.rows else ['t'])
            w.writeheader()
            w.writerows(rec.rows)
        at, rms, worst = summary(rec.rows)
        drive = [r for r in rec.rows if START_X + 10.0 < r['x'] < END_X - 5.0]
        bias = mean([r['steer_ego'] - r['steer_measured'] for r in drive])
        frame = mean([abs(r['cross_follower'] - (r['y'] - LINE_Y)) for r in drive])
        marks = ' '.join(f'{at[m]:+.2f}' for m in MARKS)
        print(f'   run {run}: y at x = -85..5: {marks}', flush=True)
        print(f'          rms {rms:.2f} m, worst {worst:.2f} m; ego - wheels {bias:+.4f} rad;'
              f' |follower cross - truth| {frame:.3f} m; {name}', flush=True)
        results.append((rms, worst))
    return results


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    parser.add_argument('--speed', type=float, default=3.0, help='m/s, sim_speed:= (3)')
    parser.add_argument('--runs', type=int, default=2)
    parser.add_argument('--tracker', default='mppi_lag')
    parser.add_argument('--launch', nargs='*', default=[], help='more name:=value')
    parser.add_argument('--out', default=os.path.join(ROOT, 'log', 'straight-hold'))
    args = parser.parse_args(argv)
    os.makedirs(args.out, exist_ok=True)
    command = ['ros2', 'launch', 'aav_bringup', 'sim.launch.py', 'graphics:=simple',
               'season:=none', 'world:=proving_ground', 'stack:=best',
               f'tracker:={args.tracker}', 'reversing:=false', f'start_x:={START_X:g}',
               f'sim_speed:={args.speed:g}'] + args.launch
    log_path = os.path.join(args.out, f'sim-{args.speed:g}.log')
    print(' '.join(command), flush=True)
    with open(log_path, 'w') as log:
        launch = subprocess.Popen(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                                  start_new_session=True)
        rclpy.init()
        rec = Holder()
        try:
            up = rec.spin_for(cc.UP_TIME, lambda: rec.last_truth is not None and rec.glob)
            if not (up and rec.spin_for(cc.UP_TIME, rec.follow.server_is_ready)):
                print(f'   it never came up: see {log_path}', flush=True)
                return 1
            rec.spin_for(cc.SETTLE)
            hold(rec, args.speed, args.runs, args.out)
        finally:
            rec.destroy_node()
            rclpy.shutdown()
            cc.stop(launch)
    return 0


if __name__ == '__main__':
    sys.exit(main())
