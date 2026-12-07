# Car measurements and the URDF

The car's measurements live in one file, `ros/bringup/aav_description/config/vehicle.yaml`. Every
other part reads them from there, so a number only ever changes in one place.

| Who reads it | What it takes |
|---|---|
| `urdf/aav.urdf.xacro`, then `robot_state_publisher`, then `/tf_static` | body, wheels, and every sensor's mount (the frames) |
| `aav_ego` (ego.launch.py) | wheelbase, steering limit, reverse speed; and its body: mass, track, centre of mass, tyre grip, the throttle's and brake's accelerations |
| `aav_spine` (spine.launch.py) | wheelbase, track |
| `aav_legacy` (legacy.launch.py) | wheel diameter, encoder counts per revolution |
| `aav_navigation` (navigation.launch.py) | footprint (both costmaps), minimum turning radius (SmacPlannerHybrid), reverse speed |
| `aav_turtlesim`, `aav_sim_models`, `aav_simulator` | wheelbase, and in Ravensim the whole model |
| `aav_drive_to_point`, `carla_adapter` | `actuators.max_brake`; `actuators.max_accel` |
| `firmware/spine` (`spine-core`) | **copies** of `max_steering_angle` and `max_reverse_speed` (it can't read the file). Change both together: `test_vehicle.py` checks they match |

`aav_description/aav_description/vehicle.py` does the derived maths: turning radius =
wheelbase / tan(max steering angle), and the footprint polygon from the body. Its tests
(`ros/bringup/aav_description/test/test_vehicle.py`) run without ROS.

## What is measured, and what is still a guess

Checked against `vehicle.yaml` on 5 Dec (T5.5 v1). The audit's tape measurements are from
PR #18 (1 Nov); the rest are from 5 Dec: a tape, a spirit level and the 4 Dec drive. The
file tags every number: `MEASURED <date>`, `UNMEASURED (T5.5 v2)` (the old guess, kept so
the stack still runs) or `OLD (T5.5 v2)` (measured, but the car has changed since).

**Measured (18):**

| Value | In the file | How |
|---|---|---|
| `wheelbase` | 1.561 m | tape, 1 Nov |
| `track` | 0.75 m | the average of front 0.650 m and rear 0.850 m, 1 Nov |
| `wheel_diameter` | 0.455 m | tape round the tyre, 142.9 cm / pi, 5 Dec (was 0.36) |
| `wheel_width` | 0.091 m | tape, 3.6 in, 5 Dec |
| `body` | 2.121 x 1.015 x 1.72 m, overhang 0.40 m | tape, 5 Dec. The height is to the top of the lidar, the highest point (the roof is about 1.33 m). The overhang is 17 cm behind the rear tyre + its radius |
| `imu_link` xyz, rpy | 0.49, 0.00, 1.44 m; 0.012, 0.033, 0 rad | xyz 1 Nov; rpy as the lidar's: they share the top disc |
| `lidar_link` xyz, rpy | 0.49, 0.00, 1.52 m; 0.012, 0.033, 0 rad | xyz 1 Nov; pitch 1.9 deg nose down (spirit level, 5 Dec), roll 0.7 deg (the IMU, parked) |
| `gps_link` xyz, rpy | 0.00, 0.00, 1.40 m; 0 | z 1 Nov; one antenna is a point, so its rotation isn't used |
| `radar_link` xyz | 1.74, 0.00, 0.755 m | tape, 5 Dec: 4-5 cm behind the front of the front tyres |
| `camera_left_link`, `camera_right_link` xyz | 0.91, +/-0.235, 1.50 m | tape, 5 Dec: 81 cm behind the bumper, 18.5 in apart |
| `camera_rear_link` xyz | -0.40, 0.017, 1.03 m | tape, 5 Dec: at the rear bumper |
| ground clearance | 0.220 m, a comment only | tape, 1 Nov; nothing reads it |

**Old (3):** `max_steering_angle`, `steer_offset`, `steer_rate`. The 4 Dec drive and a
27 Nov video measured them, but issue #68's stopgap (5 Dec) changed the steering Jrk and
the tie rod. The file keeps the guesses and the old readings in its comments.

**Unmeasured (25):** `max_reverse_speed`, `mass`, `free_wheel_mass`, `centre_of_mass`,
`tyre_grip`, `encoder_counts_per_rev`, `speed_wheels`; every other number under
`actuators:` (tests 3.10-3.12, 4.1-4.5); every number under `brake:` (car day A7, rows
6-8); the radar's and the three cameras' `rpy`.

Measure the car, replace the number and tag it `MEASURED <date>`.

`test_vehicle.py` reads the tags (`vehicle.measurement_tags`). Until T5.5 v2 is done it
only warns, listing every value with no tag and every one still `UNMEASURED` or `OLD`;
set `T5_5_V2_DONE = True` there once v2 is done, and each one fails the test.

## The frames

REP-103 and REP-105 conventions:
- metres and radians;
- x forward, y left, z up;
- angles positive counter-clockwise, so a positive steering angle turns left.

| Frame | Where |
|---|---|
| `base_link` | On the ground, under the centre of the rear axle. Everything is measured from here. |
| `chassis` | The body box, from `body.length/width/height` and `rear_overhang` |
| `imu_link`, `gps_link`, `radar_link`, `camera_left_link`, `camera_right_link`, `camera_rear_link`, `lidar_link` | `sensors.<name>.xyz` (m) and `rpy` (rad), relative to `base_link` |
| `*_steering_joint`, `*_wheel_joint` | Front wheels steer about z; all wheels spin about y |

Why it matters:
- `navsat_transform` uses `base_link -> gps_link` to remove the antenna offset from every
  GPS fix, so measure the antenna itself, not the receiver box. It is mounted over the rear
  axle (Ben, 23 Oct), which is best: a heading error can't move the GPS position, and
  reversing keeps its heading ([Learn: GPS](learn-gps.md#mount-the-antenna-over-the-rear-axle)).
- The EKFs use `imu_link` to rotate IMU readings into the car's frame. If the IMU is
  mounted turned or upside down, its `rpy` must say so, or yaw comes out backwards.

## How to measure

The tape-measure route, step by step, with pictures: [the measuring map](measure-the-car.md#the-measuring-map)
(`pixi run python3 tools/measure_map.py`; `--readings` turns chained readings into these numbers).

1. Park on level ground with the wheels straight.
2. Mark `base_link`: plumb down from the centre of the rear axle and chalk the spot.
3. Measure each item with a tape:
   - **wheelbase:** rear axle centre to front axle centre;
   - **track:** left wheel centre to right wheel centre;
   - **wheel diameter:** across the tyre, loaded;
   - **body:** bumper to bumper, side to side, ground to the top, and the rear overhang
     behind the rear axle;
   - **each sensor:** x forward and y left of the chalk mark, z up from the ground.
4. **Steering limit:** turn to full lock and measure the angle of the inside and outside
   front wheels. The value in the file is the "virtual" centre wheel. A good
   approximation is atan(wheelbase / R), where R is the turning radius to the middle of
   the rear axle. Measure R by driving a full circle at full lock at walking pace.
5. **Mass and centre of mass:** four bathroom scales, then the rear lifted
   (measure-the-car.md, M7 and M7b). See "Weight and balance" below.

## Weight and balance

Ego knows the car's weight (`aav_ego/dynamics.py`). Most of it is guessed today.

| `vehicle.yaml` | Today | Measured by |
|---|---|---|
| `mass` | 181 kg (Ben: about 400 lb) | M7: the four scales added up |
| `centre_of_mass.x` | 0.70 m ahead of the rear axle (a guess) | M7: wheelbase × front ÷ total |
| `centre_of_mass.height` | 0.55 m (a guess) | M7b: the rear lifted, the front weighed again |
| `tyre_grip` | 0.7 g (dry asphalt: 0.7-0.9) | test 4.3: full brake; if the wheels skid, the deceleration in g |
| `actuators.max_accel`, `max_brake` | 1.5 and 3.0 m/s², empty | tests 4.1 and 4.3; 4.9 and 4.10 again with a person aboard |

What ego does with them:

| The load (people, cargo) changes | The load doesn't change |
|---|---|
| how hard the car can speed up: the same motor, more mass | how fast it may take a turn: sliding and tipping don't depend on the mass |
| how hard it can brake, so how far it needs to stop | |
| the energy in a crash: ½ m v² | |

- **Speeding up:** ego never asks for more than the motor can give the loaded car:
  `max_accel × mass ÷ (mass + payload)`.
- **Turns:** ego slows the car so the sideways acceleration stays under 2 m/s², or under
  half of what slides or tips the car if that is lower. It keeps the turn the driver asked
  for and lowers the speed, so the car stays on its path. At full lock (2.86 m) that is
  2.4 m/s: it only matters above the car's 1 m/s, so today in the simulator. Checked in
  Gazebo (22 Oct, `sim_speed:=3`): asked 3 m/s at full lock, ego allowed 2.40 m/s and the
  car held 2.37-2.43 m/s, 1.9-2.0 m/s² sideways.
- **Braking:** never softened. If the load means the brakes can't stop the car as fast as
  ego plans (`max_deceleration`), ego warns at start-up and when the payload changes.
- **Payload** is a parameter (ego.yaml, 0 kg): `ros2 param set /ego payload 80` when
  someone gets in.

Tipping matters on this car: a 75 cm track (the average; 65 cm at the front) is narrow for a 1.5 m tall car. The car tips
when the sideways acceleration reaches g × (track ÷ 2) ÷ (height of the centre of mass):
6.7 m/s² at 0.55 m high, but 3.7 m/s² at 1 m. Ego keeps to half of that.

From M7 and M7b (any unit, as long as all four are the same):

```python
from aav_description import vehicle
v = vehicle.load()['vehicle']
x, height = vehicle.centre_of_mass(v, front=FL + FR, rear=RL + RR,
                                   front_lifted=FL2 + FR2, lift=0.25)   # lift in m
```

## Look at it

You need Jazzy installed and the workspace built: see [Your first day](first-day.md).

```bash
ros2 launch aav_description view.launch.py
```

The developer window's CAR tab (`pixi run dev-window`) shows the car and every sensor frame (red x forward, green y left, blue
z up). Each sensor is an orange box. A slider window moves the steering and wheel joints.

The shapes are only for looking at, and every size comes from `vehicle.yaml`: a red tub
over the wheels, a cabin with a white roof and a seat, a bumper and headlights at the
front, and a white mark on each wheel so you can see it turn. The simulator and the planner use only
the collision shapes: the body's outline between the bumpers, and the four wheels.

![The car model in Gazebo (before 16 Nov)](img/gazebo-car.png)

After editing `vehicle.yaml`, rebuild and relaunch:

```bash
colcon build --packages-select aav_description --symlink-install
```

With `--symlink-install`, later edits to `vehicle.yaml` only need a relaunch.

Two other ways to inspect the model:
- Print the generated URDF: `xacro ros/bringup/aav_description/urdf/aav.urdf.xacro`.
- Draw the frame tree as a diagram: `ros2 run rqt_tf_tree rqt_tf_tree`.

## In Ravensim

Ravensim (`aav_simulator`, [its page](own-simulator.md)) builds the simulated car from the
same `vehicle.yaml`: the wheelbase, the steering's full lock, the outline it hits things
with, and where each sensor sits. So the simulated car turns like the real one. It
publishes its own odometry on `/vehicle/sim/odom`, but no TF: `robot_localization` owns
`odom -> base_link`, exactly as on the car.

Until 16 Nov Gazebo did this job, with `aav.gazebo.xacro` adding its Ackermann steering,
IMU and NavSat plugins ([Gazebo, as it was](history/gazebo-as-it-was.md)).
