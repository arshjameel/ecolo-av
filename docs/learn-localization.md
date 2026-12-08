# Localization from zero

"Localization" means: **where is the car, which way is it facing, and how fast is it
going?** No one sensor answers that well. This page shows how our car mixes several
weak answers into one good one.

**You'll learn:**
- odometry, and why it drifts;
- what an IMU measures;
- fusion, and the idea behind a Kalman filter, with one tiny example in numbers;
- robot_localization, the stock package we use;
- the frames `map`, `odom` and `base_link` (REP-105), and TF;
- exactly what our two EKFs read, from their config files;
- how to look at all of it on your own computer.

[Maps and position](maps-and-position.md) has the big picture of the two EKFs
and the map. This page explains **why** it works.

[How the car knows its speed](learn-speed.md) builds on this page.

## 1. Odometry: counting your steps

**Odometry** = working out where you are from how you've moved.

```text
start ──► 1.0 m/s for 2 s, turning 0.1 rad/s ──► "I'm about 2 m ahead, a bit to the left"
```

| Our odometry source | Measures | Topic |
|---|---|---|
| Wheel speed (today: the hardware lead's Arduino, on CAN 0x200/0x201) | forward speed | `/vehicle/odom` |
| The steering angle (KEFC: the KTC-100 pot, through the Jrk) | turn rate = speed × tan(angle) ÷ wheelbase | `/vehicle/odom` |
| The IMU's gyro | turn rate | `/sensors/imu/data` |

### Why it drifts

Every small error is **added up** forever.

| Error | After 100 m |
|---|---|
| Wheel size off by 1 % (ours is a guess: 0.30 m) | 1 m too far or too short |
| Heading off by 1° | **1.7 m** to the side |
| Heading off by 5° | 8.7 m to the side |

Heading errors hurt most. That's why GPS is needed to stay true over a long drive.

## 2. The IMU

An **IMU** (inertial measurement unit) is a chip that feels motion.

| Part | Measures | Good | Bad |
|---|---|---|---|
| Gyro | turn rate (rad/s), on 3 axes | fast and smooth | a small bias: the heading creeps |
| Accelerometer | acceleration (m/s²), with gravity | shows tilt | noisy; twice-integrated it's useless for position |
| Magnetometer | the earth's magnetic field | an absolute heading | fooled by the motor and steel. **Not used by us yet** |

Ours: a Yahboom 10-axis IMU on USB. `imu_filter_madgwick` turns its raw data into a
relative orientation. The EKFs use only its **yaw rate**: how fast the car turns.

## 3. Fusion: two weak answers make one good one

| Source | Strong at | Weak at |
|---|---|---|
| Wheels + IMU | smooth, fast (50+ Hz), short-term | drift over long distances |
| GPS | never drifts | noisy, slow (1-5 Hz), can jump |

**Fusion** keeps the best of each: smooth from the wheels and IMU, true from GPS.

## 4. The Kalman filter, in one tiny example

A Kalman filter keeps two things for every number it tracks:
1. a **best guess**;
2. **how unsure** it is (the variance: the error squared).

It repeats two steps.

| Step | What happens | Uncertainty |
|---|---|---|
| **Predict** | move the guess with the odometry | grows |
| **Update** | a measurement arrives: move the guess toward it | shrinks |

### One dimension, in numbers

The car drives along a straight road. Position in metres.

**Before:** the wheels say **10.0 m**. After a long drive, they're unsure: variance
**4** (about ±2 m).

**A GPS fix arrives:** it says **12.0 m**, variance **1** (about ±1 m).

| Step | Sum | Result |
|---|---|---|
| How much to trust GPS: the **gain** K | 4 ÷ (4 + 1) | **0.8** |
| New guess | 10.0 + 0.8 × (12.0 − 10.0) | **11.6 m** |
| New variance | (1 − 0.8) × 4 | **0.8** (about ±0.9 m) |

- The answer sits **closer to GPS**, because GPS was less unsure.
- The new variance (0.8) is **smaller than either** (4 or 1). Two answers beat one.
- Then the car drives on: predict adds the movement, and the variance grows again
  until the next fix.

An **EKF** (extended Kalman filter) does the same with many numbers at once (x, y,
heading, speeds...), and handles turning, where the maths isn't a straight line.

## 5. robot_localization: the stock EKF

We don't write our own filter. `robot_localization` (version 3.8.3, Jazzy) gives us:

| Node | Job |
|---|---|
| `ekf_node` | the filter. We run it **twice**: `ekf_local` and `ekf_global` |
| `navsat_transform_node` | GPS degrees → map metres ([Learn: GPS](learn-gps.md)) |

Each input has a list of 15 true/false values: which parts of the message to use.

```text
x, y, z,   roll, pitch, yaw,   vx, vy, vz,   vroll, vpitch, vyaw,   ax, ay, az
```

## 6. Frames: map, odom, base_link (REP-105)

![Frames on our car, from above, and the TF tree](img/frames.svg)

| Frame | Is | Moves? | Set by |
|---|---|---|---|
| `map` | pinned to the earth at the datum. x east, y north | never | - |
| `odom` | where the car started today | can **hop** a little when GPS corrects it | `ekf_global` publishes `map → odom` |
| `base_link` | the car: on the ground, under the middle of the rear axle. x forward, y left | smoothly | `ekf_local` publishes `odom → base_link` |
| `imu_link`, `gps_link`, `radar_link`, `camera_*_link` | each sensor | fixed to the car | `robot_state_publisher`, from `vehicle.yaml` |

REP-105 is the ROS rule for these names. REP-103 sets the units and directions:
metres, radians, x forward, y left, z up.

### TF: the frame tree

**TF** is ROS's service for "where is frame A, seen from frame B, at time t?"

| Idea | Means |
|---|---|
| A tree | each frame has **one** parent. `map → odom → base_link → gps_link` |
| One publisher per link | two nodes publishing `odom → base_link` would fight. That's why `imu_filter_madgwick` has `publish_tf: false` |
| `/tf` | links that move (the EKFs), many times a second |
| `/tf_static` | links that never move (sensor mounts), sent once |
| Chaining | ask for `map → gps_link`; TF multiplies the links in between |

## 7. Our two EKFs: their real inputs

From `ros/localization/aav_localization/config/`. Both run at 30 Hz, in 2D
(`two_d_mode: true`: no height, roll or pitch).

| Input | What it gives | `ekf_local` uses | `ekf_global` uses |
|---|---|---|---|
| `/vehicle/odom` (the backend) | wheel speed, turn rate | vx, vy, vyaw | vx, vy, vyaw |
| `/sensors/imu/data` | the gyro | vyaw | vyaw |
| `/localization/gps/odom` (navsat_transform) | GPS as map x, y | - | **x, y** |
| `/localization/gps/heading` (gps_heading) | the heading, from the GPS receiver's velocity, while the car moves | - | **yaw** |

| | `ekf_local` | `ekf_global` |
|---|---|---|
| `world_frame` | `odom` | `map` |
| Publishes | `/localization/odom/local` | `/localization/odom/global` |
| TF | `odom → base_link` | `map → odom` |
| Used by | the path follower and local costmap | the planner and global costmap; navsat_transform |
| Starts at | (0, 0), sure of it | `start_x`, `start_y`, `start_yaw` from the launch file; unsure (yaw ±18°) |

Four choices worth knowing:

| Choice | Why |
|---|---|
| **vy = 0 is fused** | a car can't slide sideways. Telling the filter so keeps it honest |
| **The IMU gives the turn rate, never the heading** | no magnetometer, so the IMU's heading is only relative. The start heading comes from `start_yaw`; once the car moves, the GPS receiver's own velocity says which way it points (below) |
| **The heading trusts the turn rate** | yaw process noise 0.01, not the stock 0.06: the gyro and wheels give the turn rate well, so the heading follows them and GPS only nudges it. With 0.06 it wandered up to ±25° at walking pace (below) |
| **Each backend sets its own covariance** | the CAN spine works out the turn rate from the measured steering. Today's wheel sensors can't (no steering angle on the bus), so `spine_bridge role:=sensors` sends a huge covariance (1e3) for it, and the EKF ignores that part |

With `gps:=false`, `ekf_global` doesn't run, and a fixed `map → odom` (zero) stands in.

### How well it works

| Where | Result |
|---|---|
| Gazebo | both EKFs within 0.2 m, parked |
| Gazebo, driving (22 Oct) | the global EKF's heading, 3 min forward and back at 0.5-1 m/s: median 2.6° off, worst 14° (yaw noise 0.06: median 6.2-6.7°, worst 39-54°). From a start 29° wrong: right within 10 s. With a gyro biased 0.6°/s: median 3.8° |
| Gazebo, driving (25 Oct) | with the heading from the GPS velocity (below), 5 Hz GPS, 4 runs each: median **1.6-2.1°** off (was 2.2-2.8), 95 % of the time under 4.9-6.0° (was 7.2-9.1), worst 8.5-13.6° (was 11.4-27.1), forward and reversing alike |
| Gazebo, harder (25 Oct, 2 runs each) | a gyro biased 0.6°/s: median 1.5-1.9° (was 3.3-4.3). Started 30° wrong: under 5° after 5.4-6.1 s (was 7.8-10.0), 3 s of it parked |
| Ravensim, T6.3's test (7 Dec, 3 runs) | the global EKF's 2-D position RMSE 0.108-0.113 m against the truth (under 0.15 m); a replay twice: 0.109 m both times, 0.010 m apart; the contract check 0 failed ([below](#t63s-done-test-position-and-replay)) |
| Ravensim, gyro bias sweep (2 Dec, 35 runs) | biases 0, ±0.2, ±0.5, ±1.0 °/s, with GPS heading: median 1.57-1.69° forward, 1.85-1.98° reversing; 95 % under 4.96-5.53° ([below](#the-real-gyros-bias-t63)) |
| Bench | 0.03-0.3 m from the truth |
| The car | the EKFs never run on it yet. Its gyro's bias, measured offline from a drive (4 Dec): −0.077 °/s ([below](#the-real-gyros-bias-t63)) |

### Where the heading comes from (TODO 13)

One GPS antenna can't tell which way the car points while it stands still. Once it moves,
three things can:

```text
  GPS fixes, one after another      the receiver's own velocity      a compass
     •  •   •  • ─▶ (0.5 m noise:     ──▶ (Doppler: 0.05 m/s,          🧭 (the motors
     slow to settle)                   so 6° at 0.5 m/s, 3° at 1 m/s)  bend it)
```

The global EKF had only the first. **Now it has the second too**: `gps_heading`
(`aav_gps_heading_rs`) turns the receiver's velocity (`/sensors/gps/fix_velocity`, from
`ublox_gps`) into a heading on `/localization/gps/heading`:

| Step | What it does |
|---|---|
| 1 | direction of the velocity = where the antenna goes |
| 2 | reversing (the wheels say so): turn it round 180° |
| 3 | an antenna off the rear axle swings out in a turn: take that out (0 today: it's over the axle) |
| 4 | slower than 0.3 m/s, or the GPS's speed and the wheels' disagree by 0.3 m/s: say nothing |
| 5 | how sure: the velocity's noise across the travel ÷ the speed, plus 2° |

robot_localization can't do this alone: it turns a world-frame velocity into the car's
frame with its own heading, so a wrong heading never shows.

What we looked at (`pixi run tools/ros.sh --local python3 tools/heading_check.py`: Gazebo, 3.5 min forward and back at
0.5-1 m/s, against the truth):

| Option | Verdict |
|---|---|
| **(a) The GPS velocity's direction** | **kept**: every number better (table above). No stock package does it; ours is small: `gps_heading.py`, its sums in `course.py`, tested without ROS |
| (b) The magnetometer, through `imu_filter_madgwick` (`use_mag`) | not now: the Yahboom's `/sensors/imu/mag` is raw counts, not tesla; it needs a calibration away from steel, and the motors' current moves it while driving; Ottawa's declination is 12.5° W. Gazebo can't show the motors' effect, so a sim test would flatter it |
| (c) Lidar scan matching | not in our environment (no KISS-ICP, slam_toolbox, rf2o); a new dependency. It gives turn, not north: it helps the local EKF, not this |
| (d) Settings: `use_odometry_yaw`, `yaw_offset`, `differential` | no effect with a datum: `navsat_transform` only uses them to set the map frame, which the datum fixes. `differential` on GPS would throw away its position |

**The receiver's rate matters.** The car's receiver sends one fix a second from the
factory; Gazebo's sends five. At 1 fix a second (3 runs without, 2 with): median
2.2-3.1° (was 2.8-5.4), worst 10.1-16.9° (was 10.4-21.2). Five a second is a receiver
setting (u-center, once), for whoever sets it up (Q18).

**What's left**, beyond software. Built in software; the hardware lead decides:

| Upgrade | Heading | Standing still? |
|---|---|---|
| Today: one antenna, velocity + gyro | 1.6-2.1° median, worst ~14°, in Gazebo | no: the gyro carries it |
| RTK (the ZED-F9R can, with a base station or NTRIP) | position to 1-2 cm, so the fixes' own heading gets ~25 times better | no |
| Two antennas (a moving base, e.g. two ZED-F9P), 1 m apart | about 0.4° | **yes** |
| The ZED-F9R's own fusion (its built-in IMU, `publish.esf` in `ublox_gps.yaml`) | to measure: it needs a calibration drive | after calibrating |

Real GPS errors drift slowly, not fresh each fix as in Gazebo ([Learn: GPS](learn-gps.md)):
that hurts the heading from fixes more than the heading from velocity, so on the car the
gain should be at least as big. To check with the first drive's bag.

### T6.3's done-test: position and replay

**The test** ("Project Proposal Current", the team's Google Doc, section 9.7):
- **What:** validate both EKFs, navsat_transform, the localization topics and the TF chain on
  simulated sensors.
- **Done when:** the **2-D position RMSE is under 0.15 m** against the simulator's truth, and
  **replay gives the same result twice**.
- **Also:** the final interface check depends on T1.5 and T1.6.

RMSE of the worst of three runs is the test; the mean, median, p95 and max are reported
beside it. 🖥️ Every number here is simulated (Betsi, 7 Dec).

**How:**
- **Run:** `tools/heading_check.py`, unchanged: Ravensim's empty world, its 258 s walking-pace
  drive (forward, reversing, gentle turns, short stops), no gyro bias, GPS and EKF (no NDT).
- **Seeds:** `noise_seed` 1, 2, 3, one run each, each on its own ROS domain (`tools/ros.sh --local`).
- **Scored:** `/localization/odom/global` against `/vehicle/sim/truth`, both in `map`, from a
  `ros2 bag record` beside each run.

**Position:**
- **The drive:** the first to the last command, its stops included.
- **The whole recording:** the start-up included.

| Run | RMSE, drive | Mean | Median | p95 | Max | RMSE, whole |
|---|---:|---:|---:|---:|---:|---:|
| seed 1 | 0.108 m | 0.095 | 0.088 | 0.192 | 0.331 | 0.114 |
| seed 2 | 0.110 m | 0.096 | 0.089 | 0.198 | 0.294 | 0.110 |
| seed 3 | **0.113 m** | 0.099 | 0.090 | 0.209 | 0.347 | 0.117 |

**Worst run 0.113 m: under 0.15 m.** With the start-up included, the worst is 0.117 m.

**Replay twice:**
- **What:** seed 1's raw inputs (the odometry, the raw IMU, the GPS fix and velocity, its
  `/clock`), played twice into `replay.launch.py`.
- **`gps_heading`:** it had its inputs both times, and its 1,071 headings were identical to
  the bit.

| | RMSE against the truth, drive | whole |
|---|---:|---:|
| the live run | 0.108 m | 0.114 |
| replay A | 0.109 m | 0.114 |
| replay B | 0.109 m | 0.114 |

| Replay A against B | RMSE of the difference | Max | Bit-identical |
|---|---:|---:|---:|
| the drive | 0.010 m | 0.12 m | 0 % |
| the whole recording | 0.020 m | 1.13 m (start-up) | 1.2 % |

**The same aggregate RMSE, not bit-identical:**
- **The result:** both replays score the same RMSE (0.109 m), but their poses aren't the same
  to the bit (1.2 % match exactly).
- **Where they differ (what the data shows):** `gps_heading`'s output is identical, so the
  differences arise in the EKFs. They match a GPS fix showing up in one 30 Hz output cycle in
  one run and the next cycle in another, with the bag played at real speed.
- **Not proven:** robot_localization's internal timing wasn't logged, so this explanation is
  supported by the evidence, not measured.
- **The 1.13 m:** the first fix, 1.13 m of GPS noise from the parked car. The global EKF starts
  100 m unsure on purpose (`initial_estimate_covariance`), so every run takes that fix almost
  in full; replay A's output showed it one cycle earlier than B's.
- **Enough for T6.3.** T6.8 asks for more ("the same estimate within 0.03 m"): that passes as
  an RMSE, not as a maximum.

**The interface check** (`tools/check_graph.py --profile sim`, `pixi run check sim`'s command,
run on this computer only, against Ravensim's defaults):

| Check | Result |
|---|---|
| The contract | 0 failed, 86 ok. Every localization topic with the right type and publisher |
| Rates | both EKFs 30 Hz, `navsat_transform` 5 Hz, the IMU and the odometry 50 Hz, the GPS 5 Hz: within the contract's limits |
| TF | `map → odom → base_link` at 30 Hz; the sensors' static frames |
| The health check | OK |

**The contract's own gaps** (none fails the check):
- **`/sensors/gps/fix_velocity`:** listed as live only in `sim`, but `gps_heading` needs it in
  replay and on the car too.
- **`/tf` and `/tf_static`:** each has an idle publisher the contract doesn't list
  (`imu_filter_madgwick`, `navsat_transform`: their TF output is turned off).
- **Not fixed here:** `docs/interfaces.yaml` is unchanged; the fix is for the team to review.

**`navsat_transform`'s start-up error** ("Latitude 45.386d more than 20d from N pole"):
robot_localization 3.8.3 starts with UTM zone 0, which is GeographicLib's polar projection,
until the datum sets zone 18. One GPS fix that arrives in those few milliseconds fails, is
logged, and is dropped. That's upstream behaviour with our `wait_for_datum: true`; the
positions are right afterwards.

**Not covered:**
- faster driving and other worlds (the lot tour, 19 Nov: mean 0.10 m, worst 0.29 m);
- the `replay` profile's contract check;
- the local EKF's accuracy (T6.9, with GPS off).

**Rerun it:** the scripts, the bags and the reports are kept outside git (Betsi's
`aav-t6.3-results/rmse-2026-12-07/`, and the package `aav-t6.3-package-2026-12-07`, given
to the team for review). Its `rerun.sh` rebuilds every table here from the saved bags and
says "reproduced" when each matches. No production code and no EKF parameter changed.

**Status:** 🧪 100: done in simulation, pending the team's review (Betsi, 7 Dec). Not ✅:
nothing has run on the car.

### The real gyro's bias (T6.3)

A gyro reads a little wrong, all the time: its **bias**. Unchecked, the heading drifts by
the bias × time. The plan's last item for T6.3 was: does the real one's bias hurt the
global EKF? Two steps, by Betsi, 2-6 Dec.

> **Not T6.3's done-test:** that is position and replay ([next section](#t63s-done-test-position-and-replay)).
> The gyro work is supporting evidence.

**Every number below is marked:** 🖥️ simulated · 🚗 measured on the car (offline, from a
recording) · 💭 assumed.

#### Step 1 🖥️: the bias the simulator can take

`tools/heading_check.py` (unchanged), Ravensim at `51ff8bc2`, the global EKF with GPS
heading, against the truth. Biases 0, ±0.2, ±0.5, ±1.0 °/s on `sim_imu`'s `gyro_bias`;
`noise_seed` 1 three times, seeds 2 and 3 once: **35 runs**. A separate witness compared the
IMU with Ravensim's own: every run got exactly its bias.

| | Forward | Reversing |
|---|---|---|
| Median error, no bias | 1.58-1.60° | 1.91-1.94° |
| Median error, any bias to ±1 °/s | 1.57-1.69° | 1.85-1.98° |
| 95 % under (any bias) | 4.96-5.53° | 5.26-5.51° |
| Worst, one run | 9.9-22°: as bad at no bias (noise, not the bias) | 9-14° |

Between 0 and ±0.2 °/s the two can't be told apart (1.58 against 1.60°).

**What this covers, and only this:** the global EKF, with GPS heading at 5 Hz and wheel
odometry, at 0.2 m/s and faster, one route at walking pace, an empty world, in Ravensim.
**It doesn't cover:** the local EKF (not scored), driving without GPS (nothing corrects the
heading), parking (not scored), the real car (no wheel odometry, so no GPS heading: below).
It's not a breaking point either: the sweep stopped at ±1 °/s.

#### Step 2 🚗: the real gyro's bias, while moving

| The recording | |
|---|---|
| Bag | `2026-12-04-0126_full-route-2` (MCAP), 4 Dec, 01:26-01:49, 1,345 s, driven by RC |
| ESP32 log | `2026-12-04-0126_full-route-2.esp32.log`: its own clock runs 01:26:38-01:49:04, the bag's 01:26:36-01:49:01, so it's this drive. Asked for as `0124_full-route`: no such file in the Drive folder |
| SHA-256, zip | `daef143ea10445f674e5db5baeea199334caa49a9a0b34db5c02a2764c1a55ac` |
| SHA-256, the MCAP inside | `2504754301fb8bc1c1b864aad91d40ec1e2b42ed7b97fcaa15bb3dfd7b769a64` |
| SHA-256, ESP32 log | `0dfbcb772721b4d1aafed6261630eae49420802d66c93da5ff10d55eb8d6f0a5` |
| IMU | `/sensors/imu/data_raw`: 269,835 messages, 200.6 Hz, no gap over 11.3 ms |
| GPS | the new u-blox NEO-M9N, `/navpvt`: 13,449 at 10 Hz, every fix 3D |
| Not in it | wheel odometry, lidar |

**The reference doesn't use the IMU:** the GPS's course (its velocity's direction). The
older 25 March figure (+0.12 °/s) was against FAST-LIO's `/odometry`, which runs on the same
gyro: circular, so not used.

**Two methods:**

| | Short windows (the first look) | Long baselines (kept) |
|---|---|---|
| How | straight 10 s stretches: the mean gyro against the slope of the GPS course | the gyro added up between two good GPS headings 60-300 s apart, against the course change between them |
| Chosen by | speed ≥ 1 m/s, `headAcc` ≤ 8°, course range ≤ 12°, GPS turn rate ≤ 0.5 °/s, forward only | both ends: speed ≥ 1 m/s, `headAcc` ≤ 5°; the baselines don't overlap |
| Result | −0.087 °/s ± 0.10 (s.e.), 10 windows, spread 0.33 | **−0.077 °/s, ±0.02** (spread of 5 independent 60 s baselines) |
| Change the choices | the mean moves from +0.06 to −0.13 | stays −0.06 to −0.09: lag 0 or −80 ms, `headMot` or `atan2(velN, velE)`, 60-300 s, ends only where straight |
| The first look's −0.255 °/s (6 windows) | not reproduced: its six windows weren't listed | — |

**Why long baselines:** the GPS course is only good to a few degrees (`headAcc`: median 8°).
Over 10 s that's a turn-rate error of about 0.3 °/s, as big as the bias itself. Over 60 s
the same error is 5 times smaller, and the gyro's own noise averages out. The gyro's scale
error is fitted too: −0.1 to +0.3 %, so turns don't leak into the bias.

**The answer:** 🚗 **−0.077 °/s (−0.0013 rad/s), ±0.02 (1σ)**, one drive. The few
non-zero readings while stopped agree (−0.10 °/s). In Step 1 this lies between 0 and
−0.2 °/s, where the global EKF's heading didn't change (in those conditions only).

**What else the recording showed** 🚗:

| Check | Found |
|---|---|
| Clocks | IMU: stamped by the host on arrival. GPS: the GNSS time of the fix. Host − GNSS: 25 ms (21-32), drifting 5 ppm |
| IMU against GPS lag | best match at −80 ms, but hardly better than 0 (r 0.870 against 0.869): small, not pinned down. Long baselines don't care |
| The GPS velocity's ROS stamp | the NAV-PVT time it came from, exactly; its velocity is NAV-PVT's |
| Mounting | z up; pitched 1.16°, rolled 0.14° (a 0.02 % effect on yaw). Sign right |
| Stopped | the gyro reads exactly 0 (85 % of samples): the module's own still filter |
| Moving | no dead band: readings one step (0.061 °/s) from 0 are as common as any. So the bias does reach the EKF while driving |
| Noise while moving | 0.027 rad/s a sample at 200 Hz, vibration included. The driver's covariance says 0.0025; that number was never measured |
| Reversing | none in this drive |

**Assumed, not measured** 💭:

| Assumption | Why it matters |
|---|---|
| The bias stays the same through the drive, and from day to day | one recording, one power-up: T6.5 |
| The GPS course is the car's heading | true if the car doesn't slide (it went ≤ 2.1 m/s) and the antenna is over the rear axle: `vehicle.yaml` says so (23 Oct), not re-checked since the receiver was replaced |
| The receiver's `headAcc` is honest | the baselines' spread suggests it's cautious (closer to 1° than 8°) |
| The simulator's answer holds on the car | Ravensim's gyro differs: 50 Hz not 200, its bias stays when parked, and its GPS sends 5 Hz not 10 |

#### Still open

| What | Where |
|---|---|
| **No GPS heading on the car.** `gps_heading` returns without publishing until `/vehicle/odom` arrives, and wants the GPS's and the wheels' speeds to agree within 0.3 m/s. The car has no wheel odometry today | **T6.8 blocker** |
| The local EKF's heading with this bias | T6.9 |
| Driving without GPS: −0.077 °/s is about 4.6° a minute (arithmetic) | T6.9 |
| The bias over time, power-ups and temperature | T6.5 |
| The noise, measured properly (Allan variance), and the driver's covariance | T6.5 |

**Rerun it:** the scripts, the 35 runs' raw output and witness logs, and the reports are
kept outside git (Betsi's `aav-t6.3-results/`: `phase1-2026-12-02/`,
`dec04-real-gyro-bias/`, both in the package `aav-t6.3-package-2026-12-07`), with the bag
on the team Drive. Python with `mcap`,
`mcap-ros2-support` and numpy; nothing in the repo changed.

## 8. Next: matching the lidar to a map (NDT and ICP)

Built as a trial on 29 Oct (`aav_ndt`, research [pick 2](designs/2026-10-28_research-picks.md)). GPS gets the car to within a metre or two. To get to centimetres without RTK,
match what the lidar sees now against a map of the lot.

### NDT: blobs

**NDT** (Normal Distributions Transform) keeps a blob per square, not every point.

![NDT in four steps: the map, its blobs, a scan off by 1.4 m and 9°, and the scan slid onto the blobs](img/learn-ndt.png)

| Step | What happens |
|---|---|
| 1 | Drive the lot once and keep the lidar's points: the map |
| 2 | Cut the map into squares (cubes, in 3D). In each, keep only the points' centre and spread: a blob |
| 3 | A new scan arrives. Dead reckoning has drifted, so it lands in the wrong place |
| 4 | Slide and turn the scan until its points sit inside the blobs. That slide is the car's error |

Big squares first, then smaller: big ones see far, small ones are precise.

### ICP: nearest points

**ICP** (Iterative Closest Point) keeps every map point.

![ICP: pair each scan point with its nearest map point, move to close the pairs, repeat](img/learn-icp.png)

| Step | What happens |
|---|---|
| 1 | Pair each scan point with the nearest map point (the black lines) |
| 2 | Find the one slide and turn that closes the pairs best |
| 3 | Repeat. The pairs get better each time |

Look at the posts on the left: some pairs are wrong at first. ICP still gets there
because most pairs are right; start it too far off and it locks onto the wrong post.

### Which to use

| | NDT | ICP |
|---|---|---|
| The map holds | one blob per square: small | every point: big |
| Starting far off | copes better (big squares first) | needs a close start |
| Speed | fast, the same for any map | slower as the map grows |
| Used by | Autoware (`ndt_scan_matcher`) to find the car in a map | KISS-ICP, to **make** the map (scan after scan) |

So: **make** the map with KISS-ICP, **find** the car in it with NDT, and give that
pose to `ekf_global` beside GPS.

### Two ways the lidar can feed the EKFs

| | KISS-ICP into `ekf_local` (`kiss_ekf:=true`, a trial) | NDT into `ekf_global` (`ndt_ekf:=true`, a trial) |
|---|---|---|
| Needs a map? | **No**: each scan is matched to the last few | **Yes**: a saved map of the lot (`pixi run ndt-map drive` in the simulator) |
| What it says | how far the car moved since the last scan | where the car **is** on the map |
| Drifts? | yes, slowly, like the wheels (but it doesn't slip) | no: the map holds it |
| Fed as | a speed (`twist`), beside the wheels and the IMU | a position and heading (`pose`), beside the GPS |
| Its EKF | `ekf_local`: smooth, `odom → base_link` | `ekf_global`: `map → odom`, may jump |
| Good for | wheels that slip, or no wheel speed at all | holding the car where GPS can't (trees, buildings, no GPS) |

```
lidar ─► KISS-ICP ─► "moved 0.10 m, turned 1°" ─► ekf_local  (no map)
lidar ─► NDT + map ─► "at x 12.31, y 4.02, 87°" ─► ekf_global (needs the map)
```

The rule for each: odometry (how far I moved) goes to `ekf_local`; anything that says
where I am on the map goes to `ekf_global`. Results of NDT into `ekf_global`:
[trials](history/trials-log.md#ndt-into-the-global-ekf-30-oct).

Not Tesla's way: Tesla has no lidar. Its "occupancy network" turns camera images into
3D cubes, each marked filled or empty. That looks like NDT's squares, but it doesn't
match a scan to a map.

`pixi run python3 tools/ndt_demo.py` draws both pictures with real NDT and ICP (`tools/ndt_demo.py`,
numpy only). Each ends within about 2 cm.

From the lidar's points to cubes, the costmap and NDT, step by step:
[Learn: lidar](learn-lidar.md).

## Try it

| You want to see | Run |
|---|---|
| Start Ravensim, with both EKFs | `pixi run sim` |
| The frame tree, and who publishes each link | `pixi run tools/ros.sh ros2 run rqt_tf_tree rqt_tf_tree` |
| The car on the map, live | `pixi run tools/ros.sh ros2 run tf2_ros tf2_echo map base_link` |
| The GPS correction alone | `pixi run tools/ros.sh ros2 run tf2_ros tf2_echo map odom` |
| The local estimate | `pixi run tools/ros.sh ros2 topic echo --once /localization/odom/local` |
| Every setting the filter really uses | `pixi run tools/ros.sh ros2 param dump /ekf_global` |
| Drive, then watch the numbers change | `pixi run keyboard --sim` |

Drive in a circle with the keyboard, and watch `tf2_echo map odom`: it stays small.
That's the GPS soaking up the drift.

## Where this lives in the code

| What | Where |
|---|---|
| The EKFs' settings | `ros/localization/aav_localization/config/ekf_local.yaml`, `ekf_global.yaml` |
| GPS to metres | `ros/localization/aav_localization/config/navsat.yaml` |
| How they start, and topic names | `ros/localization/aav_localization/launch/localization.launch.py` |
| The IMU filter | `ros/sources/aav_sensors/config/imu_filter.yaml` |
| The heading from the GPS velocity | `ros/localization/aav_gps_heading_rs` (`gps-heading-core`: the sums, no ROS) |
| Measure the heading in Ravensim | `pixi run tools/ros.sh --local python3 tools/heading_check.py` (`tools/heading_check.py`) |
| Sensor positions on the car | `ros/bringup/aav_description/config/vehicle.yaml` |
| Wheel speed into `/vehicle/odom` | `aav_spine/spine_bridge.py`, `aav_legacy` `encoder_udp.py`, `aav_sim_models/sim_adapter.py` |
| Why the EKFs meet in TF, not on a topic | [Topic areas](naming.md) |
| Frames in the contract | `docs/interfaces.yaml`, `frames:` |
