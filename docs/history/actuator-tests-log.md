# actuator-tests: the log

Sections moved out of [actuator-tests.md](../actuator-tests.md) to keep it short; word for word.

## Moved from actuator-tests.md on 2 Dec

### Tested, 29 Oct

| Where | Result |
|---|---|
| Gazebo, empty world (`--sim --skip camera radar battery`) | every drive and sensor line PASS: 0.34 m/s held for 0.30, still 0.5 s after the brake, steering +0.50 / -0.50 / 0.000 rad, IMU 0.25 vs wheels 0.25 m/s, Doppler 0.36 vs 0.34. Lidar FAIL: the empty world has none (name it with `--skip lidar`) |
| Bench (`--bench`), spine armed | every sensor line PASS (IMU 50 Hz, \|a\| 9.78; GPS 5 Hz; camera 640x360 10 Hz; battery 50.9 V). The drive stopped itself: the front wheels read 0 for over 2 s of a slow start (8 Hall clicks a turn), so the "speed nobody sees" stop, then at 2 s, fired; now 4 s. The run again at 4 s: not yet done |
| `--no-drive`, the real car | untested: no car |

#### Why it fails (23 Nov)

Ben, 23 Nov: "Fix the speed loop". Looked there first. Nothing was changed: the fix that
exists is the real car's firmware, and already has a decision (25 Oct, TODO 27).

| | |
|---|---|
| Which loop | the simulated car runs the spine's `default` profile (`car_model.py` `SpeedLoop`, the same code as `spine-core`, line for line) |
| Cause 1 | that profile's **known overshoot** ([the speed loop's profile](../actuator-tests.md#the-speed-loops-profile-todo-27)): its integral fills during ego's 1 m/s² ramp and empties slowly. The speed is still climbing when the test drops its command |
| Cause 2 | the rule compares the speed with **1 s before**. The tests drop the command 1.0 s (`speed-up`, `throttle-map`) or 1.5 s (`brake`) after 95 % of the speed. So the rise it sees happened **during the hold**, while the command was still up |
| After the command fell | the speed rose **0.003 m/s** (3.034 to 3.037: the throttle's 0.1 s lag), then fell. The loop cuts the throttle at once and brakes |

Measured in Ravensim (23 Nov, Ben's MacBook, `world:=empty nav:=false sim_speed:=3`):

| Test, command | `default`: speed when the command drops | Result | `smooth`: speed then | Result | `firm` |
|---|---|---|---|---|---|
| `speed-up` 3 m/s | 3.03 | **stopped by the rule** | 2.89 | ran to the end | ran to the end |
| `brake` 1 m/s | 1.11 | ran | 0.97 | ran | ran |
| `brake` 2 m/s | 2.20 | **stopped by the rule** | 1.94 | ran | ran |
| `brake` 3 m/s | not reached | | 2.90 | ran | ran |
| `throttle-map` 0.75 m/s | 0.80 | ran | 0.72 | ran | ran |
| `throttle-map` 1.5 m/s | 1.60 | **stopped by the rule** | 1.44 | ran | ran |
| `throttle-map` 2.25, 3 m/s | not reached | | 2.17, 2.89 | ran | ran |
| `car-test --lot --sim` | | **FAIL** at step 4.1 (its own simulator) | | **PASS**, 6 of 6 (`--attach` to `pixi run sim ... speed_loop:=smooth`) | not run |

The stops are no slower: from 2 m/s, `default` on the car model 2.10 s; `smooth` 2.14 s in
Ravensim (the same brake); `firm` 1.22 s.

!!! note "`smooth` is not a full cure"
    On the car model alone, a quick loop with 1 % overshoot still trips the rule in
    `speed-up` at 2 and 3 m/s: from 95 % to 100 % of 3 m/s is 0.15 m/s, inside the rule's
    second. `smooth` passes because it is slow at the end: 2.89 m/s when the command drops.

| Choice | Changes | Cost |
|---|---|---|
| (a) hold the top speed longer than the rule's 1 s before slowing | the tests' procedure (the hallway passes hold 2.5 s) | longer runs: more room in the lot |
| (b) the lot's twin runs `speed_loop:=smooth` | the simulator's car only | the twin no longer tests the loop the car's spine runs |
| (c) `smooth` becomes the spine's default | **the real car's firmware**, every model of it, the shared vectors | decided 25 Oct to wait for the stands (TODO 27) |

### Tested, 19 Nov (Ravensim only, the car on the ground)

`pixi run car-test --stands --sim --no-manual`, Ben's MacBook, its own Ravensim (road world,
domain 110), about 7 minutes:

| Step | Result |
|---|---|
| 1-2 preflight, sensors | PASS (Ravensim has no battery: skipped, and said) |
| 3a-c steering | PASS: lines for `max_steering_angle`, `steer_offset`, `steer_lag`, `steer_rate`, `steer_deadband` |
| 4 wheel-steps | PASS: 0.10 → 0.09, 0.20 → 0.21, 0.30 → 0.31, 0.15 → 0.23 m/s |
| 5a heartbeat | PASS: still 0.50 s after the output mux paused |
| 5b-d GPS, IMU, camera | PASS: the watchdog named each 2.11, 0.57, 1.09 s after its last message; still 0.41-0.45 s after its word |
| 5e lidar (since 19 Nov, TODO 246) | PASS: the watchdog named it 1.12 s after its last cloud (limit 2 s); still 0.45 s after its word |
| 5f-g Pi, cable | SKIPPED: not in Ravensim |
| 5h e-stop | PASS: still 0.67 s after it |

### Tested, 22 Nov (Ravensim, the car on jacks)

`pixi run car-test --stands --sim --no-manual`, Ben's MacBook, its own Ravensim started
`on_stands:=true` (road world, domain 88): **12 PASS, 2 SKIPPED** (a Pi's link, a cable).

| Step | Result |
|---|---|
| before | Ravensim said "the car is on stands already" |
| 1 preflight | PASS. stands: IMU still (its speed change 0.07 m/s, the wheels' 0.29); stands: GPS still (Doppler's median 0.06 m/s of 562 readings, the largest 0.13) |
| 3a-c steering | PASS: the same `vehicle.yaml` lines as on the ground |
| 4 wheel-steps | PASS: 0.10 → 0.11, 0.20 → 0.20, 0.30 → 0.30, 0.15 → 0.22 m/s |
| 5a heartbeat | PASS: still 0.33 s after the output mux paused |
| 5b-e GPS, IMU, camera, lidar | PASS: named 2.06, 0.53, 0.87, 1.10 s after the last message |
| 5h e-stop | PASS: still 0.50 s after it |
| after | Ravensim said "the car is now on the ground" |

| What the run on jacks showed | Means |
|---|---|
| Run 1: "stands: GPS still" FAILED on a still car (Doppler at most 0.13 m/s) | the mark was the largest reading; now the median |
| Run 2: the live IMU watch stopped a still car (0.16 m/s in 2 s) | noise: about one run in three at Ravensim's 0.2 m/s²; the mark now allows for the IMU's own noise |
| Every watchdog line starts `odom DISAGREE` (wheels 0.24 m/s, GPS 0.02) | right on stands, and latched: on the car too, `pixi run clear watchdog` after |
| The watchdog also says `camera FROZEN` while the wheels turn | Ravensim's pictures have no noise, so a still car's are identical; a real camera's are not. **Step 5d passes on that word here, so on jacks it does not prove a lost camera is caught** (TODO 274) |

Nothing here has run on the real car: "as on the car" above is what the design says, not
a measurement.

The first runs (19 Nov) found: Ravensim's cameras build on first use (the runner now waits for the
camera), and the watchdog writes `STOP: gps STALE (...)`, not `STOP - ...` as the contract
said (fixed there). **On the car: untested.**

### Proven in Gazebo (15 Oct)

`world:=empty`, `sim_speed:=3`, `vehicle.yaml`'s guessed numbers in the actuator model.
The script should give them back:

| Number | `vehicle.yaml` | Measured | Test |
|---|---|---|---|
| `max_accel` | 1.5 m/s² | 1.496 | `speed-up`; 1.495 in `throttle-map` |
| `throttle_lag` | 0.1 s | 0.100 | `speed-up` |
| `throttle_deadband` | 0 | 0.113 ⚠️ | `throttle-map`: Gazebo's car starts rolling about 0.3 s after the model does |
| `drag` | 0.1 /s | 0.100 | `coast` |
| `max_brake` | 3.0 m/s² | 3.045 | `brake` |
| `brake_lag` | 0.2 s | 0.200 | `brake` |
| `steer_rate` | 0.8 rad/s | 0.817 | `steer-rate` |
| `steer_lag` | 0.1 s | 0.105 | `steer-rate` |
| `steer_offset` | 0 | 0.000 | `steer-centre`, `steer-sweep`, `straight` |
| `steer_deadband` | 0.005 rad | 0.005 | `steer-centre` |
| `max_steering_angle` | 0.5 rad | 0.495 | `steer-sweep` (the deadband leaves 0.005 short) |
| real angle, full-lock circle | 0.5 rad | 0.484 (was 0.433) | `circles`: fixed 15 Oct (below) |
| real angle at 0.2 / 0.35 rad | 0.2 / 0.35 | 0.196 / 0.341 | `circles`: yaw rate, odometry circle and GPS circle agree within 1% |

Other figures from the same runs: 0 → 3 m/s in 6.2 s; IMU and wheel-speed g agree
(0.054 vs 0.056 g mean); stopping from 1.1 / 2.2 / 3.1 m/s took 1.05 / 2.57 / 4.46 m;
drift over 10 m was 0.06 m; the full-lock circle was 6.8 m across, not 5.75 (6.0 m since the fix below).

!!! success "Fixed: Gazebo's car now reaches full lock (S3, 15 Oct)"
    Told 0.5 rad, the car turned as if 0.433. The cause was Gazebo's Ackermann system
    (gz-sim 8): it turns `steering_limit` into a smallest circle, wheelbase ÷ sin(limit),
    so a limit of 0.5 stopped the middle wheel at 0.447. Tyre slip (about 3%) took the
    rest. Now `vehicle.gazebo_steering_limit` gives Gazebo 0.578, worked out from
    `max_steering_angle`. `vehicle.yaml` and the real car's meaning don't change.

    | `circles --sim`, 1 m/s | Before | After |
    |---|---|---|
    | full lock, left / right | 0.433 | 0.485 / 0.484 rad (3% short) |
    | 0.35 rad, left / right | 0.339 | 0.342 / 0.341 |
    | 0.2 rad, left / right | 0.194 | 0.197 / 0.196 |
    | circle across, full lock | 6.8 m | 5.93-5.98 m |
    | Gazebo's wheels at full lock, inside / outside | 0.498 / 0.405 (worked out) | 0.563 / 0.449 (Ackermann: 0.563 / 0.449) |

    The wheels now point exactly where Ackermann says. The last 3% is the tyres
    sliding sideways, at every angle: the real car will slide too, and `circles` on the
    car measures it. `steer-sweep --sim` still reads 0.495 (the deadband).

!!! note "Gazebo's IMU"
    Gazebo's own IMU never felt the car speed up or brake (0.00 m/s² while speeding up at
    0.6). `sim_imu` now gives it the car's acceleration ([Simulation](../simulation.md)).

#### Checked in Gazebo and against a pretend real car (15 Oct)

| What was done | What happened |
|---|---|
| Ctrl-C during `speed-up`, at about 1.5 m/s | "STOPPING: Ctrl-C"; stood still, exited in 3.2 s |
| `/safety/estop` true during `speed-up` | "STOPPING: /safety/estop is true"; stood still |
| The keyboard slot sends zeros during `straight` | "someone else is driving"; stood still |
| Gazebo, without `--sim` | refused: add `--sim` |
| A pretend REAL announcer, no keyboard attached | checklist printed, then refused |
| ... a stage-3 test without `--stands` | refused |
| ... `--sim`; `--max-speed 1.5` | refused; refused |
| ... typed "yes" | "Cancelled: nothing moved" |
| ... typed "speed-up", but no car | refused: no `/vehicle/odom` |
