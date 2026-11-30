# Weak points, 30 Nov: every area scored once

Ben, 29 Nov: "test stuff and test all the algorithms. lets start figuring out our weak
points if we have any?"

Scores, not gates (Ben, 19 Nov): a weak score is a finding, not a failure.
**No default was changed.** Research code (Ben's MASc) is scored apart, at the end, and
is not counted in the capstone's weak points.

## The five weakest links tonight, ranked

| # | Weak link | The number | Sim or car? | Smallest next step |
|---|---|---|---|---|
| 1 | **The stop at B on the real car is unmeasured.** In the sim the point driver stops 0.03-0.20 m from B (18 of 18 drives). But the sim's GPS is 0.5 m of white noise with no bias; the car's is 1-3 m, no RTK; and today's car coasts in `open` | sim: 0.03-0.20 m; car: none | **car** | car-day test 4.3 (5 stops from 1 m/s) and 10 point drives to a tape mark (TODO 316) |
| 2 | **The speed loop overshoots and settles slowly.** Every 1 m/s drive tops out at 1.14 m/s; the speed steps overshoot 10-16 % and take 11-13 s to come within 5 %; the watchdog said "speed OVER" 3 times in 5 min of driving | +14 % at 1 m/s | sim first, then car | score `speed_loop:=smooth` against `default` on the speed steps and rung 3 (TODO 308, 317) |
| 3 | **The heading when the car sets off.** The GPS-only global EKF (the champion) had the heading 8-17° wrong (leg 1, 2 runs) just after setting off, on the campus; in the lot the follower saw map -> odom turn 11-34° at once, 5 times in 5 min. With NDT: 1-2° | 17° worst | sim, then car (worse GPS) | hold the global heading until the car has moved a few metres, or take the IMU's turn (TODO 318) |
| 4 | ✅ **Fixed 30 Nov** ([how](kerbs.md#a-held-car-backs-up-and-looks-30-nov-todo-319): back up 4.86 m and look; `--kerb` 2 of 2). **Something that goes away keeps holding the car.** A 0.3 m kerb: the car stops 1.2-1.3 m before it (good), but once the kerb is gone it never moves again (2 of 2: 140 s of "no progress", the goal aborted). The post beside the bumper faded to 84 of 100 in the local costmap | 2 of 2 stuck | sim | let a kerb seen while standing expire as the rest do; "a held car always gets out" (TODO 319) |
| 5 | **The whole global costmap every second, twice.** On the campus with the champion costmap (no chunks): 41 MB a second on `/global` and 41 MB on `/global_raw`, 82 MB/s; the costmap node 30 % of a core, 480 MB | 82 MB/s | sim | send the whole map once, then updates; or make the chunks (ours' pick) the champion (TODO 320) |

What is fine (no weak point found): every sensor fault and lock fires; the car reverses
when it must; the lane is kept within 0.07-0.10 m; no topic was late; the people rung
passed three times last night.

```text
 sensors ─► localization ─► perception ─► behaviour ─► planning ─► control ─► actuators
   ok        (3) heading     (4) memory      ok          ok        (2) speed     (1) car
                             (5) costmap size                       loop          brake, GPS
```

## How it ran

| | |
|---|---|
| Where | Ben's MacBook (M4 Max), Ravensim headless, one simulator at a time, ROS domain 223, `quiet_machine.py` before each run |
| When | 30 Nov, 00:29 to about 02:30, branch `weak-points` (from `night-29nov`, 2d13d9d6) |
| Logs | `~/aav-tests/2026-11-30-weak-points/` (one log a run; the league runs in `cc/`) |
| Stack | `sim-check`: the sim's default (`stack:=ours`). `measure controllers`: `stack:=best` (the champions), as the league runs it |
| Not redone | the followers, straight lines, keep-the-line and the goal snap: [League scores, 29 Nov](league-results-2026-11-29.md) |

## 1. Every algorithm, and what scores it

| Level | Champion | Challengers | Scored by | Tonight |
|---|---|---|---|---|
| pose | `ekf` | `ndt_ekf`, `kiss_ekf`, `ekf_lane` (ours'), `kinematic_ekf`; AMCL (`amcl:=`, the lot only) | `measure controllers` (`--ndt-ekf`, `--kiss-ekf`, `--amcl`) | ekf, ekf_lane, ndt_ekf on the campus |
| costmap | `ours` | `ours_chunks`, `ours_all_chunks` (ours') | `sim-check` obstacle cases, `measure bandwidth` | the whole map, bandwidth |
| navigator | `ours` | - | every drive | - |
| path | `lattice_rs` | `lattice_rs_smooth`, `hybrid_rs`, `lattice_rs_strong`, `lane` (ours'), `lane_lanelet2`, `lane_jerk`, `diffusion` | `measure controllers --planners`; `lane_score.py` | lattice, hybrid, smooth, diffusion_rs (lot, box); lattice, hybrid (campus); lane (University Drive) |
| steer | `mppi_lag` | `mppi_lag_calm`, `mppi_lag_1k` (ours'), `mppi_lag_smooth`, `mpc_lag`, `mpc_lag_rs`, `mpc` | `measure controllers --trackers`; `straight_metrics.py` | cited: [29 Nov](league-results-2026-11-29.md) |
| smoother | `ours` | - | every drive | - |
| lanes | `off` | `ramp`, `camera`, `both` | `lane_score.py` | cited: [20 Nov](league-results-2026-11-20.md) |
| behaviour | `off` | `on` (ours'), `on_per_kind` | `sim-check --movers`, `--people` (rung 7) | cited: rung 7 and movers, 29 Nov |
| kerbs | `off` | `on` (ours'), `patchwork` | `sim-check --kerb` | `on` |
| point driver | `aav_drive_to_point_rs` | - | `sim-check --drive-to-point`, `measure atob` | 2 runs |
| speed loop | `default` | `smooth`, `lqi`, `firm` | `sim-check --speed-steps`, rung 3 | `default` |
| safety locks | watchdog, geofence, e-stop, stop zone, heartbeat | - | `sim-check --faults`, `--actuator-faults`, `car-test --stands --sim`, `bench-check --geofence` | all |
| models | RF-DETR, diffusion, the learned lanes | FP16 twins, Core ML | `measure onnx` | all |

## 2. Gate 4: A to B at 1 m/s, stop within 1 m

`sim-check --drive-to-point-only`, twice (the empty world, the sim's GPS: 0.5 m white
noise), then `measure atob` on its 18 CSVs.

| Score | 1 m/s (10 drives) | 3 m/s (8 drives) | Mark | |
|---|---:|---:|---:|---|
| Stopped from B, by the truth | 0.03-0.19 m | 0.10-0.20 m | 1 m | fine |
| Past B, by the truth | -0.16 to +0.19 m | +0.07 to +0.18 m | | fine |
| Top speed | **1.14 m/s** | 3.18 m/s | 1.0 | weak (link 2) |
| Hardest slowing | 0.73-0.82 m/s² | 1.28-1.40 m/s² | plan 1.5 | gentle |
| The last metre took | 1.7-2.0 s | 2.1-2.6 s | | fine |

| Stops it on the way | How fast | How far |
|---|---:|---:|
| Ctrl-C (cancel) | 1.4 s | 0.8 m |
| the e-stop | 1.2 s | 1.1 m |
| a GPS fault (2 s timeout, then the watchdog) | 3.3-3.4 s | 2.8-2.9 m |

**What the sim can't say:** the car's GPS error (1-3 m, biased, no RTK), how the car
brakes (`open` coasts), the wheel speed and the steering's pull. Gate 4's blockers 1-7
in the [weak links](designs/2026-11-04_weak-links.md) all still stand.

## 3. Localization: the campus tour

`measure controllers --tours campus --speed 2.5`, 3 legs, 538 m, `mppi_lag`. Two runs
each (the second in `cc/pose-*-2`).

| Pose | Legs | EKF off the truth, worst a leg (m): run 1; run 2 | EKF heading, worst a leg (deg): run 1; run 2 | Jumps |
|---|---:|---|---|---:|
| `ekf` (the champion) | 6/6 | 0.29, 0.31, 0.33; 0.30, 0.31, 0.34 | **17**, 4, 9; 8, 5, 7 | 0 |
| `ekf_lane` (ours') | 6/6 | 0.31, 0.31, 0.32; 0.30, 0.31, 0.34 | 10, 4, 6; 8, 4, 4 | 0 |
| `ndt_ekf` | 6/6 | 0.31, **0.13, 0.13**; 0.32, **0.13, 0.13** | **1, 2, 1; 2, 1, 2** | 0 |

| Finding | |
|---|---|
| Position | every pose within 0.33 m of the truth; NDT 0.01-0.05 m mean, its NEES 1.0-1.1 (honest) after the first leg (9.1 on it) |
| **Heading** | where the samples line up (run 1, leg 1), the 17° came 2 s after setting off from a standstill; every leg starts standing. The GPS's heading needs speed; until then the EKF guesses. NDT knows the heading from the start |
| The lot (`measure timing`) | the follower logged "map -> odom moved 0.02-0.13 m and 11-34 degrees: a relocalisation, taken at once", 5 times in 5 min: each start of a leg |
| NDT on the car | needs a map of the place; none yet (TODO 63) |

## 4. Planners

`measure controllers --planners own own_hybrid own_smooth diffusion_rs --tours lot
obstacle --reversing`, one run; then the campus with `own` and `own_hybrid`.

| The lot, 4 legs | `own` (lattice) | `own_hybrid` | `own_smooth` | `diffusion_rs` |
|---|---:|---:|---:|---:|
| Legs | 4/4 | 4/4 | 4/4 | 4/4 |
| Plan time, mean / worst (ms) | 8 / 28 | 13 / 46 | 15 / 43 | 51 / 69 |
| Path length (m) | 135 | 134 | 146 | 132 |
| Gear changes | 2 | 3 | 2 | 1 |
| Kept to the turning radius | yes | yes | yes | **no** (2.84 m, 0.25 m tighter than full lock) |
| Sway (m/s²) | 0.030 | **0.026** | 0.038 | 0.032 |
| Off the path, worst (m) | 1.12 | **0.46** | 0.75 | 0.47 |

The box in the lane: every planner 1/1, 30-31 m, no stop.

| The campus, 3 legs | `own` | `own_hybrid` |
|---|---:|---:|
| Legs | 3/3 | 3/3 |
| Plan time, mean / worst (ms) | 93 / 137 | **31 / 81** |
| Sway (m/s²) | 0.218 | **0.106** |
| Off the path, mean / worst (m) | **0.11 / 0.66** | 0.29 / **2.23** |
| End: off the goal (m) | 0.91 | 1.42 |

The lane planner (`lane_route:=true`, University Drive, 3 legs, `tools/lane_score.py`):
3/3, **0.07-0.10 m** off the lane's centre, 100 % in the lane, 0 crossings
(0.24 m on 20 Nov).

| | Weak or fine |
|---|---|
| Plan times | fine: under 140 ms everywhere |
| Hybrid-A* on the campus | half the sway, but 2.2 m off its own path once and 1.4 m from the goal: worth a look before it challenges |
| Diffusion | cuts 0.25 m inside full lock on the lot: its guard should refuse that |

## 5. Things in the way, kerbs, people

`sim-check` cases (the sim's `stack:=ours`).

| Case | Result | Score | |
|---|---|---|---|
| `--lidar-obstacle` (a post, the radar off) | FAIL by its rule | stopped **0.77 m** before it (the stop zone); the local costmap held it at 84 of 100, not 99 | weak (link 4) |
| `--rear-obstacle` (backing up) | PASS | stopped 0.86 m before the post, the stop zone | fine |
| `--low-box` (0.5 m, `lidar_memory` 0, then 3 s) | PASS | 0.54 / 0.65 m clear, goal reached | fine |
| `--kerb` (0.3 m, the lidar; then with the radar) | **FAIL, 2 of 2** | stopped 1.23 / 1.29 m before it (the step finder saw it 8.5 m out); kerb taken away: the car **never moved again** | weak (link 4) |
| Rung 7, people (29 Nov, cited) | PASS 3 of 3 | found in 0.39 s, 0.09-0.12 m off the truth, the crossing walker 1.10-1.23 m clear | fine |
| `--obstacle`, `--movers-only --moving-only` (29 Nov, cited) | PASS | 0.74 m from the box; every mover held | fine |

Why the kerb holds: a kerb seen under every beam is kept while the car stands before it
(TODO 219's note). A real kerb doesn't go away, but a false one does (a walker's feet were
kept as a kerb for ever on 20 Nov). Nothing lets the car out.

## 6. Control: stopping, reversing, the speed loop

| Test | Result | Score | |
|---|---|---|---|
| `--stop-point` (spine, full brake) from 0.5, 0.75, 1 m/s | PASS | 0.07, 0.17, 0.22 m (predicted 0.10, 0.19, 0.30); the stopping law plans 0.81-1.88 m | fine (the law is cautious) |
| The e-stop through ego (`--actuator-faults`), from 0.9 m/s | PASS | **1.18 m**, 1.7 s | slow beside the spine's 0.22 m |
| The point driver's stop at 3 m/s | PASS | 1.3-1.4 m/s² | fine |
| `--speed-steps`: -0.5, +1, +2 m/s | PASS | overshoot **15.9, 15.2, 10.1 %**; within 5 % after **10.9, 11.0, 13.3 s** | weak (link 2) |
| `--three-point` (6.5 m street) | PASS | the goal 0.96 m, 17° off; **7 changes of direction** (2 to 4 would do); 0.48 m from a wall | works, clumsy |
| `--blocked-street` (3.5 m, back out) | PASS | 1 change of direction, 0.84 m from a wall | fine |
| Oscillation | cited | sway, left-right changes: [29 Nov](league-results-2026-11-29.md) (`map_correction:=slow` the default since) | fine |

Stops from 2 and 3 m/s by the e-stop: **not measured** tonight (`--stop-point` runs to
1 m/s only).

## 7. Timing and load

`measure timing` (the test lot, 120 s parked, 300 s driving), `measure bandwidth` (the
campus, driving, 30 s), `ps` during the campus tour.

| Score | Result | |
|---|---|---|
| Late messages (> 0.1 s), every key topic | **0**, parked and driving; no stalls | fine |
| The run's CPU | 2.7-3.0 cores of 16 | fine on a Mac; the Orin has 12 |
| `/drivers/nav/costmap/global` + `global_raw` | **41 MB each, 1 Hz: 82 MB/s** | weak (link 5) |
| The cameras, the lidar | 6.9 MB/s each camera, 9.2 MB/s the lidar | as expected |
| The heaviest nodes (excluding the simulator's) | costmap 30 %, planner 20 %, `mppi_lag` 29 % (its own count); `scripted_driver` 17 % and `run_info` 13 % (Python, doing nothing much) | the two Python nodes are cheap wins on the Orin |

## 8. Safety locks

| Lock | Test | Result |
|---|---|---|
| Sensor watchdog, 15 faults (`--faults`) | stale, NaN, frozen, jump, the watchdog hung and killed | **15 of 15** stopped the car, 1.5-3.7 s and 0.7-3.9 m |
| ... the slowest | odom frozen | **9.4 s, 7.8 m**: it needs the GPS's 10 s window to disagree |
| Actuator faults (`--actuator-faults`) | weak brake, dead brake, stuck throttle, stuck steering | all PASS by the rule; a **dead brake coasts 9.7 m** (only OVERSPEED says so); stuck steering: STUCK after 4.2 s, 1.2 m off the line, the goal never ended |
| Stands (`car-test --stands --sim`) | preflight, sensors, steering, wheels, heartbeat, faults, e-stop | **12 PASS**, 2 skipped (the Pi link and the cable: car only) |
| Heartbeat | stands step 5a | still 0.33 s after the mux paused |
| Geofence (`bench-check --geofence`, 12 m fence) | the lock closed at 1.08 m/s | stopped 1.04 m on (it counts on 1.56 m), 10.1 m from the start; a person drove it back in |

**Fixed on the way:** `bench-check`'s graph check failed on every run: the contract said
the RC pad's topics must be live on the bench, but nothing on the bench starts the pad.

## 9. Perception models (`measure onnx`, no ROS)

| Model | Result | ms (CPU / Core ML) |
|---|---|---|
| RF-DETR (detector) FP32 | ok, 99.3 % on Core ML | 26.5 / 7.8 |
| RF-DETR FP16 on Core ML | **FAIL: 7 boxes lost** (known, [ONNX](onnx.md#fp16): keep FP32 on the Mac) | 9.5 |
| diffusion planner, both | PASS | 61 / 9.2 |
| learned lanes, both | PASS | 5.5 / 1.7 |

## 10. Research (Ben's MASc, off by default; not counted above)

| Code | Score | Where |
|---|---|---|
| `mpc_data` | tonight on the lot, 1 run: **3/4 legs**, sway 0.045, 11.9 ms a tick (worst 18.8), 0 missed; 29 Nov: 11/12 legs over 3 runs | `cc/research-mpc-data`; its README |
| `safe_mpc` (the MPC's barriers) | 29 Nov: 9/9 on the straight, 8/8 on the lot; with nothing to keep off it rides like `mpc_lag_rs`, a little rougher | [29 Nov](league-results-2026-11-29.md) |
| The safety filter | not run in Ravensim yet (its README) | - |

## What to fix next

| # | Fix | The smallest next step | Size | Sim or car | TODO |
|---|---|---|---|---|---|
| 1 | The stop at B on the car | car-day test 4.3, then 10 point drives to a tape mark at 1 m/s | a car day | car | 316 (with 7's blockers) |
| 2 | The speed loop's overshoot | score `speed_loop:=smooth` on `--speed-steps` and rung 3, 2 runs each | 1 hour | sim, then car | 317, 308 |
| 3 | The heading when setting off | hold `ekf_global`'s yaw until the car has moved 2-3 m (or until GPS speed > 0.5 m/s), then score the campus start | half a day | sim, then car | 318 |
| 4 | ✅ A thing that went away still holds the car (fixed 30 Nov: back up and look) | expire a standing kerb after a set time, and let the navigator ask a person; score `--kerb` and `--lidar-obstacle` | half a day | sim | 319 |
| 5 | The global costmap's size | publish `/global` and `/global_raw` once, then `costmap_updates`; or `ours_all_chunks` the champion | half a day | sim | 320 |
| 6 | The frozen-wheel lock: 9.4 s | a faster cross-check on the IMU's acceleration when the wheels say "still" | half a day | sim | 321 |
| 7 | Hybrid-A* 2.2 m off on the campus; diffusion inside full lock | look at the plans (`--plans`); the guard checks the radius | small each | sim | 321 |
| 8 | The two idle Python nodes | `run_info`, `scripted_driver` in Rust, or slower timers | small | sim | 321 |

Needs the car to judge: 1 (GPS, brakes, wheels), the e-stop's real stopping distance, and
the dead brake (does the red button cut the motor?). Everything else can be fixed and
scored in the sim first.
