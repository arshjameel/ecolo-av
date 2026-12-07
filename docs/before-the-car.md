# Before the live car test

The one page to read before the next car day (written 30 Nov, before the exam break).
The full runbook is [Car day](car-day.md); the tests are [Proving it](proving-it.md).

> Nothing below has run on the car yet. "Passes" means it passes in Ravensim.

## 1. Before you leave

| Step | Who | Check |
|---|---|---|
| Merge the PRs, in order: #55, #56, #57, then `held-car` | a teammate approves each | CI green on each |
| `pixi run test` on the laptop that goes | laptop person | all green |
| `pixi run ladder all --sim` on that laptop | laptop person | rungs 1, 2, 3, 4, 5 and 7 PASS |
| [Car day A0](car-day.md#session-0-before-leaving-at-home) | laptop person | its list |

## 2. The order on the day

The car-day steps and the ladder's rungs, together. A rung is run by a person, one at a
time (`ladder all --car` is refused), and recorded with `pixi run ladder record`.

```text
 A1 safety ─► A2 back up ─► A5 our stack ─► A6 steering ends ─► A7 brake
   ─► A8 the ESP32 ─► A9 keyboard, joystick (3.1-3.8, 3.2b) ─► rung 1 (stands, no drive)
   ─► A10 walking pace ─► rungs 2, 3 (ground) ─► A11
 a later day: rung 4 (navigate), as car-day says: autonomy after A11, on another day
```

| Rung | Where | The car's command (today) | After |
|---|---|---|---|
| 1 · accelerate, brake, turn | on stands | `pixi run car-test --stands --only sensors steer-sweep steer-rate steer-centre heartbeat gps imu camera lidar pi-link cable estop` | A9 |
| 2 · speed up, slow down | the ground | `pixi run actuator-test speed-up`, then `brake` | A10 |
| 3 · a straight line | the ground | `pixi run actuator-test hold`, then `straight` | rung 2 |
| 4 · navigate, empty costmap | the lot, another day | on the Orin `~/aav-jazzy/aav.sh tools/record.sh --lidar rung4`, a goal from the map window, then `score_drive.py` on the bag | A11 |
| 5, 7 | not on the car yet | (no car command) | |

| Watch out | Why |
|---|---|
| **Rung 1 can't pass whole yet** | the wheel sensors are on the front and the motor drives the rear, so on stands nothing measures the spinning wheels: the preflight's drive and `wheel-steps` are refused until `vehicle.yaml` says `speed_wheels: rear` (TODO 49b). Run the steps above and record them with a note |
| **Rungs 2 and 3 need the Orin at 1 m/s** | car-day's launches cap the car at `max_speed:=0.3`; `hold` asks for 1 m/s for 30 s. Restart the Orin's launch with `max_speed:=1.0` for them (the tests' own cap is 1 m/s) |
| **Reversing only after 3.2b** | `reversing` is on by default on the car, and with it the 4.94 m back up. Until test 3.2b (backward, gently) passes, launch with `reversing:=false`: then a held car has no back up and stays held (weak point 4 comes back) |
| **Record every session on the Orin** | `~/aav-jazzy/aav.sh tools/record.sh --lidar <session>` ([car day, session 10](car-day.md#session-10-what-to-record)) |

## 3. What changed since the last car day (21 Nov)

| What | Was | Now | Why |
|---|---|---|---|
| The follower's line (`map_correction`) | `newest` | **`slow`** | the straight-line wander fell from 0.63 to 0.18 m (Ben, 29 Nov) |
| The navigator's back up when held | 1 m | **4.94 m**, at 0.25 m/s | a kerb taken away held the car for good (Ben, 30 Nov) |
| A kept kerb the lidar sees through | kept | **forgotten** | the same fix; a real kerb stays |
| The stop for people (`people:=true`) | on | on | kept on (Ben, 29 Nov) |
| The throttle | codes 475-700 | **0-100 %** | only once #56 is merged |
| The Motor Pi's speed loop | `open` | **try `pi`** on rung 3, the ground only | the default changes only if it passes (Ben, 29 Nov) |

> ⚠️ **The back up is now 4.94 m.** Keep 6 m clear behind the car whenever it navigates.
> The rear stop zone (1 m behind the bumper) still stops it for anything it sees.

> ⚠️ **`pi` is never on stands** (`legacy.yaml`: with the front wheels still, the loop
> raises the throttle; the preflight refuses it). And with `pi` the geofence holds every
> program until `vehicle.yaml` has `pi_loop_decel`, which rung 2's brake test (4.3)
> measures. So: rungs 1 and 2 on `open`, write `pi_loop_decel`, then rung 3 on `pi`.

## 4. What to measure

Each one is a weak point the simulator can't settle ([weak points](history/weak-points-2026-11-30.md)).

| Measure | How | Why |
|---|---|---|
| **The stop at B** | 10 point drives to a tape mark; measure the bumper to the tape | the sim stops 0.03-0.20 m from B, but its GPS has no bias (weak point 1) |
| **The GPS's offset** | park on a measured mark for 2 min; log `/sensors/gps/fix`; repeat after 10 min | the error drifts slowly: if it holds, subtracting it fixes the stop at B |
| **The speed overshoot** | rung 3's hold at 1 m/s: the peak and the time to settle | the sim peaks at 1.14 m/s and settles in 11-13 s (weak point 2) |
| **The heading as it sets off** | rung 4: the map window's heading beside the car's, the first 5 m | the GPS-only EKF was 8-17° off in the sim (weak point 3) |
| **The e-stop's distance** | rung 1, then the ground at 1 m/s | never measured |
| **`free_wheel_mass`**, the creep floor | the stands, the throttle in percent | for the car model and the new throttle |

## 5. The known weak points

| # | Weak point | State | On the day |
|---|---|---|---|
| 1 | The stop at B | open | measure it (section 4) |
| 2 | The speed loop overshoots 10-16 % | open | measure it on rung 3 |
| 3 | The heading as the car sets off | a challenger (`ekf_noise:=motion`), off by default | watch it on rung 4 |
| 4 | Something that went away holds the car | **fixed** 30 Nov (sim) | keep 6 m clear behind |
| 5 | The global costmap: 82 MB/s on the campus | open | the lot's map is small: not on the day |

## 6. If something goes wrong

| What | Do |
|---|---|
| The car moves when it shouldn't | the e-stop; then [Car day, A1](car-day.md#session-1-safety-first) |
| It stands and won't go | wait: the recoveries take about 70 s, then it backs up 4.94 m and looks again |
| A rung fails | record it as it is (`ladder record`); a fail is information, not a reason to retry until it passes |
| The laptop is busy | a fail under load shows amber: run it again when quiet |
