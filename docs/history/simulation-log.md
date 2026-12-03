# Simulation: the log

Dated records moved out of [simulation.md](../simulation.md) on 3 Dec, word for word. Most
were measured in Gazebo, our simulator until 16 Nov ([as it was](gazebo-as-it-was.md)).

## The steering, checked in Gazebo (22 Oct)

**Steering, checked 22 Oct** (PLAN T2.3): driven at 1 m/s on a fixed steer, the Gazebo car's
circle against the bicycle model's (wheelbase ÷ tan(steer)):

| Steer | Model | Gazebo | Off |
|---|---:|---:|---:|
| 10° left | 8.90 m | 9.05 m | +1.7% |
| 10° right | 8.90 m | 9.14 m | +2.7% |
| 20° left | 4.31 m | 4.43 m | +2.7% |
| full lock, 28.6° | 2.87 m | 2.93 m | +2.1% |

All within the 5% asked. It turns 2-3% wide: tyre slip in Gazebo, or the measured point not quite on the rear axle.

## The lidar on a Mac (15 Oct, Gazebo)

| | |
|---|---|
| On the Mac, alone (Gazebo, 15 Oct) | stable: 10.0 Hz, real-time factor 0.99, Gazebo at about 80% of one core with the camera and radar too. `sim-check` passes with it |
| On the Mac, with YOLO too, the morning of 15 Oct | **flaky**: `sim-check --perception` failed 3 runs out of 3 with the lidar on (a stuck global EKF twice, a 2.5 s stall once). Without it, it passed |
| Why it was off | anything that shows the lidar (a screen, a check) pulls 9 MB/s of reliable clouds. Fast DDS's shared memory fails on the Mac (`open_and_lock_file failed`), so they go over loopback UDP, and with YOLO running, other processes start missing messages (one lost `/clock` for 2 minutes) |
| Then | on by default again: with the Mac quiet, everything together passed twice |

## On a Mac (15 Oct, Gazebo)

Ben's Mac (Apple silicon, macOS), 15 Oct, in Gazebo (Ravensim's numbers match: [Our own simulator](../own-simulator.md)):

| Question | Answer |
|---|---|
| Did the camera and lidars crash Gazebo? | no. The camera, the radar stand-in and the roof lidar all render headless, with ogre2 on Metal, with no window and no `--headless-rendering` |
| Rates (simulated time) | camera 10.0 Hz, radar 10.0 Hz, lidar 10.0 Hz, IMU 50.0 Hz, GPS 5.0 Hz, wheel speed 50.0 Hz |
| Real-time factor | 0.98-0.99 |
| `ros2 topic hz` on the camera | shows **nothing**: Jazzy's `hz` always subscribes best effort, and a 690 kB image is lost over UDP. Count it reliably instead: `ros2 topic echo --qos-reliability reliable --field header.stamp /sensors/camera/front_left/image_raw` (90 frames in 10 s) |
| `pixi run check sim`, `pixi run check road` | 0 failed |
| Gazebo's window too (`gui:=true`) | the 11 Oct runs used it; not run again on 15 Oct |

## sim-check's runs, 15-24 Oct (Gazebo)

Ran on Ben's Mac, 15 Oct (in Gazebo), after the topic renaming:

| Run | Result |
|---|---|
| `pixi run sim-check` | all pass: start-up, the contract (0 failures), sensors, a scripted drive of 6.3-6.5 m (plan 6.5 m), the global EKF within 0.1-0.3 m of the truth |
| `pixi run sim-check --obstacle` (the lidar on) | all pass: the lidar at 10.0 Hz with 12654 hits; the car stood still 0.79 m before the box; with the box gone, Nav2 reached its goal 29.6 m on |
| `pixi run -e ml sim-check --perception` | all pass: YOLO saw the sign from 11.2 m, the lock went on at 18.2 m, the car stood with its bumper 4.8 m before the sign, then reached its goal at 39.9 m |
| The same, with the lidar on | failed 3 times out of 3 that morning (why: [the lidar](../simulation.md#the-lidar-the-sim-only)), so the lidar went off by default |
| The same, afternoon, a quiet Mac (an orphaned Gazebo and five leftover ROS daemons stopped) | **passed 2 out of 2** with the lidar, three cameras, the radar and YOLO: the sign seen from 9.6 m, the car stood 3.6 m before it, then reached its goal. So the lidar is on by default again |
| The test_lot world with its new sensors | front cameras 6.9 and 9.7 Hz, rear 7.7 Hz, lidar 9.7 Hz with 2891 hits a sweep on the walls, building and cars |
| `pixi run sim-check --lane` (gone with the lane follower, 19 Nov) | ✅ 15 Oct, after the cameras moved: back to the lane's centre within 5 cm in 5 s |
| `pixi run sim-check --obstacle --lidar-obstacle` (15 Oct, the lidar into Nav2; twice) | all pass: the box 0.32-0.46 m ahead with radar and lidar; with the radar off, the lidar alone stopped the car 0.16-0.55 m before a person-sized post, the costmap 100 of 100 there; both goals reached once they were gone |
| `AAV_RMW=cyclone pixi run sim-check --obstacle --lidar-obstacle --plan-around`, `--ghost` (22 Oct, MPPI, the planner seeing the sensors) | all pass: with `plan_around:=false` the box 0.37 m ahead, the post 0.26 m; with the planner seeing them, round the box 3.9 m clear, never stopped; the ghost 0.13 m |
| `pixi run sim-check --faults` (15 Oct) | all 10 faults pass: the car stood still 1.7-4.1 s after each, and the watchdog (or `collision_monitor`, for the radar) said why; then let go |
| `AAV_RMW=cyclone pixi run sim-check --faults` (23 Oct, two runs, three other Gazebos on the Mac) | the new `hud stop` passes both times: stood still 2.5 s after the heartbeat stopped, "STOP: hud STALE", then drove again. 12 of the other 13 pass; `odom freeze` failed both times ([still to do](../simulation.md#still-to-do)) |
| `pixi run sim-check --faults` (24 Oct, three runs, after [frozen wheels and MPPI](../simulation.md#frozen-wheels-and-mppi)) | **all 25 pass, three times out of three**. `odom freeze`: still 7.8-10.4 s after it, "the wheels and the GPS disagree"; normal driving's worst GPS gap 0.04-0.08 m/s (the limit 0.15) |
| `pixi run sim-check --faults --no-watchdog` (15 Oct) | the before column [below](../simulation.md#what-the-car-does-before-and-after): only the radar stopped the car |
| `pixi run sim-check --spine` (15 Oct) | all 21 pass: the spine profile's graph, drive, EKF and a Nav2 goal; the command stream lost: full brake 209 ms, still 0.66 s, latched; both e-stops: brake within 12 ms, latched; disarmed: no motion ([the spine in the loop](../simulation.md#the-spine-in-the-loop-spinetrue)) |

Ten runs in all, on a Mac shared with other work (load 5-17 on 16 cores). One more
`--perception` run without the lidar failed too: the car never moved, and the log doesn't
say why. So the full graph with YOLO is still a little flaky on a busy Mac.
