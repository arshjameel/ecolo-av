# Ravensim: the log

Dated records moved out of [own-simulator.md](../own-simulator.md) on 3 Dec, word for word:
Ravensim against Gazebo, before Gazebo went on 16 Nov ([as it was](gazebo-as-it-was.md)).

## Moved from own-simulator.md on 3 Dec

### Head to head, with the cameras (8 Nov, Ben's Mac, quiet: load 4-15)

The same `sim-check` legs on both, one run after the other, nothing else running.

| Check | Ours | Gazebo |
|---|---|---|
| `sim-check` (start-up, contract, sensors, all 3 cameras, lidar, scan, scripted drive, EKF, wheels) x 3 | **3 of 3 pass**; 43-49 s a run; EKF vs truth 0.11-0.40 m | 2 of 3: once the EKF never came up in 120 s; 45-46 s; 0.10-0.14 m |
| `--obstacle` (the box) | pass: 0.36 m before it, goal reached after | pass: 0.28 m |
| `--lidar-obstacle` (the post) | pass: 0.33 m | pass: 0.25 m |
| `--speed-steps`: overshoot | 15.9, 15.2, 10.1 %; within 5 % after 10.9-13.3 s | the same to 0.1 % and 0.1 s |
| Those three legs together | 4 min 5 s | 4 min 22 s |
| `--lane-only` (road) | pass: within 5 cm in 5.4 s, overshoot 3 cm | pass: 5.1 s, 5 cm |
| `measure lane`, a campus road, 120 s | 171 m, error mean 4 cm, lane lost in 0-1 % | 60 m, ended in the other lane, lost in 68 % |
| `drop-in`, road world | every camera, the lidar, the radar at 10 Hz: pass. `/perception/voxels/cubes` silent (the voxels trial is off) | not run |
| `--perception` (RF-DETR and the stop-sign lock) | **fail**: the detector saw the sign but the lock never came on while driving | pass: locked at 68 px, stood 3.9 m before it |

**The stop sign on ours, what we know:** parked 6 m from it (`start_x:=19`), RF-DETR finds
it (score 0.93, 62 px tall: the watcher wants 55) and the lock comes on. Still pictures
along the road: 0.84-0.94 from 19 m to 4 m away. Gazebo's box at the same place is taller
(68 px against our 52). While driving, the lock never came on. [[untested]] why.

#### Three times each, then the switch (8 Nov, quiet Mac)

| Check, on ours | Runs | Result |
|---|---|---|
| `--perception` (RF-DETR, the stop-sign lock) | 3 | **3 of 3 pass**: locked at x = 17.7-18.2 m (56-71 px), stood 3.9-4.4 m before the sign. Before them, 4 of 5 with a listener |
| `--faults` (14 faults, the watchdog's own two) | 3 | **3 of 3**: 25 of 25 checks each |
| `--drive-to-point-only` (1 and 3 m/s, cancel, e-stop, GPS fault) | 3 | **3 of 3**: 17 of 17 checks each; B within 0.09-0.27 m |
| `--obstacle` with the box drawn in the pictures | 1 | pass: 0.35 m before it; the cameras drew it ("placed models: [obstacle]") |

**The stop sign:** the lock never came on while driving in 1 of the first 5 runs, and in
none of the next 3. A listener logged every box: a picture every 0.1 s, no gaps, the
detector's box 50 ms after each picture's stamp, growing smoothly as the car came near.
No fault found in the sign's size, height or pose, or the camera's mount; the one failure's
cause is not known. Our box is smaller than Gazebo's at the same place (52 px against 68);
the lens's own sum gives about 49 px, so ours is the nearer.

**Found and fixed on the way:** with `faults:=true` our front left camera_info went to the
relay's topic too, so `--faults` waited for the lens and failed; now only the picture moves
(`--image-topic`), as Gazebo's bridge does.

So on 8 Nov `DEFAULT_SIMULATOR` became `own`. `sim-check` says which simulator it runs, every
time (`simulator:=`).

### Results (7 Nov, Ben's Mac, other agents running: load 30-40)

| Check | Ours | Gazebo |
|---|---|---|
| `drop-in`, test lot | odom, status, IMU, GPS, radar, lidar: pass. Cameras: nothing (none yet) | pass (5 Nov) |
| A goal (then Nav2's), (14, 0) in the test lot | succeeded; the truth 0.4 m short, 0.9 m aside | succeeded (5 Nov) |
| `sim-check`: start-up, contract, lidar, scan, scripted drive, EKF vs truth (0.05-0.20 m), wheels vs IMU | pass | pass |
| `--lidar-obstacle` (the post) | pass: stopped 0.20 m before it | pass |
| `--obstacle` (the box) | stopped **0.33 m** before it; then the goal failed: a TF lookup ran late on the loaded Mac | 0.23 m (3 Nov) |
| `--speed-steps` (-0.5, 1, 2 m/s): overshoot | 15.8, 15.2, 10.1 %; within 5 % after 10.9-13.3 s | 15.9, 15.2, 10.1 %; 11-13 s (TODO 27) |
| `--drive-to-point`, 1 m/s | 7 of 8 pass, B within 0.11-0.34 m; the +150° leg refused (B inside the tightest turn from where the last leg stopped) | pass (0.2) |
| `--drive-to-point`, 3 m/s | 3 of 4 pass, B within 0.05-0.12 m; one leg held by the sensor watchdog (a stale sensor on the loaded Mac) | pass (0.2) |
| Real-time factor | 0.71-1.00 under that load | not run here: its renderer didn't load in this worktree |
