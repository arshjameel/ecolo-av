# TODO

The current work list, grouped by topic. One line a row; the details live in the linked
pages. Tick items off as they land; each tick = a commit.

- Ben's messages, word for word: `docs/history/messages-*.md`.
- What is finished: [todo-done](docs/history/todo-done.md). The whole list as it was before
  this reorganisation (19 Nov), word for word:
  [there](docs/history/todo-done.md#the-whole-list-as-it-was-on-19-nov-before-the-reorganisation).

Status: ⬜ not started · 🔧 started · 🟡 built, a challenger or still being scored ·
👀 watching · ✅ done (then moved to todo-done).

## A clean slate, then one stack

Ben, 2 Dec: "lets not build anything yet. Lets just write everything down and clean up and
merge all teh todo documents and documentation as a whole so we have a clean slate". His
decisions: [the conversation](docs/history/conversation.md#2-december-one-mpc-the-trajectory-a-clean-slate).
The phases in order; each phase one pull request. Nothing is built until Ben says go.
Ben's answers (2 Dec): Phase 0 first; the research wording out of code comments too; the
data-driven MPC stays in the repo, off and undocumented; EGM for the two designs.

### Phase 0: a clean slate (docs only)

| # | What | Status |
|---|---|---|
| 0.1 | One `TODO.md`: the 18 to-do files merged into 12 sections, one line a row; done and obsolete rows to `todo-done` | ✅ 2 Dec |
| 0.2 | The research wording out of the docs and the code's comments (CLAUDE.md, 2 Dec); the data-driven MPC kept, off, with no docs | ✅ 2 Dec |
| 0.3 | About 20 snapshots to `docs/history/`; about 8 pages merged; stub pages where many links point in | ✅ 3 Dec: 27 pages moved, getting-started and run merged into first-day; trials and algorithms-2026-12-01 into [the league](docs/league.md) (trials.md a short pointer page, algorithms-2026-12-01 to history) |
| 0.4 | `docs/try-the-car.md` for Arsh: the virtual car, the bench, then the real car, with the debugging screens | ✅ 2 Dec |
| 0.5 | Stale pages fixed: Nav2 and Gazebo wording, status's "Next", decisions | ✅ 3 Dec: status, decisions, two designs, howto-driver; learn-nav2 renamed learn-navigation; own-costmap, own-planner, own-navigator, own-smoother, mppi-lag, simulation, own-simulator, vehicle-model, safety-case, bandwidth and controllers say what runs today; their Nav2 and Gazebo comparisons to `docs/history/*-log.md` |
| 0.6 | The longest pages cut down, their headings kept | 🔧 hud, actuator-tests, proving-it, own-planner; 3 Dec: testing-plan 662 → 441 lines, how-self-driving-works 1356 → 1055, car-day 1143 → 989 (the diffusion trial to trials.md, dated records to the car-day log). Left: car-day and how-self-driving-works are short of a third; what remains is commands, safety steps and the lessons themselves |
| 0.7 | The reading order: 15 core pages first (`tools/build_docs.py`) | ✅ 2 Dec |
| 0.8 | A link check in `tools/tests` | ✅ 2 Dec: `tools/tests/test_doc_links.py` |
| 0.9 | The flaky `aav_legacy` uplink test (exactly 50 frames) made less strict | ✅ 2 Dec: `>= 45` |

### Phase 1: the safety bug

| # | What | Status |
|---|---|---|
| 1.1 | **Coasting:** asked 0.00-0.01 m/s, the car rolled on at 0.24-0.52 m/s for 2 s; the watchdog's OVERSPEED lost 2 of 76 league legs ([league](docs/league-results-2026-12-02.md#what-went-wrong)). Almost zero must brake; a test that shows it | 🔧 3 Dec. Fixed: the speed loop took 0.01 m/s as a speed and coasted in its 0.2 m/s coast band; now a set speed under 0.05 m/s brakes and holds (spine-core, the sim's car model, the MPC and MPPI models; tests in spine-core, `test_car_model.py`, `test_watchdog.py`). Left: on the model, a slow-down gentler than about 0.3 m/s² still latches OVERSPEED with the `default`, `smooth` and `lqi` loops (the car follows 0.25-0.3 m/s over its command, slowing under the watchdog's 0.3 m/s²; the coast band equals the watchdog's 0.2 m/s margin); `firm` never does. Pick `firm`, or a watchdog rule that sees the command fall |

### Phase 2: two short designs (EGM: draft, then review)

| # | What | Status |
|---|---|---|
| 2.1 | **The one MPC:** `mpc_lag_rs` + calm (smooth reference, sideways jerk) + the barriers + the trajectory's speed + the steering's lag, slack and rate in its model; the lane edges as limits; what is deleted | ✅ 3 Dec: [the design](docs/designs/2026-12-03_one-mpc.md) written and EGM-reviewed ([review](docs/designs/2026-12-03_one-mpc_review.md)); code follow-ups 3.3a-3.3e |
| 2.2 | **One lane map, ours:** the tiles' lane layer in our own format (each lane's centre and edges, next and neighbour lanes, stop lines, who gives way), a version in `chunks.yaml`; made from OpenStreetMap, fixed in our own map editor by driving; no XML, no JOSM, no Lanelet2 converter. Design reviewed, its settings accepted (Ben, 3 Dec): `lanemap/`, the campus under 1 s, sway at most 10 % worse than `lanes.yaml` ([design](docs/designs/2026-12-03_lane-map.md)) | ⬜ |

### Phase 3: the driving defaults

| # | What | Removed | Status |
|---|---|---|---|
| 3.1 | The trajectory (`trajectory:=true reference:=trajectory`) and `replan_from:=path` the defaults | the flat speed | ✅ 3 Dec: the three defaults flipped in `vehicle.py`, navigation, sim and car launches (and behaviour's parameter); `trajectory:=false`, `reference:=path`, `replan_from:=car` the fallback; `reference:=trajectory` gives the path's speed where no trajectory or follower reads it |
| 3.1a | **MPPI with the trajectory's speed misses long campus legs** (3/6, no progress; `+flat` 6/6; the one MPC 6/6 on the same trajectory): find why in `mppi_lag`'s `trajectory.rs`; until then `reference:=path` for MPPI, or the MPC the default ([league](docs/league-results-2026-12-03.md#the-campus-the-morning-of-3-dec)) | — | ✅ 3 Dec: the stop lines. Behaviour's trajectory stopped at the next point past a line (sliding ahead of a creeping car), MPPI backed off a line it stood at, and its gentle slow-down sat over 2 s in the watchdog's OVERSPEED band; now a point at the stop, never backwards under a trajectory, and `ConstraintCritic` costs that band: campus 6/6 (2 runs, 0 OVER) |
| 3.2 | The smooth lane join the default | the lattice join (a `save/` tag first) | ✅ 3 Dec: the only join; `lane_join:=` and the lattice's join gone (`save/lattice-join`); the lattice joins only where the ease can't |
| 3.3 | The one MPC built | the Python `mpc_lag`, `mpc_smooth`, `mpc_calm`, `safe_mpc` and their switches | ✅ 3 Dec: `mpc_lag_rs` with calm, the barriers (the ghost and `/world/things`), the trajectory's speed and the steering's deadband always on; `aav_track` and the variants gone (`save/mpc-variants`). Left: moving things in the barriers, the HUD's and developer window's live swap (nothing to swap), the rename to `mpc` |
| 3.3a | The one MPC: the tube's 0.3 m into `config/mpc_lag_rs.yaml`; drop `mpc_lag_tube:=` and `mpc_barrier_gamma:=` (design F1) | two tuning switches | ✅ 3 Dec: the tube and gamma (0.05) tuned in the yaml, the node refuses a bad gamma; both switches gone, and `barrier-watch`'s `step` mode and `--gamma` with them |
| 3.3b | Strip the debug HUD's key 1 and the developer window's SWAP: `aav_track`'s live swap, nothing to swap now (design F2) | dead controls | ✅ 3 Dec: key 1, SWAP, their service clients, `/track/set_parameters` in the contract and their tests gone; `debug-core`'s `swap` is `sim_only` now, the gate the window's goals and e-stop still use |
| 3.3c | Test the one MPC's `model.rs` against the shared `car-model` crate, not only the frozen `vectors.json` (design F3) | — | ⬜ |
| 3.3d | The one MPC's worst tick with 8 things on the Orin (50 ms budget); its deadband test at vehicle.yaml's 0.005 rad (design F4) | — | ⬜ |
| 3.3e | The one MPC's `barriers.topic` empty by default; `ghost:=true` sets it (design F5) | the ghost topic on the car | ✅ 3 Dec: the node's default and the yaml empty; navigation.launch.py names `/safety/ghost/marker` only with `ghost:=true` (a launch test checks both ways) |
| 3.4 | The league: the one MPC against MPPI, both on the trajectory, 3 runs; the winner the default | — | ✅ 3 Dec: MPPI stays the default, 18/18 legs; the MPC 17/18, 11 % faster on the campus at half the CPU, but more sway there (0.05 m against 0.03) and times vary up to 25 s (`~/aav-tests/2026-12-03-followers-3runs/`) |
| 3.4a | The one MPC stuck on University's south bend (run 2 of 3): 1.2 m off the path, under 0.5 m in 10 s, then the planner's "the car doesn't fit at the start" (error 205); no OVERSPEED latch | — | ✅ 3 Dec: the MPC's QP, not the planner. Beside a thing (a post by the stop line; walkers), each barrier row was scaled by its inputs' part alone, so a slow car's row was nearly all slack; the QP ran out of iterations and its half-way plan steered (0.45 rad at 0.1 m/s): the car crept into the post, the stop zone held it, and 205 followed. Now each whole row is scaled to length 1 (the same rule); test `at_a_stop_beside_a_thing_the_plan_settles_and_steers_straight` (248 unsolved QPs to under 60). University, 3 runs: 9/9 legs (was 8/9), off the path 0.12 / 0.17 / 0.20 m (was 0.12 / 0.47 / 0.62), bend 75 s (was 74-110), sway 0.039 (was 0.062); campus, 2 runs: 3/3 legs, 0.13 / 0.32 / 0.43 m (was 0.22 / 0.34 / 0.36; the bend 6 cm worse, base also moved to NDT) (`~/aav-tests/2026-12-03-mpc-bend-4..6/`) |
| 3.4b | MPPI lurches pulling onto University Drive: jerk 5.8 m/s³ RMS (3 runs) against the MPC's 0.3; the first leg only | — | ✅ 3 Dec: no lurch; the score. `drive_metrics.ride()` thinned the true track to 0.2 s but kept its last sample however close: a last step of 0.04 s as the car slowed read as one jerk of 30 m/s³, 2 to 9 RMS over the leg. Now `evenly()`, no short last step (a test). The leg's jerk 6.43 / 9.03 / 2.00 → 0.15 / 0.16 / 0.16 (3 runs, 3/3 reached), its hardest speed change 2.5 / 3.0 / 1.5 → 0.5. MPPI's driving unchanged (`~/aav-tests/2026-12-03-mppi-lurch-3/`). The 3-run league can't be re-scored exactly (its saved tracks are every 0.5 s), but its other high jerks were the same step: the MPC's lot exit 8.11, its University Drive 2.21, MPPI's lot exit 2.46; every other leg 0.2-0.8; on the saved tracks the fix moves only legs that end on a short step. Earlier jerk scores (2-3 Dec league pages) over-read the same way: a note on the 3 Dec page |
| 3.5 | The trajectory's limits tuned (28 % more time a metre on 2 Dec) | — | ⬜ |
| 3.6 | An NDT map of the lot (`pixi run ndt-map drive`), then NDT scored there | — | ⬜ |
| 3.6a | NDT the default where a map exists (Ben, 3 Dec): checked alone | — | ✅ 3 Dec: University, 3 runs each follower, NDT on (`ndt_ekf` auto) against off: 18/18 legs both ways; off the path MPPI 0.19 against 0.28 m, the MPC 0.17 against 0.23 (`~/aav-tests/2026-12-03-ndt-check/`). The misses seen earlier were two sims at once on a full disk |

### Phase 4: one map

| # | What | Removed | Status |
|---|---|---|---|
| 4.1 | Our lane format in the tiles, made from OpenStreetMap | — | ⬜ |
| 4.2 | The map editor draws and fixes lanes, stop lines and links | — | ⬜ |
| 4.3 | The planner, behaviour (stop lines), the costmap and NDT read the tiles | `lanes.yaml`, Lanelet2, `lane_graph:=`, `lanes_from:=` | ⬜ |
| 4.4 | The Pi reads the tiles from its own disk: `/map` (the whole campus, about 41 MB) never over WiFi | — | ⬜ |

### Phase 5: the car (the team and the hardware lead)

| # | What | Who | Status |
|---|---|---|---|
| 5.1 | The Orin on JetPack 7.2, our stack on it | the team, the hardware lead | ⬜ |
| 5.2 | The GPS: is its driver running on the car's ROS; a fix outside | the team | ⬜ |
| 5.3 | The ESP32 on a fixed address on the router | the hardware lead | ⬜ |
| 5.4 | The first drive on our stack, the ladder rung by rung (`try-the-car.md`) | the team | ⬜ |
| 5.5 | Drive the campus with the lidar and cameras: a point cloud, the lanes fixed in the editor | the team | ⬜ |
| 5.6 | Later: the cameras' lane lines correct the car's sideways place | — | ⬜ |

### Along the way

| What | When |
|---|---|
| #64: a teammate's approval, then the merge queue | now (Ben) |
| The old worktrees removed | after #64 merges |
| GitHub Pages turned on (Arsh) | after #64 merges |


## How the rest is laid out

The open work outside the plan above, in 12 sections. One line a row; the page linked
in each row has the details. A row keeps its old number where code or docs cite it
("TODO 175"); a new row has none. Every row as it was before 2 Dec, word for word:
[todo-done](docs/history/todo-done.md#the-whole-list-as-it-was-on-2-dec-before-the-clean-slate).
The other to-do lists were merged in here on 2 Dec: [team-todo](docs/history/team-todo.md) (A1-E3),
[the plan's T-tasks](docs/plan.md), [the testing plan](docs/testing-plan.md),
[weak points](docs/history/weak-points-2026-11-30.md), [wrap-up](docs/wrap-up.md#6-the-order),
[status](docs/status.md), [the CAN plan](docs/can-plan.md#still-to-confirm-from-the-pdf) and
[tests](docs/tests.md).

## 1. Weak points in the simulator

From [weak points, 30 Nov](docs/history/weak-points-2026-11-30.md#what-to-fix-next); each scored before and after.

| # | What | Status |
|---|---|---|
| 317 | The speed loop overshoots 10-16 %: score `speed_loop:=smooth` on `--speed-steps` and rung 3, 2 runs each (with 163) | ⬜ |
| 163 | The sim car against its command: the backing legs end 1 m off | 🔧 |
| 318 | The heading at set-off: hold `ekf_global`'s yaw until the car has moved 2-3 m, then score the campus starts | ⬜ |
| 320 | The global costmap is 82 MB/s on the campus: send it once, then updates (or `ours_all_chunks`) | ⬜ |
| 321 | Frozen-wheel lock takes 9.4 s; Hybrid-A* 2.2 m off on the campus; diffusion inside full lock; idle `run_info` and `scripted_driver` | ⬜ |
| 306 | Ravensim: the car stays stuck after a hit, even in reverse (`sim-core` `step`) | ⬜ |
| 307 | Both EKFs' diagnostics say ERROR "No events recorded" while they publish | ⬜ |
| 274 | Ravensim's cameras have no noise, so the watchdog says FROZEN on jacks | ⬜ |
| 287 | `pixi run sim` sometimes takes ~240 s to start: time a cold start | ⬜ |
| 268 | `sim-check --ghost` FAILs with the default `mppi_lag` (the gap reads `nan`) | ⬜ |

## 2. The ladder and the virtual car

The plan: [wrap-up](docs/wrap-up.md#6-the-order) and [Proving it](docs/proving-it.md).

| # | What | Status |
|---|---|---|
| 277 | The rungs still to build: 6 (the lidar's costmap), 8 (the cameras), 9 (rules of the road), S (sensors) | 🟡 1-5 and 7 pass in Ravensim |
| 266 | Two step tests missing: a steering step on the ground, a lane change | 🟡 hold a speed done |
| 267 | One step-test harness for every path follower: a sideways step and a speed step, one table | ⬜ |
| 269 | A run log: every test run's commit, command, settings and result in one place | ⬜ |
| 270 | The car's scores beside the simulator's, same route (also T2.5, T2.7) | ⬜ after the car drives |
| 253 | The campus twin's pass test: a replayed drive scores within NDT's error of the real one | 🟡 built |
| 271 | The tests window's buttons pressed by a person beside a simulator; Linux | 🟡 |
| 273 | The lot twin fails and lacks the 10 % / 0.2 m rule; the route twin is unscored; cards 1, 3, 7, 8 have no rung | 🟡 |
| 278 | Screens step 6; the LADDER tab runs rung 1, Record, Open; old command names removed | 🟡 steps 1-5 |
| 309 | Rungs 1, 2, 4 fail under load beside three windows: lighter rungs or screens, or say so | 🟡 |
| 301 | Phase A on the virtual car: re-run after 285's fix, C++ and Rust ESP32 (303) | 🟡 |
| 272 | The jacks: free-wheel mass (20 kg) and drag are guesses; rear-wheel odometry; the panels don't show "on stands" | 🟡 |
| 313 | Rung 7: the prediction's doubt is loose; a 1 s WAIT beside a walker; the dev window draws the circle | 🟡 |
| 315 | The proving ground: traffic moving when no test runs; a cyclist | 🟡 |
| 23 | The nightly sim job: drop `continue-on-error` after green nights | 👀 |
| — | `pixi run replay <bag>`: a recorded drive into `replay.launch.py` in one command (today two: [try the car](docs/try-the-car.md#9-recording-and-the-work-at-home)) | ⬜ |

## 3. Position and maps

Phase 4 above holds the one lane map. Pages: [map tiles](docs/map-tiles.md), [maps from drives](docs/maps-from-drives.md).

| # | What | Status |
|---|---|---|
| 210 | NDT leads (`pose_source:=ndt`): the car refuses it until 261 and a real map | 🟡 challenger |
| 231 | AMCL in Rust: the campus (no 2D map yet), more runs | 🟡 |
| 121 | NDT's score floor on the campus: how high does a wrong pose score? | ⬜ |
| 175 | Three levels: a route level that hands the planner one 64 m chunk at a time, then score | 🔧 |
| 191 | Stops reset the drift: the parked yaw creep, before and after (the car) | 🔧 |
| 312 | `label-drive` and `map-area` read `video/*.ts`; movable things out of NDT's map | 🟡 video recorded |
| 322 | The map's kerbs inside the lidar's blind circle, when NDT is sure (a challenger) | ⬜ |
| 259 | Occupancy across passes, and 260 the offline pipeline, on real drives | 🟡 built |
| 216 | Kinematic-ICP: no gain in the sim; keep for the car or strip | 🟡 |

## 4. Planning and following

The one MPC and the trajectory are Phases 2-3 above. Folded into them: 213, 284, 326 (2.1),
324 (3.1), the smooth lane join (3.2), the map tiles and Lanelet2 rows (4.1-4.3).

| # | What | Status |
|---|---|---|
| 178 | Hybrid-A*: score again with `--runs 2` after the `far_step` fix | 🟡 |
| 177 | Steering-rate-aware lattice moves: worse on the box, cut inside the radius; keep or strip | 🟡 |
| 212 | Smooth MPPI: calmest, further off the path; keep or strip | 🟡 |
| 214 | Passing with a jerk limit: calmer, further off; keep or strip | 🟡 |
| 169 | Followers on the road ahead's line: `mpc_lag`, the campus live | 🔧 |
| 152 | The planner's and `mppi_lag`'s times on the Orin, then `stack:=car` (also M6) | 🔧 |
| 206 | The pedal: a joystick drive in the sim, tune `pedal_let_off` | 🔧 |
| 171 | No switch leaves a gap: respawn, age checks | 🔧 |
| 159 | The safety case: a throttle stuck wide open; the spine in the loop | 🔧 |

## 5. Behaviour and perception

| # | What | Status |
|---|---|---|
| 288 | Stop signs: the detector fires on a sign's back; a far sign holds APPROACH ~55 s; global EKF at (0, 0) still READY | 🟡 |
| 219 | Kerbs at speed: a 0.10 m kerb is never seen | 🔧 |
| 217 | A tracker with a motion model per kind: keep or strip | 🟡 |
| 215 | Patchwork++ ground for kerbs: real kerbs are its test | 🟡 |
| 262b | The learned lane finder: driven and scored; the car's pictures; neighbour lines wrong | 🟡 |
| 243 | Our models from Rust on the Orin (TensorRT); diffusion on the campus (also D3, T8.3) | 🟡 |
| 264 | The camera's lanes where they miss lines | 🟡 |
| — | Lidar clustering beyond a height band (T8.4); 200 labelled frames from the car (T8.1) | ⬜ |

## 6. Screens and the web pages

Pages: [hud](docs/hud.md), [car screens](docs/car-screens.md), [web screens](docs/designs/2026-11-27_web-screens.md).

| # | What | Status |
|---|---|---|
| 289 | The web pages: not the default yet (needs rung 1 on it); steps 5-6 | 🟡 steps 1-4 |
| 311 | The website: the official raven (University Communications, D2); steps 3, 5, 6 | 🟡 |
| 276 | The navigation view: the stop zone's box and local costmap seen live; Linux | 🟡 |
| 323 | Tint the 3D ground by cost in the developer window | ⬜ |
| 114 | The developer window on a slower laptop | ⬜ |
| 197 | Rerun (`view-bag`): Ben keeps or drops | 🔧 |
| — | Screens readable in daylight and at night (test F.8); the screens on the Pi 5 itself, boot and crash tests (T9.2, T9.6) | ⬜ |

## 7. Firmware and the last Python

| # | What | Status |
|---|---|---|
| 300 | The spine's test mode can't start while the Pi's frames stream: the team's choice | ⬜ |
| 176 | The last spine-core API items (a reviewed safety change) | 🔧 |
| 0b | The spine's state machine follow-up (Arsh) | ⬜ |
| 265 | Python left: `lane_pose`, `street_router`, the battery and radar drivers, `legacy_uart_bridge`, `rc_driver`, `camera_stream`, voxels | 🔧 |
| — | The RC's right stick: nine choices to check, then flash ([design](docs/designs/2026-11-22_rc-right-stick.md)) | 🟡 built |
| — | Flash the Rust Picos (wheel, sentinel); a spare Pico 2 and a 3.3 V CAN module | ⬜ |

## 8. Needs the car or the hardware lead

The steps: [try the car](docs/try-the-car.md), [car day](docs/car-day.md), [car setup](docs/car-setup.md).

| # | What | Status |
|---|---|---|
| 173 | Ours on the car: the seven blockers (158), then driven, recorded and scored (157) | ⬜ |
| — | The upgrade: the Orin to JetPack 7.2 (A2, A3, T1.3), the Pis to Ubuntu 24.04 (A4, T1.4), after a proven restore | 🔧 |
| 297 | Back up every car computer before any reflash (A1); find `best.pt` | ⬜ |
| 310 | The Orin's web page on the Orin | 🟡 built |
| 246 | Phases 0, A-E on the real car (247-251, 254, 255, 258, 261, 275): built, untested there | 🟡 |
| 304 | A laptop beside the real car, on its network | 🟡 |
| 325 | The wheel speed on the ESP32's page while the car rolls (Rust firmware) | 🟡 |
| 316 | The stop at B on the real car: test 4.3, then 10 point drives to a tape mark (T7.7) | ⬜ |
| 49b, 101 | A speed sensor on the driven wheels; then the brake follows a wish (C7, T3.5, T3.9) | ⬜ |
| 46, 49 | Steering and brake position sensors; 22o both front wheels' angles (B6, Q2, 207) | ⬜ |
| 14, 60, 61 | Weigh the car; the wheel diameter; the tracks; sensor positions (D1, T3.2, T6.1) | ⬜ |
| 67, 79 | The steering actuator's ends and centre; then brake and throttle (B5, T3.3) | ⬜ |
| 52b, 27 | Refit the car model; the `smooth` loop on the car; 104 phase B; 257 with a person aboard | ⬜ |
| 285 | The free wheels' spin-up on the real stands (`free_wheel_mass`); the preflight and `speed_loop.mode pi` | ⬜ |
| 37c, 25, 156 | Cameras on the Orin and the Pi, their calibration and the lidar's (C3, C4 freezes, T6.6, T6.7) | ⬜ |
| — | GPS: its driver on the car's ROS (C1, T6.4); `ekf_global` tuned for it (N7, Q18); IMU Allan variance (T6.5) | ⬜ |
| — | The GPS receiver (ZED-F9R) to 5 Hz: the contract expects 4.5 Hz, the car gives ~1 Hz; the Orin page's Nodes tab shows it amber until then (Ben, 3 Dec) | ⬜ hardware lead |
| — | A parked GPS report: fix rate, status, spread over 2 min, one verdict (today `ros2 topic echo`: [try the car](docs/try-the-car.md#11-when-the-gps-or-the-lidar-isnt-working)) | ⬜ |
| 218 | Kerbs on the car: record by a real 0.15 m kerb, then `kerbs:=true`; 120 the campus map against a drive | ⬜ |
| 299 | What each stop cuts; the brake on power loss; the e-stop input (B3, B4, Q3, Q6) | ⬜ hardware lead |
| — | CAN: U7 fitted, the actuators' wire counts, the rotors ([CAN plan](docs/can-plan.md#still-to-confirm-from-the-pdf), B7) | ⬜ hardware lead |
| — | Power: 5 V for the Pis, the 12 V rail, the Orin's supply, a wiring diagram, a 1 h soak (E1-E3, T4.1-T4.7) | ⬜ hardware lead |
| — | The network map, chrony, our stack at boot, stable device names (A6-A8, C8, T6.2) | ⬜ |
| 64, 100 | The first lot visit: datum, clocks, the fence, the site file; written permission (S-2, S-3) | ⬜ |
| 68, 74 | The car-ready checklist, a test card per session (S-1); the first moves | ⬜ |
| 92, 126 | The people named (e-stop person, safety driver); the hardware debug plan | ⬜ |
| 75, 76 | The localization Pi's machine file; Python's speed on the Orin | ⬜ |
| 71 | The hardware panel's actuator pages (the two-way ESP32 link) | ⬜ |
| #53 | The Rust ESP32's USB log on the car (Arsh) ([budget](docs/firmware.md#the-usb-logs-budget-2-dec-issue-53)) | ⬜ |
| — | Bring in what lived only on the car (D2); the battery reader or drop it (C9, T4.4) | ⬜ |
| — | The Mac as the operator station: measure the car's WiFi; a read-only network audit, the photo list | ⬜ |
| 65, 125 | The 2024-25 / 2025-26 teams' recordings: find them; rename their topics | ⬜ |
| 296 | CARLA once, on the lab's NVIDIA PC (Q31) | ⬜ |
| — | The car tests still ⬜ in [tests](docs/tests.md): 2.3, 3.9, 3.13, 4.8-4.18, 5.4, 5.5, F.8 | ⬜ |

## 9. The team decides

Also [Q1-Q34](docs/decisions.md) and its "Also waiting on the team".

| Question | Today |
|---|---|
| Reversing on long drives: cost more, or stay short? (122) | ours reverses where the plan says |
| The brake after boot, the steering on an e-stop | one constant each in `spine-core` |
| The RC's right stick, the left stick as one pedal, the failsafe on CH6 and CH2 | built, not flashed |
| The runaway rule trips on 0.05 m/s wheel noise (248) | unchanged: a safety lock |
| The indoor geofence with `stands:=true` (hallway tests) | the hallway tests use their own fence |
| `ROS_DOMAIN_ID` for the car and every laptop | 0-101 safe; never above 232 |
| The spine's arming rules: boot latched, arm on a 0 → 1 edge | Proposed |
| The GPS driver | `ublox_gps`, Tentative |
| N3: `respawn` on device nodes? | none today |
| 249: 87 GB an hour of recording: a big SSD (tell the hardware lead) | open |
| Owners for each area (Q33) | open |
| Rotate the leaked secrets (Q34, A5) | open |

## 10. Docs and process

| # | What | Status |
|---|---|---|
| 298 | The longest pages cut down (Phase 0.6): car-day, how-self-driving-works, testing-plan left | 🔧 |
| #50 | GitHub Pages: Arsh turns it on, then checks the site | 🟡 built |
| 292b | CI faster (file times, the car kit only when it changes): fork branch `cleanup-wip`, not wired in | ⬜ |
| — | The final report from the rungs ([wrap-up](docs/wrap-up.md#5-the-final-report)) | ⬜ |
| — | The language model's plan on screen (T9.7) | 🔧 |

## 11. Ideas kept, not picked

| Idea | When |
|---|---|
| 279 Ravensim's views for the job (`view:=drive`, `algo`, `where`, `sensors`) | after `pixi run screens` is used |
| 281 Better trees: kinds and sizes from OpenStreetMap and NDT's points | later |
| 282 Weather and light for perception tests: sun, night, rain, snow | after the learned lane finder is scored |
| 283 A lived-in campus: parked cars, people, cyclists, faded paint, signs | down the road |
| 108 Shadow mode: the drivers score themselves while a person drives | after real recordings |
| 96 A model builds our own algorithms from our recordings | after the car's data |
| 78 The talking model: explains, never drives | design first |
| Burn (pure-Rust inference) as a challenger to `ort`; candle and tract noted | after the Orin's TensorRT numbers |
| Learned scan models for AMCL, Transformer MCL, Scan Context | after real maps |
| zenoh (`rmw_zenoh`), if Fast DDS gives trouble on the car's WiFi (205); kiddo (200) | if needed |
| Learned state-space models of what the linear model misses | after hours of car logs |
| micro-ROS again | once the hardware is known |
| numpy above 2.3.5 in the `ml` environment | when coremltools passes 9.0 |
| "Two drive paths": the bridge refuses a second mux or heartbeat | later |
| A stop sign seen stays on the map | needs two rules first |
| The little robot's eyes on the HUD | later |
| The research backlog ([research ideas](docs/designs/2026-11-04_research-ideas.md)) | paused |

## 12. For the 2027-28 team

Learned models: each needs training data and GPUs we don't have this year (Ben, 28 Oct):
learned BEV (BEVFusion, BEVFormer); one network for perception, prediction and planning
(UniAD); world models (GAIA-1) and vision-language driving (EMMA); predicting others' paths
(MTR, Wayformer); state-space models (Mamba).
