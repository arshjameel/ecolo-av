# Every algorithm, 1 Dec: who leads, who challenges, and why

Ben, 1 Dec: "Lets maybe get a list of all the areas and the active, challenger and others
as well as positives and negatives of each. Basically why the leader is the leader and
what do we get by switching." And: "Ideally, I would like to switch to safe_mpc and maybe
a pathing that keeps on the correct side of the road. I am thinking comfort so the less
acceleration the better and the better safety ... Same with the mapping and all of that.
We created all these algorithms like lanelet but I don't think we are using them."

This page only reads what is already written down. **Nothing was run for it.** Each
number names its source. "Not scored" means no score exists. *Guess:* marks an opinion.

> **The short version**
> - **The car runs much less than the simulator.** On the car: a GPS-only EKF, the
>   lattice, `mppi_lag`, no behaviour, no kerbs, no lanes, and the speed loop in `open`
>   (the car coasts). The sim's `ours` adds the lane planner, behaviour, kerbs and the
>   lane finder in the EKF.
> - **Ben is right about Lanelet2: nothing uses it.** It is worse than that: **no lane
>   map runs on the car at all**, Lanelet2 or `lanes.yaml`. `car.launch.py` has no
>   `lane_route` or `lane_map` switch, and no lane map of a real place is in git.
> - **`mppi_lag` leads on comfort** everywhere: about half the sway of every MPC.
> - **`safe_mpc` can't be the team's default.** Its barriers are Ben's MASc research,
>   off by default (CLAUDE.md, "Outside the capstone's scope"). The team-legal one is
>   `mpc_lag_rs`: cheaper on CPU, rougher to ride.
> - **We don't score most of comfort.** "Sway" counts only the sideways wobble. Nobody
>   scores forwards acceleration or jerk in the league.

## Contents

1. [The short table](#1-the-short-table-one-row-per-area)
2. [Each area](#2-each-area)
3. [Ben's goals, mapped](#3-bens-goals-mapped)
4. [A "best by design" stack to aim for](#4-a-best-by-design-stack-to-aim-for)
5. [Built but not used](#5-built-but-not-used)

## Where the facts come from

| Source | What it gives |
|---|---|
| `ros/bringup/aav_description/config/stacks.yaml` | each level's champion, options, and the `ours` stack |
| `ros/bringup/aav_bringup/launch/car.launch.py` | what the car really starts (lines ~748-790) |
| `ros/drivers/aav_navigation/launch/navigation.launch.py` | the defaults the car inherits |
| [League, 16 Nov](league-results-2026-11-16.md) | every level scored inside `ours` |
| [League, 20 Nov](league-results-2026-11-20.md) | stage 2: challengers, planners, lanes, MPC vs MPPI |
| [League, 29 Nov](league-results-2026-11-29.md) | the followers; straight lines; `map_correction`; the goal snap |
| [Weak points, 30 Nov](weak-points-2026-11-30.md) | every area scored once; the five weakest links |
| [Trajectories design](designs/2026-11-30_trajectories.md) | tonight's challengers: the trajectory, the car command |
| [Our own planner](own-planner.md), [our own costmap](own-costmap.md), [trials](trials.md), [maps from drives](maps-from-drives.md), [barriers](barriers.md) | each area's detail |

**Three stacks** (stacks.yaml, `stacks:`):

| Stack | What | Who runs it |
|---|---|---|
| `best` | every level's champion | the league's baseline (`measure controllers`) |
| `car` | the champions approved for the car | `car.launch.py` (it doesn't read `stack:=` yet: its choices are hard-wired) |
| `ours` | every level we built, plus behaviour and kerbs | the simulator's default (`pixi run sim`) |

## 1. The short table: one row per area

| Area | On the car today | Sim default (`ours`) | Challengers | Built but unused or stripped |
|---|---|---|---|---|
| Pose (localization) | `ekf`: GPS + IMU + wheels | `ekf_lane` (+ the lane finder) | `ndt_ekf`, `kiss_ekf`, `kinematic_ekf`, `pose_source:=ndt` | AMCL (`amcl:=`, scored only, lot only) |
| Maps | empty map (`empty_map`); NDT only if `ndt_map:=` given | the world's map, lanes.yaml | KISS-SLAM maps from drives (`map-drive`) | the map editor; no map of the real lot yet |
| Route (which roads) | **none** | `lanes.yaml` (road graph) | Lanelet2 (`lane_graph:=lanelet2`) | Valhalla / campus router (`aav_routes`): built, not in any stack |
| Path planner | `lattice_rs` (Nav2's lattice, ported) | `lane` (right lane's centre; lattice off the map) | `lattice_rs_strong`, `lattice_rs_smooth`, `hybrid_rs`, `lane_lanelet2`, `lane_jerk`, `diffusion`; `goal_snap:=line`, `replan_from:=path`, `lane_corners:=clothoid` | Nav2's Smac 2D, NavFn, Theta* (gone 17 Nov) |
| Follower | `mppi_lag` (2000 samples, `map_correction:=slow`) | `mppi_lag_1k` | `mppi_lag_calm`, `mppi_lag_smooth`, `mpc_lag_rs`, `mpc_lag`, `mpc`, `mpc_full`; `reference:=trajectory` | Stanley, LQR, pure pursuit (`save/trackers-stanley-lqr-pp-2026-11-26`); research: `safe_mpc`, `mpc_data` |
| Smoother | ours (`aav_smoother`) | ours | none | Nav2's (gone 17 Nov) |
| Behaviour | **off** | `on` (road ahead + things) | `on_per_kind` | - |
| Costmap | `ours` (whole map) | `ours_all_chunks` | `ours_chunks` | Nav2's (gone 17 Nov) |
| Obstacles, kerbs, people | flat lidar scan + radar into the costmap; **kerbs off**, things off | kerbs `on`, things `on` | `patchwork`, `on_per_kind`, `voxels:=true` | the camera lane followers (`save/lane-followers`) |
| Lane costs (keep right) | **off** | **off** | `ramp`, `camera`, `both` | - |
| Stop zone, safety | stop zone, watchdog, geofence, e-stop, heartbeat | the same | `adaptive_brake:=true` (sim trial) | research: the CBF safety filter (shadow) |
| Speed loop | Motor Pi `speed_loop.mode: open` (coasts); ESP32 open-loop throttle | spine-core `default` (simulated) | Motor Pi `pi`; spine `smooth`, `lqi`, `firm` | - |
| Joystick, RC | `teleop_twist_joy` (stock); RC via ROS or RC direct | the same | `joy_teleop:=ackermann` (1 Dec) | - |
| Car command, trajectory | twists to ego | twists to ego | `car_command:=true`, `trajectory:=true`, `reference:=trajectory` (built 30 Nov-1 Dec, off) | - |

## 2. Each area

Scores are the sim's (Ravensim, Ben's Mac) unless it says "car". Sway: m/s² RMS, the
sideways wobble a passenger feels (smaller is calmer). "Off the path": metres.

### 2.1 Pose: where the car is

| Algorithm | What it is | Status | Best scores | + | − |
|---|---|---|---|---|---|
| `ekf` | robot_localization's two EKFs: GPS, IMU, wheels | **champion, the car** | campus 30 Nov: within 0.29-0.34 m; heading worst **17°** at set-off | simple, no map needed | heading wrong for the first metres; the car's GPS is 1-3 m, no RTK |
| `ekf_lane` | + the lane finder's lines as a sideways pose (TODO 155) | sim default | 17 Nov: sideways 9.2-9.6 → 6.9-7.8 cm (Univ. Dr.); 30 Nov campus heading worst 10° | better across the lane | needs paint and a lane map; nothing on the car |
| `ndt_ekf` | + NDT (Autoware's scan-to-map) into the global EKF | challenger, **closest** | 16 Nov: Univ. sway 0.063 → **0.046**, off centre 0.10 → **0.03 m**; 30 Nov heading **1-2°**, 0.13 m off | best position and heading | needs a lidar map (none of the real lot, TODO 63); stopped once on Univ. Dr. (2 of 3 runs) |
| `kiss_ekf` | KISS-ICP lidar odometry into the local EKF | challenger | 1 Nov (Gazebo): no clear win | drift 0.04 m / 100 m alone | needs the `kiss` environment |
| `kinematic_ekf` | Kinematic-ICP's idea, in Rust | challenger | 20 Nov: no gain in the sim (no wheel slip) | built for real wheel slip | never scored on real data |
| AMCL (`aav_amcl_rs`) | particle filter on a 2D map | scored only, never steers | lost itself (29 Oct, Gazebo); not run on the campus | ours in Rust | only the test lot has a 2D map |

**Why the leader leads:** `ekf` needs nothing but the GPS, so it runs anywhere.
`ndt_ekf` failed the rule on 16 Nov (one stop, one reverse) and needs a map.

**What switching would gain / cost:** `ndt_ekf` gains the heading (17° → 2°) and halves
the sway on the road. It costs a mapping drive of each place first, and the stop found on 16 Nov.

### 2.2 Maps

| Algorithm | What it is | Status | Best scores | + | − |
|---|---|---|---|---|---|
| Empty map | no map: the costmap from the sensors only | **the car** | - | nothing to make | the planner knows no roads |
| World maps (`.sdf` → 2D, `lanes.yaml`) | the sim's own maps; campus from OpenStreetMap (`pixi run campus`) | sim | - | exact | generated, not in git; sim only |
| NDT map from the EKF's poses (`ndt-map`) | clouds placed by the EKF | built | 33 cm off the truth's map (median) | simple | blurred walls |
| KISS-SLAM (`map-drive`, `map-area`) | KISS-ICP + loop closures + pose graph, fitted to GPS | **challenger, not on the car** | 19 Nov sim: map **2.3 cm** off; NDT on it 3.5-4.7 cm | the way to an NDT map of the real lot | "Not yet run on the car"; no loop closure seen in the sim |

**Why the leader leads:** the car has no map of anywhere real yet.
**What switching would gain / cost:** a mapped lot unlocks `ndt_ekf`, AMCL and a lane map.
It costs one recorded drive and a check that the real lidar sweep works.

### 2.3 Route: which roads, which lane

| Algorithm | What it is | Status | Best scores | + | − |
|---|---|---|---|---|---|
| `lanes.yaml` | road centre lines, Dijkstra, moved onto the right lane | sim default (inside `path:=lane`) | 16 Nov campus 6/6, 533-562 s, sway 0.088 | small, proven | 129 painted roads only on the campus |
| Lanelet2 (`lanelet-map`, Rust) | Lanelet2's `.osm`: lanes, neighbours, one way, stop lines | challenger (`path:=lane_lanelet2`) | 16 Nov campus 6/6 but **717 s**; Univ. 389 s vs 343 s | 517 roads; stop lines; lane changes | slower (service-road detours); its stop lines feed nothing yet (TODO 220) |
| Valhalla / campus router (`aav_routes`) | street routing to GPS waypoints | built | not scored | directions by a building's name | not in any stack; suggestions only |

**Why the leader leads:** `lanes.yaml` was as good and faster on both tours (16 Nov).
**What switching would gain / cost:** Lanelet2 gains more roads and stop lines. It costs
time on the campus until the detours go. **On the car neither runs** (see 3.3).

### 2.4 Path planner

| Algorithm | What it is | Status | Best scores | + | − |
|---|---|---|---|---|---|
| `lattice_rs` | Nav2's State Lattice in Rust, Reeds-Shepp moves | **champion, the car** | 30 Nov lot 4/4, 8 ms a plan; Univ. off centre **1.43 m, 58 % over the line** (16 Nov) | turning radius kept; reverses | no idea of lanes; 0.8 m swerve near a goal (29 Nov) |
| `lattice_rs_strong` | + a stronger smoother | in `lane`, off the map | Univ. 66 % over the line | no staircase | as above |
| `lane` | right lane's centre by the road graph; lattice joins it | **sim default** | 30 Nov Univ.: **0.07-0.10 m** off centre, **100 % in lane, 0 crossings**; box passed and back in 8.6-9.6 m | the only one that keeps right | needs a lane map; the join is 1 m sideways in 2 m (29 Nov: 7/12 legs on the straight) |
| `lane_jerk` | Apollo's piecewise-jerk QP for a pass | challenger | 20 Nov box sway 0.108 vs 0.148, but off the path 0.22 vs 0.11 | calmer pass | further off; tours barely pass anything |
| `hybrid_rs` | Nav2's Hybrid-A* in Rust | challenger | 20 Nov box sway **0.044** vs 0.218; 30 Nov campus sway 0.106 vs 0.218 but 2.2 m off its path, 1.4 m from goal | calmest ride | 74 % over the line (16 Nov); campus miss |
| `lattice_rs_smooth` | smooth lattice moves | challenger | 20 Nov cut inside the turning radius once | - | not drivable once |
| `diffusion` (Rust) | a model draws 16 paths, a guard checks, lattice behind | challenger | 20 Nov lot sway **0.022** (calmest), 100 % model plans; 26 Nov 6/8 legs, 0.62 m/s; 30 Nov 0.25 m inside full lock | calm | slower, got stuck; guard missed a too-tight turn |
| `goal_snap:=line` | the goal moved onto the car's line | challenger | 29 Nov: near-goal worst 0.76 → **0.28 m**; rung 5 pass | kills the goal swerve | one cell only (0.25 m) |
| `replan_from:=path` | replan from the old path, not the car | challenger | 29 Nov: no gain for `mppi_lag` | ratchet gone | not needed once `map_correction:=slow` |

**Why the leader leads:** the car's lattice keeps the turning radius and needs no map;
`lane` needs a lane map the car hasn't got.
**What switching would gain / cost:** `lane` gains the right side of the road (58 % → 0 %
over the line). It costs a lane map of the real place, and a gentler join first.

### 2.5 Follower (path tracking)

| Algorithm | What it is | Status | Best scores | + | − |
|---|---|---|---|---|---|
| `mppi_lag` | Nav2's MPPI in Rust, with the actuators' lag | **champion, the car** | 29 Nov lot sway **0.031**, campus **0.249**, all legs; straight + `map_correction:=slow`: wander 0.63 → **0.18 m** RMS | calmest everywhere; reads the costmap | 3.6 ms a tick, 29 % CPU; recovery crossed the line by up to 2.5 m |
| `mppi_lag_1k` | the same, 1000 samples | sim default | 20 Nov: no column worse, 1.8 ms a tick | half the CPU | not timed on the Orin (TODO 152) |
| `mppi_lag_smooth` | SMPPI's idea: sample the steering's change | challenger | 20 Nov lot sway **0.018**, but off the path 0.22 vs 0.14 | calmest of all | drifts off the path |
| `mpc_lag_rs` | our lag-aware MPC in Rust, a 0.3 m tube | **strongest challenger** | 29 Nov all legs; campus sway 0.461 (2× MPPI); **0.81 ms, 5 % CPU**; worst miss 3.40 m | 6× cheaper; reverses | sways twice as much; one campus miss |
| `mpc_lag` | the same in Python | reference | 29 Nov best recovery (5.7°), lost legs on the lot | recovers well | slow, loses legs |
| `mpc` (`aav_track`) | a plain MPC | challenger | 29 Nov quiet machine: 6/6 campus, sway 0.467 | - | rough |
| `safe_mpc` | `mpc_lag_rs` + barriers | **research, off** | 29 Nov straight: sway 0.253 (the roughest) | goes round a ghost | Ben's MASc: not the team's |
| `mpc_data` | DeePC | **research, off** | 30 Nov lot 3/4 legs, 11.9 ms | - | forward only |

**Why the leader leads:** every leg on every tour, and half the sway of any MPC (29 Nov).
**What switching would gain / cost:** `mpc_lag_rs` gains about 6× less CPU on the Orin.
It costs comfort: twice the sway on the campus.

### 2.6 Smoother

| Algorithm | What it is | Status | Best scores | + | − |
|---|---|---|---|---|---|
| ours (`aav_smoother`) | Nav2's velocity smoother, knowing it steers a car | **champion, everywhere** | 8 Nov: ego clipped 0-0.1 % of steering vs 9-15 % behind Nav2's | keeps the bend when slowing | no jerk limit |

**Why the leader leads:** the only one left. **Switching:** nothing to switch to.

### 2.7 Behaviour: the road ahead

| Algorithm | What it is | Status | Best scores | + | − |
|---|---|---|---|---|---|
| off | follower's own speed | **the car** | 16 Nov Univ. sway 0.074 vs 0.063 | less to go wrong | no stop signs, no hold for movers |
| `on` | the road ahead + things: stop law, hold for anything moving near | sim default | rung 7 (people) pass 3/3; `--movers-only` all pass (29 Nov) | stops for people | untested on the car |
| `on_per_kind` | a motion model per kind (Fast-Poly, OC-SORT) | challenger | 20 Nov: better lot, worse box; nobody walks on those tours | right model per thing | not scored with people |

**Why the leader leads on the car:** not yet tested there.
**Switching would gain:** stops for people and stop signs. **Cost:** a car test.

### 2.8 Costmap

| Algorithm | What it is | Status | Best scores | + | − |
|---|---|---|---|---|---|
| `ours` (whole map) | Nav2's layers in Rust | **champion, the car** | weak point 5: **82 MB/s**, 480 MB on the campus | simple | heavy on big maps |
| `ours_chunks` | the 64 m chunks round the car and route | challenger | 16 Nov: same drive, a third of the memory | light | - |
| `ours_all_chunks` | and the local costmap from chunks | sim default | 16 Nov: same times, half the memory | lightest | - |

**Why the leader leads:** the car's map is empty, so chunks save nothing there yet.
**Switching would gain:** fixes weak point 5 on big maps. **Cost:** almost none (*guess*).

### 2.9 Obstacles, kerbs, people

| Algorithm | What it is | Status | Best scores | + | − |
|---|---|---|---|---|---|
| Flat scan + radar + stop zone | lidar to a 2D scan | **the car** | `--obstacle` 0.74 m from the box (29 Nov) | proven | misses kerbs below 0.3 m |
| kerbs `on` (step finder) | sudden steps 0.10-0.5 m | sim default | 16 Nov stopped 0.80-0.82 m before a 0.3 m kerb; 30 Nov "held car" fixed (back up 4.86 m, `--kerb` 2/2) | sees kerbs | **off on the car** |
| `patchwork` | Patchwork++'s ground by patch | challenger | 20 Nov better on most columns, more left-right changes on the lot | finer ground | real kerbs are its test |
| `voxels:=true` | lidar as 0.25 m cubes | trial | 3 Nov: once drove through the post | sees low things | slower |
| things (`aav_things_rs`) | lidar cubes grouped into tracked things | sim default (with behaviour) | rung 7 found in 0.39 s | - | off on the car |
| RF-DETR detector | camera object detector (ONNX) | built | 99.3 % on Core ML (FP32) | - | FP16 loses boxes |

**Why the leader leads:** the kerbs and things have never run on the car.
**Switching would gain:** the car stops for kerbs. **Cost:** a car test; false kerbs could hold it.

### 2.10 Lane costs: the correct side of the road in the costmap

| Algorithm | What it is | Status | Best scores | + | − |
|---|---|---|---|---|---|
| off | no lane costs | **champion, everywhere** | - | - | the lattice crosses the centre line |
| `ramp` | lane map's roads, cheapest at the right lane's centre | challenger | 15 Nov campus: over the line 75 % → 2-27 % (2 runs); 16 Nov: a tie once `path:=lane` | works with any planner | needs a lane map |
| `camera` | the same from the lane finder's lines | challenger | 20 Nov: off centre 1.41 → 1.35 m; over the line 52 % → 41 % | no map needed | barely helps; misses lines |
| `both` | map where it has one, camera elsewhere | challenger | not scored | - | - |

**Why the leader leads:** `path:=lane` already keeps right in the sim, so `ramp` tied.
**Switching would gain:** a keep-right push for the lattice and the car. **Cost:** a lane map, or weak camera lanes.

### 2.11 Stop zone and safety locks (never swapped)

| Algorithm | What it is | Status | Best scores |
|---|---|---|---|
| Stop zone (`aav_stop_zone`) | Nav2's collision_monitor stop, ported | **everywhere** | 0.74-0.86 m before a box or a post (29-30 Nov) |
| Watchdog, geofence, e-stop, heartbeat | the locks | **everywhere** | 15 of 15 faults stopped the car; frozen odom slowest (9.4 s, 7.8 m) |
| One stopping law (`stop_law.py`) | S(v) from the brake, lags, speed loop | everywhere | stop-point 0.07-0.22 m (predicted 0.10-0.30) |
| Adaptive brake | brakes harder if the car slows less than modelled | sim trial | not in the league |
| CBF safety filter (`aav_safety_filter_rs`) | trims (v, w) to keep the car able to stop | **research, shadow** | not run in Ravensim |

The locks are never swapped out (CLAUDE.md, "Everything is a drop-in").

### 2.12 Speed loop: throttle and brake

| Algorithm | What it is | Status | Best scores | + | − |
|---|---|---|---|---|---|
| Motor Pi `open` | speed ÷ full-throttle speed; brakes only below 0.05 m/s | **the car** (`legacy.yaml`) | not scored | 2025-26's, simple | **coasts past B**; no brake while moving |
| Motor Pi `pi` | feed-forward + PI on the wheel speed, throttle or brake | built, not on | not scored on the ground | brakes while moving | needs the wheel speed and test 4.3 |
| ESP32 open loop | 475 forward / 525 reverse start, 2.2 rad/s steering | the car (RC direct) | - | - | no feedback |
| spine `default` | spine-core's PI | sim default | 30 Nov: **overshoot 10-16 %**, 11-13 s to settle | - | weak point 2 |
| spine `smooth` | gentler start | challenger | 16 Nov: a tie | calmer start | overshoot not scored |
| spine `firm` (+ `smooth` models) | stiffer | challenger | 16 Nov: stops without overshoot, but 23 % more left-right changes | stops on time | rougher |
| spine `lqi` | one signed acceleration | challenger | 16 Nov: slower (173 vs 157 s) | - | MPCs can't model it |

**Why the leader leads:** `open` is what the 2025-26 team proved; `pi` waits for a ground test.
**Switching would gain:** the car brakes while moving and stops at B. **Cost:** a car day (test 4.3).

### 2.13 Joystick and RC

| Algorithm | What it is | Status | + | − |
|---|---|---|---|---|
| `teleop_twist_joy` (stock) | the stick is a turn rate | **the car** | stock, proven | can't steer at a standstill (Q27) |
| `joy_teleop:=ackermann` (`aav_joy_teleop_rs`) | the stick is the wheels' angle | challenger, 1 Dec, **untested on the car** | steers at a standstill | new |
| RC via ROS / RC direct | ESP32 reads the sticks | the car | a person outranks all | - |

Not scored: people's drivers have no league.

### 2.14 The car command and the trajectory (tonight's challengers)

| Algorithm | What it is | Status | Best scores | + | − |
|---|---|---|---|---|---|
| Twists to ego | speed + turn rate; ego turns it into a steering angle | **everywhere** | - | stock mux works | P2, P3, P7: no steering at rest, no acceleration ahead |
| `trajectory:=true` | behaviour writes pose, speed, accel, time (forward-backward pass, Autoware's idea) | challenger, built 1 Dec | not scored ("not yet in Ravensim or the league") | one plan in time | **jerk not limited yet** |
| `reference:=trajectory` | the followers take their speed from it | challenger, built 1 Dec | pretend car only | speed ahead of time | needs `trajectory:=true` + behaviour |
| `car_command:=true` | the steering angle beside each twist, to ego | challenger, built 30 Nov | not scored | steers at rest, no `atan` | ego ignores the acceleration for now |

**Why the leader leads:** these were built tonight; nothing is scored.
**Switching would gain:** a smoother speed (feed-forward) and no slow-speed steering noise.
**Cost:** a new message chain to prove, rung by rung.

## 3. Ben's goals, mapped

### 3.1 Comfort: the least acceleration

| Comfort part | What gives it today | Scored? |
|---|---|---|
| Sideways wobble ("sway") | `mppi_lag` (+ `map_correction:=slow`); `mppi_lag_smooth` the calmest | **yes**: `drive_metrics.sway`, every league |
| Sideways push in bends (total lateral accel) | the trajectory's curve cap √(a_lat / k); the smoother | **no**: sway subtracts a 4 s average, so a long bend counts nothing |
| Forwards acceleration and braking | the smoother's limits; the stop law | **only at A to B** (`atob_score.py`: hardest slowing 0.73-0.82 m/s²) |
| Jerk | nothing limits it (trajectory: "Jerk: not limited yet") | **only at A to B** (`peak_jerk`) |
| Speed overshoot | the speed loop | `--speed-steps` (10-16 % overshoot) |
| Steering activity | `mppi_lag` least (0.185 rad/s RMS, 29 Nov straight) | yes, the straight tour only |

**The gap:** the league doesn't score forwards acceleration, jerk or total lateral
acceleration. To pick "the least acceleration" we must add those columns first
(`tools/drive_metrics.py` has `accelerations` and `peak_jerk` already; *guess:* a small change).

### 3.2 Safety

| What | Today |
|---|---|
| The locks | every fault stops the car (30 Nov: 15 of 15) |
| Things in the way | stop zone 0.74 m from a box; kerbs on in the sim only |
| People | behaviour `on`: rung 7 pass 3/3, in the sim only |
| On the car | behaviour, things and kerbs are **all off** |

The biggest safety gain on the car is *not* a new follower. It is turning on what the
sim already runs (behaviour, things, kerbs), each after its own car test.

### 3.3 The correct side of the road

| Piece | Built | In the sim's `ours` | On the car |
|---|---|---|---|
| Lane planner (`path:=lane`) | yes | **yes** | **no**: `car.launch.py` has no `lane_route` or `lane_map` |
| Lane map (`lanes.yaml`) | the campus's from OpenStreetMap; a road world | yes | **none**: no real place's map in git |
| Lanelet2 routing (`lane_graph:=lanelet2`) | yes | no (a challenger) | no |
| Lane costs (`ramp`) | yes | no | no |
| Lane finder as a pose (`lane_pose`) | yes | yes | no |

So today **nothing keeps the car on the right side of the road**. In the sim, `path:=lane`
does it well: 0.07-0.10 m off the lane's centre, 0 crossings (30 Nov).

### 3.4 `safe_mpc`: the rule, plainly

| | |
|---|---|
| What it is | `mpc_lag_rs` with `mpc_barriers:=true`: control barrier functions in the MPC |
| The rule | CLAUDE.md, "Outside the capstone's scope": the barriers are Ben's MASc research, **off by default**, not a team deliverable; "don't turn it on by default". The trajectories design (D7) keeps that |
| Its scores | 29 Nov straight: all legs, sway **0.253** (the roughest of five); lot sway 0.053 vs `mppi_lag`'s 0.024 |
| To make it the default | Ben would have to reverse the rule, and the proofs stay out of the repo |
| The team-legal option | `mpc_lag_rs`, no barriers |

| Team-legal option, 29 Nov | `mppi_lag` | `mpc_lag_rs` |
|---|---:|---:|
| Lot sway | **0.031** | 0.056 |
| Campus sway | **0.249** | 0.461 |
| Campus worst off the path (m) | **1.28** | 3.40 |
| Straight wander, with `map_correction:=slow` (RMS m) | **0.18** | 0.27 |
| Tick (ms) / CPU | 3.60 / 29 % | **0.81 / 5 %** |

For comfort, **`mppi_lag` wins**. `mpc_lag_rs` wins only on CPU.

### 3.5 Mapping

| Need | Tool | State |
|---|---|---|
| A 3D map for NDT | `map-drive` (KISS-SLAM) | sim-proven (2.3 cm); never on a real drive |
| A 2D map for the planner, AMCL | the same | the same |
| A lane map for `path:=lane` | `lanes.yaml` or Lanelet2 `.osm` | the campus's from OpenStreetMap, generated; **none of the lot** |
| Fixing a map by hand | `pixi run map-edit` | built |

## 4. A "best by design" stack to aim for

*Guess, from the scores above.* Each row is a target, not a decision.

| Area | Aim for | The evidence today | Score next (before it can be champion) | Risk |
|---|---|---|---|---|
| Maps | a KISS-SLAM map of the real lot, then its lane map | sim: map 2.3 cm off | one recorded drive: `pixi run record-drive`, then `pixi run map-drive bags/<drive>` | the real lidar's sweep; no loop closures seen |
| Pose | `ndt_ekf` where there's a map, `ekf` elsewhere; hold the heading at set-off | heading 17° → 1-2°; Univ. sway 0.063 → 0.046 | `pixi run measure controllers --ndt-ekf --tours lot campus university --runs 3` | the 16 Nov stop; no map = no NDT (TODO 210, 318) |
| Route | `lanes.yaml`; Lanelet2 once its stop lines feed behaviour and its detours go | Lanelet2 717 s vs 533-562 s | `measure controllers --stacks ... path:=lane_lanelet2 --tours campus university --runs 3` | slower routes |
| Path | `lane` + `goal_snap:=line` on mapped roads; lattice off them | 0.07-0.10 m off centre, 0 crossings | first a gentle lane join; then the `straight` tour with a lane map: `measure controllers --tours straight lot university --runs 3`; `pixi run ladder run 5` | today's join: 7/12 legs on the straight |
| Follower | `mppi_lag` (`map_correction:=slow`); 1k samples on the Orin | calmest everywhere | Orin timing (TODO 152); `measure controllers --trackers mppi_lag mpc_lag_rs --tours straight lot campus --runs 3` (D6) | CPU on the Orin |
| Speed profile | `trajectory:=true reference:=trajectory`, **with a jerk limit** | not scored | rung 4; `sim-check --speed-steps`; the league with new accel and jerk columns | new chain |
| Car command | `car_command:=true` | not scored | rungs 2-3, the bench | ego and the mux |
| Smoother | ours | the only one | - | - |
| Behaviour | `on` | rung 7 pass 3/3 | `pixi run ladder run 7`; on the car, a walker test | false holds |
| Costmap | `ours_all_chunks` | half the memory, same drive | `measure bandwidth` on the campus (weak point 5) | small |
| Kerbs | `on` (held-car fix) | 0.80 m before a kerb | `pixi run sim-check --kerb`, then a real kerb | false kerbs |
| Lane costs | `both` as a second keep-right push (*guess*) | `ramp` 75 % → 2-27 % over the line | `tools/lane_score.py` on Univ. Dr. with the lattice, 3 runs | weak camera lanes |
| Speed loop | Motor Pi `pi`; spine `smooth` | `default` overshoots 10-16 % | `sim-check --speed-steps` `smooth` vs `default` (TODO 317); car test 4.3 | brake on the ground |
| Joystick | `ackermann` after a car test | not scored | the bench, then stands | new driver |
| Safety locks | unchanged | 15 of 15 faults | - | - |

## 5. Built but not used

| Thing | Where | State |
|---|---|---|
| **Lanelet2 routing** | `lanelet-map` crate; `lane_graph:=lanelet2` | a challenger since 16 Nov; in no stack; its stop lines feed nothing |
| **`lanes.yaml` on the car** | `path:=lane` | the sim's default, but the car can't start it |
| Street routes, campus directions | `aav_routes` (Valhalla) | in no stack, not scored |
| Diffusion planner | `aav_diffusion_rs`, `aav_diffusion_planner` | a challenger; on the car only with `diffusion_trial:=true` (0.5 m/s) |
| Hybrid-A* | `planner_search:=hybrid` | a challenger; calmest, leaves the lane |
| Smooth lattice moves, 32 headings | `lattice_moves:=smooth`, `lattice_headings:=32` | trials |
| Clothoid corners | `lane_corners:=clothoid` | a tie (17 Nov) |
| Jerk-limited pass | `lane_pass_shape:=jerk` | a challenger |
| The MPC's corridor | `mpc_lag_corridor:=true` | off; scored 26 Nov (tag `save/corridor-2026-11-29`) |
| `mpc`, `mpc_full`, `mpc_lag` | `aav_track` | challengers / reference |
| `mppi_lag_smooth`, `mppi_lag_calm` | `stacks.yaml` | challengers |
| `kiss_ekf`, `kinematic_ekf`, AMCL | localization | challengers, scored only |
| KISS-SLAM maps, the map editor | `map-drive`, `map-edit` | built; never on real data |
| Lane costs `ramp`, `camera`, `both` | the costmap | challengers |
| `patchwork`, `voxels:=true` | perception | challengers |
| `on_per_kind` | things | a challenger |
| Adaptive brake | `adaptive_brake:=true` | a sim trial |
| Plain-English driving | `aav_language` | built; not a stack level |
| The car command, the trajectory, the Ackermann joystick | 30 Nov-1 Dec | challengers, not scored |
| **Research, off by default** | `safe_mpc` (barriers), `aav_mpc_data`, `aav_safety_filter_rs` | Ben's MASc, not the team's |
| **Stripped, with a tag** | Stanley, LQR, pure pursuit (`save/trackers-stanley-lqr-pp-2026-11-26`); the camera lane followers (`save/lane-followers`); stock AMCL (removed 20 Nov, TODO 232; `save/nav2-amcl`); the Python safety twins (`save/python-*`) | scores kept in the league pages |
| **Removed** | Nav2 (17 Nov), Gazebo (16 Nov) | [Nav2, as it was](history/nav2-as-it-was.md) |
