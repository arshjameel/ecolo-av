# aav_mpc_lag

**The one MPC** (3 Dec, [design](../../../docs/designs/2026-12-03_one-mpc.md)): the
lag-aware MPC in Rust, with every MPC variant's best parts always on. It plans the steering
and the set speed through the car's own lags, follows a smoothed line, costs the sideways
jerk, takes the trajectory's speed, keeps off things by barriers, and knows the steering's
deadband. A challenger to `mppi_lag` (`tracker:=mpc_lag_rs`); the name stays `mpc_lag_rs`
for now (a rename to `mpc` can follow).

```
navigator --FollowPath--> mpc_lag_rs --cmd_vel_nav--> velocity_smoother
   -> stop zone -> /drivers/nav/cmd_vel (twist_mux 20) -> ego
```

| Part | On | Section |
|---|---|---|
| The lag model (speed loop, throttle, brake, steering motor and linkage, dead times) | always | [Crate](#crate-mpc-lag) |
| The steering's deadband in the plan | always (vehicle.yaml's `steer_deadband`) | [The steering](#the-steering-in-the-model-3-dec) |
| Forward and back | `reversing:=true` | [Forward and back](#forward-and-back-todo-213) |
| The tube (±0.3 m) | always | [The tube](#the-tube-ben-21-nov) |
| The smoothed line, the sideways jerk's cost | always | [Calm](#calm) |
| The trajectory's speed | while a fresh one comes; else the cruise | [Interface](#interface) |
| The barriers (the ghost, what the lidar sees) | always | [Barriers](#barriers) |
| The corridor (the lane's lines) | `mpc_lag_corridor:=true` (a challenger) | [The corridor](#the-corridor-ben-26-nov-a-challenger-off-by-default) |

What went on 3 Dec (git tag `save/mpc-variants`): the Python MPCs (`aav_track`'s `mpc`,
`mpc_full`, `mpc_lag`), the league's `mpc_smooth`, `mpc_calm`, `safe_mpc`, and the switches
`mpc_lag_reference:=`, `mpc_lag_lateral_jerk:=`, `mpc_barriers:=`.

## Overview

| Part | What it is |
|---|---|
| `crates/mpc-lag` | the maths, no ROS: the path, the car model in the path's frame, the QP, the tracker |
| `crates/mpc-node` | the ROS node, binary `mpc_lag_rs` (rclrs): messages in and out only |
| `config/mpc_lag_rs.yaml` | its own settings: every part on (calm, the tube, the barriers' things topic and gamma); first the Python `mpc_lag`'s gains |

| | Rust `mpc_lag_rs` |
|---|---|
| A tick on a Mac (U-turn at 2 m/s) | 0.75 ms mean, 2.4 ms worst (the Python's: 5.3 ms, 26 ms) |
| Reversing | yes since 20 Nov (TODO 213, `gears.rs`): it stands at each cusp (under 0.05 m/s) and plans backwards at the reverse limit |
| The lot tour with `--reversing` (20 Nov, one run) | 4 of 4 legs; 3.4 m and 4.4 m backwards, a stop at each cusp; off the path 0.16 m mean, 0.65 worst; sway 0.054 m/s²; a tick 0.75 ms |

```sh
pixi run sim world:=test_lot tracker:=mpc_lag_rs
pixi run measure controllers --trackers mpc_lag_rs mppi_lag --tours lot --reversing
```

### Forward and back (TODO 213)

```text
   forward  ─────────►  cusp  ◄───────── backwards  cusp  ─────────► forward
   stretch 0          (stand)  stretch 1          (stand)  stretch 2
```

| Step | What |
|---|---|
| Cut | the path is cut where a segment turns against its pose's yaw (`gears.rs`, as `gears.py`) |
| Mirror | a backwards stretch goes to the MPC turned round: yaw + pi, speed and steering negated. The same bicycle about the rear axle, so the model needs no change |
| Speed | backwards, the MPC plans up to `max_reverse_speed` (vehicle.yaml's, with `reversing:=true`; 0 refuses a path that reverses) |
| Stop | each stretch ends at its cusp, so the plan slows to 0 there; within 0.3 m it holds 0 |
| Change | the next stretch once the car stands (under 0.05 m/s) within 0.3 m; or after standing 2 s within 1.5 m (a lock held it short). The estimate's steering turns round with it |
| Goal | checked on the last stretch only; the progress check starts again at each stretch |

### The tube (Ben, 21 Nov)

Ben: "It doesn't need to be super aggressive sticking to the line so that it doesn't
oscillate so much."

```text
   cost on e_y
     │\                 /
     │ \               /
     │  \_____________/      ← flat: no pull to the centre
     └──────┼─────┼──────  e_y (m)
          -tube    +tube
```

| Setting | What |
|---|---|
| `mpc_lag.tube` (m; the node's own default 0 = off) | e_y is costed only beyond it: its target is e_y clipped to ±tube, so inside the tube the plan keeps the line it has. Heading, steering and speed are costed as before |
| `config/mpc_lag_rs.yaml` | **0.3 m** (tuned 21 Nov: University Drive's sway 0.251 to 0.160, every leg); `0`: off. Tuned there only: the launch switch `mpc_lag_tube:=` went on 3 Dec |

Tested: `closed_loop.rs` `in_the_tube_it_holds_its_line_and_outside_it_comes_back` (0.15 m
off: it keeps its line and steers less; 1 m off: back inside 0.25 m, at 1 and 3 m/s).

### The steering in the model (3 Dec)

The team lead, 2 Dec: "stearing is an issue and we need to model that in the MPC so that we
account for it."

```text
command ─> dead time ─> deadband ─> motor (rate) ─> linkage (lag) ─> wheels (+ offset)
```

| Piece | vehicle.yaml (`actuators:`) | In the estimate | In the plan |
|---|---|---|---|
| Rate | `steer_rate` 0.8 rad/s (ego's 0.6 the limit) | yes | yes, and each command within it |
| Lag | `steer_lag` 0.1 s | yes | yes |
| Dead time | `steer_dead_time` (unset: 0) + the MPC's `mpc_lag.latency` 0.1 s (`config/mpc_lag_rs.yaml`) | the queue | whole ticks |
| Offset | `steer_offset` 0 | yes | yes |
| Deadband | `steer_deadband` 0.005 rad | yes | **since 3 Dec**: the prediction holds the motor's target for a smaller change; the slopes stay smooth (a deadband would flatten them). Not while a barrier is near: a plan held straight at a thing dead ahead has no side to turn to |

The same numbers `mppi_lag`'s `LagModel` takes (`vehicle.mpc_lag_rs_params`).

On the pretend car (`closed_loop.rs`, `told_the_steering_s_deadband_it_sways_less`; `--
--nocapture` prints it), its steering ignoring changes under the band, the MPC told the
band against not told (0). Sway summed over four paths (a staircase, a wiggly bend, a clean
bend, 0.5 m off a straight), m/s²; mean off the path, summed, m:

| Band, speed | Told: sway · off | Not told: sway · off |
|---|---|---|
| 0.01 rad, 1 m/s | 0.036 · 0.134 | 0.037 · 0.130 |
| 0.01 rad, 2 m/s | **0.179** · 0.154 | 0.184 · 0.152 |
| 0.02 rad, 1 m/s | **0.038** · 0.133 | 0.041 · 0.132 |
| 0.02 rad, 2 m/s | **0.194** · 0.154 | 0.200 · 0.154 |
| 0.04 rad, 1 m/s | **0.046** · 0.152 | 0.050 · 0.138 |
| 0.04 rad, 2 m/s | **0.227** · **0.159** | 0.258 · 0.179 |

Less sway everywhere (3 to 12 %), as close to the path within 5 mm a path. The deadband
in the estimate alone (before 3 Dec) barely helped: 0.242 against 0.258 at 0.04 rad, 2 m/s.
Tried and dropped: sending a small change just past the deadband (it chattered at 0.04 rad).

### Calm

The league (2 Dec): the MPC swayed about twice `mppi_lag`, and it was not its model. It
followed every small bend of the planner's path, one best answer a tick. Two answers, both
always on since 3 Dec (the league's `mpc_calm`: University's sway 0.123 to 0.050):

```text
   raw      ──┐  ┌──────┐     ┌───      each step of a lattice cell: steering
              └──┘      └─────┘
   smooth   ──╮__╭──────╮_____╭───      the path averaged over ±2 m first
```

| Part | What | Setting (`config/mpc_lag_rs.yaml`) |
|---|---|---|
| The smoothed line (`smooth.rs`, `Reference`) | each point of the path the mean of its neighbours within ±2 m (a point every 0.1 m, triangle weights; the window shrinks near the ends, so they stay put). A straight line stays straight; a bend of radius R moves in about window² / (12 R) | `mpc_lag.reference: smooth`, `mpc_lag.smooth_window: 2.0` m (`raw`: the path as it comes) |
| The sideways jerk (`tracker.rs`, `lateral_jerk`) | a cost on (v² / L · the wheels' change a tick / dt)² along the plan | `mpc_lag.lateral_jerk: 0.03` (0 = off) |

On the pretend car (`closed_loop.rs`, `a_smoothed_line_and_the_jerk_cost_ride_calmer`;
`-- --nocapture` prints it, `CALM_SWEEP=1` the other windows and weights). Sway (m/s²,
the league's definition) · left-right changes /100 m · worst off the **raw** path (m):

| Path, 2 m/s | raw | smooth | smooth + jerk 0.03 |
|---|---|---|---|
| a lattice's staircase | 0.175 · 38 · 0.12 | 0.070 · 18 · 0.05 | **0.055** · 18 · 0.05 |
| a bend with a ±0.05 m wiggle | 0.193 · 52 · 0.07 | 0.059 · 6 · 0.10 | **0.048** · 0 · 0.11 |
| a clean 8 m bend | 0.073 · 0 · 0.01 | 0.054 · 0 · 0.06 | 0.046 · 0 · 0.07 |
| the U-turn (3.6 m bends) | 0.323 · 7 · 0.10 | 0.274 · 5 · 0.13 | 0.241 · 5 · 0.20 |

| Tried | Found |
|---|---|
| Windows 0.5, 1, 1.5, 2, 3 m | under 1 m barely helps (a 0.1 m step still steers); 3 m cuts the U-turn's bends by 0.22 m. **2 m** |
| The jerk cost alone, 0.001 to 0.1 | it scales with v⁴: little at 1 m/s; at 2 m/s 0.03 takes the staircase to 0.088. Best on top of the smoothing |
| The cost on the sideways push itself (v²κ) | not tried: it is `q`'s wheels − r term again, scaled by v², and it fights a real bend |

| Ravensim, 2 Dec (2 runs, `docs/league-results-2026-12-02.md`) | Legs | Sway lot | Sway Univ. |
|---|---|---|---|
| raw | 14/14 | 0.046 | 0.123 |
| smooth (`mpc_smooth`) | 14/14 | 0.040 | 0.093 |
| smooth + jerk 0.03 (`mpc_calm`, now the one MPC) | 14/14 | 0.038 | 0.050 |

### The corridor (Ben, 26 Nov; a challenger, off by default)

Ben: "maybe instead of a line we use two lines and the car just needs to stay between
them" ([design](../../../docs/designs/2026-11-26_corridor.md)).

```text
   left line  ─────────────────────────────────────
              ↑ left room = to the line − half the car − margin
   the plan   ═════════════════════════════════════   free anywhere in between
              ↓ right room
   right line ─────────────────────────────────────
```

| Part | What |
|---|---|
| The clip | e_y's target is e_y clipped to **[−right room, +left room]** at each point of the horizon, not to ±tube. The same QP |
| The room | to that side's lane line, less half the car (vehicle.yaml's `body.width`, never copied) and `corridor.margin` (0.2 m); below 0 is 0 (a lane narrower than the car: keep to the plan) |
| The lines | the lane map (`lanes.yaml`, read once by `behaviour-core`'s reader, as the behaviour planner reads it): the car's own lane, its two painted lines, measured from the plan's point (a plan off-centre gets a lopsided room) |
| No lane there | the ±tube, as before. Backwards stretches: the tube too |
| The goal | the room shrinks to 0 over the last 5 m, so the car comes to the goal (Nav2's 1 m check) |
| `corridor.rs` | `Corridor` (a room every 0.5 m along the path), `Room`, `Keep`, `Lines`, `Lanes` (the map, `Frame`: odom in map), `target` |
| `Geared` | `set_lanes`, `set_frame`: each forward stretch's corridor made when the path comes (in m along it, so the map correction's moves don't change it) |
| Status | `corridor_left_m`, `corridor_right_m` (nan: no lane here) |

| Switch | What |
|---|---|
| `mpc_lag_corridor:=true` | sim.launch.py and navigation.launch.py: the corridor on. Its lane map: `lane_route:=`'s (the sim's `path:=lane`), else `lane_costs:=`'s, else `lane_map:=`'s. None: a warning, the tube only |
| `corridor.lane_map`, `corridor.half_width` | the node's: set by the launch (`vehicle.mpc_lag_corridor_params`) |
| `corridor.margin` | `config/mpc_lag_rs.yaml`: 0.2 m |

Why the lane map, not `/world/road_ahead`'s edges or the camera's lines: it is there on
University Drive with `path:=lane` (the planner reads the same file), needs no
`behaviour:=true lane_map:=` (which also moves the road ahead's line), and no frame-by-frame
lag. The camera's lines (`/perception/lane/geometry`) are left for where there is no map.

```sh
pixi run measure controllers --trackers mpc_lag_rs --tours university --reversing \
  --runs 2 --launch path:=lane mpc_lag_corridor:=true
```

| University Drive, 26 Nov (2 runs, `path:=lane`) | Legs | Sway (m/s²) | The straight's sway | In the lane | Over the centre line | Past the kerb |
|---|---|---|---|---|---|---|
| the tube (0.3 m, the default) | 6/6 | 0.171 | 0.107 | 100 % | 0 % | 0 % |
| the corridor | 5/6 | 0.175 | 0.137 | 100 % | 0 % | 0 % |

The lost leg: the car stopped 1 m off its lane's centre at a goal (the goal check is 1 m),
and the next plan found the car didn't fit at its start. Not yet better than the tube.

Tested: `corridor.rs` (a straight lane, a lopsided one, one narrower than the car, no lane,
the lane map through a frame); `closed_loop.rs` `in_the_corridor_it_holds_its_line_and_outside_it_comes_back`
(1.2 m left in a lopsided lane: held, where the tube pulls it back; 1.2 m right: back
inside 0.55 m; its body never over a line; 1 and 3 m/s), `a_lane_narrower_than_the_car_keeps_it_on_the_plan`,
`with_no_lane_known_the_corridor_is_the_tube` (the same commands); `geared.rs` (forwards
only).

### Barriers

Always on since 3 Dec. The tracker follows its path, even into an object. With keep-out
circles set, the plan may only creep up to them. The idea: Ali, Shen and Hashim's linear MPC
with control barrier functions (`docs/acknowledgements.md`).

```text
   H = (the body's middle to the circle's centre)² − radius²
   the rule, each tick of the plan:   H(next) ≥ (1 − gamma) · H(now)
```

| Part | What |
|---|---|
| `barrier.rs` | `Circle` (in the path's frame; `from_world`), H, its slope, `met_within`, `room_to_stop`, `Rules` (`gamma` 0.05, `ahead` 0.8 m, `weight`, `stop`: the stopping law) |
| `MpcLag::set_barriers(rules, circles)` | the rule as rows of the QP, linear in the plan's change, with a slack a tick, each row (its slack too) scaled to length 1; none set: the tracker as it was |
| The stop rule | holding its steering, the car would meet the circle within S(v) and its own wait: the set speed ramps to 0. S(v) is the one stopping law (`ego_core::stop_law::StopCurve`), ego's and the behaviour planner's |
| `Report` | `barrier` (m to the nearest edge), `barrier_slack` (m², the rule broken in the plan), `barrier_stop` |

Where the circles come from (the node): each thing's centre and width, with the car's own
radius and a margin. Forward stretches only. The status gains `barrier_m`,
`barrier_slack_m2`, `barrier_stop`.

| Source | Topic (`barriers.*`) | Runs with |
|---|---|---|
| The ghost, a pretend person | `topic`: `/safety/ghost/marker`, set by the launch only with `ghost:=true` (empty otherwise: the car never subscribes it, 3 Dec) | `ghost:=true` |
| What the lidar sees (`aav_things_rs`) | `things_topic`: `/world/things`; the nearest `things_max` (8) | `things:=true` (our stack's default with a lidar) |
| The local costmap | not read: cells, not circles | - |

A thing is taken where it is now; its speed is not used yet (the design's O2).

| Parameter | Default | Means |
|---|---|---|
| `barriers.topic`, `barriers.things_topic` | empty; `/world/things` | empty: not read; both empty: no barriers |
| `barriers.things_max` | 8 | the nearest things held at once (each is rows of the QP) |
| `barriers.gamma` | 0.05 | the share of the room a tick may use, above 0 up to 1 (1: a plain distance limit); set in `config/mpc_lag_rs.yaml` (the launch switch `mpc_barrier_gamma:=` went on 3 Dec); the node refuses one outside |
| `barriers.ahead` | 0.8 m | from base_link to the body's point |
| `barriers.body_radius`, `barriers.margin` | 1.12 m, 0.2 m | the car's own radius from that point, and what is kept beyond it |
| `barriers.stop_jerk` | 2.0 m/s³ | the stopping law's jerk (ego's) |

```sh
pixi run sim world:=test_lot tracker:=mpc_lag_rs ghost:=true
pixi run ghost --local ahead 10
```

A tick with a barrier near: 3 to 13 ms (0.5 without).

| Fixed 3 Dec (TODO 3.4a) | |
|---|---|
| What | beside a thing, at a stop, the QP ran out of iterations, and its half-way plan steered (0.45 rad at 0.1 m/s in Ravensim): the car crept into a post at a stop line, and the stop zone held it there |
| Why | a row was scaled by its inputs' part alone; a slow car's inputs barely move H, so its slack's number grew up to 1000 times the others' |
| Fix | the whole row, its slack too, scaled to length 1 (the same rule; the QP converges) |

### Why our own QP, not clarabel

`clarabel` (Apache-2.0, pure Rust) was the first choice. We kept a port of `qp.py`'s ADMM:

| | ADMM (ours) | clarabel |
|---|---|---|
| Warm start from the last tick | yes: the multipliers | no (an interior point method) |
| Same answers as the Python | yes: the same iterations, to 1e-9 on the model, 1e-3 on the commands | no: another algorithm, other stopping |
| Size | 90 numbers, 180 rows: dense is small | built for big sparse problems |
| New dependencies | none | clarabel and its tree |

## Interface

**`mpc_lag_rs`** (`crates/mpc-node/src/main.rs`), started by `aav_navigation`'s
`navigation.launch.py tracker:=mpc_lag_rs` (reverses with `reversing:=true`, since 20 Nov)

| Item | What |
|---|---|
| Action server | `/follow_path` (`nav2_msgs/action/FollowPath`): the newest path replaces the last without a stop |
| Subscribes | `/localization/odom/local` (Odometry); `/tf` (map -> odom: held, and moved toward the newest at most 0.1 m/s and 1°/s at the car; each new map path comes into odom by the held one and the running path moves with it, TODO 186); `/world/trajectory` (aav_interfaces/Trajectory, map; `trajectory_topic`, emptied by the launch's `reference:=path`): its planned speed from the car's foot on is the speed the MPC plans for along its horizon, in the cruise's place (the lower of it and the bends' and path end's limits; forward stretches only; older than `road_ahead_timeout`, 0.5 s: the cruise, logged once on each change). The line stays the path's; `/safety/ghost/marker` (Marker, `barriers.topic`) and `/world/things` (aav_interfaces/Things, `barriers.things_topic`): the barriers' circles |
| Publishes | `/cmd_vel_nav` (TwistStamped: its set speed, and `v tan(steer) / L`); `/drivers/nav/track/status` (DiagnosticStatus: the Python trackers' keys, `solve_ms`, `iterations`, `solved`, `wheels_est_rad`, `speed_limit_mps`, `feed_forward_rad`, `map_gap_m`); `/drivers/nav/lag_aware` (Bool, latched: true while a path runs). With `car_topic` (`car_command:=true`, 1 Dec, a challenger): `/drivers/nav/follower/car_cmd` (AckermannDriveStamped: the speed and its own steering angle, the twist's stamp; held through a stop; `acceleration`: the trajectory's at the foot while it tracks one, else 0, ego ignores it until step 4). The status gains `trajectory` (true while tracking) |

Results: succeeded; aborted with `FAILED_TO_MAKE_PROGRESS`, `INVALID_PATH`, `TF_ERROR`,
`UNKNOWN` (no odometry, or a QP that can't be solved); canceled. The goal and progress
checks are Nav2's (`mppi-lag`'s `GoalCheck`, `ProgressCheck`, the same as `checks.py`).

### Parameters

From `navigation.launch.py` (`vehicle.mpc_lag_rs_params`: `track_params` without the
lookahead, and vehicle.yaml's actuators; nothing copied):

| Name | From |
|---|---|
| `rate_hz`, `odom_topic`, `stamped`, goal and progress checks | `nav2.yaml`'s `controller_server` block |
| `cruise_speed` | RPP's `desired_linear_vel`, or `max_speed:=` |
| `acceleration`, `deceleration` | the velocity smoother's |
| `max_brake`, `wheelbase`, `max_steering_angle`, `actuators.*` | vehicle.yaml (dead times 0 while unset) |
| `max_steering_rate` | the lower of vehicle.yaml's `steer_rate` and ego.yaml's |
| `map_correction` | the launch's switch (never in the yaml) |
| `max_reverse_speed` | vehicle.yaml's with `reversing:=true`, else 0 (forward only) |
| `trajectory_topic` | the launch's `reference:=trajectory` (the default since 3 Dec): `/world/trajectory`; else empty (off) |
| `barriers.topic` | the launch's `ghost:=true`: `/safety/ghost/marker`; else empty (not subscribed) |
| `mpc_lag.speed_loop` | the spine's speed loop profile the car runs: the sim's `speed_loop:=` (`default`, `smooth`, `firm`; `lqi` is refused at launch); never in the yaml (TODO 163) |

From `config/mpc_lag_rs.yaml`: `lateral_accel`, `odom_timeout`, the map correction's rates,
`mpc_lag.*` (`horizon`, `q`, `tube`, `r`, `r_rate`, `q_speed`, `r_speed`, `latency`, `reference`,
`smooth_window`, `lateral_jerk`; also `w_slack`, `terminal`, `substeps`, `max_iter`, `rho`,
`sqp` at the node's defaults), `barriers.*` (but `topic`) and `corridor.margin`. `aav_navigation`'s
`test_launch_params.py` checks the file sets nothing the launch sets (the file would win).

### Crate `mpc-lag`

| Module | Holds | Ported from (Python, removed 3 Dec) |
|---|---|---|
| `path.rs` | `Path`: the foot (searched forward from the last), the curvature, `wrap` | `path.py` |
| `model.rs` | `step`: the car with its lags in the path's frame; `PiLoop` (the spine's PI in f64) | `lag_model.py` |
| `qp.rs` | `solve`: OSQP's ADMM; `RowMatrix` (sparse rows) | `qp.py` |
| `tracker.rs` | `MpcLag`: the estimate, the nominal plan, linearise, condense, one QP, the command; `set_speed_reference` (a trajectory's speed, step 3) | `trackers/mpc_lag.py` |
| `gears.rs` | `Gears`: the path cut at its cusps, which stretch the car is on; `mirror` | `gears.py` |
| `barrier.rs` | `Circle`, `Rules`: keep-out circles and their rule | none |
| `corridor.rs` | `Corridor`, `Lanes`: the room each side to the lane's lines (a challenger) | none |
| `smooth.rs` | `Reference`: the path smoothed before the MPC follows it | none |
| `geared.rs` | `Geared`: the MPC forward and back, a stretch at a time | `track_node.py`'s gears |

## Invariants

- Forward and back with `reversing:=true`; a change of gear only standing at a cusp.
  Never both followers: with it, `mppi_lag` doesn't start.
- A path with no cusp is one forward stretch: the same commands as `MpcLag` alone.
- The model stays the Python's: `vectors.json` (made by `lag_model.py` before it went)
  holds `model.rs` to it.
- Every steering command within full lock and the steering rate; every set speed within
  0..cruise forwards, 0..-max_reverse_speed backwards, and the smoother's ramps.
- Nothing in the safety path changes: the smoother, the stop zone, twist_mux's slot,
  the locks and e-stops all sit after `cmd_vel_nav`. It doesn't read the costmap.
- The corridor changes nothing unless `mpc_lag_corridor:=true` gives it a lane map; it
  only moves e_y's target (a cost), never a limit, and is not a safety lock.
- Barriers change nothing unless circles are heard; they are not a safety lock, and none
  of the locks depends on them.
- The maths has no ROS; the node has no maths. Rust API Guidelines; `cargo fmt` and
  `cargo clippy` clean.

## Side Effects

- Publishes `/cmd_vel_nav` and its status only while a path runs. No files, no hardware.

## Verification

```sh
cd ros/drivers/aav_mpc_lag && cargo test --release -p mpc-lag      # tools/test.sh runs it
cargo test --release -p mpc-lag --test closed_loop -- --nocapture   # prints the tick time
```

| Test | Covers |
|---|---|
| `tests/vectors.rs` | the model against `lag_model.step` (frozen): 240 states, three cars, both PI loops (worst 4e-15). The tracker's commands no longer match the Python's (smoothed, jerk-costed, the deadband planned) |
| `qp.rs` | hand answers: free, a box, an equality, a coupling row; the warm start (the same 400 and 50 iterations as `qp.py`); bad problems |
| `path.rs`, `model.rs`, `tracker.rs` | the foot past the ends, a circle's curvature; the motor's rate, the brake never reversing, the drift on a bend; `interp`, `D'D`, the queues |
| `gears.rs`, `geared.rs` | the cut at each cusp, the mirror, when the next stretch is taken (and not while rolling); a reversing path refused forward only; backwards within the reverse limit; a forward path gives `MpcLag`'s own commands |
| `smooth.rs`, `tests/closed_loop.rs` (calm) | a straight line stays straight, its ends put; a cell's step becomes a slope; a bend moves in under 0.06 m; raw is the path itself, a bad window refused; on the pretend car: raw, smooth and smooth + jerk on a staircase, a wiggly bend, a clean bend and the U-turn at 1 and 2 m/s (half the sway or less where the path wiggles, never more anywhere, within 0.12 m of the raw path, 0.22 m on the U-turn); a negative jerk weight refused |
| `corridor.rs`, `tests/closed_loop.rs` (corridor) | the room on a straight, lopsided and too-narrow lane, none known (the tube), shrinking to the goal, the lane map through a frame; on the pretend car: held inside, back from outside, the same commands with no lane |
| `barrier.rs`, `tests/barrier.rs` | H's sign and slope, the reach, the bend held, the room to stop, the rule's induction; on the pretend car: through the object without barriers and never touching with (3 objects, 1 and 3 m/s, with 0.2 s of dead time), round it at speed and back on the path, stopped short when slow and head on, a smaller gamma turning sooner, the stop rule alone, a far object changing nothing, bad rules refused; a stop line beside a post (3 Dec, TODO 3.4a): the QP settles (under 60 of 600 ticks unsolved, 248 before) and the wheels stay straight at the stop |
| `tests/closed_loop.rs` (steering) | a pretend car whose steering ignores changes under 0.01, 0.02, 0.04 rad: the MPC told the band sways less than not told, on four paths at 1 and 2 m/s, as close to the path |
| `tests/closed_loop.rs` | a pretend car (ego's ramps, the shared car model at 100 Hz): straight at 1 and 3 m/s, no speed overshoot, a 1 m offset, an 8 m bend, the U-turn at 2 m/s with vehicle.yaml's lags (0.21 m off the raw path, the smoothed line cutting its 3.6 m bends) and doubled (0.15 m), the stop at the end, the dead-time queues, the tick time, bad numbers. Forward and back (a pretend ego both ways): 8 m straight back (under 0.05 m off), 6 m on, a stop at the cusp (0.02 m short, 0.03 m/s), back round a 5 m bend (0.007 m off); forward, back, forward (each gear changed within 0.11 m of its cusp, standing). A trajectory's speed (step 3, `mppi-lag`'s `trajectory.rs`): 1 m/s held on a 3 m/s cruise, 0 asked before the trajectory's stop at 12 m and held |

`colcon test --packages-select aav_mpc_lag` runs the same; `pixi run test` everything.
