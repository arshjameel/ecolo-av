# Trajectories, one car command, and who decides what

* **Author:** Ben (the questions), written up 30 Nov 2026
* **Date:** 2026-11-30
* **Status:** Being built, as challengers (1 Dec; the trajectory message, step 2, built). Ben decided D1 (trajectories) and D3
  (Ackermann all the way down, option C): "lets start building it". The rest of D1-D7 stay
  open for the team; each new message lands beside today's, off by default, and the
  contract changes (`docs/interfaces.yaml`) go to the team in the PR.
* **Builds on:** [the whole car](2026-11-14_the-whole-car.md) (the road ahead, the league),
  [one shape](2026-11-13_one-shape.md) (the levels and their switches).

Ben, 30 Nov: "So are we using geometry or tragectory and would tragectory be an
improvement", "Do we have ackermann all the way down the stack. We shoudln't be
converting", "maybe we should add trajectory to the plan", "how does behaviour plan into
this". His words: [messages, 30 Nov](../history/messages-2026-11-30.md).

> **The short version**
> 1. **Today:** the planner draws a *path* (where, no times); behaviour adds a *speed* at
>    each point; only the follower makes a *trajectory* (where and when), 3 s at a time.
> 2. **Proposed:** one **trajectory** message (pose, speed, acceleration, time at each
>    point) from the planning side, and one **car command** (steering angle and its rate,
>    speed, acceleration) from the follower to ego, in place of the twist, for the
>    automatic drivers. Autoware's shapes, as ideas.
> 3. **Who decides what:** behaviour decides *what* (stop, wait, pass, which lane); the
>    planner turns that into the trajectory (costs on one side, speeds on the other); a
>    guard checks, never plans (the stop zone; Ben's CBF filter stays research).
> 4. Each step is a **challenger** beside today's stack, scored in the league, the car last.

## 1. Today, top to bottom

```text
 goal ─► ROUTE ─────► PATH ─────────► BEHAVIOUR ───► FOLLOWER ──────► SMOOTHER ─► STOP ZONE
        which roads   the line         how fast       stays on the     steering    stops for
        (lanes.yaml;  (lattice, or     (stop signs,   line (MPPI with  rate, full  what's
        Lanelet2 a    the lane's       kerbs, goal:   the lag; MPC a   lock        right ahead
        challenger)   centre)          the road ahead) challenger)
                                                           │
                                       TwistStamped: speed + turn rate
                                                           ▼
   twist_mux (person 100 > RC 95 > tests 60 > ... > navigation 20) ─► EGO ─► Ackermann
                                                           ▼
   output mux ─► Motor Pi bridge (speed loop) ─► ESP32 ─► throttle %, brake, steering
```

| Driver | How it reaches the car |
|---|---|
| Joystick, keyboard | a twist ─► twist_mux ─► ego ─► Ackermann ─► Motor Pi ─► ESP32 |
| RC, switch on "RC via ROS" | the ESP32 reads the sticks ─► ROS ─► a twist ─► twist_mux (95) ─► ego |
| RC, switch on "RC direct" | the ESP32 drives from the sticks itself; ROS bypassed (the fallback) |
| Navigation, the point driver, tests | a twist ─► twist_mux ─► ego |

### Path, speed, trajectory

| Word | Means | Ours today |
|---|---|---|
| Path (geometry) | where: poses, no times | the planner (`nav_msgs/Path`) |
| Speed along it | how fast at each point | behaviour's road ahead: a limit every 0.5 m, 40 m out |
| **Trajectory** | where **and when**: pose, speed, acceleration, time | only inside the follower, 3 s at a time, 20 times a second |

### Twist and Ackermann

A **twist** is ROS's general command: forward speed (m/s) and turn rate (rad/s), from
robots that turn on the spot. **Ego** turns it into Ackermann: the steering angle from the
wheelbase, then the car's limits (full lock, steering rate, braking).

```text
 twist: 1.0 m/s, turn 0.3 rad/s ─► ego: angle = atan(wheelbase × turn ÷ speed) ≈ 25° ─► the car
```

The round trip is exact while the car moves: our MPPI and MPC think in steering angles
inside, turn them into a twist, and ego turns it back. It breaks only at a standstill: a
twist can't say "turn the wheels" at 0 m/s (open question Q27).

### Nav2 and Ackermann

Nav2 went on 17 Nov; we ported its parts to Rust, each knowing it drives a car:

| Part | How it knows it's a car |
|---|---|
| Planner (State Lattice) | only moves the car can make: its turning radius from `vehicle.yaml`; Reeds-Shepp (forward and back) with reversing |
| Follower (`mppi_lag`) | samples steering angles with the car's motion model, plus the actuators' delays: Nav2's MPPI assumed they answer at once, the reason for `mppi_lag` (7 Nov) |
| Smoother | the steering's rate and full lock |
| Ego | the last check on every command, from any driver |

## 2. What's wrong with it

| # | Problem | Seen |
|---|---|---|
| P1 | **Nobody plans in time.** The planner's path has no times; a walker crossing means stop and wait, never "pass behind them" | sim-check `--moving`, rung 7 |
| P2 | **The speed loop doesn't know what's coming.** It gets a speed, not the acceleration wanted: it reacts, and overshoots | weak point 2: 1 m/s peaks at 1.14, 11-13 s to settle |
| P3 | **Steering can't be asked for at a standstill** | Q27 |
| P4 | **The line, not the follower, was most of the sway**: the line moved under the car (fixed: `map_correction:=slow`), and the lattice's 0.8 m swerve near the goal (`goal_snap`, a switch) | [league, 29 Nov](../league-results-2026-11-29.md) |
| P5 | **Behaviour does two jobs.** It decides the rules *and* enforces a speed cap from the stopping law ("room left − stopping distance ≥ 0"), the same barrier-shaped function the guard checks | `aav_behaviour_rs`, `stop_law` |
| P6 | **The wrong side of the road** costs more only with a challenger: the lane costs layer (off in the champion), or the lane-centre planner (`path:=lane`, ours) | `stacks.yaml` |
| P7 | **Slow speeds steer wrong** (Ben, 1 Dec). Ego's angle is `atan(wheelbase × turn ÷ speed)`: below 0.05 m/s the wheels hold where they are; just above it, a small number over a small number, so a little noise swings the wheels. A person on the panel steers only while creeping | `ego-core` `ackermann.rs` (`min_speed_for_steering`) |
| P8 | **Nothing comes back from the ESP32 today.** The steering and brake positions, faults and the RC switch need the uplink (TX1, TODO 50; H9, H10): off. The only measurement is the wheel speed, on the Orin. Ego steers from a model of the actuators, never checked | `interfaces.yaml` `/vehicle/status`, `/vehicle/steering` |

## 3. The proposal

### 3.1 One trajectory message (P1, P2)

The planning side publishes a **trajectory**: at each point the pose, the speed, the
acceleration, the time from now (Autoware's `Trajectory` as the idea). Today's path plus
the road ahead is most of it already:

```text
 today:     PATH (poses) + ROAD AHEAD (a speed limit each 0.5 m) ─► follower makes its own 3 s
 step 1:    the same two, joined into one TRAJECTORY (pose, v, a, t) ─► follower tracks it
 step 2:    a planner that plans in space and time: pass behind a walker, not stop for them
```

| Step | Change | Risk |
|---|---|---|
| 1 | behaviour joins the path and its speeds into a trajectory; the follower tracks it (MPPI and MPC already take a reference) | small: the same information, one message |
| 2 | a space-time planner as a challenger (e.g. a speed planner over the path, then a lattice with time) | larger: new algorithm, scored on rung 7 and `--moving` |

### 3.2 One car command (P2, P3, P7)

The automatic drivers send ego a **car command** (Autoware's `Control` as the idea): the
steering angle and its rate, the speed, the acceleration. Ego keeps every check it has.

| Option | Gain | Cost |
|---|---|---|
| A. Keep twists (today) | stock tools work: twist_mux, teleop | P2, P3 stay |
| B. Ackermann everywhere | steering at a standstill, no round trip | our own mux (twist_mux speaks twist only); every driver changed |
| **C. The car command, with acceleration** (proposed) | B's gains, and the speed loop gets the acceleration ahead of time (feed-forward), for P2 | B's cost; the contract changes (`interfaces.yaml`, then `can_codec.py`/`protocol.rs` only if the spine takes acceleration) |

People (joystick, keyboard, RC via ROS) could keep twists through a small adapter, so the
"person always outranks the computer" rule and its mux stay as they are.

### 3.3 Ego knows the car (P7, P8)

Ego is the one place that knows the car's state, as best it can, uplink or not
(Ben, 1 Dec: "maybe the ego needs to do all the calculations as best it can anyway"):

| Ego knows | How, today | With the uplink |
|---|---|---|
| Speed | **measured**: the front wheel sensors, on the Orin | the same |
| Steering angle | **modelled**: its twin of the actuator (lag, rate) | measured corrects the model |
| Brake, throttle | modelled | the brake measured; the throttle never (no sensor) |

The speed also goes down to the ESP32 (UART **frame version 4**, 1 Dec), so the board's
own overspeed and stop rules run below ROS. Not for control: about 20-40 ms old by then.

```text
 wheel sensors ─CAN─► Orin: /vehicle/odom ─► ego (the twin)
                                        └──► Motor Pi: the speed loop (pi)
                                                └─UART v4─► ESP32: overspeed, stopped
```

### 3.4 Who decides what (P5, P6)

```text
 BEHAVIOUR: decides WHAT          PLANNER: makes the trajectory      GUARD: checks, never plans
 stop here, wait, pass,     ─►    costs on one side,          ─►     the stop zone (team);
 which lane                       speeds on the other                the CBF filter (research)
```

| Layer | Owns | Today | Change |
|---|---|---|---|
| Behaviour | the rules: stop lines, waiting, passing, which lane | also caps the speed itself | hands the planner constraints (stop at s = 34 m, keep right) |
| Planner | the trajectory: the lane's costs (wrong side dearer), the speeds from the stopping law | path only | owns the speed profile (3.1) |
| Guard | the guarantee, independent of what it checks | the stop zone; the CBF filter in shadow | unchanged: never depends on behaviour being right |

Keeping a speed cap in both behaviour and the guard is defence in depth, as long as the
guard never trusts behaviour.

### 3.5 The barriers (CBF): where they'd sit

**A filter in front of ego, on the automatic drivers only**, not in ego: ego also carries
the joystick, and a person must always outrank the computer. That is where
`aav_safety_filter_rs` already sits, in shadow. It stays **Ben's research, off by default**
(CLAUDE.md; Ben, 22 Nov): `safe_mpc` (`mpc_lag_rs` with `mpc_barriers:=true`) can't be the
team's default without reversing that rule. The team's path is `mpc_lag_rs` without the
barriers, if it wins the league.

## 4. The defaults and their challengers (30 Nov)

| Level | Champion (the car) | "Ours" (the sim's default) | Challengers |
|---|---|---|---|
| Pose | `ekf` (GPS only) | `ekf_lane` | `ndt_ekf`, `kiss_ekf`, `kinematic_ekf`; `ekf_motion` (branch `ekf-noise`, not ready) |
| Costmap | `ours` | `ours_all_chunks` | `ours_chunks` |
| Path | `lattice_rs` | `lane` | `lattice_rs_smooth`, `lattice_rs_strong`, `hybrid_rs`, `lane_lanelet2`, `lane_jerk`, `diffusion` |
| Steer (follower) | `mppi_lag` | `mppi_lag_1k` | `mppi_lag_calm`, `mppi_lag_smooth`, `mpc_lag`, `mpc_lag_rs` |
| Lane costs | off | off | `ramp`, `camera`, `both` |
| Behaviour | off | on | `on_per_kind` |
| Kerbs | off | on | `patchwork` |
| Navigator, smoother | ours | ours | none |
| Route map | `lanes.yaml` | `lanes.yaml` | Lanelet2, ours in Rust (`lane_graph:=lanelet2`) |

The list itself: `ros/bringup/aav_description/config/stacks.yaml`.

## 5. Decisions for Ben and the team

| # | Question | Suggested |
|---|---|---|
| D1 | Add the trajectory message (3.1 step 1)? | **Ben, 1 Dec: yes**, as a challenger beside path + road ahead |
| D2 | A space-time planner (3.1 step 2)? | after D1, scored on rung 7 and `--moving` |
| D3 | The car command (3.2): A, B or C? | **Ben, 1 Dec: Ackermann all the way down** ("We shoudln't be converting"): C, for the automatic drivers; people keep twists |
| D4 | Move the speed cap from behaviour to the planner (3.4)? | yes, with D1; the guard unchanged |
| D5 | The lane costs: make `ramp` (or `path:=lane`) the champion, so the wrong side costs more on the car? | score `ramp` against `off` on the lot first |
| D6 | Re-score `mpc_lag_rs` against `mppi_lag` now the line holds still? | yes: cheap, the league as it is |
| D7 | The barriers stay research (3.5)? | yes, as Ben ruled on 22 Nov |

## 6. Steps, once decided

| Step | What | Where it's scored |
|---|---|---|
| 0 | the wheel speed down to the ESP32 (frame version 4, 3.3) | the bridges' tests; the car on the ground, Rust firmware only |
| 1 | D6: the followers re-scored, 2 runs each, the `straight` and campus tours | `measure controllers` |
| 2 | the trajectory message in `interfaces.yaml`, then behaviour writes it | the launch and contract tests. **Built 1 Dec** as a challenger, off: `trajectory:=true`, below |
| 3 | `mppi_lag` and `mpc_lag_rs` track it (a switch: `reference:=path\|trajectory`) | rung 4, the league. **Built 1 Dec** as a challenger, off: `reference:=trajectory`, below |
| 4 | the car command and ego reading it (a switch); the speed loop's feed-forward | rungs 2-3 (the overshoot), the bench. **First half built 1 Dec**: `car_command:=true`, below |
| 5 | a space-time planner as a challenger | rung 7, `sim-check --moving` |
| 6 | the car, rung by rung, once each wins in the sim | [Before the live car test](../before-the-car.md) |

## 6a. Built so far (1-2 Dec)

**The car command** (`car_command:=true`; sim, car and navigation launches; off by default):

```text
 mppi_lag / mpc_lag_rs ─ twist ────────► smoother ─ twist ─► stop zone ─ twist ─► twist_mux ─► ego
                       └ car command ──►    "     └ car ───►    "      └ car ──────────────────►  ┘
                         (same stamp)       angle as it is,       speed it sent         angle used while
                                            at any speed          (0 on a stop)         the twist is its twin
```

| Part | Change |
|---|---|
| followers (`car_topic`) | `/drivers/nav/follower/car_cmd`: the speed and their own angle, the twist's stamp |
| smoother (`car_command`) | reads the car command in the twist's place: no `atan`, the wheels turn at a standstill; `/control/car_cmd_smoothed` beside its twist |
| stop zone (`car_in`, `car_out`) | passes it on as `/drivers/nav/car_cmd`, at the speed it sent |
| ego (`car_cmd_drivers [nav, joy, rc]`) | steers by the angle only while the twist from twist_mux is its twin (same stamp and speed): every lock and the person's priority unchanged |

**People's car command** (1 Dec, Ben: "ackermann all the way down"): instead of 3.2's
adapter, the people's drivers send a car command too, beside their twists.

| Driver | Switch (off by default) | The car command |
|---|---|---|
| joystick: `aav_joy_teleop_rs` (Rust, in `teleop_twist_joy`'s place, same node name and yaml) | `joy_teleop:=ackermann` | `/drivers/joy/car_cmd`: the stick x `max_steering_angle`; the deadman and the one zero on release as stock |
| RC via ROS: `rc_driver` (Rust only) | `car_command` (`car.launch.py car_command:=true` passes it) | `/drivers/rc/car_cmd`: the stick's angle; a stop's zeros keep the last angle, speed 0 |

twist_mux still picks from the twists, so a person still outranks the computer.

Not yet: ego using its acceleration (the feed-forward, P2, step 4; the followers fill it with
`reference:=trajectory`, below); a score in the league; the keyboard.

**The trajectory** (`trajectory:=true`, with `behaviour`; sim, car and navigation launches;
off by default): behaviour publishes `/world/trajectory` (`aav_interfaces/Trajectory`) beside
each road ahead, with its stamp. Nothing reads it yet.

```text
 road ahead's limits ──┐
 the curve: √(a_lat/|k|) ┼─► the lowest cap ─► forward pass  ─► backward pass  ─► speed, accel, time
 the car's speed now ──┘                      (speed up at a)   (slow down at d)   at each point
```

| Choice | What we chose | Why |
|---|---|---|
| The method | the forward-backward pass (Autoware's jerk-free baseline; Lipp and Boyd's time-optimal profile) | known, simple, exact for acceleration limits; `behaviour-core` `trajectory.rs`, no ROS |
| Past a stop | the arrays **end** at the first stop (where the speed reaches 0 and stays) | every time is finite; no +inf for a reader to trip on |
| Direction | forward only (speed ≥ 0). 2 Dec: backing along the line (the car's heading over 90° from the line's) is a reverse leg, capped at `max_reverse_speed`, and the node sends it **empty** | the message and the followers are forward only; empty, they keep their own reverse speed |
| Cusps | 2 Dec: a cusp (the heading turning over 90° between neighbours) is a **stop**; the arrays end there | before, the line ran through the cusp at the curve's cap (about 0.8 m/s) and back over itself, so a follower's foot could land on the other leg |
| Curvature | the heading's change between neighbouring points, over their distance | the road ahead has none of its own |
| Limits | each the softer of ego's (`ego.yaml`) and the car model's (`vehicle.yaml`); sideways, ego's own rule (comfort, half of slide and tip) | the same numbers ego holds the car to |
| Too fast already | slows at the most braking, never a jump | the car can't do better; the guards still hold it |
| Jerk | 2 Dec: at most ego's `max_jerk` (2 m/s³), below | the 1 Dec scores, below |

Still out of scope: planning in time around moving things (step 5).

**Scored 1 Dec** (Ravensim, `mppi_lag`, `reference:=trajectory`), against the flat speed:

| | flat speed | trajectory, no jerk limit |
|---|---|---|
| sway (University box) | 0.249 | **0.195** (better) |
| jerk RMS (m/s³) | **0.20** | 0.92 |
| hardest speed change (m/s²) | **0.76** | 1.05 |
| the lot's legs reached | **4/4** | 2/4 |

And `mpc_lag_rs` with the trajectory was stopped by the watchdog (OVERSPEED) on the lot's
"turn back" leg. Ben asked for comfort on 1 Dec (as passed on, not his words): as little acceleration as
can be, sway first.

**The jerk limit** (2 Dec, `behaviour-core` `trajectory/jerk.rs`, on whenever
`trajectory:=true`; the old passes stay as the baseline, `Limits` without a jerk):

```text
 speed │      ╭──────────╮         the baseline's corners (the acceleration jumps)
       │    ╭─╯          ╰─╮       are rounded: the push builds and eases at max_jerk
       │ ╭──╯              ╰──╮
       └─┴────────────────────┴──► along the line      ■ the stop: never later
```

| Choice | What we chose | Why |
|---|---|---|
| The method | step the car in time (20 ms); each step take the most jerk after which a jerk-limited brake still meets every limit ahead (Haschke et al., IROS 2008; Reflexxes' idea) | time-optimal under the jerk limit, and simple to check |
| The jerk | ego's `max_jerk` (`ego.yaml`, 2 m/s³), which behaviour already reads for the stopping law | no new number |
| From one plan to the next | each starts from the last plan's acceleration **a tick on, by time** (`accel_at`, from the plan's own 20 ms steps over its first second); under 0.05 m/s the car starts from rest | a plan every 0.1 s from 0 would never let the push build. Until 2 Dec it was the acceleration at the point nearest the car: a tick moves the car a few cm, so that was always the plan's first point, and the push never built (below) |
| A stop too close | **the full brake wins**: the acceleration jumps to the least braking that meets the stop (at most `max_deceleration`) | a jerk limit must never make the car stop later; the stopping law's caps are kept at every point |
| The acceleration sent | the plan's at each point (it was each step's mean) | the jerk between points is then at most `max_jerk` |
| Cost | 0.25 ms a plan (40 m, a stop at 35 m, release build) | at 10 Hz, nothing |

Tests (`behaviour-core`, 9 new): the jerk never above the limit (4 roads); a stop within the
stopping law's distance at every point; a stop too close gets the full brake; unchanged where
already within the limit (cruising, and before a far stop's slowing); the next plan carries on
the last push; a cusp is a stop; a reverse leg capped; the brake's distance against a stepped
one.

**Why it was slow on long legs** (2 Dec league: "down University Drive" 157 s against 73 s
without the jerk limit; the run's `results.json` tracks):

| What the car did | Cause | Fix |
|---|---|---|
| sped up at 0.18 m/s² (0 to 2.2 m/s in 14 s; 0.3 m/s² without the jerk limit) | each plan started from the push at the point nearest the car: always the last plan's first, so the push was 0 every 0.1 s (about `max_jerk` × 0.1 s / 2 = 0.1 m/s²) | the push a tick on, by time (`accel_at`) |
| at a stop line, crept **back** at 0.07 m/s for 17 s, forward, back again: 78 s and 62 s lost; the line wants 2 s standing under 0.05 m/s | the trajectory planned the car standing (a few mm/s of odometry and the last plan's braking) or creeping (under 0.1 m/s); with reversing on, `mppi_lag` cut its samples above that cap and kept those below, and their mean came out backwards | under 0.05 m/s a plan starts from rest; `mppi_lag` never backs up under a cap above 0 (a cap of 0 still may: a cusp's reverse leg) |
| cruised at 2.35 m/s, as without the jerk limit | - | the road ahead's end (40 m) was not the cause |

Tests: `behaviour-core` `replanning_every_tick_still_speeds_up_at_the_limits` (a plan every
0.1 s: 2.5 m/s in about 3 s; the old way 0.36 m/s after 4 s) and
`a_creeping_car_is_not_stopped_by_its_last_push`; `mppi-lag`
`a_trajectory_standing_backs_the_car_up_one_pushing_never_does`. Not yet scored again in
Ravensim.

**The followers track it** (step 3; `reference:=trajectory`, needs `trajectory:=true` and
behaviour; sim, car and navigation launches; off by default: `path`, as before).

```text
 /world/trajectory ─► the car's foot on its line ─► the foot's time t0
                                                     │
   step k of the horizon:  speed planned at t0 + (k + 1) dt ──► mppi_lag: ConstraintCritic's cap
                           the same, 0.3 s later (the lead) ──► mppi_lag: each command's cap
                           speed planned at t0 + (k + 1) dt ──► mpc_lag_rs: v_lim, the speed target
   accel at the foot ───────────────────────────────────────► the car command's acceleration
```

| Choice | What we chose | Why |
|---|---|---|
| What it replaces | only the speed reference: `vx_max` (MPPI), the cruise (MPC) | the line is the plan's, which the trajectory is resampled from: lateral behaviour unchanged |
| Foot | the nearest point on the trajectory's line, in map (the follower's held map -> odom) | the trajectory starts at the car's foot and is short |
| By time, not distance | step k reads the speed planned at the foot's time + (k + 1) dt | a car at rest would read 0 m/s at its foot for ever |
| Interpolation | time linear in arc length at the foot; speed linear in time | exact for a constant accel between points |
| MPPI's lead | each command may ask the speed planned 0.3 s later (`trajectory_lead`) | the command is a set speed: it leads the speed loop's and actuators' lags; the critic still costs the model's speed against the plan |
| MPC | no lead; the bends' and path end's limits still hold (the lower wins); forward stretches only | its model has the lags in it |
| Past the end | the last point's speed: 0 at a stop | the arrays end at the first stop |
| Stale | older than `road_ahead_timeout` (0.5 s), empty or not usable: the old speed; logged once on each change; the status's `trajectory` key | a lost behaviour planner must not stop the follower (ego's guards still hold) |
| Acceleration | the trajectory's at the foot, in the car command (`drive.acceleration`); 0 otherwise | step 4 gives it to the speed loop as feed-forward; ego ignores it for now |

The maths: `mppi-lag`'s `trajectory.rs` (no ROS, 6 tests), reused by `mpc_lag_rs`. Closed loop
on the pretend cars: 1 m/s held and a stop near 12 m, where the flat speed went on past.
Not yet in Ravensim or the league (rung 4).

**The wheel speed to the ESP32**: UART frame version 4 from both bridges (`frame_version: 4`,
the Rust firmware only; the car stays on 1). TODO 325.

## 7. Not in this design

- The barriers' maths and proofs (research, off by default).
- Rust's version: not a limit here; the problems are the algorithms and the measurements.
- Tinting the 3D ground by cost in the developer window: a separate small job (TODO 323).

## Credits

Autoware's `Trajectory` and `Control` message shapes and its planning/control split, as
ideas only (Apache-2.0, `docs/acknowledgements.md`). Ben's words of 1 Dec:
[messages, 1 Dec](../history/messages-2026-12-01.md).
