# Trajectories, one car command, and who decides what

* **Author:** Ben (the questions), written up 30 Nov 2026
* **Date:** 2026-11-30
* **Status:** Proposed, for after the exam break. Nothing here is built or decided. D1-D7
  below are for Ben and the team; the contract changes (`docs/interfaces.yaml`) need the
  team's yes first.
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

### 3.2 One car command (P2, P3)

The automatic drivers send ego a **car command** (Autoware's `Control` as the idea): the
steering angle and its rate, the speed, the acceleration. Ego keeps every check it has.

| Option | Gain | Cost |
|---|---|---|
| A. Keep twists (today) | stock tools work: twist_mux, teleop | P2, P3 stay |
| B. Ackermann everywhere | steering at a standstill, no round trip | our own mux (twist_mux speaks twist only); every driver changed |
| **C. The car command, with acceleration** (proposed) | B's gains, and the speed loop gets the acceleration ahead of time (feed-forward), for P2 | B's cost; the contract changes (`interfaces.yaml`, then `can_codec.py`/`protocol.rs` only if the spine takes acceleration) |

People (joystick, keyboard, RC via ROS) could keep twists through a small adapter, so the
"person always outranks the computer" rule and its mux stay as they are.

### 3.3 Who decides what (P5, P6)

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

### 3.4 The barriers (CBF): where they'd sit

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
| D1 | Add the trajectory message (3.1 step 1)? | yes, as a challenger beside path + road ahead |
| D2 | A space-time planner (3.1 step 2)? | after D1, scored on rung 7 and `--moving` |
| D3 | The car command (3.2): A, B or C? | C, for the automatic drivers; people keep twists |
| D4 | Move the speed cap from behaviour to the planner (3.3)? | yes, with D1; the guard unchanged |
| D5 | The lane costs: make `ramp` (or `path:=lane`) the champion, so the wrong side costs more on the car? | score `ramp` against `off` on the lot first |
| D6 | Re-score `mpc_lag_rs` against `mppi_lag` now the line holds still? | yes: cheap, the league as it is |
| D7 | The barriers stay research (3.4)? | yes, as Ben ruled on 22 Nov |

## 6. Steps, once decided

| Step | What | Where it's scored |
|---|---|---|
| 1 | D6: the followers re-scored, 2 runs each, the `straight` and campus tours | `measure controllers` |
| 2 | the trajectory message in `interfaces.yaml`, then behaviour writes it | the launch and contract tests |
| 3 | `mppi_lag` and `mpc_lag_rs` track it (a switch: `reference:=path\|trajectory`) | rung 4, the league |
| 4 | the car command and ego reading it (a switch); the speed loop's feed-forward | rungs 2-3 (the overshoot), the bench |
| 5 | a space-time planner as a challenger | rung 7, `sim-check --moving` |
| 6 | the car, rung by rung, once each wins in the sim | [Before the live car test](../before-the-car.md) |

## 7. Not in this design

- The barriers' maths and proofs (research, off by default).
- Rust's version: not a limit here; the problems are the algorithms and the measurements.
- Tinting the 3D ground by cost in the developer window: a separate small job (TODO 323).

## Credits

Autoware's `Trajectory` and `Control` message shapes and its planning/control split, as
ideas only (Apache-2.0, `docs/acknowledgements.md`).
