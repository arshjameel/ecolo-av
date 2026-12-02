# aav_mpc_data

> **Outside the capstone's scope:** Ben Woodhead's own research, toward his MASc thesis.
> Not a team deliverable, and nothing in the stack turns it on. Only
> `tracker:=mpc_data` starts it. Don't count it in the capstone's status or reports.

A **data-driven MPC** that follows the navigator's paths: it has no model of the car. It
records the car's own recent driving, and plans with that (DeePC). A challenger beside
`aav_mpc_lag`, which is told the car's model and lags (TODO 314).

```
navigator --FollowPath--> mpc_data --cmd_vel_nav--> velocity_smoother
   -> stop zone -> /drivers/nav/cmd_vel (twist_mux 20) -> ego
```

## Overview

| Part | What it is |
|---|---|
| `crates/data-mpc` | the maths, no ROS: the recorded samples, the rank check, the DeePC QP, the tracker |
| `crates/data-mpc-node` | the ROS node, binary `mpc_data` (rclrs): messages in and out only |
| `config/mpc_data.yaml` | its own settings |

### Only published methods

| Idea | From | Where |
|---|---|---|
| Recorded inputs and outputs, in block-Hankel matrices, stand in for a model, if the inputs are rich enough | Willems, Rapisarda, Markovsky, De Moor 2005, "A note on persistency of excitation" (the fundamental lemma) | `data.rs` |
| Plan with a combination `g` of the recorded windows; `lambda_g` on `g`, a slack `sigma_y` on the past outputs | Coulson, Lygeros, Dörfler 2019, "Data-Enabled Predictive Control: In the Shallows of the DeePC" (arXiv:1811.05890) | `deepc.rs` |
| The squared (2-norm) form of both regularisations | Berberich, Köhler, Müller, Allgöwer 2021, "Data-driven model predictive control with stability and robustness guarantees", IEEE TAC | `deepc.rs` |
| Windows from several separate stretches of data | van Waarde, De Persis, Camlibel, Tesi 2020, IEEE Control Systems Letters | `data.rs` |

Nothing new is added. Berberich et al.'s guarantees need a linear system, bounded noise
and a terminal constraint; this car is not linear and there is no terminal constraint,
so **no guarantee is claimed**. It is scored, like every challenger.

## How it works

```text
   the car's last 12 s  ──▶  windows of 20 samples (L = past 5 + future 15)
                                  │
     the rank check (Willems) ────┤ rich?  no ──▶ keep learning, or stop the car
                                  ▼ yes
     DeePC QP: the combination g of the windows whose past matches the last 0.5 s,
               and whose future stays on the path, within every limit
                                  ▼
     first input: steering, acceleration  ──▶  set speed and turn rate on cmd_vel_nav
```

### What it records (10 Hz)

| | What | Why |
|---|---|---|
| Input 1 | the steering, less the bend's own (`atan(L kappa)`) | the bend becomes the reference, so a curve and a straight look alike in the data |
| Input 2 | the acceleration of the set speed | the ramps are plain bounds on it |
| Output 1 | e_y: metres off the path (+ left) | what we score |
| Output 2 | e_heading: the heading error | e_y's rate: with it, 5 past samples pin down the state |
| Output 3 | the speed | the speed is planned too |

The path's error terms, as `aav_mpc_lag` uses, not a body-frame state: the path frame
makes "follow the path" a regulation to 0, which is what DeePC does best, and it needs no
pose in odom (which drifts and is not linear in the steering). The price: e_y's response
grows with the speed (it is bilinear), so data from one speed fits another only roughly.
The 12 s sliding window keeps the data near today's speed.

Each sample pairs the input sent with the outputs measured one period later, so the
newest measurement is in the past window. Slower than 0.3 m/s nothing is recorded: a car
standing is not the same system.

### The modes

| Mode | When | Steering | Speed |
|---|---|---|---|
| **Learning** | at the start, and while the data is not rich enough | the bend's own, less 0.3 e_y and 1.0 e_heading (a plain feedback) | toward 1.5 m/s (or the path's limit) |
| **Predicting** | the rank check passes and 5 fresh samples exist | DeePC's first input | DeePC's first acceleration |
| **Stopping** | the rank check fails while predicting | held | down at `deceleration` to 0 |

Learning and Predicting add a small **dither** (a random binary sequence: ±0.02 rad,
±0.2 m/s²), as Coulson et al. excite their data. Without it the inputs a smooth
controller makes on a straight road lose rank in seconds. Every command is clipped to
full lock, the steering rate, the ramps and `0..cruise` after the dither.

### The rank check, and why the fallback is a stop

Willems' lemma needs the inputs' block-Hankel matrix of depth `L + n` (n: the car's
states, taken as 5) to have full row rank. The check: each input scaled to RMS 1, a
pivoted Cholesky of the Gram matrix, and its smallest pivot at least 1e-4 of the largest.

| Fails | Then |
|---|---|
| while learning | keep learning (the dither makes the data rich) |
| while predicting | **stop**: the steering held, the set speed down at `deceleration`. Stood still, the data is forgotten and learning starts again. The node warns once, and its status says WARN |

**A stop, not "hold the last command":** with poor data there is no model to say what a
held command does next. On a bend a held steering drifts the car off the road. A stop is
safe whatever the data says.

### The QP

| | |
|---|---|
| Unknowns | `g` (one weight a window, about 100) and `sigma_y` (15) |
| Cost | e_y, e_heading and the speed's gap to the path's limit; the inputs; the steering's change; `lambda_g |g|²`, `lambda_y |sigma_y|²` |
| Hard bounds | full lock, the steering rate, `-deceleration <= a <= acceleration`, `0 <= set speed <= cruise` (inputs only, so it is always feasible once the data is rich) |
| Solver | **clarabel** (Apache-2.0, interior point, pure Rust): 10 to 20 iterations, 13 ms a solve on a Mac (16 worst) |

Why not `aav_mpc_lag`'s ADMM: over `g`, the rows are dense rows of data, badly
conditioned; the ADMM did not converge in 4000 iterations on the bounds test (any rho
from 0.001 to 10). clarabel is already used in this repo (`docs/acknowledgements.md`).

## Interface

**`mpc_data`** (`crates/data-mpc-node/src/main.rs`), started only by `aav_navigation`'s
`navigation.launch.py tracker:=mpc_data` (and so `pixi run sim tracker:=mpc_data`)

| Item | What |
|---|---|
| Action server | `/follow_path` (`nav2_msgs/action/FollowPath`): the newest path replaces the last without a stop |
| Subscribes | `/localization/odom/local` (Odometry); `/tf` (map -> odom, held and slewed as `mpc_lag_rs` does, TODO 186) |
| Publishes | `/cmd_vel_nav` (TwistStamped, 10 Hz); `/drivers/nav/track/status` (DiagnosticStatus: the followers' keys, and `data_mode`, `data_samples`, `data_columns`, `data_excitation`, `data_slack`, `data_predicted_cross_m`; WARN while stopping) |
| Doesn't | say `/drivers/nav/lag_aware`: it has no lag model, so ego's lead stays on (the data sees the car with it) |

Forward only: `reversing:=true` refuses it (`vehicle.FORWARD_ONLY_TRACKERS`), and a path
that reverses is refused (`INVALID_PATH`). Results as `mpc_lag_rs`: succeeded; aborted
with `FAILED_TO_MAKE_PROGRESS`, `INVALID_PATH`, `TF_ERROR`, `UNKNOWN`; canceled.

### Parameters

From `navigation.launch.py` (`vehicle.mpc_data_params`, nothing copied): `odom_topic`,
`cruise_speed` (or `max_speed:=`), `acceleration`, `deceleration` (the smoother's), the
goal and progress checks (`nav2.yaml`), `wheelbase`, `max_steering_angle` (vehicle.yaml),
`max_steering_rate` (the lower of vehicle.yaml's and ego.yaml's), `map_correction`.

From `config/mpc_data.yaml`: `mpc_data.*` (each line there says what it does).

## Invariants

- Off by default: nothing but `tracker:=mpc_data` starts it; never a default, never on
  the car's list.
- Every steering command within full lock and the steering rate; every set speed within
  0..cruise and the smoother's ramps (`tests/closed_loop.rs` checks every tick).
- Nothing in the safety path changes: the smoother, the stop zone, twist_mux's slot, the
  locks and e-stops all sit after `cmd_vel_nav`.
- The maths has no ROS; the node has no maths. Rust API Guidelines; `cargo fmt` and
  `cargo clippy` clean.

## Side Effects

- Publishes `/cmd_vel_nav` and its status only while a path runs. No files, no hardware.

## Verification

```sh
cd ros/drivers/aav_mpc_data && cargo test --release -p data-mpc      # tools/test.sh runs it
cargo test --release -p data-mpc --test closed_loop -- --nocapture    # prints the numbers
pixi run measure controllers --trackers mpc_lag mpc_data --runs 3 --tours lot
```

| Test | Covers |
|---|---|
| `data.rs` | random inputs are rich; a constant input, one sine wave, a still input and too few samples are not; windows never cross a gap; the oldest drop out |
| `deepc.rs` | on a known linear system the plan's outputs are what the system does with its inputs (to 2e-3), and it steers back to the path; far off and too slow, every bound holds; bad shapes refused |
| `tracker.rs` | bad settings refused; no path, not a number; it starts learning within its ramps; the speed limit slows for the goal |
| `tests/closed_loop.rs` | the pretend car (vehicle.yaml's bicycle and lags, ego's ramps, 100 Hz): a 3.5 m lane change and a 12 m bend at 2.5 m/s: DeePC drives from x = 9.8 m, 100 % of the ticks after, worst e_y 0.058 m and 0.052 m; every limit kept every tick. With no dither it never trusts its data; with the dither turned off while predicting the rank check trips once, the car stops (steering held, speed falling) and learns again |

### The league (29 Nov)

`pixi run measure controllers --trackers mpc_lag mpc_data --runs 3 --tours lot` (Ben's
MacBook, ROS domains 207 to 212, forward only; `mpc_lag` is `aav_track`'s Python one).
Scores, not gates (Ben, 19 Nov).

| The lot, 3 runs each | `mpc_lag` | `mpc_data` |
|---|---:|---:|
| Legs reached | 12/12 | **11/12** |
| Sway (m/s², RMS) | 0.054 | **0.044** |
| Left-right changes per 100 m | 14.1 | 18.2 |
| Off the path, mean (m) | 0.15 | 0.21 |
| Off the path, worst (m) | 1.11 | 1.46 |
| Mean speed (m/s) | 0.88 | 0.66 |
| Time, all legs (s) | 534 | 678 |
| Steering work, last leg (rad/s RMS) | 0.307 | 0.364 |

What the numbers say:

- **Calmer, but looser and slower.** Less sway, but more left-right changes (the dither),
  further off the path, and slower: each leg starts by learning at 1.5 m/s.
- **The lost leg** (run 1, "round the building"): its set speed fell faster than the car
  followed (asked 0.22 m/s, did 0.49 for 2 s), so the sensor watchdog latched OVERSPEED
  and the lock held the car. Standing, the progress check failed again and again, and the
  navigator gave up. The plan's `deceleration` (the smoother's 2 m/s²) is more than this
  car's speed loop follows at low speed; the data doesn't know the bound is the car's.
- **The rank check tripped once** (run 1, later, the car held by the lock): 50 windows for
  50 rows, ratio 9e-5 under 1e-4, so it stopped and learned again, as designed.
- No QP failed. A tick's time was not in the status that day (`missed_ticks` added after);
  in the tests a solve takes 13 ms.
