# League scores, 2 Dec: every algorithm, with comfort

Ben, 2 Dec: "lets test the rest. lets include testing the ladder and all the algorithms."
Ben, 1 Dec, on comfort: "Sway is the most important. That makes you stick to your stomack".

Scores, not gates (Ben, 19 Nov). **No default was changed.**

## How it ran

| | |
|---|---|
| Branch | `next-2dec`: #63, the comfort scores, the smooth lane join, the Lanelet2 fix, the map tiles, the trajectory's jerk limit |
| Base | `stack:=ours`: `mppi_lag` calm, lane route, behaviour and things, kerbs, the costmap in chunks |
| How | one level's option swapped at a time, as on 16 Nov |
| Tours | `lot` (4 legs, reversing allowed) and `university` (3 legs, lane map) |
| Runs | **one each**: a difference under about 20 % may be noise |
| Where | Ben's MacBook, Ravensim headless, ROS domain 122, overnight 2 Dec |
| Results | `~/aav-tests/2026-12-02-next/league/<option>/` (not in git) |
| Full test | 2,288 tests, 0 failures (7 skipped) |
| Ladder | `pixi run ladder all --sim`: every built rung passed |

## The comfort columns

| Column | What you feel |
|---|---|
| **Sway** (m/s², RMS) | the side-to-side rocking: the most important |
| Jerk (m/s³, RMS) | the lurch. **Noisy with one run**: one lurch moves it a lot (the base 1.75, the whole costmap 0.29, same driving) |
| Speed changes (m/s², RMS) | pushed back into the seat, or forward |
| Push in a turn (m/s², worst) | sliding sideways |
| Steering (rad/s, RMS) | how busy the wheel is |

## Every option

`_2`: run again after the first try hit a start-up race (below).

| Option | Legs | Sway lot | Sway Univ. | Jerk | Speed changes | Push in a turn | Steering | Off path, worst (m) | Time (s) |
|---|---|---|---|---|---|---|---|---|---|
| **ours (the base)** | 7/7 | 0.021 | 0.057 | 1.75 | 0.235 | 1.50 | 0.219 | 1.05 | 344 |
| pose: `ndt_ekf` | 3/3 | - | **0.043** | 0.31 | 0.267 | 1.27 | 0.181 | 0.67 | 185 |
| pose: `kiss_ekf` | 0/0 | - | - | - | - | - | - | - | - |
| pose: `ekf_lane` | 3/3 | - | 0.057 | 1.42 | 0.268 | 1.38 | 0.188 | 0.86 | 186 |
| pose: `kinematic_ekf` | 7/7 | 0.020 | 0.062 | 1.77 | 0.233 | 1.45 | 0.217 | 0.71 | 344 |
| costmap: whole | 7/7 | 0.023 | 0.057 | 0.29 | 0.222 | 1.30 | 0.219 | 0.79 | 344 |
| costmap: all chunks | 7/7 | 0.021 | 0.058 | 0.26 | 0.214 | 1.35 | 0.220 | 0.90 | 342 |
| path: lattice strong (_2) | 7/7 | 0.025 | 0.079 | 1.77 | 0.229 | 1.10 | 0.225 | 0.92 | 349 |
| path: lattice smooth | 7/7 | 0.021 | 0.114 | 0.27 | 0.223 | 1.15 | 0.236 | 1.08 | 376 |
| path: Hybrid-A* | 6/7 | **0.019** | **0.032** | 0.63 | 0.207 | **0.71** | 0.217 | 1.32 | 264 |
| path: diffusion | 7/7 | 0.020 | 0.081 | 0.26 | 0.219 | 1.09 | 0.226 | 1.08 | 344 |
| path: Lanelet2 (fixed) | 6/7 | 0.023 | 0.100 | 0.40 | 0.243 | 1.61 | 0.247 | 2.07 | 286 |
| path: lane jerk | 7/7 | 0.023 | 0.055 | 0.66 | 0.226 | 1.17 | 0.220 | 0.91 | 343 |
| path: smooth lane join | 7/7 | 0.024 | 0.063 | 1.48 | 0.227 | 1.30 | 0.217 | 1.17 | 345 |
| path: goal snap (_2) | 7/7 | 0.024 | 0.063 | 0.26 | 0.213 | 1.39 | 0.219 | 0.80 | 342 |
| steer: MPPI smooth (_2) | 4/7 | **0.010** | - | 0.28 | 0.132 | 0.19 | 0.168 | 1.48 | 200 |
| steer: `mpc_lag_rs` | 7/7 | 0.044 | 0.138 | 2.87 | 0.250 | 1.02 | 0.226 | **0.47** | 348 |
| steer: `mpc_lag` (Python) | 7/7 | 0.049 | 0.190 | 0.30 | 0.220 | 1.30 | 0.273 | 0.53 | 360 |
| steer: `safe_mpc` (**research**) | 7/7 | 0.044 | 0.128 | 2.69 | 0.254 | 0.93 | 0.224 | 1.12 | 346 |
| steer: `mpc_data` (**research**, forward only) | 4/7 | 0.052 | - | 0.97 | 0.155 | 0.37 | 0.375 | 1.06 | 188 |
| lanes: lane costs (_2) | 7/7 | 0.022 | 0.064 | 0.27 | 0.225 | 1.36 | 0.221 | 1.84 | 343 |
| behaviour: off | 7/7 | 0.021 | 0.059 | 0.57 | 0.197 | 1.28 | 0.214 | 0.81 | 332 |
| behaviour: per kind | 7/7 | 0.025 | 0.056 | 0.25 | 0.222 | 1.18 | 0.219 | 0.76 | 346 |
| kerbs: off | 7/7 | 0.020 | 0.065 | 0.32 | 0.235 | 0.99 | 0.224 | 1.83 | 347 |
| kerbs: Patchwork++ | 7/7 | 0.021 | 0.070 | 0.31 | 0.224 | 1.63 | 0.221 | 0.81 | 353 |
| trajectory (`mppi_lag`) | 7/7 | 0.022 | 0.056 | 1.55 | 0.190 | 0.87 | 0.234 | 1.95 | 359 |
| trajectory (`mpc_lag_rs`) | 7/7 | 0.044 | 0.119 | 0.32 | 0.219 | 1.04 | 0.206 | 0.50 | 357 |
| **trajectory + jerk limit** (`mppi_lag`) | 7/7 | 0.021 | **0.048** | 0.30 | **0.143** | 1.31 | 0.240 | 0.97 | 531 |
| trajectory + jerk limit (`mpc_lag_rs`) | 7/7 | 0.054 | 0.102 | 2.13 | 0.213 | 1.00 | 0.207 | 0.46 | 368 |
| car command | 7/7 | 0.023 | 0.059 | 0.43 | 0.225 | 1.33 | 0.223 | 0.90 | 343 |

## What it says

| Finding | Evidence | Next |
|---|---|---|
| **The trajectory + jerk limit is the calmest full run** | every leg; University sway 0.048 (base 0.057); speed changes 0.143, the lowest of any option that reached every leg | it takes twice as long on the long University legs (157 s against 73 s; 150 against 82): find why the speed stays low, then score with `--runs 3` |
| `mppi_lag` stays the calmest follower | every MPC sways 2-3 times more (lot 0.044-0.049 against 0.021) | keep `mppi_lag` |
| `safe_mpc` (research) rides like `mpc_lag_rs` | sway 0.128 against 0.138 on University | research, off |
| `ndt_ekf` calmer where there is a lidar map | University sway 0.043, the steering quietest (0.181) | the lot has no lidar map: a drive to map it |
| Hybrid-A* the calmest planner, but missed one leg | sway 0.019 / 0.032; "round the bend south" ran out of time | its time limit on long legs |
| MPPI smooth fails on University | twice: 0.9 m off the path on the first leg, then "the car doesn't fit at the start" | keep it off |
| The Lanelet2 fix reaches 6 of 7, sways more on University | 0.100 against 0.057; one leg aborted by the follower | look at the tighter joins (4.5 m) the rebase left |
| The smooth lane join: no gain yet | sway 0.063 against 0.057 | check the planner really used it (its status), then tune |
| The costmap options, behaviour per kind, kerbs, goal snap, car command | within the noise of the base | no change |

## What went wrong in the run

| What | Why | Done |
|---|---|---|
| Lattice strong and lane costs: the lot's 4 legs refused in 0 s | a start-up race: goals sent before `map -> odom` existed ("FollowPath refused: no map -> odom yet") | run again (`_2`): every leg |
| Goal snap: lost the first University leg, then every leg after | the car ended wedged ("the car doesn't fit at the start") | run again: every leg |
| `ndt_ekf`, `ekf_lane`: University only | the lot has no lidar map | - |
| `kiss_ekf`: nothing ran | it needs the `kiss` environment | - |
| `mpc_data`: refused with `--reversing` | it drives forward only | run forward only |

The start-up race is the test runner's: `controller_compare.py` should wait for `map -> odom`
before the first goal.

## Follow-up (2 Dec, branch `traj-speed`)

| Found | Numbers | Fix |
|---|---|---|
| The jerk-limited trajectory sped up slowly | 0.18 m/s² (0.3 without the limit): each plan's push restarted from 0 | the next plan starts from the last one's push a tick on, by time |
| It lost 78 s and 62 s at a stop line | the car crept back at 0.07 m/s, then forward, and never stood 2 s still | `mppi_lag` never backs up under a planned speed above 0; a car under 0.05 m/s plans from rest |
| The start-up race | goals before `map -> odom` | `controller_compare.py` waits for `map -> odom -> base_link` and the odometry (60 s, then says what is missing) |

Not yet scored again. Details: [the trajectories design](designs/2026-11-30_trajectories.md#6a-built-so-far-1-2-dec).

## Follow-up: Hybrid-A* on long legs (2 Dec, branch `hybrid-time`)

| Found | Numbers | Fix |
|---|---|---|
| Not the time limit: the step | the car stopped 0.7 m across a chunk line, so the goal was off the costmap; the straight line's step landed on the road's edge by the car (cost 227), facing off it: 1,000,000 iterations, no path (0.64 s here, 5 s in the sim), every replan | `far_step: grid`, Hybrid-A*'s default: the step at the end of the cheapest way over the costmap, down the road. That leg: **7 ms**, then 2 ms |

Not yet scored again. To score it (the same base as `run-next-2dec.sh`):

```sh
BASE="planner:=own costmap:=own navigator:=own plan_smoothing:=strong map_correction:=slow mppi_lag_steer_gamma:=0.05 costmap_chunks:=auto behaviour:=true things:=true lane_route:=true kerbs:=true"
pixi run measure controllers --trackers mppi_lag --tours lot university --reversing --runs 2 \
  --launch $BASE lane_route:=false planner_search:=hybrid --out ~/aav-tests/hybrid-time
```

Details: [own-planner.md](own-planner.md#a-far-goal-round-a-bend-the-step-goes-down-the-road-2-dec).

## The MPC's sway: tuning or model? (2 Dec, afternoon)

Ben: "why is mpc have a sway problem. that would be a model probelm correct?"
`mpc_lag_rs` inside the same base, lot and University, **2 runs each**; the weights in
`config/mpc_lag_rs.yaml`; `--lag-scale` makes the simulated car's lags 0.7 or 1.3 times what
both followers' models assume.

| Setup | Sway lot | Sway Univ. | Left-right changes /100 m, lot | Univ. |
|---|---|---|---|---|
| `mpc_lag_rs` today (`q` e_y 1.0, `r_rate` 1.0) | 0.050 | 0.120 | 14.4 | 9.9 |
| `r_rate` 5 | 0.041 | 0.124 | 9.9 | 9.1 |
| `r_rate` 10 | 0.040 | **0.106** | 7.6 | **6.4** |
| `q` e_y 0.3 | 0.046 | 0.132 | 12.3 | 11.7 |
| `q` e_y 0.3, `r_rate` 5 | **0.039** | 0.109 | 7.9 | 7.8 |
| the car's lags × 0.7 | 0.047 | 0.120 | 13.7 | 9.8 |
| the car's lags × 1.3 | 0.047 | 0.121 | 13.1 | 10.3 |
| `mppi_lag`, lags × 0.7 | 0.022 | 0.057 | 7.6 | 7.5 |
| `mppi_lag`, lags × 1.3 | 0.021 | 0.066 | 6.1 | 7.6 |

| Question | Answer |
|---|---|
| Is it the model? | **No.** A car 30 % quicker or slower than the model barely moves the MPC's sway (0.047 against 0.050; 0.120 against 0.121) |
| Is it the weights? | **Partly.** Steering changes made dearer (`r_rate` 10) halve the left-right changes and take about 20 % off the sway, but it stays about **2× `mppi_lag`'s** |
| Then what? | the structure: the MPC follows the path's own small bends faithfully, one best answer each tick; MPPI averages hundreds of tries and pays for each steering change (`steer_gamma`). The next try: smooth what the MPC follows, or a cost on the sideways push, not more weight |

`lag_0.7`'s University runs lost legs to the start-up race fixed this afternoon
(`frames_ready.py`), not to the MPC. No default changed: `r_rate` stays 1.0 until the next try.

### Follow-up: smooth what it follows (2 Dec, evening, branch `mpc-smooth`)

Both next tries built, off by default, and measured on the crate's pretend car
(`closed_loop.rs`, `a_smoothed_line_and_the_jerk_cost_ride_calmer`): the league's sway on the
car's true track, the left-right changes, and the worst distance from the **raw** path.

| Path (2 m/s) | raw | smooth (±2 m) | smooth + jerk 0.03 |
|---|---|---|---|
| a lattice's staircase (0.1 m steps) | 0.175 · 38 · 0.12 m | 0.070 · 18 · 0.05 m | **0.055** · 18 · 0.05 m |
| a bend with a ±0.05 m wiggle | 0.193 · 52 · 0.07 m | 0.059 · 6 · 0.10 m | **0.048** · 0 · 0.11 m |
| a clean 8 m bend | 0.073 · 0 · 0.01 m | 0.054 · 0 · 0.06 m | 0.046 · 0 · 0.07 m |
| the U-turn (3.6 m bends) | 0.323 · 7 · 0.10 m | 0.274 · 5 · 0.13 m | 0.241 · 5 · 0.20 m |

Each cell: sway (m/s²) · left-right changes /100 m · worst off the path. At 1 m/s the
staircase goes 0.070 to 0.013. The jerk cost alone (no smoothing) helps less: 0.175 to 0.088
on the staircase at 0.03. Not yet scored in Ravensim (`$BASE`: this page's base, the
switches in "How it ran"):

```sh
pixi run measure controllers --trackers mpc_lag_rs mpc_smooth mpc_calm mppi_lag \
  --tours lot university --reversing --runs 2 --launch $BASE
```


## Three runs each (2 Dec, late afternoon)

The best options again with `--runs 3`, to get past one run's noise. Lot (4 legs) and
University (3 legs), both ways, with `--reversing`; results in
`~/aav-tests/2026-12-02-runs3/`. Sway in m/s², lower is better.

| Option | Legs | Sway lot | Sway Univ. | Jerk lot | Time (s) |
|---|---|---|---|---|---|
| ours (the default) | 21/21 | 0.026 | 0.056 | 0.32 | 1051 |
| `path_hybrid` | 21/21 | **0.018** | **0.029** | 0.21 | 1056 |
| `trajectory_jerk` | 20/21 | 0.020 | 0.051 | 0.59 | 1236 |
| `path_lane_join` | 17/21 | 0.020 | 0.060 | 0.99 | — |
| `path_lanelet2` | 17/21 | 0.020 | 0.070 | 0.22 | — |
| `pose_ndt_ekf` | 9/9 Univ. | — | 0.043 | — | — |
| `steer_mpc_lag_rs` | 21/21 | 0.051 | 0.119 | 0.63 | 1035 |
| `trajectory_mpc` | 21/21 | 0.045 | 0.123 | 1.19 | 1081 |

### What it says

- **Hybrid-A\* is the calmest planner**, again: about a third less sway on the lot and
  half on University, every leg reached, no slower.
- **The trajectory** (with its jerk limit) sways a little less than the default, but is
  slower: 1.12 m/s on average over the legs it drove (1,379 m in 1,236 s), against the
  default's 1.43 m/s (1,508 m in 1,051 s), about 28 % more time a metre. It slows for
  each bend (sideways push 2 m/s² at most), speeds up gently (1 m/s², jerk 2 m/s³) and
  starts braking early for each stop; the default runs at its top speed and lets MPPI
  brake late.
- **The MPC** still sways about twice as much as MPPI. The smoothed MPC is scored next
  (`mpc_smooth`, `mpc_calm`).
- **The smooth lane join is used**: the planner's status says `join: smooth smooth`.

### What went wrong

| Problem | Why | Fix |
|---|---|---|
| `path_lane_join`, `path_lanelet2`: one lot run each, all 4 legs failed in 0.1 s | `mppi_lag` had not yet heard `map -> odom` when the first goal came, 7.5 s after launch; the runner had, so its wait passed | the runner sends a goal again when it was refused for that, within 2 s, before the car moved: 2 s apart, at most 5 times (`frames_ready.refused_before_ready`) |
| `pose_ndt_ekf` on the lot never came up | no NDT map of the test lot in that folder (`maps/ndt/test_lot.pcd` is made, not kept in git) | make it with `pixi run ndt-map drive` before scoring NDT on the lot |
| `trajectory_jerk`: 1 University leg; `hybrid` (evening): 1 lot leg | the sensor watchdog latched OVERSPEED: the car rolled on at 0.24 and 0.52 m/s for 2 s while asked for 0.00 and 0.01 m/s, just after a goal; it held the car until the follower gave up (error 105) | 2 of 76 runs; the same cause both times, not the planner's: find why the car doesn't slow when asked for almost nothing |

## The new options scored (2 Dec, evening)

The merged branch (`main`, `next-2dec`, the tiles reader, the smoothed MPC, Hybrid-A*'s
time limit), 2 runs each, with `--reversing`; results in `~/aav-tests/2026-12-02-final/`.

### The smoothed MPC (`mpc_smooth`, `mpc_calm`)

| Follower | Legs | Sway lot | Sway Univ. | Jerk Univ. | Steering Univ. |
|---|---|---|---|---|---|
| `mpc_lag_rs` | 14/14 | 0.046 | 0.123 | 0.42 | 0.188 |
| `mpc_smooth` | 14/14 | 0.040 | 0.093 | 2.19 | 0.133 |
| `mpc_calm` | 14/14 | 0.038 | **0.050** | 0.44 | **0.082** |
| `mppi_lag` (default) | 14/14 | **0.022** | 0.058 | 0.80 | 0.192 |

- **`mpc_calm` takes 60 % of the MPC's sway off on University**, where it now sways less
  than MPPI and works the steering less than half as much. On the lot MPPI is still calmer.
- `mpc_smooth` alone helps less, and its jerk is high on University.

### Hybrid-A* with the time limit (`lane_route:=false planner_search:=hybrid`)

| Legs | Sway lot | Sway Univ. |
|---|---|---|
| 13/14 | 0.022 | 0.029 |

The leg missed ("round the building", lot) was not the planner's: the sensor watchdog
latched OVERSPEED (asked 0.01 m/s, did 0.52 for 2 s) and held the car until the follower
gave up; the same as `trajectory_jerk`'s lost leg (above).

### Lanelet2's lanes from the tiles (`lanes_from:=tiles`) against the OSM file

| Lanes from | Legs | Sway campus | Sway Univ. | Off path max campus (m) | Time (s) |
|---|---|---|---|---|---|
| `osm` | 12/12 | 0.109 | 0.067 | 2.16 | 1045 |
| `tiles` | 12/12 | 0.113 | 0.064 | 1.34 | 1108 |

The same within one run's noise: the tiles reader drives as the whole file does.

### The start-up retry

No goal needed sending again in these runs (`sent again`: 0), so no run lost its legs
at start-up.
