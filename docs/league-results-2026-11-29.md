# League scores, 29 Nov: the path followers

Ben, 29 Nov: "we should do lots of testing to figure out the best defaults again. like the
various mpc, the missing objects in the road. etc"

Scores, not gates (Ben, 19 Nov): a worse score is fine if it opens room to improve.
**No default was changed.** The recommendation below waits for Ben's OK.

## How it ran

| | |
|---|---|
| Command | `ROS_DOMAIN_ID=213 pixi run measure controllers --trackers mppi_lag mpc_lag mpc_lag_rs mpc --tours lot obstacle campus --runs 2` |
| Where | Ben's MacBook (M4 Max), Ravensim headless, plain pictures |
| When | 29 Nov, 10:35 to about 12:30, on `night-29nov` (a4b571b1) |
| Its folder | `log/controller-compare/20261129-103535` (not in git) |
| A caveat | someone watched Ravensim with grass and Christmas on during part of the campus tour: some of `mpc`'s campus runs saw every sensor go STALE (see below) |

## The lot: 4 legs, 2 runs each

|  | mppi_lag | mpc_lag_rs | mpc | mpc_lag |
|---|---:|---:|---:|---:|
| Legs reached | **8/8** | **8/8** | **8/8** | 6/8 |
| Sway (m/s²) | **0.031** | 0.056 | 0.066 | 0.050 |
| Left-right changes per 100 m | **10.4** | 14.0 | 14.5 | 13.2 |
| Off the path, mean (m) | 0.20 | 0.15 | 0.18 | **0.14** |
| Off the path, worst (m) | 1.20 | 0.70 | 1.25 | **0.52** |
| Mean speed (m/s) | 0.91 | 0.92 | **0.95** | 0.77 |

## The box in the lane

|  | mppi_lag | mpc_lag | mpc_lag_rs | mpc |
|---|---:|---:|---:|---:|
| Legs reached | 2/2 | 2/2 | 2/2 | 2/2 |
| Sway (m/s²) | **0.031** | 0.053 | 0.057 | 0.077 |
| Left-right changes per 100 m | **9.9** | 21.3 | 13.1 | 22.8 |
| Off the path, mean (m) | **0.13** | 0.14 | 0.17 | 0.14 |
| Off the path, worst (m) | **0.44** | 0.50 | 0.59 | 0.46 |

## The campus: 3 legs, 2 runs each, up to 2.5 m/s

|  | mppi_lag | mpc_lag_rs | mpc_lag | mpc |
|---|---:|---:|---:|---:|
| Legs reached | **6/6** | **6/6** | **6/6** | 1/6 |
| Sway (m/s²) | **0.249** | 0.461 | 0.555 | 0.269 |
| Off the path, mean (m) | 0.22 | 0.20 | **0.19** | 0.13 |
| Off the path, worst (m) | 1.28 | 3.40 | **1.12** | 0.97 |
| Mean speed (m/s) | **2.23** | 2.14 | 2.18 | 0.75 |
| The tracker's tick, mean (ms) | 3.60 | **0.81** | 6.08 | 0.99 |
| Follower CPU (%) | 29 | **5** | 32 | 19 |

`mpc` (aav_track) on the campus: both runs stopped near the start. The navigator gave up
(the planner's costmap went 7 to 38 s old) while the sensor watchdog saw every stream go
STALE: the computer was starved, not only the tracker. Its 36 missed ticks are counted,
but this tour should be run again on a quiet machine before judging `mpc` there.

## What it says

| Part | Recommended | Why |
|---|---|---|
| **The default follower** | **keep `mppi_lag`** | every leg on every tour, and the smoothest ride everywhere (half the sway of the others) |
| **The strongest challenger** | `mpc_lag_rs` | every leg; about 6 times less CPU (0.81 ms a tick, 5 %): worth it on the Orin. Its worst miss on the campus (3.40 m) is what to fix |
| `mpc_lag` (Python) | keep as the reference for `mpc_lag_rs` | 2 legs lost on the lot; the Rust twin does as well or better |
| `mpc` | a challenger | every leg once the computer was quiet; sway like `mpc_lag_rs` |
| `mpc_data` (research, off) | not in this league | its own lot league is in its README (11/12 legs) |

## Run again on a quiet machine (29 Nov, 13:54 to 14:20)

`ROS_DOMAIN_ID=205`, nothing else running (load 2 to 11). Logs: `~/aav-tests/2026-11-29-quiet/`.

| Check | Result |
|---|---|
| `ladder all --sim` on the proving ground (recorded) | rungs 1, 2, 3, 4 and 7 **PASS**, one simulator |
| `sim-check --obstacle` | **PASS**: stopped by the stop zone 0.74 m from the box (top speed 1.10 m/s); once it was taken away, the goal 29.0 m on |
| `sim-check --movers-only --moving-only` | **PASS**, every case: the walker ahead (1.14 m), the oncoming car (2.00 m clear), the person along the roadside (never held), cross traffic (18.93 m clear) |
| `mpc` on the campus, 2 runs | **6/6 legs**, sway 0.467 m/s², 0.20 m off the path (worst 1.34), 1.97 m/s |

So the morning's failures were the busy computer. `mpc` on the campus rides like
`mpc_lag_rs` (sway 0.46): `mppi_lag` stays the smoothest.

## Straight lines

Ben, 29 Nov: "we want stable straight lines". On the proving ground the car "drives off
the road in a straight line", and "when it accelerates from a stop ... it goes curve then
straightens out". So a new tour, `straight`, and new scores beside the old ones.

```
 x = -95                                                  x = 10
   ●━━━━━━━━━━━━━━━━━━ 105 m, the centre line ━━━━━━━━━━━━━━━▶ goal    leg 1: east, from a standstill
 goal ◀━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━●    leg 2: west, from a standstill
   ●╲ 1 m left, turned 5 deg out
     ╲___________________________________________________________▶ goal    leg 3: the recovery
```

| | |
|---|---|
| Command | `pixi run measure controllers --domain 223 --tours straight --speed 3 --runs 3 --trackers mppi_lag mpc_lag_rs mpc_lag mpc safe_mpc` |
| Where | Ben's MacBook, Ravensim headless, one simulator at a time, ROS domain 223; `quiet_machine.py` said quiet before each league |
| The car | put standing still at each leg's start (`sim_place.py`'s move); up to 3 m/s, as the dry run |
| The scores | `tools/straight_metrics.py` (no ROS, tested): against the line through the goal, along its heading |
| Its folder | `log/straight-league/` (not in git) |
| `safe_mpc` | **research, off by default**: `mpc_lag_rs` with `mpc_barriers:=true ghost:=true`. No ghost was placed, so its barriers had nothing to keep off: this is what they cost on a plain road |

Every follower reached every goal: 9 of 9 legs each.

### The start swing, from a standstill on the line (legs 1 and 2, 6 legs each)

Mean, then the worst leg. Smaller is better.

| | mppi_lag | mpc_lag_rs | mpc_lag | mpc | safe_mpc (research) |
|---|---:|---:|---:|---:|---:|
| Furthest off the line, first 5 m (m) | **0.05** / 0.14 | 0.07 / 0.21 | 0.08 / 0.26 | 0.10 / 0.41 | 0.11 / 0.29 |
| Heading off the line, first 5 m (deg) | **1.2** / 2.3 | **1.2** / 3.1 | 2.1 / 5.3 | 1.7 / 5.9 | 3.0 / 7.2 |

From a standstill on the line, nobody swings much: at most 0.4 m and 7 deg.

### The steady wander, after the first 10 m (legs 1 and 2)

| | mppi_lag | mpc_lag_rs | mpc_lag | mpc | safe_mpc (research) |
|---|---:|---:|---:|---:|---:|
| Off the line, RMS (m) | 0.44 / 0.69 | 0.62 / 1.03 | 0.51 / 0.59 | 0.55 / 0.98 | **0.43** / 0.62 |
| Off the line, worst (m) | **0.79** / 1.08 | 1.27 / 1.57 | 1.03 / 1.31 | 1.24 / 2.49 | 1.07 / 1.60 |

**This is the "drives off the road".** Every follower wanders 0.4 to 0.6 m RMS, and up
to 1 to 2.5 m, off a straight road's centre line. The road is 6 m wide: 2.5 m is the edge.

### The steering's activity, from moving off (legs 1 and 2)

| | mppi_lag | mpc_lag_rs | mpc_lag | mpc | safe_mpc (research) |
|---|---:|---:|---:|---:|---:|
| Ego's steering rate, RMS (rad/s) | **0.185** / 0.202 | 0.191 / 0.220 | 0.208 / 0.253 | 0.209 / 0.247 | 0.205 / 0.260 |
| Sway, the whole tour (m/s²) | 0.192 | 0.243 | 0.224 | **0.185** | 0.253 |
| Left-right changes per 100 m | 12.7 | 4.3 | 5.2 | 4.4 | 4.5 |

### The recovery: from 1 m off, turned 5 deg out (leg 3, 3 runs)

| | mppi_lag | mpc_lag_rs | mpc_lag | mpc | safe_mpc (research) |
|---|---:|---:|---:|---:|---:|
| Heading off the line, first 5 m (deg) | 14.7 / 29.6 | 15.6 / 23.2 | **5.7** / 6.7 | 17.2 / 24.2 | 19.2 / 30.8 |
| Crossed to the other side (m) | 1.36 / **2.52** | 0.91 / 1.31 | **0.67** / 1.37 | 0.79 / 1.14 | 1.02 / 1.20 |
| Off the line after 10 m, RMS (m) | 0.64 / 0.82 | 0.65 / 0.88 | 0.67 / 0.76 | **0.63** / 0.81 | 0.78 / 0.94 |
| Metres before it stayed within 0.25 m | 100 | 83 | 102 | never | 103 |

**This is the "curve then straightens out".** In 2 of 3 runs for most followers, the car
turned 20 to 30 deg in its first 2 m, crossed the line and overshot.

## Why: the plan, not only the follower

The plans were recorded (`--plans`) and compared with where the car was
(`log/straight-plans/`, `log/straight-lanemap/`). The global EKF agreed with the truth
within 0.1 to 0.3 m throughout, so it is not where the car thinks it is.

| What we saw | Where it comes from |
|---|---|
| On the empty map, each plan is **a straight line at the car's own sideways offset**, parallel to the road, and only meets the centre line at the goal | the lattice plans from the car to the goal; nothing says where the road's centre is |
| A new plan **every 10 s, from wherever the car has got to** | the navigator keeps a valid path only `keep_path_age` (10 s), then replans from the car |
| So each follower's 0.2 to 0.5 m of error **is kept, not taken out**: the next plan starts there | the two together: a ratchet. That is the wander |
| On the recovery, some first plans **move 1 m sideways in 4 m** | the lattice's sideways moves from the offset start. The followers that track tightly (`mpc`, `mpc_lag_rs`, `mppi_lag`) do as told: a 20-30 deg swing. `mpc_lag` was laggy enough to cut it |

So no single follower is clearly worst at the start swing. The swing and the wander are
mostly the **planner and the navigator** in a world with no lane map.

### What was tried on the command line (`mppi_lag`, no default changed)

| Try | Start swing (m, deg) | Wander after 10 m (RMS m) | Recovery: heading (deg), crossed (m) | Legs |
|---|---|---|---|---|
| As it is (3 runs above) | 0.05, 1.2 | 0.44 | 14.7, 1.36 | 9/9 |
| `plan_smoothing:=strong lattice_moves:=smooth` (2 runs) | 0.05, 1.1 | 0.52 | 8.3, **1.86** | 6/6 |
| A lane map of the road (`lane_route:=true lane_map:=` a one-lane map, 2 runs, `mpc_lag_rs` too) | - | - | - | **7/12**: the lane join moves the car 1 m sideways in 2 m; one car ended 9 m off the road |

Neither fixes it. The smoother halves the recovery's heading swing but crosses further.

## The lot, as a check (2 runs each, 1 m/s)

| | mppi_lag | mpc_lag_rs | safe_mpc (research) | mpc | mpc_lag |
|---|---:|---:|---:|---:|---:|
| Legs reached | **8/8** | **8/8** | **8/8** | **8/8** | 7/8 |
| Sway (m/s²) | **0.024** | 0.048 | 0.053 | 0.073 | 0.056 |
| Left-right changes per 100 m | **11.4** | 12.4 | 13.5 | 13.5 | **11.4** |
| Off the path, mean (m) | 0.15 | 0.18 | 0.17 | 0.16 | **0.12** |
| Off the path, worst (m) | **0.64** | 0.93 | 1.21 | 1.08 | 0.69 |

As this morning: `mppi_lag` rides smoothest; `mpc_lag` lost one leg (turn back, timed
out). `log/straight-lot/`.

## The recommendation (straight lines)

**No default was changed.** For Ben to decide:

| | Recommended | Why |
|---|---|---|
| The default follower | **keep `mppi_lag`** | the steadiest from a standstill (0.05 m, 1.2 deg), the least steering, the smallest worst wander (0.79 m); smoothest on the lot |
| Its weak spot | the recovery | it crossed the line by up to 2.5 m. `mpc_lag` recovers best (5.7 deg, 0.67 m) |
| The safe MPC (`safe_mpc`, research, off by default) | not for the default | with nothing to keep off it rides like `mpc_lag_rs`, a little rougher (sway 0.253, recovery 19 deg) |
| **The smallest fix** (proposed, not applied) | **the plan, not the follower**: when the car is near its last path, the navigator should keep that path's line (replan from the path, not from the car), so a follower's error is taken out, not kept | the ratchet above. A small change in `aav_navigator`'s `keep_path` (keep the line, re-join it, past `keep_path_age`), then this tour again |
| Then | a lane map of the proving ground, once the lane join is a smooth S-bend (`vehicle.s_bend_length`), not 1 m in 2 m | with a map the plan's reference is the centre line; today's join is too sharp to use |
