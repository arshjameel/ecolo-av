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
