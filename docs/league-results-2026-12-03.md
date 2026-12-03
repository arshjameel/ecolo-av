# League scores, 3 Dec: the full stack, both followers

The night of 2-3 Dec. Branch `one-mpc` (a6bb2823): the coasting fix, the new defaults
(the trajectory, its speed, keep-the-line, the smooth lane join) and the one MPC.
Both followers (`mppi_lag`, the one MPC `mpc_lag_rs`), 2 runs each, the lot (4 legs) and
University Drive (3 legs), with `--reversing`. Results in `~/aav-tests/2026-12-03-night/`.
How the league works: [league](league.md). The day before: [2 Dec](league-results-2026-12-02.md).

## The headline

- **196 of 196 legs reached.** Every option, both followers.
- **No OVERSPEED latch** in 56 runs (2 of 76 lost to it on 2 Dec): the coasting fix holds.
- The start-up retry sent a goal again twice, and both legs then drove.

## Sway (m/s², lower is better)

| Option | What changes | MPPI lot | MPC lot | MPPI Univ. | MPC Univ. |
|---|---|---|---|---|---|
| `defaults` | the 3 Dec defaults | 0.016 | 0.028 | 0.056 | 0.046 |
| `flat` | the old flat speed (`trajectory:=false`) | 0.016 | 0.025 | 0.058 | 0.051 |
| `ndt` | NDT with the lidar into the EKF (`ndt_ekf:=true`) | 0.015 | 0.024 | **0.041** | **0.044** |
| `hybrid` | Hybrid-A*, no lane route | **0.014** | 0.023 | **0.024** | 0.097 |
| `lanelet2` | the Lanelet2 lanes | 0.016 | 0.024 | 0.062 | 0.065 |
| `firm` | the firm speed loop | 0.031 | 0.028 | 0.058 | 0.061 |
| `full` | NDT + firm | 0.032 | 0.022 | 0.046 | 0.043 |

## The other comfort numbers, University Drive

| Option | Follower | Side changes /100 m | Jerk (m/s³) | Steering (rad) | Time (s) |
|---|---|---|---|---|---|
| `defaults` | MPPI | 5.3 | 0.40 | 0.210 | 415 |
| `defaults` | MPC | **1.1** | 0.30 | **0.138** | 375 |
| `ndt` | MPPI | 2.0 | 1.08 | 0.202 | 403 |
| `ndt` | MPC | **0.7** | 1.29 | **0.108** | 371 |
| `flat` | MPPI | 7.9 | 1.12 | 0.189 | 369 |
| `flat` | MPC | 1.5 | 0.69 | 0.106 | 361 |

**Jerk scored before 3 Dec over-reads**: a short last step (0.04 s) at a leg's end read as a lurch of up to 30 m/s³, so a mean of 1 or more may be that one step, not the driving (TODO 3.4b; fixed in `drive_metrics.ride()`, 3 Dec).

## What it says

| Finding | Why it matters |
|---|---|
| **NDT helps both followers** (University 0.056 → 0.041 MPPI, 0.046 → 0.044 MPC) | the lidar steadies the pose; worth making the default where there is an NDT map |
| **The one MPC is calmer on the road**, MPPI on the lot | on University the MPC changes side 5× less often and steers about a third less |
| **Hybrid-A\* + MPPI is the calmest pair** (0.014, 0.024) | but the MPC sways badly on Hybrid's paths (0.097): they don't go together yet |
| **The trajectory costs little now** | 5-19 % more time than flat speed, the same sway; it was twice as slow on 1 Dec |
| **The firm loop is worse** for MPPI (lot 0.031, side changes 24 /100 m) | keep `default`; the gentle slow-down latch needs another fix (TODO 1.1) |
| **Lanelet2 is still worse on University** (0.062, 0.065) | as on 2 Dec: our own lane map replaces it ([design](designs/2026-12-03_lane-map.md)) |

## What next

1. NDT as the default where a map exists (an NDT map for the campus, as for the lot).
2. The MPC on Hybrid-A*'s paths: why 0.097.
3. Three runs of the two best (`ndt` with each follower) on the campus too, before choosing the default follower.

## The campus, the morning of 3 Dec

The campus tour (3 long legs: out of the lot, along the road, round the bend), 2 runs each.
Results in `~/aav-tests/2026-12-03-campus/`.

| Run | MPPI legs | One MPC legs | MPC sway |
|---|---|---|---|
| NDT (`ndt_ekf:=true`) | 2/6 | **6/6** | 0.109 |
| GPS + EKF (no NDT) | 3/6 | **6/6** | 0.114 |
| MPPI `+flat` (`trajectory:=false reference:=path`) | **6/6** | — | — |
| MPPI `+car` (`replan_from:=car`, trajectory on) | misses "along the road" | — | — |

**MPPI with the trajectory's speed misses long campus legs** (no progress, error 105; about
1 m off the path). With the flat speed it reaches all 6, about 0.3 m off. The one MPC
tracks the same trajectory and reaches all 6. Not NDT, not `replan_from`: MPPI's reading of
the trajectory (`reference:=trajectory`) on long roads. Until it is fixed, MPPI should run
with `reference:=path` (TODO 3.1a), or the one MPC be the default follower.

**Fixed the same day (TODO 3.1a):** every miss was at a stop line. The watchdog latched
OVERSPEED on the slow-down (asked 0.2-0.3 m/s under the car for 2 s), or the car crept past
the line and then backed off it, never standing its 2 s. Behaviour's trajectory now stops at
the line itself, MPPI never backs up under a trajectory, and it avoids the watchdog's band.
MPPI with the trajectory: **6/6** on the campus (2 runs, no OVER warnings;
`~/aav-tests/2026-12-03-mppi-traj/`).
