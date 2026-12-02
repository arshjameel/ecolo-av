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
| **The smallest fix** (built the same evening as a switch, `replan_from:=path`: scored below) | **the plan, not the follower**: when the car is near its last path, the navigator should keep that path's line (replan from the path, not from the car), so a follower's error is taken out, not kept | the ratchet above. Scored below: it takes the ratchet out, but the wander stays: **not the default** |
| Then | a lane map of the proving ground, once the lane join is a smooth S-bend (`vehicle.s_bend_length`), not 1 m in 2 m | with a map the plan's reference is the centre line; today's join is too sharp to use |

## Keep the line (`replan_from:=path`), scored (29 Nov, evening)

The fix above, as a switch: a replan for the same goal starts **on the old path, 2 m
ahead of the car**, not at the car (`aav_navigator`'s README, "Keep the line"). The
default stays `car`.

```
replan_from:=car (default)         replan_from:=path
  old plan ─────────────             old plan ─────────────●━━━━━━━▶ new plan
        car ● ━━━━━━━▶ new plan            car ●   ↑ 2 m on, on the old line
```

| | |
|---|---|
| Command | `pixi run measure controllers --domain 223 --tours straight --speed 3 --runs 3 --trackers mppi_lag mpc_lag_rs` (car), and `--trackers mppi_lag+keep mpc_lag_rs+keep` (path); `--tours lot obstacle --runs 2 --trackers mppi_lag+keep`; all `--plans` |
| Where | Ben's MacBook, Ravensim headless, one simulator at a time, ROS domain 223, `quiet_machine.py` quiet before each; branch `keep-the-line` |
| Fair | "before" is **the same build, the same evening** (`replan_from:=car`), not this morning's table |
| Folders | `log/straight-car/`, `log/straight-keep-2/`, `log/lot-keep-2/`, `log/lot-keep-3/` (not in git) |

### It does what it says

Two thirds of the replans on the straight started on the old line (18 of 27 for
`mppi_lag`, 19 of 27 for `mpc_lag_rs`; the rest from the car, by the fall-backs);
with `car`, 1 of 27. The ratchet is gone: each new plan carries on the old line.

### The straight, before (`car`) and after (`path`), 3 runs each

Mean of the legs, then the worst. Smaller is better; **bold**: clearly better.

| Score | mppi_lag: car | mppi_lag: path | mpc_lag_rs: car | mpc_lag_rs: path |
|---|---:|---:|---:|---:|
| Legs reached | 9/9 | 9/9 | 9/9 | 9/9 |
| Wander after 10 m, RMS (m), legs 1-2 | 0.48 / 0.75 | 0.58 / 0.87 | 0.59 / 0.81 | **0.40 / 0.52** |
| Wander after 10 m, worst (m), legs 1-2 | 0.96 / 1.36 | 1.39 / 2.42 | 1.04 / 1.34 | 1.09 / 1.34 |
| Recovery: wander, RMS (m) | 0.56 / 0.75 | 0.75 / 0.87 | 0.65 / 0.81 | 0.76 / 0.83 |
| Recovery: crossed to the other side (m) | 1.03 / 1.28 | **0.25 / 0.74** | 1.16 / 1.83 | 1.22 / 1.38 |
| Sway, the whole tour (m/s²) | 0.188 | 0.199 | 0.237 | 0.287 |
| Left-right changes per 100 m | 13.2 | 14.7 | 4.4 | 7.2 |
| Start swing, first 5 m (m), legs 1-2 | 0.05 / 0.13 | 0.17 / 0.58 | 0.13 / 0.38 | 0.08 / 0.30 |

The start swing is over before the first replan (10 s), so the switch can't change it:
its spread (0.05 against 0.17) is how much one run differs from the next. Most of the
other differences are that size too.

### The lot and the box (`mppi_lag`, 2 runs each)

| Score | lot: car | lot: path | box: car (morning) | box: path |
|---|---:|---:|---:|---:|
| Legs reached | 8/8 | 8/8 | 2/2 | 2/2 |
| Sway (m/s²) | 0.027 | 0.026 | 0.031 | 0.026 |
| Left-right changes per 100 m | 11.4 | 9.6 | 9.9 | 16.6 |
| Off the path, mean / worst (m): the league's | 0.20 / 1.02 | 0.29 / 2.18 | 0.13 / 0.44 | 0.27 / 2.00 |
| Off the path, mean / worst (m): with the old line | 0.19 / 1.02 | **0.17 / 0.64** | - | 0.17 / 0.42 |

The league scores "off the path" against the newest `/plan` only. With `path` that plan
starts 2 m ahead of the car (the old line before it is the navigator's, not on `/plan`),
so its worst is about 2 m by construction. Counted with the old line the follower was
given, it is as close as before or closer.

**Found and fixed on the way:** in the first lot runs one left turn took 40 m for a 21 m
leg: a plan from 2 m on had no room left to make the goal's heading, and looped. A plan
from the old path more than 2 m longer than the old path's rest is now dropped, and the
next one is from the car (`rejoin_max_detour`). After it: 8/8, no loop. Before it, one of
two runs also lost the lot's last two legs (6/8: the car nosed up to a wall).

### Why the wander stays

The plans were recorded (`--plans`). With `path`, a plan sat at y = 0.08 m while the car
drove from y = -0.1 to +1.1 m over 25 m, and the global EKF agreed with the truth
(0.1-0.2 m). So:

| What is left | Where |
|---|---|
| The follower drifts up to 1 m off a straight plan, and comes back slowly | `mppi_lag` at 3 m/s: its path critics are weak on a straight. A follower's job, not the plan's. **Later that night: wrong**, it is the frame ([below](#the-follower-on-a-straight-29-nov-night)) |
| The plan's S-bend at the goal: a 0.1 m offset becomes a 1 m swerve in the last 10 m | the lattice's 16 headings (22.5 deg apart): it can't shift 0.1 m sideways gently (and the 0.25 m cells: [below](#the-swerve-near-the-goal-explained-not-fixed)). With `path`, the old line keeps the first plan's small offset to the end |
| IsPathValid said "the kept path is blocked" on the empty straight (3 times a leg in one set) | the planner's check of the inscribed cells; worth a look on its own. Each one falls back to the car |

### Recommendation

| | Recommended | Why |
|---|---|---|
| `replan_from` | **keep `car` the default**; keep `path` as a challenger | it takes the ratchet out, but on the straight `mppi_lag` wandered no less (0.58 against 0.48 m RMS), only `mpc_lag_rs` clearly less (0.40 against 0.59). The lot and the box: no loss |
| Next, for straight lines | the follower's own drift on a straight (`mppi_lag`'s path weights at 3 m/s), and the plan's S-bend at the goal | that is most of what is left |
| Then try `path` again | once those are fixed: the old line is then worth keeping | |

## The follower on a straight (29 Nov, night)

"Its path critics are weak on a straight" (above) was **wrong**. The follower holds its
own line within a few centimetres. What moved the car was **where it thought the line
was**.

### The cause

`mppi_lag` (and `mpc_lag_rs`) follows in `odom`. A path comes in `map`. With
`map_correction:=newest` (what `stack:=best`, the league and the car run) a path is put
into `odom` **once**, when it arrives, and never moved again. The local odometry drifts
from the truth, so the line drifts with it.

```
map:   ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━  the plan (y = 0)
odom:  ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━  the same plan, put into odom at the start
truth:   ●━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━  the car: on the odom line, 0.3 m off the map's
            ↑ odometry's drift, never taken out until the next plan
```

Every replan (each 10 s) then moves the line again by the global EKF's newest jump
(the follower's `map_gap_m`: 0.1-0.4 m). `map_correction:=slow` (TODO 186, `ours`'s pick
since 15 Nov) moves the follower's map -> odom toward the newest at up to 0.1 m/s while
it drives, so both go.

### The numbers that found it

| Case | What | Off the line |
|---|---|---|
| **No ROS**, held line, its own model (`--example straight`), from 0.3 m off | 1, 2, 3 m/s, 2 seeds | **0.01-0.04 m** worst after 10 m |
| the same, the car's steering 0.02 rad off and the model not told | 3 m/s | 0.12 m worst; ego - wheels = the offset, taken out by the measured steering |
| **Ravensim**, held line, no planner (`tools/straight_hold.py`), `newest` | 3 m/s, 2 runs | truth **0.23 / 0.28 m RMS**, worst 0.34 / 0.36 m; the follower's own cross-track 0.02 m; ego - wheels 0.0001 rad |
| the same, `map_correction:=slow` | 3 m/s, 2 runs | truth **0.08 / 0.12 m RMS**, worst 0.18 / 0.40 m (the 0.40: the first 10 m) |

Ruled out, with numbers:

| Suspect | Seen |
|---|---|
| a steering offset or lag between the model and the sim | ego's steering - the wheels' = 0.0001 rad mean; offline a 0.02 rad offset costs 0.07 m RMS |
| no lateral cost (only a point ahead) | `PathAlignCritic` scores the distance at the same arc length, 10 per metre; offline the car holds 0.01 m |
| the path's poses too far apart | 0.25 m; `PathAlignCritic` needs 20 reached (5 m): on at speed |
| sampling noise, a biased mean | offline 0.01 m at every speed with the node's 2000 samples |
| the frame | **yes**: the follower's cross-track was 0.2-0.3 m from the truth's, and that gap is the drift |

A test pins it (`tests/map_correction.rs`, `a_held_plan_stays_on_the_line_as_the_odometry_drifts`):
odometry drifting 1 cm/s, one plan: 0.63 m off with `newest`, 0.01 m with the held one.

### Scored: `mppi_lag` against `mppi_lag+line` (= `map_correction:=slow`)

| | |
|---|---|
| Commands | `pixi run measure controllers --domain 223 --tours straight --speed 3 --runs 3 --trackers mppi_lag mppi_lag+line`; `--tours lot obstacle --runs 2` |
| Where | Ben's MacBook, Ravensim headless, ROS domain 223, one simulator at a time; branch `straight-follower` |
| Folders | `log/straight-line/`, `log/lot-line/` (not in git) |

The straight, 3 runs each (mean / worst leg). Smaller is better; **bold**: clearly better.

| Score | mppi_lag | mppi_lag+line |
|---|---:|---:|
| Legs reached | 9/9 | 9/9 |
| Wander after 10 m, RMS (m), legs 1-2 | 0.63 / 1.03 | **0.18 / 0.24** |
| Wander after 10 m, worst (m), legs 1-2 | 1.38 / 2.48 | **0.53 / 0.85** |
| Start swing, first 5 m (m), legs 1-2 | 0.25 / 0.60 | **0.11 / 0.28** |
| Recovery: wander after 10 m, worst (m) | 1.80 / 2.65 | **0.96 / 1.01** |
| Recovery: crossed to the other side (m) | 0.71 / 0.92 | 0.47 / 0.50 |
| Sway, the whole tour (m/s²) | 0.212 | **0.145** |
| Left-right changes per 100 m | **13.0** | 19.4 |
| Off the path, mean / worst (m) | 0.30 / 2.43 | **0.09 / 0.68** |

The lot and the box, 2 runs each:

| Score | lot: mppi_lag | lot: +line | box: mppi_lag | box: +line |
|---|---:|---:|---:|---:|
| Legs reached | 8/8 | 8/8 | 2/2 | 2/2 |
| Sway (m/s²) | 0.032 | 0.031 | 0.029 | 0.039 |
| Left-right changes per 100 m | 11.6 | 15.1 | 9.9 | 9.8 |
| Off the path, mean / worst (m) | 0.17 / 0.75 | 0.13 / 0.54 | 0.27 / 0.75 | 0.13 / 0.40 |
| Closest to the box (m) | - | - | 2.40 | 2.12 |

What it costs: the wheels change side more often (13 to 19 a 100 m on the straight,
12 to 15 on the lot): small corrections as the line moves 0.1 m/s. The sway is lower or
the same, except the box (0.029 to 0.039, one run each way).

### `mpc_lag_rs`

The same cause: it follows in `odom` and takes the same `map_correction`.
Scored the same way, 2 runs each (`--trackers mpc_lag_rs mpc_lag_rs+line`,
`log/straight-line-mpc/`):

| Score | mpc_lag_rs | mpc_lag_rs+line |
|---|---:|---:|
| Legs reached | 6/6 | 6/6 |
| Wander after 10 m, RMS (m), legs 1-2 | 0.55 / 0.70 | **0.27 / 0.34** |
| Wander after 10 m, worst (m), legs 1-2 | 1.36 / 1.77 | 0.98 / 1.21 |
| Start swing, first 5 m (m), legs 1-2 | 0.11 / 0.32 | 0.17 / 0.44 |
| Recovery: crossed to the other side (m) | 1.05 / 1.29 | **0.37 / 0.73** |
| Sway, the whole tour (m/s²) | 0.230 | 0.202 |
| Off the path, mean / worst (m) | 0.22 / 0.88 | **0.11 / 0.54** |

Half the wander; less than `mppi_lag+line` gains, and its start swing a little worse
(2 runs). Not a bug in either follower: the same switch fixes both.

### The swerve near the goal (explained, not fixed)

Our lattice plans on the global costmap's **0.25 m cells**. The proving ground's goals sit
on `y = 0`, exactly **on a cell edge** (the map's origin is -100 m). Planned offline
(`aav_planner`'s `teach` example, the empty map, 40 m to the goal at (10, 0)):

| The car starts at y = | The plan's worst, last 15 m (m) |
|---:|---:|
| 0.00 to 0.24 | as the start (a straight line; the plan ends up to 0.24 m off the goal) |
| -0.01 | **0.79** (out to the left and back) |
| -0.10 | 0.70 |
| 0.26 | 1.06 |
| 0.30 | 1.10 |
| 0.50 | 1.30 |

So a car **1 cm** the wrong side of a cell edge gets a 0.8 m swerve in the last 8 m: the
goal is one cell row over, and the lattice's moves (16 headings, 22.5 deg, a 3.6 m
radius) shift no less than about 0.55 m in an S, so it goes out and comes back.
The analytic finish (`analytic_expansion_max_length` 3 m) is too short to take it.

The smallest fix (for Ben to decide; not applied, it changes the planner's goals):

| Fix | What | Cost |
|---|---|---|
| **Recommended**: snap the goal along the start's line | when the goal faces the start's way (within one heading bin), lies ahead, and is less than one cell (0.25 m) beside the start's line, plan to the point on that line beside the goal | the car stops up to 0.25 m beside the asked goal, inside the goal checker's tolerance; no swerve |
| an S-bend finish | replace the lattice's last stretch by a gentle lateral blend (the lane join's `vehicle.s_bend_length` idea) | more code; the same idea as the lane map's fix |
| a finer global costmap (0.1 m) | the edge moves closer, the swerve stays | slower plans; doesn't fix it |

Built and scored later that night, with two more causes found: [the goal snap](#the-goal-snap-29-nov-late).

### Recommendation (the follower on a straight)

| | Recommended | Why |
|---|---|---|
| `map_correction` | **`slow` the default** for `stack:=best` (`steer: mppi_lag` with `map_correction: slow` in `stacks.yaml`), and later the car's | the wander on a straight falls by 3 to 4 times (0.63 to 0.18 m RMS), the worst from 2.5 to 0.85 m; the lot and the box: every leg, no worse off the path. Cost: more small steering changes |
| Then | the goal snap above | the last swerve left on an empty road |
| Then try `replan_from:=path` again (`mppi_lag+line+keep`) | with the line no longer drifting, keeping it may now pay | not scored tonight |

**Ben, 29 Nov: `slow` is now the default**, in the simulator and on the car ("Sim and car now"). `<tracker>+newest` scores the old way in the league.

## The goal snap (29 Nov, late)

Ben, 29 Nov: "Yes, as a switch, then score." `goal_snap:=line` (planner, navigation, sim
and car launch files; **off by default**, not changed). How it works: [our own
planner](own-planner.md#the-goal-snap-goal_snapline-29-nov-a-challenger).

### What it fixes: three causes, not one

The swerve above had **three** causes, all Nav2's. Offline, all three go:

| Cause | When | `goal_snap:=line` does |
|---|---|---|
| 1. the goal one cell row over | the car 1 cm the other side of a cell edge | plans to the point on the car's line beside the goal |
| 2. the estimate: node cell corner to the goal's exact point, rounded | the goal more than half a cell across its row, **the car on its line** too | measures from the goal's cell (snapped goals only) |
| 3. the straight moves hop over the goal's cell | a long leg: the league's 105 m west leg, even on the line | the plan **is** the straight line, when the car fits all along it |

The line runs along the car's heading **bin**, not its yaw (1.3° off over 105 m is 2.4 m).

### Scored

| | |
|---|---|
| Commands | `pixi run measure controllers --tours straight --speed 3 --trackers mppi_lag mppi_lag+snap --runs 3 --domain 223`; `--tours lot obstacle --runs 2` |
| Where | Ben's MacBook, Ravensim headless, ROS domain 223, one simulator at a time, `quiet_machine.py` quiet before each; branch `goal-snap` (770178e3) |
| Baseline | today's default: `map_correction:=slow` |
| Folders | `~/aav-tests/goal-snap/straight/`, `lot/` (earlier builds: `straight-v1`, `straight-v2`, `lot-v2`) |

The straight, 3 runs each. Smaller is better; **bold**: clearly better.

| Score | mppi_lag | mppi_lag+snap |
|---|---:|---:|
| Legs reached | 9/9 | 9/9 |
| The first plan's swerve, last 15 m (m): west leg | 0.92, 0.92, 0.92 | **0.00, 0.00, 0.00** |
| The first plan's swerve, last 15 m (m): east leg | 0.00 | 0.00 |
| The car, worst off the line, last 15 m (m): east | 0.49 | **0.14** |
| The car, worst off the line, last 15 m (m): west | 0.76 | **0.28** |
| Wander after 10 m, RMS (m), legs 1-2 | 0.18 | **0.13** |
| Wander after 10 m, worst (m), legs 1-2 | 0.64 | **0.33** |
| Recovery from 1 m off: wander after 10 m, RMS (m) | 0.84 | 0.77 |
| Sway, the whole tour (m/s²) | 0.141 | 0.146 |
| Left-right changes per 100 m | 18.8 | 20.1 |
| Off the path, mean / worst (m) | 0.09 / 0.55 | 0.08 / 0.96 |

The 0.96: one west run. 20 m from the goal the car's estimated place was 0.31 m off the
line, **more than a cell**, so that replan was not snapped and the lattice swerved
0.9 m (cause 1). The recovery leg starts 1 m off: a lane change, never snapped.

The lot and the box, 2 runs each:

| Score | lot: mppi_lag | lot: +snap | box: mppi_lag | box: +snap |
|---|---:|---:|---:|---:|
| Legs reached | 8/8 | 8/8 | 2/2 | 2/2 |
| Sway (m/s²) | 0.029 | 0.029 | 0.035 | 0.026 |
| Left-right changes per 100 m | 13.9 | 13.1 | 13.1 | 9.9 |
| Off the path, mean / worst (m) | 0.13 / 0.57 | 0.14 / 0.67 | 0.14 / 0.38 | 0.09 / 0.33 |
| Closest to the box (m) | - | - | 2.83 | 2.24 |
| Time (s) | 332 | 333 | 69 | 67 |

The box: with the snap the plan goes round its right side, not its left (the same
3.6 m out), so the car passes 0.6 m nearer it, still over 2 m away. Offline, every lot leg
plans the same path, pose for pose (`tests/goal_snap.rs`).

Rung 5 (the painted road), the dry run's simulator headless (`tools/dry_run.py`'s
`SIM_ARGS`, domain 223), `pixi run ladder run 5`:

| Run | Result | Nearest a painted thing | Stops | Left outside the zone | Driven |
|---|---|---:|---:|---:|---:|
| default (off) | PASS | 0.72 m (car 1) | 0 | 0 % | 69.6 m |
| `goal_snap:=line` | PASS | 0.70 m (car 1) | 0 | 0 % | 69.9 m |

### What the earlier builds showed

| Build | What it did | The straight |
|---|---|---|
| v1: the snap, the car's own yaw for its line | the west leg's car 1.3° off: no snap; and on the line, cause 3 | no better: worst near the goal east 0.44 / 0.43 m, west 0.64 / 0.81 m (off / snap) |
| v2: + the bin's line, + the straight plan, the estimate changed for **every** search | the swerve gone from the first plans | worst near the goal west 0.78 to 0.50 m; one lot leg (turn back) drove a 13 m loop the other way |
| v3 (scored above): the estimate for snapped goals only | a plan the snap leaves alone is Nav2's | as above; the lot's loop gone |

### Recommendation (the goal snap)

| | Recommended | Why |
|---|---|---|
| `goal_snap` | **`line` for the simulator's `ours`**, once the two-cell try (next row) is scored; the car later | near the goal the car keeps its line: 0.49 to 0.14 m (east), 0.76 to 0.28 m (west); the wander after 10 m halves; the lot, the box and rung 5 pass as before |
| Next | snap up to **two cells** (0.5 m), not one | the one bad run was a replan 0.31 m off; the navigator's goal tolerance (1.0 m) leaves room. Not tried |
| Not changed | the default stays `off` | Ben decides |
