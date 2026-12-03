# Our own navigation pieces against Nav2: the log

The scores and comparisons of our Rust navigation pieces against Nav2's (8-16 Nov), moved out
of the current pages on 3 Dec, word for word. Nav2 went on 17 Nov ([as it was](nav2-as-it-was.md)).

## Moved from own-navigator.md on 3 Dec

### Scores (8 Nov, our simulator)

All ours (`navigator:=own planner:=own costmap:=own tracker:=mppi_lag`) against all Nav2
(`bt_navigator`, the lattice, Nav2's costmaps, MPPI). Both forward only: on 8 Nov
`mppi_lag` couldn't reverse (it can since 14 Nov: [MPPI that knows the lag](../mppi-lag.md#reversing)). `pixi run measure controllers --stacks nav2 own`.

#### The test lot, 1 m/s, 3 runs

| Leg | All Nav2 | All ours |
|---|---|---|
| a left turn | 3 / 3 (26-55 s) | 3 / 3 (24 s) |
| round the building | 3 / 3 (46-47 s) | 2 / 3 (44-45 s) |
| turn back (a U-turn in a 14 m lane) | **0 / 3** | **1 / 3** |
| home | 2 / 3 (87-88 s) | 1 / 3 (85 s) |
| **legs reached** | **8 / 12** | **7 / 12** |
| off the path, mean | 0.12 m | 0.17 m |
| sway | 0.038 m/s² | 0.050 m/s² |
| the follower's CPU | 17-18 % | 33-39 % |

- **Forward only, the U-turn is the hard leg for both.** A car that ends it against a
  wall can't start the next leg ("start occupied"): Nav2 lost "home" that way once, ours
  twice (once already on "round the building").

#### The box in the lane, 3 runs

| | All Nav2 | All ours |
|---|---|---|
| past the box | 3 / 3, 36-37 s | 3 / 3, 34 s |

#### sim-check, all ours

`pixi run sim-check --navigator own --planner own --costmap own --tracker mppi_lag
--obstacle --plan-around`: **all 13 checks pass** (the graph against the contract, the
Nav2 goal past the box after the stop zone, the drive round the box).

#### The campus, 2.5 m/s, 2 runs

| Leg | All Nav2 | All ours |
|---|---|---|
| out of the lot (47 m) | **2 / 2** (28-29 s) | **0 / 2**: past the goal, then round a block (251-266 m) |
| along the road (254 m) | 0 / 2: "Start occupied" | 2 / 2 (223-250 s) |
| round the bend (246 m) | 0 / 2: "Start occupied" | 2 / 2 (135-137 s) |
| **P4 to the Fieldhouse** (453 m, 18 GPS waypoints) | **0 / 2**: stuck at the lot exit after 45 m, 16 waypoints missed | **1 / 2** (263 s, 590 m driven); once stuck at the same exit |

- **Out of the lot:** `mppi_lag` misses the goal at 2.5 m/s. It does the same under
  Nav2's navigator (274 m, one run): the follower, not the navigator.
- **Ours gets past "Start occupied"** by clearing the global costmap and planning again.

#### Why "along the road" failed (TODO 144's MPPI give-up)

| What | Seen |
|---|---|
| Where | the end of "out of the lot", **inside the lot's exit** (about 73, -38) |
| The static map there | clear: nothing within 2.4 m of the car |
| The global costmap there | **lidar marks** within 1.5 m of the car: only at the two lot exits (59, -44 and 72, -38), in 7 of 6,199 samples |
| Nav2's planner | "Start occupied" |
| Nav2's MPPI (with reversing) | "Optimizer fail": every future starts in collision |

The car stops on its goal in a narrow exit, with the kerbs the lidar marked touching its
padded outline. Every future and every plan starts "in collision", and Nav2 gives up at
once (it doesn't count "start occupied" as fixable). Ours clears the costmap and plans
again. A goal a few metres past the exit would avoid it.

#### The verdict

- **8 Nov: not the sim default yet** (it is since 14 Nov, by Ben's choice). On the lot it is as good as Nav2 (7 against 8 of 12,
  inside the noise of the U-turn), on the box the same, on the campus better (4 against 2
  of 6; the route 1 against 0 of 2).
- **But:** `mppi_lag` overshoots the campus's first goal at 2.5 m/s, and uses twice
  Nav2's MPPI's CPU. Fix the follower's goal approach first, then run again.

## Moved from own-smoother.md on 3 Dec

### The smoother's scores (8 Nov, our simulator)

All ours (`navigator:=own planner:=own costmap:=own tracker:=mppi_lag`), forward only, the
test lot at 1 m/s, **3 runs each**, behind Nav2's smoother and behind ours.
`pixi run measure controllers --stacks own --smoothers nav2 own --tours lot --runs 3`.

| | Nav2's smoother | Ours |
|---|---|---|
| **legs reached** | 10 / 12 | 10 / 12 |
| **steering commands ego had to clip** (mean of the legs) | **8.6-14.8 %** | **0-0.1 %** |
| off the path, mean | 0.15 m | **0.12 m** |
| off the path, worst | 0.92 m | **0.65 m** |
| sway | 0.056 m/s² | 0.054 m/s² |
| the whole tour | 890 s | **701 s** |

| Leg | Nav2's: reached, time | Ours: reached, time |
|---|---|---|
| a left turn | 3 / 3, 24 s | 3 / 3, 24 s |
| round the building | 3 / 3, **44-171 s** | 3 / 3, **44 s every run** |
| turn back (the U-turn) | 1 / 3 | 1 / 3 |
| home | 3 / 3, 59-71 s | 3 / 3, 60-70 s |

- **Ego hardly ever clips ours.** Nav2's smoother passes on steering the wheels can't
  reach that fast; ours asks only for what the steering can do.
- **Steadier:** "round the building" took 44 s every time with ours; with Nav2's, two
  runs of three wandered (106 s, 171 s).
- **The U-turn is still the hard leg** (forward only, a 14 m lane): the follower and
  planner's problem, not the smoother's.
- **Not run yet** (cut short for car day, 9 Nov): the campus at 2.5 m/s, and
  `tracker:=mppi_lag` under Nav2's navigator. `--stacks own --smoothers nav2 own
  --tours campus --speed 2.5 --runs 2` and `--trackers mppi_lag --smoothers nav2 own`.
- Ours is the only smoother since 17 Nov, in the sim and on the car.

## Moved from own-costmap.md on 3 Dec

### The costmap's scores (8 Nov)

Our simulator, the road world, `tracker:=mppi_lag`, 3 runs each, on a quiet Mac (M4 Max).

- **Lidar obstacle:** a post 15 m ahead in the lane, radar off, the planner blind to it.
  The car must stop. Then the post goes and it must drive on.
- **Plan around:** a 1 m box in the lane; the planner sees it. The car must go round.

#### Lidar obstacle: where it stopped

| Run | Nav2's costmap | Ours |
|---|---|---|
| 1 | stopped 0.71 m short; drove on to the goal | stopped 0.20 m short; drove on to the goal |
| 2 | 0.17 m; to the goal | 0.21 m; **did not reach the goal**: after the post went it drove 6 m on, then "no progress" until Nav2 gave up |
| 3 | 0.26 m; to the goal | **did not stop**: it steered past the post (2.5 m beyond its near side); then to the goal |

- In every run the **stop zone** (collision_monitor) stopped the car first, both costmaps.
- Run 2: when stuck, Nav2's behaviour tree **cleared Nav2's costmap**, not ours, so a
  stale mark in ours could stay. Not proved, but fixed: the recovery now clears ours too.
- Run 3: MPPI is random; with Nav2's costmap it never steered round the post (0 of 3).

**Again, with the clear service** (3 more runs, ours):

| Run | Ours, with the recovery clearing it |
|---|---|
| 4 | stopped 0.64 m short; drove on to the goal (the recovery cleared ours once) |
| 5 | 0.15 m; to the goal (cleared 3 times) |
| 6 | 0.18 m; to the goal (cleared 5 times) |

3 of 3 reached the goal, all stopped by the stop zone first, and the grid was the same as
Nav2's in every cell each time. Three runs can't prove run 2's stall is gone for good.

#### Plan around: did it go round?

| Run | Nav2's costmap | Ours |
|---|---|---|
| 1 | round, **2.43 m** clear | round, **2.29 m** clear |
| 2 | 2.35 m | 2.48 m |
| 3 | 2.42 m | 2.11 m |

All six reached the goal 30 m on, never stood still, and the stop zone never fired.

#### The same grid?

While the car stood at the post, the probe took Nav2's local costmap and ours at once:

| Run | Cells the same | Lethal cells (Nav2, ours, both) |
|---|---|---|
| 1 | **100.0 %** of 40,000 | 6, 6, 6 |
| 2 | **100.0 %** of 40,000 | 6, 6, 6 |
| 3 | 94.6 % (the car was moving: the two updates came from different scans) | 15, 16, 10 |

#### CPU

| Process | Holds | CPU (of one core) |
|---|---|---|
| `controller_server` | Nav2's local costmap (with `mppi_lag` it does nothing else) | 7-9 % |
| `planner_server` | Nav2's global costmap and the planner | 6-8 % |
| `costmap` (ours) | our local **and** global costmaps | **4-5 %** |

Our local update: **0.50-0.55 ms** on average, 0.58 ms at the 95th percentile.

#### The verdict

- **The grid is right:** cell for cell the same as Nav2's when both see the same scan.
- **It is lighter:** both of ours together use about half the CPU of Nav2's local one.
- **As good on these legs, once it can be cleared:** 3 of 3 since the clear service, as
  Nav2's. Not yet a winner: six runs a leg is little, it went past the post once (run 3),
  and the radar and cameras are untested. (Nav2 then stayed the default.)
