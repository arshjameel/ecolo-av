# The league

The league says **what the car is**: for each area, the leader (the **champion**), the
**challengers** waiting to beat it, and how they are scored. A challenger runs **beside**
the champion, picked at launch, on the same routes (Ben, 29 Oct: "We want to make other
nodes or plugins that we can test and then replace the main ones if they work").

> **The short version (3 Dec)**
> - **One file** holds it: `ros/bringup/aav_description/config/stacks.yaml`.
> - **The latest scores:** [2 Dec, every algorithm with comfort](league-results-2026-12-02.md).
>   No champion changed.
> - **New defaults on 3 Dec:** the trajectory and its speed (`trajectory:=true
>   reference:=trajectory`), keep the line (`replan_from:=path`), and the smooth lane join
>   (now the only join).
> - **The one MPC** (`tracker:=mpc_lag_rs`): calm, the barriers, the trajectory's speed and
>   the steering's deadband always on. The Python MPCs and the `mpc_smooth`, `mpc_calm`
>   and `safe_mpc` variants went (tag `save/mpc-variants`).
> - **`mppi_lag` stays the default follower** until tonight's league (MPPI against the one
>   MPC) decides.
> - Nav2 and Gazebo are gone (17 and 16 Nov). Every challenger runs in Ravensim, inside our
>   own stack.

## The areas

```text
  config/stacks.yaml (aav_description)
  ┌────────────┬───────────┬──────────────────────────────┐
  │ Level      │ Champion  │ Challengers                  │
  ├────────────┼───────────┼──────────────────────────────┤
  │ pose       │ ekf       │ ndt_ekf, kiss_ekf, ekf_lane, │
  │            │           │ kinematic_ekf, gps_ekf       │
  │ costmap    │ ours      │ ours_chunks, ours_all_chunks │
  │ navigator  │ ours      │                              │
  │ path       │ lattice_rs│ lattice_rs_smooth, hybrid_rs,│
  │            │           │ lattice_rs_strong, lane,     │
  │            │           │ lane_lanelet2, diffusion,    │
  │            │           │ lane_jerk                    │
  │ steer      │ mppi_lag  │ mppi_lag_calm, mppi_lag_1k,  │
  │            │           │ mppi_lag_smooth, mpc_lag_rs  │
  │ smoother   │ ours      │                              │
  │ lanes      │ off       │ ramp, camera, both           │
  │ behaviour  │ off       │ on (road ahead and things),  │
  │            │           │ on_per_kind                  │
  │ kerbs      │ off       │ on (the step finder),        │
  │            │           │ patchwork (ground by patch)  │
  └────────────┴───────────┴──────────────────────────────┘
          │
          ▼
  pixi run sim                  ours: the simulator's default stack
  pixi run sim stack:=best      every level's champion
```

Each area, what runs where, and why the leader leads (from the 1 Dec review:
[every algorithm, 1 Dec](history/algorithms-2026-12-01.md), which has the pluses and
minuses of each):

| Area | The car | The sim (`ours`) | Challengers | Why the leader leads |
|---|---|---|---|---|
| Pose | `ekf`: GPS, IMU, wheels | `ekf_lane` (+ the lane finder) | `ndt_ekf` (the closest: heading 17° → 1-2°), `kiss_ekf`, `kinematic_ekf` | needs only the GPS; NDT needs a lidar map of each place |
| Maps | empty | the world's map and lane map | KISS-SLAM maps from drives (`map-drive`) | no map of anywhere real yet |
| Route | none | `lanes.yaml` | Lanelet2 (`path:=lane_lanelet2`) | `lanes.yaml` was as good and faster (16 Nov); our own lane map is next (TODO 2.2) |
| Path | `lattice_rs` | `lane` (the right lane's centre; the smooth join) | `hybrid_rs` (calmest), `lattice_rs_strong`, `lattice_rs_smooth`, `lane_jerk`, `diffusion`; `goal_snap:=line` | keeps the turning radius with no map; `lane` needs a lane map |
| Speed ahead | the path's (behaviour is off; the trajectory is the default once it runs, untested) | the trajectory (default since 3 Dec) | `trajectory:=false reference:=path` (the fallback) | one plan in time, with a jerk limit |
| Follower | `mppi_lag` | `mppi_lag_1k` | **the one MPC** (`mpc_lag_rs`), `mppi_lag_calm`, `mppi_lag_smooth` | every leg on every tour, about half the MPC's sway; the MPC is about 6x cheaper on CPU |
| Smoother | ours | ours | none | the only one |
| Costmap | `ours` (whole map) | `ours_all_chunks` | `ours_chunks` | the car's map is empty, so chunks save nothing there yet |
| Behaviour | off | `on` (the road ahead and things) | `on_per_kind` | not yet tested on the car |
| Kerbs | off | `on` | `patchwork` | not yet tested on the car |
| Lane costs | off | off | `ramp`, `camera`, `both` | `path:=lane` already keeps right in the sim |
| Speed loop | Motor Pi `open` | spine-core `default` | `pi`; spine `smooth`, `firm`, `lqi` | `open` is what the 2025-26 team proved; `pi` waits for a ground test |
| Joystick | `teleop_twist_joy` | the same | `joy_teleop:=ackermann` | not yet tested on the car |
| Safety locks | stop zone, watchdog, geofence, e-stop, heartbeat | the same | never swapped | (CLAUDE.md: the locks are never swapped out) |

## How they are scored

One scorecard for every challenger, on the same routes, inside the same stack.

| Rule | Why |
|---|---|
| One option swapped at a time, inside `stack:=ours` | only that option differs |
| The same tours (`lot`, `university`, `campus`, `straight`) | the same "done" for all |
| 3 runs or more before a swap | MPPI is random; one run names no winner |
| Comfort first: **sway**, then jerk, speed changes, push in a turn, steering | Ben, 1 Dec: "Sway is the most important" |
| One speed policy for every follower: the trajectory's (3 Dec) | a steering law is compared, not a speed |
| Loop time and missed 20 Hz ticks recorded | a slow follower mustn't look like bad maths |
| Nothing in the safety path changes | the same stop zone, twist_mux slot and e-stops |

```sh
pixi run measure controllers --trackers mppi_lag mpc_lag_rs --tours lot university --runs 3
pixi run measure controllers --stacks own --tours lot campus --runs 3
pixi run measure controllers --ndt-ekf --tours lot --runs 3      # a pose challenger
pixi run sim world:=campus tracker:=mpc_lag_rs                  # watch one
```

`tools/controller_compare.py` runs them; `tools/drive_metrics.py` and
`tools/score_drive.py` hold the numbers (no ROS). How a localizer or an odometry is scored
fairly: [Trials](trials.md#scoring-a-localizer-fairly).

## How a challenger wins

| Rule | Why |
|---|---|
| It wins by a margin, on 3 or more runs of the same routes | 7 of 12 against 8 is a tie |
| Scored by one scorecard: `tools/score_drive.py` on a recording | every challenger is judged the same way |
| A person approves each swap | a number alone doesn't change the car |
| The car needs its own win, on the Orin | a sim win isn't a car win |
| Scores, not gates (Ben, 19 Nov) | a worse score is fine if it opens room to improve |
| Strip only what we know won't work (Ben, 19 Nov) | its scores stay in the docs, a `save/` tag in git |

To swap a champion: change its `champion:` in `stacks.yaml`, and write the score's date and
recording in its `score:`.

## The scores

| When | What | Page |
|---|---|---|
| **2 Dec** | every algorithm, with comfort (the current results) | [league results, 2 Dec](league-results-2026-12-02.md) |
| 29 Nov | the followers; straight lines | [29 Nov](history/league-results-2026-11-29.md) |
| 20 Nov | stage 2: challengers, planners, lanes, MPC against MPPI | [20 Nov](history/league-results-2026-11-20.md) |
| 16 Nov | every level inside `ours`; Nav2's last scores | [16 Nov](history/league-results-2026-11-16.md) |
| 29 Oct-15 Nov | the first trials, most in Gazebo inside Nav2 | [the trials' log](history/trials-log.md) |

## The stacks

**Ours is the simulator's default** (Ben, 14 Nov: "Ours default now, then delete").

| `stack:=` | What it runs |
|---|---|
| `ours` (the default) | every level we built: the costmap from chunks (`ours_all_chunks`, [why](own-costmap.md#from-map-chunks-on-every-core-16-nov-todo-175-195)), the lane planner (`lane`, [why](own-planner.md#the-swap-16-nov-3-clean-runs-each)), `mppi_lag_1k` (`mppi_lag` with `map_correction:=slow`, `mppi_lag_steer_gamma:=0.05` and 1000 samples), the lane finder in the EKF (`ekf_lane`), the road ahead (`behaviour:=true`) and the kerbs (`kerbs:=true`, [why](kerbs.md#in-the-simulator)) |
| `best` | every level's champion |
| `car` | the champions approved for the car (`car.launch.py` runs these today) |
| (empty) | no stack: each switch as you give it, else the champion's |

A switch you give by hand **always wins**:

```sh
pixi run sim world:=campus                       # all ours
pixi run sim world:=campus tracker:=mpc_lag_rs   # all ours, but the MPC follows
pixi run sim stack:=best behaviour:=true         # the champions, with the road ahead
```

The launch prints what it picked, such as
`stack:=ours - pose ekf_lane, costmap ours_all_chunks, navigator ours, path lane, steer mppi_lag_1k, ...`.

!!! note "How a hand-set switch is seen"
    The switches a stack sets are empty by default in `sim.launch.py`, meaning "the
    stack's choice". Any value you give is yours, even one that matches the champion:
    `tracker:=mppi_lag` wins over `stack:=ours`' `mppi_lag_1k`.

## One switch per level (15 Nov)

Pick a level's option by its name in `stacks.yaml`, not by the switches under it.

| Switch | Options | Sets |
|---|---|---|
| `pose:=` | `ekf`, `ndt_ekf`, `kiss_ekf`, `ekf_lane`, `kinematic_ekf`, `gps_ekf` (all but `ndt_ekf` and `gps_ekf` take NDT where the world has its map, `ndt_ekf:=auto`, since 3 Dec; `gps_ekf`: never) | `ndt_ekf`, `kiss_ekf`, `lane_pose`, `odom_lidar` |
| `path:=` | `lattice_rs`, `lattice_rs_smooth`, `hybrid_rs`, `lattice_rs_strong`, `lane`, `lane_lanelet2`, `diffusion`, `lane_jerk` | `planner`, `planner_search`, `plan_smoothing`, `lattice_moves`, `lane_route`, `lane_graph`, `lane_pass_shape` |
| `steer:=` | `mppi_lag`, `mppi_lag_calm`, `mppi_lag_1k`, `mppi_lag_smooth`, `mpc_lag_rs` (the one MPC) | `controller`, `tracker`, `map_correction`, `mppi_lag_steer_gamma`, `mppi_lag_batch`, `mppi_lag_sampling` |
| `lanes:=` | `off`, `ramp`, `camera`, `both` | `lane_costs`, `lane_source` |

```sh
pixi run sim world:=campus path:=hybrid_rs       # all ours, but our Hybrid-A*
pixi run sim stack:=best steer:=mppi_lag_calm    # the champions, but the calm MPPI
```

| Who wins | Over |
|---|---|
| a single switch by hand (`planner_search:=lattice`) | everything |
| a level switch (`path:=hybrid_rs`) | the stack's pick for that level: the level's other switches go back to their fallback (`plan_smoothing` to `nav2`) |
| the stack (`stack:=ours`) | the fallback (the champions') |

`costmap`, `navigator`, `smoother` and `behaviour` are switches already (by `own`, `true`...),
so they stay as they are.

## Gone, with a tag

| What | When | Tag |
|---|---|---|
| Stanley, LQR, pure pursuit (as followers) | 26 Nov | `save/trackers-stanley-lqr-pp-2026-11-26` |
| The Python MPCs (`mpc`, `mpc_full`, `mpc_lag`), `mpc_smooth`, `mpc_calm`, `safe_mpc` | 3 Dec, into the one MPC | `save/mpc-variants` |
| The lattice's lane join, `lane_join:=` | 3 Dec | `save/lattice-join` |
| The camera lane followers | 19 Nov | `save/lane-followers` |
| Stock AMCL | 20 Nov | `save/nav2-amcl` |
| Nav2, Gazebo | 17 and 16 Nov | [Nav2, as it was](history/nav2-as-it-was.md), [Gazebo, as it was](history/gazebo-as-it-was.md) |

## Where things are

| Item | Where |
|---|---|
| The file | `ros/bringup/aav_description/config/stacks.yaml` |
| The code (no ROS) | `aav_description.stacks`: `load`, `switches`, `resolve`, `describe` |
| Its tests | `ros/bringup/aav_description/test/test_stacks.py`: every switch real, `ours` reverses, a hand-set switch wins; `aav_bringup/test/test_sim_launch.py`: ours by default, `best` is the champions, `stock` refused, a hand-set switch wins |
| The launch | `sim.launch.py stack:=` |
| The designs | [one shape](designs/2026-11-13_one-shape.md), "The league"; [the whole car](designs/2026-11-14_the-whole-car.md), step 7; [the first trials](designs/2026-10-29_trials.md) |

Not yet: `stack:=` on `car.launch.py`, and `pixi run measure league` (re-score every
challenger and propose a swap).

Latest scores: [3 Dec, the full stack](league-results-2026-12-03.md).
