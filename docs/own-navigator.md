# Our own navigator

The navigator is the boss of navigation: it takes a goal, asks the planner for a path,
hands it to the follower, plans again, and recovers when something fails. Ours is one
state machine in Rust, `aav_navigator`, the only navigator in Ravensim and on the car.

> **The short version**
> - **Package:** `aav_navigator` (Rust). `navigator:=own`, the only choice.
> - **What it is:** a car's version of Nav2's `bt_navigator` and `waypoint_follower`, as one
>   state machine.
> - **Drop-in:** Nav2's four actions, under Nav2's own names (`/navigate_to_pose`...). No
>   goal sender had to change when Nav2 went.
> - **Scores:** the league's ([The league](league.md)). Its first scores against Nav2's
>   (8 Nov) are in [the log](history/own-stack-log.md#scores-8-nov-our-simulator).

History: built 8 Nov beside Nav2, the sim's default 14 Nov, the only one since Nav2 went on
17 Nov ([Nav2, as it was](history/nav2-as-it-was.md)).

## How it fits

```
goal senders ──▶ navigator ──ComputePathToPose──────────────▶ planner
 dev window, map,    │            ──ComputePathThroughPoses────▶
 street_router,      │            ──FollowPath─────────────────▶ the follower (mppi_lag or the MPC)
 language_drive,     │            ──ClearEntireCostmap─────────▶ costmaps
 the tools           └──────────── /drivers/nav/navigator/status
                                   mppi_lag ─▶ velocity smoother ─▶ stop zone ─▶ twist_mux
```

The safety locks, the stop zone and twist_mux never change.

| Action (Nav2's name, kept) | Nav2's server it stands in for | Used by |
|---|---|---|
| `/navigate_to_pose` | `bt_navigator` | the tools, sim-check and the screens (`/goal_pose`) |
| `/navigate_through_poses` | `bt_navigator` | anyone with several poses |
| `/follow_waypoints` | `waypoint_follower` | map waypoints |
| `/follow_gps_waypoints` | `waypoint_follower` | street_router, language_drive |

**Who sends to it.** Everyone: it serves Nav2's names, so `street_router`,
`language_drive`, `sim-check`, `measure controllers`, `bench-check` and the screens all
send there. `/goal_pose` reaches it too.
`vehicle.navigator_action(name)` gives the full name.

## What it does

```
goal ─▶ plan ─▶ follow ─▶ plan again: at most every second, but keep
          │        │        a clear path up to 10 s (near the goal: 20 s, TODO 17)
          ▼        ▼
   clear global  clear local      ◀── a failure a recovery can fix
          └────────┴─▶ in turn: clear both ─▶ wait 5 s ─▶ back up 1 m (reversing only)
                       up to 6 times, then give up with Nav2's error code
```

| Step | Ours | Nav2's trees (for comparison) |
|---|---|---|
| plan | every 1 s (through-poses 3 s); a to-pose path kept up to 10 s while it ends at the goal and IsPathValid says it is clear (15 Nov, TODO 168: planning every second moved the path a few cm each time, and the car swayed twice as much) | the same (the trees' KeepAValidPath, 14 Nov) |
| the final approach | keep the path within 8 m of the goal, under 20 s old | the same |
| a failed replan, while driving a good path | keep driving; give up after 4 in a row | stops the car at once |
| through-poses | drop a pose within 1 m, **or once passed along the path** | within 1 m only |
| waypoints, GPS waypoints | **one through-poses goal**: no stop at each | stop and face each one |
| recoveries | clear, wait, back up, in turn, 6 at most | the same |
| lat/lon to the map | navsat_transform's datum (the same UTM steps) | calls `/fromLL` |
| a new goal | replaces the running one, on any action | refused on the other navigator |
| a goal in another frame (14 Nov) | `odom` and `base_link` put on the map by the latest /tf; any other refused | any frame tf2 knows, at the goal's stamp |
| a server that dies mid-goal (14 Nov) | time limits: no plan in 10 s is a timeout (recovered as one); a follower silent for 4 s ends the goal (107); a clear unanswered in 5 s failed | the lifecycle bond (4 s) takes the stack down |

Each change is in `ros/drivers/aav_navigator/PROVENANCE.md`.

The other parts around it are ours too: `aav_costmap` (and its map server),
`aav_planner`, `aav_smoother`, `aav_stop_zone`.

## Try it

| To | Run |
|---|---|
| See it | `pixi run sim` (it reverses; `reversing:=false` for forward only) |
| Score it | `pixi run measure controllers --stacks own --tours lot obstacle --runs 3` |
| The campus route | `pixi run measure controllers --stacks own --tours fieldhouse --speed 2.5` |
| The graph and a goal | `pixi run sim-check` |
| Test the maths | `cd ros/drivers/aav_navigator && cargo test -p navigator` |

## What's missing

- **The goal at speed:** `mppi_lag` passes the campus's first goal at 2.5 m/s.
- **On the car:** untested; `car.launch.py` runs it.
- **`IsPathValid`** on the final approach (14 Nov): once a second it asks the planner
  (ours, `aav_planner`); a blocked path is planned
  again. Not yet seen in a sim run.
- **Back up** (reversing only): the navigator backs up through the follower, on a
  straight line 1 m behind the car (it checks the costmap as it goes). Not yet seen in a
  sim run.
