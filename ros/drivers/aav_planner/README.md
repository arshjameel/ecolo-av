# aav_planner

Our own path planner, in Rust: Nav2's Smac **State Lattice** planner ported
(`planner:=own`); and Nav2's **Hybrid-A\*** on the same search, a challenger
(`planner_search:=hybrid`, 14 Nov). The simulator's default since 14 Nov (`stack:=ours`);
the only planner, sim and car, since Nav2 went on 17 Nov. The page: [docs/own-planner.md](../../../docs/own-planner.md).

```
global costmap (ours, /drivers/nav/costmap/global_raw), /tf
  -> planner -> /plan, /drivers/nav/planner/status
the navigator -> /drivers/nav/planner/compute_path_to_pose
```

## Overview

| Part | What it is |
|---|---|
| `crates/lattice-planner` | the maths, no ROS: the primitives file and Hybrid-A*'s arcs (`Lattice::hybrid`), the A* search (`Expansion`: lattice or Hybrid), the Reeds-Shepp and Dubins curves, the car's outline check, the two estimates (heuristics), the smoother; `lane.rs`: the lane-centre planner (`path:=lane`: the right lane's centre by the lane map's road graph, the lattice joining the ends; a loop round the block to a goal close by is the lattice's); with `lane_graph:=lanelet2` it routes on the Lanelet2 map instead (`lanelet-map`: each lane its own centre, neighbours, one way, the stop lines on the way; TODO 175); `pass.rs`: something parked on the lane line is passed by moving only its stretch left, the least that clears it, then back (Ben, 16 Nov; `lane_pass:=false`: the lattice, as before); `jerk_pass.rs`: the same pass as a piecewise-jerk QP along the lane (Apollo's idea; Clarabel), the lateral jerk held at the car's top speed (`lane_pass_shape:=jerk`, TODO 214, a challenger); `join.rs`: the smooth lane join, the car and the goal eased onto the lane line by a quintic over about 3 s at the planned speed, at least 6 m, the sideways push under 0.5 m/s² (`lane_join:=smooth`, 1 Dec, a challenger; the lattice's join by default); `tiled.rs`: the Lanelet2 lanes from the map tiles (`lanes_from:=tiles`, 2 Dec, a challenger): routed on the tiles' whole road graph, the lane line and its stop lines from the `lanes/` chunks along the route and round the car, read as they're needed and dropped behind ([page](../../../docs/own-planner.md#lanes-from-the-map-tiles-lanes_fromtiles-2-dec-a-challenger)); `steps.rs`: a goal off the costmap planned to where the way there leaves it (TODO 175); off the lane map the step is on the straight line to the goal (`far_step: straight`, the lattice's) or at the end of the cheapest way over the costmap, down the road (`far_step: grid`, Hybrid-A*'s since 2 Dec: on a bend the straight line's step left the road and the search ran out, [page](../../../docs/own-planner.md#a-far-goal-round-a-bend-the-step-goes-down-the-road-2-dec)); `snap.rs`: the goal snap (`goal_snap:=line`, 29 Nov, a challenger, off by default): a goal less than one cell beside the car's line planned to the point on it, and the curve estimate measured from the goal's cell, so a straight doesn't swerve near the goal ([page](../../../docs/own-planner.md#the-goal-snap-goal_snapline-29-nov-a-challenger)); `scenes.rs`: the hand-made maps and the example lot; `spec.rs`: the planner from its `settings` JSON (`planner_from_json`, the node's and the diffusion data's); `examples/teach.rs`: our global costmap and planner on a map file, a JSON line a request, the diffusion planner's teachers (`pixi run diffusion data`, TODO 242) |
| `crates/planner-node` | the ROS node, binary `planner` (rclrs): messages in and out only, one thread a plan |

```sh
pixi run sim planner:=own
pixi run measure controllers --planners own own_hybrid --reversing --tours lot
pixi run sim planner:=own planner_search:=hybrid                 # Hybrid-A* instead
```

## Interface

**`planner`** (`crates/planner-node/src/main.rs`), started by `aav_navigation`'s
`navigation.launch.py planner:=own`

| Item | What |
|---|---|
| Actions | `/drivers/nav/planner/compute_path_to_pose` (ComputePathToPose) and `/drivers/nav/planner/compute_path_through_poses` (ComputePathThroughPoses: a plan a leg, joined); our navigator calls both (Nav2's `bt_navigator` did, until 17 Nov) |
| Subscribes | the global costmap (`costmap_topic`: ours, `/drivers/nav/costmap/global_raw`); `/tf` (map -> odom -> base_link; older than 1 s is no pose: TF_ERROR) |
| Serves | `is_path_valid_service` (nav2_msgs/srv/IsPathValid, as Nav2's planner_server's: `/is_path_valid`): from the pose nearest the car on, a pose on a lethal or inscribed cell makes the path invalid |
| Publishes | `/plan` (nav_msgs/Path); `/drivers/nav/planner/route` (nav_msgs/Path: the route level's whole way to the goal, however far: the lane line, or the start and goal; a costmap made of chunks holds the chunks along it); `/drivers/nav/planner/route_stops` (geometry_msgs/PoseArray, with a lane map: the stop lines the route meets; Lanelet2 only); `/drivers/nav/planner/status` (DiagnosticStatus, one a plan; `how`: lane, pass (with `pass_m`) or lattice and why; `cut`: the goal was off the costmap); with a lane map `stops`, how many, and `join`: how the car's end and the goal's end met the lane line (`smooth`, `straight` or `lattice`; 2 Dec, so a run shows whether `lane_join:=smooth` was used) |
| Parameters | `settings`: one JSON block from `aav_description`'s `vehicle.planner_params` (nav2.yaml's Lattice block as tuned, with its `smoother` weights when `plan_smoothing:=strong`, or with `"search": "hybrid"` its Hybrid-A* block; `far_step`: `straight` or `grid`, the search's own by default; the car's outline, the global inflation; with `lane_route:=`, `lanes`: the lane map's roads, or `{"lanelet2": "<map.osm>"}` with `lane_graph:=lanelet2`, and the lane-centre planner runs; in it `join`: `lattice` or `smooth`, and `join_speed` (m/s, `max_speed`) with `smooth`; with `lanes_from:=tiles`, `tiles`: the map tiles folder beside the `.osm`, the `.osm` the fall-back if it has no `lanes/`); `costmap_topic`, `costmap_updates_topic`, `costmap_latched`, the frames |

## Invariants

- The same input as Nav2's lattice: the same primitives file, block and costmap.
  Hybrid-A*: nav2.yaml's own Hybrid-A* block, as Nav2's SmacPlannerHybrid gets it.
- One search for both: they differ only where `search::Expansion` says.
- Nav2's error codes; Nav2's message types.
- No ROS in `crates/lattice-planner`; no maths in the node.
- `cargo fmt` and `cargo clippy` clean.

## Side Effects

- Serves the action, publishes the topics above. Nothing else.

## Verification

```sh
cargo test -p lattice-planner                                # curves, hand-made maps
cargo test -p lattice-planner join                           # the smooth lane join (lane_join:=smooth)
cargo test -p lattice-planner --test tiles                   # the lanes from the map tiles (lanes_from:=tiles)
cargo run --release -p lattice-planner --example scenes      # the maps, timed
cargo bench -p lattice-planner                               # the lot's and campus's legs, lattice and Hybrid-A*, forward and reversing (criterion)
cargo run --release -p lattice-planner --example moves       # Nav2's moves against the smooth ones, the lot tour
cargo run --release -p lattice-planner --example hybrid      # Hybrid-A* against the lattice, the lot tour and the maps
W_DATA=0.02 cargo run --release -p lattice-planner --example staircase   # a road at an angle: the plan's own swing (TODO 168)
cargo run --release -p lattice-planner --example cusps       # the turns in a street by cusp_penalty (TODO 174)
cargo run --release -p lattice-planner --example goal_snap   # the swerve near the goal, goal_snap off and line, on the straight
cargo run --release -p lattice-planner --example lane -- <lanes.json>   # path:=lane on the campus's legs (its header: how to make the file)
cargo run --release -p lattice-planner --example steps -- <lanes.json> <chunks>   # the same legs on the chunks round the car, in steps
cargo run --release -p lattice-planner --example steps -- - <chunks> --hybrid   # the same, no lane map (lane_route:=false), Hybrid-A*; the last leg from where the 2 Dec league's car stopped
cargo run --release -p lattice-planner --example lanelets -- maps/campus/campus.osm maps/campus/lanes.yaml   # the same legs on Lanelet2 against lanes.yaml, driven with a replan every 10 m (1 Dec); the metres tighter than the car and the kinks, of the drive and of the lane line alone; `--spots`: where (2 Dec); `--tiles=DIR`: each drive again on a tiles folder's lanes, the same plans? (2 Dec)
echo '{"teachers": {}}' | cargo run --release -p lattice-planner --example teach   # the diffusion data's teacher (tools/diffusion_data.py drives it)
pixi run build && colcon test --packages-select aav_planner
```
