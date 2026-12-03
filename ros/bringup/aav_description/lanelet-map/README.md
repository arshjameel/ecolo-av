# lanelet-map

## Overview

Lanelet2 maps in Rust, with no ROS: step 6 of the three map levels
(`docs/designs/2026-11-15_three-levels.md`, TODO 175). Ben, 14 Nov: "convert lanelet2 to
rust". Our own reader of Lanelet2's standard `.osm` format; no crate for it exists.
The route level routes on it (`aav_planner` `lane.rs`, `lane_graph:=lanelet2`); next, the
behaviour planner (the stop lines into the road ahead).

```text
 map.osm ─▶ from_osm ─▶ lines, lanelets, rules ─▶ the routing graph
 from, to ─▶ route (A*) ─▶ [lanelets] ─▶ centre lines, stops_on (the stop lines met)
```

| Word | Means |
|---|---|
| lanelet | one stretch of one lane: a left and a right line, driven first point to last |
| follows | B starts where A's two lines end |
| beside | they share a line; a lane change only over a dashed (or virtual) one |
| rule | a stop sign, right of way, an all-way stop, a light, and its stop line |

## Interface

| Item | What |
|---|---|
| `LaneletMap::from_osm(text, Origin)` | read a map; points from `local_x`/`local_y`, or lat/lon east and north of the origin (WGS-84) |
| `lanelets()`, `lanelet(id)`, `line(id)`, `rule(id)` | the parts |
| `Lanelet::centre` | the lane's middle: lines drawn in pairs across the lane (as many points, each pair square to it within 11°, as `tools/campus_lanelet.py` draws them), the middle of each pair; else both lines resampled by length, a point every 1 m (2 Dec: by length, on a curve the middle wandered inside the lane, and the campus joins turned tighter than drawn) |
| `following(id)`, `beside(id)` | the routing graph |
| `nearest(x, y)` | the lanelet whose centre line passes nearest (an R-tree of the centre lines' segments, `rstar`; of two as near, the smaller id) |
| `route(from, to)` | A* over lanes: length driven, a lane change counted as 10 m, a turn-round 100 m more; `None` if no way |
| `stops_on(route)` | each stop line met: (lanelet, rule, the line's middle) |
| `place_on(id, x, y)`, `places_near(x, y, within)` | where a point meets a lanelet: a `Place` (m along, m off, the lane's heading there, the foot) |
| `point_at(id, along)`, `half_widths(id, along)` | a point on the centre line; m to the left and right bounds |
| `route_between(from, to)` | Dijkstra from one `Place` to another: never backwards, a change of lane where the car is (`LANE_CHANGE_COST`, 10 m), a turn-round `TURN_ROUND_COST` (100 m) more than its length; a `Route` (lanelets, where each is joined, cost) |
| `Lanelet::turns_round()` | a dead end's turn onto the other way: more than 150° (`TURN_ROUND_ANGLE`) in under 15 m (`TURN_ROUND_SPAN`); in a 3.5 m lane the car turns round only in several moves (1 Dec) |
| `route_line(route, to)` | its line: the centre lines joined, a change eased across over `LANE_CHANGE_LENGTH` (20 m) |
| `stops_between(route, to)` | the stop lines met between the two places |
| `MapError` | why a file couldn't be read |
| `lanelet-route <map.osm> x0 y0 x1 y1` (a binary) | route between two map points, placed on their nearest lanelets (`route_between`, as the planner does), timed: the metres driven, the whole lanelets' metres, turn-rounds, stop lines. The campus map: `tools/campus_lanelet.py` (run by `pixi run campus`). Before 1 Dec it counted whole lanelets: the "15-18 % longer" than `campus-route` |

Not yet: right of way and all-way stops in the route (read, not used), lanes driven both ways (`one_way=no`), areas, a map writer, Lanelet2's traffic
rules by country.

## Testing

`cargo test` here (`tools/test.sh` runs it, with `cargo fmt` and `cargo clippy`).
