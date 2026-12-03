# Map tiles: every layer in one chunk

Ben, 1 Dec: "a route format that includes, costmaps, ndt, rodes, lane marking, static
ojects, etc all together that is chuncked and loaded as we go".

**RavenTiles version 2.** The map is still cut into fixed 64 m squares (chunks). Now each
chunk carries **every layer**, and one reader loads them all.

## Quick start

```sh
pixi run campus                                   # makes maps/campus/chunks/, every layer
pixi run map-edit maps/campus/chunks              # look at it: the map editor
pixi run map-edit maps/campus/chunks --around 300,600 --reach 2    # somewhere else
```

The map editor opens the 7 x 7 chunks round `--around` (map metres; 0,0 is the datum, in
the middle of campus). Tick the **Lanes**, **Stop lines** and **Objects** layers on and off.

![The campus's tiles in the map editor: lanes, stop lines, buildings, trees](img/map-tiles-campus.jpg)

The editor on the campus's tiles (2 Dec, its own `--screenshot`): white lane lines
(dashed where a lane change is allowed), red stop lines, buildings (orange), trees (green)
and fences (violet), over the street map and the 64 m chunks.

## What a tile holds

```text
 maps/campus/chunks/
 ├── chunks.yaml        the manifest: version, grid, layers, datum, road graph
 ├── fine/3_2.pgm       costmap, 0.25 m cells
 ├── coarse/3_2.pgm     costmap, 1 m cells
 ├── ndt/3_2.pcd        NDT's points
 ├── lanes/3_2.osm      the lanes touching the chunk          ◀ new
 ├── stops/3_2.yaml     the stop lines in it                  ◀ new
 └── objects/3_2.yaml   the static objects touching it        ◀ new
```

Chunk `3_2` is 3 squares east and 2 north of the grid's origin.

| Layer | File | Holds | Made by |
|---|---|---|---|
| fine, coarse | `.pgm` | the costmap: free, taken, unknown | `chunk-map` (map-chunks) |
| ndt | `.pcd` | NDT's points | `ndt-chunks` (ndt-core) |
| **lanes** | `.osm` | every **lanelet** whose left or right line touches the chunk, **whole**: its lines (solid, dashed, kerb), points, stop signs and stop lines | `tile-layers` (map-tiles) |
| **stops** | `.yaml` | each stop line whose middle is in the chunk: x, y, heading, road | `tile-layers` |
| **objects** | `.yaml` | each object whose outline touches the chunk: id, class, outline, height, source | `tile-layers`; the map editor's save |

A chunk with nothing in a layer has no file there.

## The manifest

```yaml
version: 2                 # 1 (or none): costmap and NDT only
origin: [-900.0, -900.0]   # chunk 0_0's lower-left corner (m, map frame)
size: 64.0                 # a chunk's side (m)
layers: {fine: 625, coarse: 625, ndt: 699, lanes: 415, stops: 48, objects: 1422}
datum: [45.386, -75.696]   # where the map frame is on the Earth
road_graph: ../campus.osm  # the whole Lanelet2 map, for routing
```

| Field | Why |
|---|---|
| `version` | a reader knows what it may find; an old folder still loads |
| `layers` | which layers are there: "not there" is different from "nothing here" |
| `road_graph` | routing needs the whole road graph. It is small, so it stays one file |

## Lanes across a chunk's edge

```text
        chunk 0_0          │       chunk 1_0
                           │
   ══ lanelet A ═══════════╪══════▶══ lanelet B ═══▶
                           │
   lanes/0_0.osm: A        │  lanes/1_0.osm: A and B
```

A lanelet is written **whole** into every chunk it touches, with its own ids. Loading
both chunks keeps each id once: A is one lanelet again, and B follows A again.
Each chunk's file is a real Lanelet2 map: `lanelet-map`, JOSM or Lanelet2 open it alone.

## Objects

```yaml
objects:
- id: 17
  class: building          # tree, building, parked_car, pole, other
  ring: [[1, 2], [9, 2], [9, 7], [1, 7]]   # outline, m, map frame
  height_m: 12.5           # optional
  band_m: [0.0, 2.0]       # optional: the heights a label covered
  source: map              # map (OpenStreetMap), person, camera, passes
```

An object in two chunks has one id, so it loads once.

## How to make tiles

| From | Command | Writes |
|---|---|---|
| the campus (OpenStreetMap) | `pixi run campus` | every layer: lanes from `campus.osm`, stops from `lanes.yaml`, objects from `objects.yaml` |
| a drive, edited | `pixi run map-edit bags/<drive>/map`, then **Approve and save** | the new folder's `chunks/`: costmap, NDT, the labels as objects; lanes if the drive's folder has a `lanes.osm` |
| any folder with a `chunks.yaml` | `cargo run --release --bin tile-layers -- <tiles> --osm F --datum LAT,LON --stops F --objects F` (in `ros/bringup/aav_description/map-tiles`) | the layers given |

On the campus `tile-layers` takes 0.8 s. All 2,901 lanelets read back the same, with the
same followers.

## What reads it today

| Reader | Uses |
|---|---|
| `map-tiles` (Rust, no ROS) | `Tiles::load(wanted)`: every layer of the chunks `map_chunks::wanted` picks round the car; `Tiles::text`: one chunk's file |
| the map editor | the Lanes, Stop lines and Objects layers; opens a tiles folder as a map |
| our costmap, NDT | the costmap and NDT layers, as before |
| **our planner**, `lanes_from:=tiles` (2 Dec, a challenger, off) | the **lanes**: routed on the whole road graph, the lane line and its stop lines from the chunks along the route ([own planner](own-planner.md#lanes-from-the-map-tiles-lanes_fromtiles-2-dec-a-challenger)) |

The first node to read a new layer is the planner, behind its switch. By default it still
reads `campus.osm` whole; behaviour reads its stops from `lanes.yaml`.

### The planner's lanes, loaded as it goes

```text
 each plan:  route on the whole road graph ──▶ the chunks it crosses + 3 x 3 round the car
                                               + a ring round each
             read the new ones, drop the rest ──▶ the lane line from those lanelets
```

| When | What loads |
|---|---|
| the first plan | every lane chunk along the route to the goal, and 5 x 5 round the car |
| each replan | only the chunks not held yet; the ones behind are dropped |
| on the campus | at most 29 of the 415 lane chunks held (the six tour legs, 2 Dec) |
| an old folder (no `lanes/`) | none: the planner logs why and reads the `.osm` whole |

## Why this format

| Choice | Why |
|---|---|
| Lanes as Lanelet2 `.osm`, whole lanelets | our `lanelet-map` reads it with no new code; stitching is "keep each id once"; any Lanelet2 tool opens a chunk |
| Not lanes cut at the edge | cut lines need new joining code and break the lanelet's own shape |
| Stops and objects as small YAML | the same style as `labels.yaml` and `lanes.yaml` |
| The road graph whole | routing needs all of it; the campus's is 3 MB |
| `chunks.yaml` extended, not a new file | one manifest; version 1 readers still read the grid |

## Not done yet

- Only the planner's lanes load from the tiles (`lanes_from:=tiles`, off). Next: the
  behaviour planner's stop lines from `stops/` behind the same switch, then the objects.
- Lanes for a drive's map need a lane map drawn first (`lanes.osm` in its folder).
- The editor shows lanes, stops and objects; it cannot edit them yet.

## Code

| Where | What |
|---|---|
| `ros/bringup/aav_description/map-tiles/` | the format, the reader, the writer, `tile-layers` |
| `ros/bringup/aav_description/map-edit/src/tiles.rs` | labels to objects; a tiles folder opened as a map; what the window draws |
| `ros/hud/aav_dev_window/src/map_edit/main.rs` | the window's new layers |
| `tools/campus_world.py` (`tile_layers`) | `pixi run campus` runs `tile-layers` |
