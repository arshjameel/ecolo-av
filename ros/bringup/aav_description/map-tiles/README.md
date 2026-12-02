# map-tiles

## Overview

**RavenTiles with every layer** (Ben, 1 Dec: "a route format that includes costmaps, ndt,
roads, lane marking, static objects, etc all together that is chunked and loaded as we
go"). A Rust crate with no ROS. The page: [docs/map-tiles.md](../../../../docs/map-tiles.md).

```text
 <tiles>/
 ├── chunks.yaml        the manifest: version 2, the grid, the layers, datum, road graph
 ├── fine/i_j.pgm       costmap, 0.25 m cells        (map-chunks writes it)
 ├── coarse/i_j.pgm     costmap, 1 m cells           (map-chunks)
 ├── ndt/i_j.pcd        NDT's points                 (ndt-core)
 ├── lanes/i_j.osm      the lanelets touching the chunk, whole (Lanelet2's format)
 ├── stops/i_j.yaml     the stop lines whose middle is in it
 └── objects/i_j.yaml   the static objects touching it
```

## Interface

| Item | What |
|---|---|
| `Tiles::open(dir)` | read `chunks.yaml` (version 1, map-chunks' own, still reads: its layers are the folders there) |
| `Tiles::load(&want)` | every layer of the chunks wanted (`map_chunks::wanted`, or `all_at(keys, detail)`): `Loaded { costmap, ndt, lanes, stops, objects }`, each `None` if the folder hasn't the layer |
| `Tiles::road_graph()` | the whole Lanelet2 map the manifest names, for routing |
| `Tiles::keys(layer)`, `all_keys()` | the chunks with a file |
| `Manifest` (`read`, `write`, `has`) | `chunks.yaml` |
| `Layer` | `Fine`, `Coarse`, `Ndt`, `Lanes`, `Stops`, `Objects`: folder, extension, a chunk's path |
| `lanes::cut`, `lanes::join`, `lanes::read` | a Lanelet2 map into chunks; chunks' files back into one map, each id once (two different texts for one id are refused) |
| `Stop`, `Object` (`ObjectClass`, `ObjectSource`) | a stop line; a static object |
| `items::stops_from_lanes_yaml`, `objects_from_world_yaml` | the campus's `lanes.yaml` stops and `objects.yaml` |
| `write::write_layers(dir, &Sources)` | the lanes, stops and objects layers into a folder with a `chunks.yaml`, then the manifest as version 2 |
| `geom::line_chunks`, `ring_chunks`, `segment_touches` | which chunks a line or an outline touches |
| `tile-layers <tiles> [--osm F] [--datum LAT,LON] [--stops F] [--objects F]` (a binary) | the same from the command line; `pixi run campus` runs it (the campus: 0.8 s) |

## Invariants

- A lanelet is written **whole** into every chunk it touches, with its own ids: joining
  keeps each id once, so whole lanelets and the routing graph come back.
- Each element's text is copied as written: a joined map holds exactly what the whole map did.
- An object is in every chunk its outline touches (one id); a stop only in its middle's.
- A layer written replaces its folder whole. Layers not given are left as they were.

## Testing

`cargo test` here (`tools/test.sh` runs it, with `cargo fmt` and `cargo clippy`).
