//! A tiles folder written and read back: every layer, lanes stitched across a chunk's
//! edge, an old folder with only the costmap and NDT, a layer missing.

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::{Path, PathBuf};

use lanelet_map::Origin;
use map_chunks::files::write_chunks;
use map_chunks::{wanted, ChunkKey, Detail, Grid, Point, WholeMap};
use map_tiles::items::{objects_from_world_yaml, stops_from_lanes_yaml};
use map_tiles::write::{relative_road_graph, write_layers, Sources};
use map_tiles::{all_at, lanes, Layer, Manifest, Object, ObjectClass, ObjectSource, Stop, Tiles};

fn scratch(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("map-tiles-{name}-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("a scratch folder");
    dir
}

/// 64 m chunks from (0, 0).
fn grid() -> Grid {
    Grid::new(Point::new(0.0, 0.0), 64.0).expect("a grid")
}

/// Two lanelets in a row along y = 10..13.5: A from x = 40 to 70 (over chunk 0's edge at
/// 64), B from 70 to 100 (chunk 1 only), with a stop line and a stop sign at B's end.
fn two_lanelets() -> String {
    let node = |id: i64, x: f64, y: f64| {
        format!(
            "<node id=\"{id}\" lat=\"0\" lon=\"0\"><tag k=\"local_x\" v=\"{x}\"/>\
             <tag k=\"local_y\" v=\"{y}\"/></node>"
        )
    };
    let way = |id: i64, nodes: &[i64], kind: &str, subtype: &str| {
        let nds: String = nodes.iter().map(|n| format!("<nd ref=\"{n}\"/>")).collect();
        format!(
            "<way id=\"{id}\">{nds}<tag k=\"type\" v=\"{kind}\"/>\
             <tag k=\"subtype\" v=\"{subtype}\"/></way>"
        )
    };
    let lanelet = |id: i64, left: i64, right: i64, rule: Option<i64>| {
        let rule = rule.map_or(String::new(), |r| {
            format!("<member type=\"relation\" role=\"regulatory_element\" ref=\"{r}\"/>")
        });
        format!(
            "<relation id=\"{id}\"><member type=\"way\" role=\"left\" ref=\"{left}\"/>\
             <member type=\"way\" role=\"right\" ref=\"{right}\"/>{rule}\
             <tag k=\"type\" v=\"lanelet\"/><tag k=\"subtype\" v=\"road\"/></relation>"
        )
    };
    [
        node(1, 40.0, 10.0),
        node(2, 55.0, 10.0),
        node(3, 70.0, 10.0),
        node(4, 100.0, 10.0),
        node(5, 40.0, 13.5),
        node(6, 55.0, 13.5),
        node(7, 70.0, 13.5),
        node(8, 100.0, 13.5),
        node(9, 120.0, 20.0),
        way(10, &[5, 6, 7], "line_thin", "dashed"),
        way(11, &[1, 2, 3], "line_thin", "solid"),
        way(12, &[7, 8], "line_thin", "dashed"),
        way(13, &[3, 4], "curbstone", "high"),
        way(14, &[4, 8], "stop_line", ""),
        way(15, &[9], "traffic_sign", "stop"),
        lanelet(100, 10, 11, None),
        lanelet(101, 12, 13, Some(200)),
        "<relation id=\"200\"><member type=\"way\" role=\"ref_line\" ref=\"14\"/>\
         <member type=\"way\" role=\"refers\" ref=\"15\"/>\
         <tag k=\"type\" v=\"regulatory_element\"/><tag k=\"subtype\" v=\"traffic_sign\"/>\
         </relation>"
            .to_string(),
    ]
    .iter()
    .fold(String::from("<osm version=\"0.6\">\n"), |s, e| s + e + "\n")
        + "</osm>\n"
}

/// A folder as `chunk-map` and `ndt-chunks` leave it: a costmap free round (0..128,
/// 0..64), NDT points in chunks 0_0 and 1_0, a version 1 `chunks.yaml`.
fn old_folder(dir: &Path) {
    let data = vec![0i8; 128 * 64];
    let map = WholeMap {
        origin: Point::new(0.0, 0.0),
        resolution: 1.0,
        width: 128,
        height: 64,
        data: &data,
    };
    write_chunks(&grid(), &map, dir).expect("the costmap's chunks");
    let points = [
        ndt_core::Point::new(10.0, 10.0, 1.0),
        ndt_core::Point::new(80.0, 10.0, 2.0),
    ];
    ndt_core::chunks::write_chunks(&dir.join("ndt"), &grid(), &points).expect("NDT's chunks");
}

fn stops() -> Vec<Stop> {
    vec![Stop {
        x: 100.0,
        y: 11.75,
        heading: 0.0,
        road: "Test Road".into(),
    }]
}

fn objects() -> Vec<Object> {
    vec![
        Object {
            id: 1,
            class: ObjectClass::Building,
            ring: vec![[50.0, 30.0], [80.0, 30.0], [80.0, 50.0], [50.0, 50.0]],
            height_m: Some(9.0),
            band_m: None,
            source: ObjectSource::Map,
        },
        Object {
            id: 2,
            class: ObjectClass::ParkedCar,
            ring: vec![[10.0, 20.0], [14.5, 20.0], [14.5, 22.0], [10.0, 22.0]],
            height_m: None,
            band_m: Some([0.0, 2.0]),
            source: ObjectSource::Person,
        },
    ]
}

fn full_folder(name: &str) -> PathBuf {
    let dir = scratch(name);
    let tiles = dir.join("chunks");
    old_folder(&tiles);
    let osm = dir.join("lanes.osm");
    fs::write(&osm, two_lanelets()).expect("the lane map");
    let text = two_lanelets();
    let stops = stops();
    let objects = objects();
    write_layers(
        &tiles,
        &Sources {
            lanes: Some((&text, Origin::default())),
            stops: Some(&stops),
            objects: Some(&objects),
            road_graph: Some(relative_road_graph(&tiles, &osm)),
            datum: Some([45.386, -75.696]),
        },
    )
    .expect("the layers");
    tiles
}

fn ids(map: &lanelet_map::LaneletMap) -> BTreeSet<i64> {
    map.lanelets().map(|l| l.id).collect()
}

#[test]
fn every_layer_round_trips() {
    let tiles_dir = full_folder("round");
    let tiles = Tiles::open(&tiles_dir).expect("opens");
    let m = tiles.manifest();
    assert_eq!(m.version, 2);
    assert_eq!(m.road_graph.as_deref(), Some(Path::new("../lanes.osm")));
    assert_eq!(m.datum, Some([45.386, -75.696]));
    assert_eq!(m.layers[&Layer::Fine], 2);
    assert_eq!(m.layers[&Layer::Ndt], 2);
    assert_eq!(m.layers[&Layer::Lanes], 2, "0_0 (A) and 1_0 (A and B)");
    assert_eq!(m.layers[&Layer::Stops], 1);
    assert_eq!(
        tiles.keys(Layer::Objects),
        BTreeSet::from([ChunkKey::new(0, 0), ChunkKey::new(1, 0)])
    );

    let want = all_at(tiles.all_keys(), Detail::Coarse);
    let loaded = tiles.load(&want).expect("loads");
    assert_eq!(loaded.costmap.as_ref().map(BTreeMap::len), Some(2));
    let ndt = loaded.ndt.expect("NDT");
    assert_eq!(ndt[&ChunkKey::new(1, 0)][0].z, 2.0);
    assert_eq!(loaded.stops, Some(stops()));
    assert_eq!(loaded.objects, Some(objects()), "each object once, by id");
    let lanes = loaded.lanes.expect("lanes");
    assert_eq!(ids(&lanes), BTreeSet::from([100, 101]));
    let stop_rule = lanes
        .rule(200)
        .expect("the stop sign came with its lanelet");
    assert!(stop_rule.is_stop());
    let road_graph = tiles.road_graph().expect("reads").expect("named");
    assert_eq!(ids(&road_graph), ids(&lanes));
    // The manifest reads back the same after it is written again.
    m.write(&tiles_dir).expect("writes");
    assert_eq!(&Manifest::read(&tiles_dir).expect("reads"), m);
}

#[test]
fn lanes_stitch_across_a_chunk_edge() {
    let tiles = Tiles::open(&full_folder("stitch")).expect("opens");
    let whole = lanelet_map::LaneletMap::from_osm(&two_lanelets(), Origin::default())
        .expect("the whole map");

    // Chunk 0_0 alone: A whole, though it runs on into 1_0; B is not there.
    let left = tiles
        .load(&all_at([ChunkKey::new(0, 0)], Detail::Fine))
        .expect("loads");
    let left = left.lanes.expect("lanes");
    assert_eq!(ids(&left), BTreeSet::from([100]));
    assert_eq!(left.lanelet(100), whole.lanelet(100));

    // Both: one A, not two, and B follows it again.
    let both = tiles
        .load(&wanted(&grid(), Point::new(60.0, 11.0), &[], 0.0))
        .expect("loads");
    let both = both.lanes.expect("lanes");
    assert_eq!(ids(&both), BTreeSet::from([100, 101]));
    assert_eq!(both.following(100), &[101]);
    assert_eq!(both.lanelet(101), whole.lanelet(101));
    assert_eq!(
        both.route(100, 101),
        whole.route(100, 101),
        "the route across the edge"
    );
}

#[test]
fn an_old_folder_still_loads() {
    let dir = scratch("old");
    old_folder(&dir);
    let tiles = Tiles::open(&dir).expect("opens a version 1 folder");
    assert_eq!(tiles.manifest().version, 1);
    assert_eq!(
        tiles.manifest().layers.keys().copied().collect::<Vec<_>>(),
        vec![Layer::Fine, Layer::Coarse, Layer::Ndt]
    );
    let loaded = tiles
        .load(&wanted(&grid(), Point::new(10.0, 10.0), &[], 0.0))
        .expect("loads");
    assert_eq!(loaded.costmap.map(|c| c.len()), Some(2));
    assert_eq!(loaded.ndt.map(|n| n.len()), Some(2));
    assert!(loaded.lanes.is_none() && loaded.stops.is_none() && loaded.objects.is_none());
    assert!(tiles.road_graph().expect("no graph is fine").is_none());
}

#[test]
fn a_missing_layer_or_chunk_file() {
    let tiles_dir = full_folder("missing");
    // A chunk with no file in a layer the folder has: nothing there.
    fs::remove_file(Layer::Stops.path(&tiles_dir, ChunkKey::new(1, 0))).expect("removed");
    // A layer the manifest doesn't list: None, even with its folder still there.
    let mut manifest = Manifest::read(&tiles_dir).expect("reads");
    manifest.layers.remove(&Layer::Objects);
    manifest.write(&tiles_dir).expect("writes");

    let tiles = Tiles::open(&tiles_dir).expect("opens");
    let loaded = tiles
        .load(&all_at(
            [ChunkKey::new(0, 0), ChunkKey::new(1, 0)],
            Detail::Fine,
        ))
        .expect("loads");
    assert_eq!(loaded.stops, Some(Vec::new()));
    assert!(loaded.objects.is_none());
    // Far from everything: every layer there, and empty.
    let far = tiles
        .load(&all_at([ChunkKey::new(9, 9)], Detail::Fine))
        .expect("loads");
    assert_eq!(far.lanes.map(|l| l.lanelets().count()), Some(0));
    assert_eq!(far.costmap.map(|c| c.len()), Some(0));
}

#[test]
fn two_maps_in_one_folder_are_refused() {
    let a = two_lanelets();
    let b = a.replace("v=\"100\"", "v=\"101\""); // node 4 moved: same id, other text
    assert_ne!(a, b);
    let err = lanes::join([a.as_str(), b.as_str()]).expect_err("refused");
    assert!(err.to_string().contains("node 4"), "{err}");
}

#[test]
fn the_campus_files_read() {
    let stops = stops_from_lanes_yaml(
        "roads: []\nstops:\n- {heading: -1.0277, road: \"L\\xE9onard Avenue\", x: 602.5, y: 696.1}\n",
    )
    .expect("reads");
    assert_eq!(stops[0].road, "Léonard Avenue");
    let objects = objects_from_world_yaml(
        "objects:\n- class: tree\n  height: 9.42\n  ring:\n  - [1, 2]\n  - [3, 4]\n  - [5, 2]\n\
         - class: building\n  ring: [[0, 0], [1, 0], [1, 1]]\n",
    )
    .expect("reads");
    assert_eq!(objects[1].id, 2);
    assert_eq!(objects[0].height_m, Some(9.42));
    assert_eq!(objects[1].class, ObjectClass::Building);
    assert!(objects_from_world_yaml("objects:\n- class: dragon\n  ring: []\n").is_err());
}
