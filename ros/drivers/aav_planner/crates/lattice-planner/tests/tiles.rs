//! The lane planner's lanes from the map tiles (`lanes_from:=tiles`, a challenger, 2 Dec):
//! a small Lanelet2 map cut into 64 m tiles by the map-tiles writer, in a temporary folder,
//! against the same map read whole.

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

use costmap::Grid;
use lanelet_map::{LaneletMap, Origin};
use lattice_planner::lane::{How, LaneRouter, LaneSettings};
use lattice_planner::tiled::TiledLanes;
use lattice_planner::{scenes, Pose};
use map_chunks::{ChunkKey, Point};
use map_tiles::write::{relative_road_graph, write_layers, Sources};
use map_tiles::Manifest;

fn never() -> bool {
    false
}

fn scratch(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("tiled-lanes-{name}-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("a scratch folder");
    dir
}

/// 64 m chunks from (-100, -500): the road crosses an edge at x = 28, 92 and 156, and
/// y = 76 and 140.
fn chunk_grid() -> map_chunks::Grid {
    map_chunks::Grid::new(Point::new(-100.0, -500.0), 64.0).expect("a grid")
}

/// One lanelet: its id, its centre line, the joint it starts at and the one it ends at.
type Lane = (i64, Vec<(f64, f64)>, i64, i64);

/// The test map: one lane east along y = 0 from x = 0 to 150, a bend north, and on up
/// x = 200 to y = 150, in 50 m lanelets that follow each other (they share their joints'
/// points); a stop line where lanelet 2 ends (x = 100); and a road far off (y = -400).
fn test_osm() -> String {
    let lanes: [Lane; 7] = [
        (1, vec![(0.0, 0.0), (50.0, 0.0)], 0, 1),
        (2, vec![(50.0, 0.0), (100.0, 0.0)], 1, 2),
        (3, vec![(100.0, 0.0), (150.0, 0.0)], 2, 3),
        (
            4,
            vec![
                (150.0, 0.0),
                (175.0, 0.0),
                (190.0, 4.0),
                (198.0, 12.0),
                (200.0, 25.0),
                (200.0, 50.0),
            ],
            3,
            4,
        ),
        (5, vec![(200.0, 50.0), (200.0, 100.0)], 4, 5),
        (6, vec![(200.0, 100.0), (200.0, 150.0)], 5, 6),
        (9, vec![(0.0, -400.0), (50.0, -400.0)], 10, 11),
    ];
    let mut nodes: Vec<(i64, f64, f64)> = Vec::new();
    let mut joints: BTreeMap<i64, (i64, i64)> = BTreeMap::new();
    let add = |nodes: &mut Vec<(i64, f64, f64)>, x: f64, y: f64| {
        let id = i64::try_from(nodes.len()).expect("few") + 1;
        nodes.push((id, x, y));
        id
    };
    let (mut ways, mut relations) = (String::new(), String::new());
    for (k, (id, centre, from, to)) in (0_i64..).zip(&lanes) {
        let n = centre.len();
        let (mut left, mut right) = (Vec::new(), Vec::new());
        for i in 0..n {
            let joint = match i {
                0 => Some(*from),
                i if i + 1 == n => Some(*to),
                _ => None,
            };
            let pair = if let Some(&pair) = joint.and_then(|j| joints.get(&j)) {
                pair
            } else {
                let (a, b) = (centre[i.saturating_sub(1)], centre[(i + 1).min(n - 1)]);
                let h = (b.1 - a.1).atan2(b.0 - a.0);
                let (x, y) = centre[i];
                let pair = (
                    add(&mut nodes, x - 1.75 * h.sin(), y + 1.75 * h.cos()),
                    add(&mut nodes, x + 1.75 * h.sin(), y - 1.75 * h.cos()),
                );
                if let Some(j) = joint {
                    joints.insert(j, pair);
                }
                pair
            };
            left.push(pair.0);
            right.push(pair.1);
        }
        for (w, ids) in [(1000 + 2 * k, &left), (1001 + 2 * k, &right)] {
            let nds: String = ids.iter().map(|n| format!(r#"<nd ref="{n}"/>"#)).collect();
            ways += &format!(
                r#"<way id="{w}">{nds}<tag k="type" v="line_thin"/><tag k="subtype" v="solid"/></way>"#
            );
        }
        let rule = if *id == 2 {
            r#"<member type="relation" role="regulatory_element" ref="3000"/>"#
        } else {
            ""
        };
        relations += &format!(
            r#"<relation id="{id}"><member type="way" role="left" ref="{}"/><member type="way" role="right" ref="{}"/>{rule}<tag k="type" v="lanelet"/></relation>"#,
            1000 + 2 * k,
            1001 + 2 * k
        );
    }
    // The stop line across lanelet 2's end, and its sign.
    let (a, b, sign) = (
        add(&mut nodes, 100.0, -1.75),
        add(&mut nodes, 100.0, 1.75),
        add(&mut nodes, 100.0, -3.0),
    );
    ways += &format!(
        r#"<way id="2000"><nd ref="{a}"/><nd ref="{b}"/><tag k="type" v="stop_line"/></way><way id="2001"><nd ref="{sign}"/><tag k="type" v="traffic_sign"/><tag k="subtype" v="stop"/></way>"#
    );
    relations += r#"<relation id="3000"><member type="way" role="ref_line" ref="2000"/><member type="way" role="refers" ref="2001"/><tag k="type" v="regulatory_element"/><tag k="subtype" v="traffic_sign"/></relation>"#;
    let mut osm = String::from("<?xml version=\"1.0\"?>\n<osm version=\"0.6\">\n");
    for (id, x, y) in nodes {
        osm += &format!(
            r#"<node id="{id}" lat="0" lon="0"><tag k="local_x" v="{x}"/><tag k="local_y" v="{y}"/></node>"#
        );
        osm.push('\n');
    }
    osm += &ways;
    osm += &relations;
    osm += "\n</osm>\n";
    osm
}

/// A tiles folder of the test map, as `pixi run campus` makes the campus's: the map beside
/// it as the road graph, its lanes cut into `lanes/`.
fn tiles_folder(name: &str) -> PathBuf {
    let dir = scratch(name);
    let osm = dir.join("test.osm");
    let text = test_osm();
    fs::write(&osm, &text).expect("the map");
    let tiles = dir.join("chunks");
    fs::create_dir_all(&tiles).expect("the folder");
    Manifest::new(chunk_grid())
        .write(&tiles)
        .expect("a manifest");
    write_layers(
        &tiles,
        &Sources {
            lanes: Some((&text, Origin::default())),
            road_graph: Some(relative_road_graph(&tiles, &osm)),
            ..Sources::default()
        },
    )
    .expect("the lanes layer");
    tiles
}

fn whole() -> LaneletMap {
    LaneletMap::from_osm(&test_osm(), Origin::default()).expect("the map")
}

fn key_at(x: f64, y: f64) -> ChunkKey {
    chunk_grid().key_at(Point::new(x, y))
}

#[test]
fn the_same_lane_line_and_stops_as_the_whole_map_across_chunk_edges() {
    let dir = tiles_folder("same");
    let osm = LaneRouter::from_lanelets(whole(), LaneSettings::default());
    let tiled = LaneRouter::from_tiles(
        TiledLanes::open(&dir).expect("opens"),
        LaneSettings::default(),
    );
    assert!(tiled
        .describe()
        .starts_with("7 lanelets (Lanelet2), the lane line from"));
    let start = Pose::new(5.0, 0.0, 0.0);
    let goal = Pose::new(200.0, 140.0, std::f64::consts::FRAC_PI_2);
    let line = osm.lane_line(&start, &goal, 5.0).expect("a line");
    assert_eq!(tiled.lane_line(&start, &goal, 5.0), Some(line.clone()));
    assert!(line.len() > 1000, "{} poses: the whole way", line.len());

    // The tiles held: round the car and along the route, not the road far off.
    let t = tiled.tiles().expect("tiles");
    let held = t.held();
    assert!(held.contains(&key_at(5.0, 0.0)) && held.contains(&key_at(200.0, 140.0)));
    assert!(!held.contains(&key_at(25.0, -400.0)), "{held:?}");
    assert_eq!(
        t.with_near(|m| m.lanelets().count()),
        Some(6),
        "every lanelet of the route, the far road not"
    );

    // Planned: the same path and the same stop line (lanelet 2's, at x = 100).
    let grid = Grid::new((-20.0, -20.0), scenes::RESOLUTION, 960, 720, 0);
    let planner = scenes::planner(false);
    let a = osm
        .plan(&planner, &grid, &start, &goal, &never)
        .expect("a path");
    let b = tiled
        .plan(&planner, &grid, &start, &goal, &never)
        .expect("a path");
    assert!(matches!(a.how, How::Lane(_)), "{:?}", a.how);
    assert_eq!(a.how, b.how);
    assert_eq!(a.plan.poses, b.plan.poses);
    assert_eq!(a.route, b.route);
    assert_eq!(a.stops, b.stops);
    assert_eq!(b.stops.len(), 1, "{:?}", b.stops);
    assert!((b.stops[0].0 - 100.0).abs() < 1e-6, "{:?}", b.stops);
}

#[test]
fn chunks_load_and_drop_as_the_car_moves() {
    let dir = tiles_folder("moves");
    let t = TiledLanes::open(&dir).expect("opens");
    assert!(
        t.held().is_empty() && t.with_near(|_| ()).is_none(),
        "nothing before a plan"
    );
    let east: Vec<(f64, f64)> = (0..=30).map(|k| (f64::from(k) * 5.0, 0.0)).collect();
    let first = t.load_along((0.0, 0.0), &east).expect("loads");
    assert!(first.loaded > 0 && first.dropped == 0, "{first:?}");
    assert_eq!(first.loaded, first.held);
    // The same again: nothing read, nothing dropped.
    let again = t.load_along((0.0, 0.0), &east).expect("loads");
    assert_eq!((again.loaded, again.dropped), (0, 0));
    assert!(t.held().contains(&key_at(0.0, 0.0)));

    // Further on, up x = 200: the chunks round the start dropped, those ahead read.
    let north: Vec<(f64, f64)> = (0..=2)
        .map(|k| (200.0, 140.0 + f64::from(k) * 5.0))
        .collect();
    let later = t.load_along((200.0, 140.0), &north).expect("loads");
    assert!(later.dropped > 0 && later.loaded > 0, "{later:?}");
    assert!(!t.held().contains(&key_at(0.0, 0.0)), "behind: dropped");
    assert_eq!(
        t.with_near(|m| (m.lanelet(1).is_some(), m.lanelet(6).is_some())),
        Some((false, true))
    );

    // A router on the tiles routes from the car on: back at the start, all of it again.
    let router = LaneRouter::from_tiles(t, LaneSettings::default());
    let line = router
        .lane_line(&Pose::new(5.0, 0.0, 0.0), &Pose::new(120.0, 0.0, 0.0), 5.0)
        .expect("a line");
    assert!(line.last().is_some_and(|p| (p.x - 120.0).abs() < 0.3));
    assert!(router
        .tiles()
        .expect("tiles")
        .held()
        .contains(&key_at(5.0, 0.0)));
}

fn error_of(dir: &Path) -> String {
    TiledLanes::open(dir).expect_err("refused").to_string()
}

#[test]
fn an_old_tiles_folder_without_lanes_is_refused_with_why() {
    // A version 1 folder: the costmap's grid, no lanes/ (the node then reads the .osm).
    let dir = scratch("old");
    Manifest::new(chunk_grid()).write(&dir).expect("a manifest");
    let err = error_of(&dir);
    assert!(err.contains("no lanes layer"), "{err}");
    assert!(err.contains("chunks.yaml"), "{err}");

    // Lanes, but no road graph to route on.
    let dir = scratch("no-graph");
    Manifest::new(chunk_grid()).write(&dir).expect("a manifest");
    write_layers(
        &dir,
        &Sources {
            lanes: Some((&test_osm(), Origin::default())),
            ..Sources::default()
        },
    )
    .expect("the lanes layer");
    let err = error_of(&dir);
    assert!(err.contains("no road_graph"), "{err}");
    // No folder at all.
    assert!(TiledLanes::open(&scratch("none").join("missing")).is_err());
}
