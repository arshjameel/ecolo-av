//! Far goals in steps on the campus's chunks, no ROS (TODO 175): each leg of the campus
//! and University Drive tours planned on our global costmap made of the chunks round the
//! car and along the route (as `costmap_chunks:=auto` holds them), the car put at a point
//! 30 m along each plan, again until it is there. Each step: the chunks held, how it was
//! planned, its length, whether it was cut, the wall time (the step's choice too) and the
//! search's iterations.
//!
//! ```sh
//! pixi run python3 -c "import json; from aav_description import lane_map; \
//!   print(json.dumps(lane_map.costmap_block(lane_map.load('maps/campus/lanes.yaml'))))" \
//!   > /tmp/campus_lanes.json
//! cargo run --release -p lattice-planner --example steps -- /tmp/campus_lanes.json \
//!   ../../../maps/campus/chunks
//! # Off the lane map (lane_route:=false), as the node plans then (steps::plan_toward);
//! # --hybrid: Hybrid-A* (planner_search:=hybrid) instead of the lattice.
//! cargo run --release -p lattice-planner --example steps -- - ../../../maps/campus/chunks --hybrid
//! ```
//!
//! The last leg is University's "round the bend south" again, from where the 2 Dec
//! league's car started it (0.7 m and 11 degrees off the second goal): there the goal is
//! off the chunks held, and the straight line's step left the road (no path, 2 Dec).

use std::path::Path;

use costmap::{footprint, ChunkSource, Costmap, Pose2, Settings};
use lattice_planner::lane::{roads_from_json, How, LaneRouter, LaneSettings};
use lattice_planner::{length, scenes, steps, Plan, PlanError, Planner, Pose};

/// Where a leg starts: at the tour's start, where the last leg ended, or here (x, y,
/// heading degrees).
#[derive(Debug, Clone, Copy)]
enum From {
    TourStart,
    LastGoal,
    Here(f64, f64, f64),
}

/// A leg: its name, where it starts, its goal (x, y, heading degrees).
type Leg = (&'static str, From, (f64, f64, f64));

const LEGS: [Leg; 7] = [
    (
        "campus: out of the lot",
        From::TourStart,
        (73.0, -38.0, 45.0),
    ),
    (
        "campus: along the road",
        From::LastGoal,
        (165.0, -111.0, -40.0),
    ),
    (
        "campus: round the bend",
        From::LastGoal,
        (139.0, -190.0, 109.0),
    ),
    (
        "university: onto University Drive",
        From::TourStart,
        (87.7, -72.6, -67.4),
    ),
    (
        "university: down University Drive",
        From::LastGoal,
        (139.9, -196.4, -67.0),
    ),
    (
        "university: round the bend south",
        From::LastGoal,
        (169.0, -337.4, -129.0),
    ),
    (
        "university: round the bend south, from the 2 Dec league's car",
        From::Here(139.982, -195.699, -78.15),
        (169.0, -337.4, -129.0),
    ),
];
/// m the pretend car drives along each plan before the next.
const DRIVE: f64 = 30.0;

fn settings() -> Settings {
    let outline = footprint::parse("[[1.8, 0.5], [1.8, -0.5], [-0.2, -0.5], [-0.2, 0.5]]");
    Settings {
        rolling: false,
        width: 0.0,
        height: 0.0,
        resolution: 0.25,
        track_unknown: true,
        footprint: footprint::padded(&outline.expect("an outline"), 0.05),
        inflation: Some((3.0, 1.0)),
        static_layer: true,
    }
}

/// The pose `metres` along `poses` (the last if shorter).
fn along(poses: &[Pose], metres: f64) -> Pose {
    let mut left = metres;
    for w in poses.windows(2) {
        let d = (w[1].x - w[0].x).hypot(w[1].y - w[0].y);
        if d >= left {
            return w[1];
        }
        left -= d;
    }
    poses[poses.len() - 1]
}

/// One plan as the node makes it: the lane-centre planner with a lane map, else the
/// planner to the goal or, off the costmap, to the step [`steps::plan_toward`] picks.
/// The plan, how it was made, whether it was cut short, and the route level's way.
fn plan(
    router: Option<&LaneRouter>,
    planner: &Planner,
    grid: &costmap::Grid,
    car: &Pose,
    goal: &Pose,
) -> Result<(Plan, String, bool, Vec<Pose>), PlanError> {
    let never = || false;
    match router {
        Some(router) => router.plan(planner, grid, car, goal, &never).map(|p| {
            let how = match p.how {
                How::Lane(m) => format!("lane {m:.0} m"),
                How::Pass(m, d) => format!("lane {m:.0} m, passing {d:.2} m left"),
                How::Lattice(why) => format!("lattice ({})", why.word()),
            };
            (p.plan, how, p.cut, p.route)
        }),
        None => steps::plan_toward(planner, grid, car, goal, &never)
            .map(|(p, cut)| (p, "planner".to_string(), cut, vec![*car, *goal])),
    }
}

fn main() -> Result<(), String> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let hybrid = args.iter().any(|a| a == "--hybrid");
    let args: Vec<&String> = args.iter().filter(|a| *a != "--hybrid").collect();
    let [lanes, chunks] = args.as_slice() else {
        return Err(
            "usage: steps <lanes block .json, or - for none> <chunks folder> [--hybrid]".into(),
        );
    };
    let router = if lanes.as_str() == "-" {
        None
    } else {
        let text = std::fs::read_to_string(lanes).map_err(|e| format!("{lanes}: {e}"))?;
        let block: serde_json::Value = serde_json::from_str(&text).map_err(|e| e.to_string())?;
        Some(LaneRouter::new(
            roads_from_json(&block)?,
            LaneSettings::default(),
        ))
    };
    let source =
        ChunkSource::open(Path::new(chunks.as_str()), 100.0, 1).map_err(|e| e.to_string())?;
    let planner = if hybrid {
        scenes::hybrid_planner(true)
    } else {
        scenes::planner(true)
    };
    let mut costmap = Costmap::new(settings(), Vec::new());
    costmap.set_chunks(source).map_err(|e| e.to_string())?;
    let mut last_goal = scenes::CAMPUS_START;
    for (name, from, (x, y, deg)) in LEGS {
        let goal = Pose::new(x, y, deg.to_radians());
        println!("{name}");
        let mut car = match from {
            From::TourStart => scenes::CAMPUS_START,
            From::LastGoal => last_goal,
            From::Here(x, y, deg) => Pose::new(x, y, deg.to_radians()),
        };
        let mut route: Vec<(f64, f64)> = Vec::new();
        for step in 0..40 {
            costmap.set_ahead(&route);
            costmap
                .follow_chunks((car.x, car.y))
                .map_err(|e| e.to_string())?;
            costmap.update(&Pose2::new(car.x, car.y, car.yaw), None, &[]);
            let (w, n) = costmap.chunk_window().ok_or("no window")?;
            let began = std::time::Instant::now();
            let result = plan(router.as_ref(), &planner, costmap.grid(), &car, &goal);
            let ms = began.elapsed().as_secs_f64() * 1e3;
            match result {
                Ok((plan, how, cut, way)) => {
                    println!(
                        "  step {step}: car ({:.0}, {:.0}), {n} chunks from ({}, {}); {how}, \
                         {:.0} m{}, {ms:.0} ms, {} iterations; route {:.0} m",
                        car.x,
                        car.y,
                        w.i0,
                        w.j0,
                        length(&plan.poses),
                        if cut { ", cut" } else { "" },
                        plan.iterations,
                        length(&way)
                    );
                    route = way.iter().map(|q| (q.x, q.y)).collect();
                    if !cut {
                        break;
                    }
                    car = along(&plan.poses, DRIVE);
                }
                Err(e) => {
                    println!(
                        "  step {step}: car ({:.0}, {:.0}): no path after {ms:.0} ms: {e}",
                        car.x, car.y
                    );
                    break;
                }
            }
        }
        last_goal = goal;
    }
    Ok(())
}
