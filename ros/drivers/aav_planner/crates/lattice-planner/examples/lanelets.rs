//! The route level on the campus, Lanelet2 against `lanes.yaml` (Ben, 1 Dec: "lanelet2 can
//! we optimize, why is it slower"), no ROS. For each leg of the campus and University Drive
//! tours (`tools/controller_compare.py`'s TOURS):
//!
//! - the first plan: the lane line's length on each map and how the planner makes the path;
//! - a drive: plan, go [`REPLAN_EVERY`] m along the plan, plan again from there (as the
//!   navigator replans while the car drives). The metres driven, each plan's way (`L` lane,
//!   else the lattice and why: `o` off the map, `s` short, `d` a detour), the degrees the
//!   driven path turns, the metres of it tighter than the car turns, the stop lines passed.
//!
//! ```sh
//! cargo run --release -p lattice-planner --example lanelets -- \
//!   maps/campus/campus.osm maps/campus/lanes.yaml
//! ```

use costmap::Grid;
use lanelet_map::{LaneletMap, Origin};
use lattice_planner::curves::wrap;
use lattice_planner::lane::{roads_from_json, How, LaneRouter, LaneSettings};
use lattice_planner::{length, scenes, Planner, Pose};

/// (name, x, y, heading degrees): the legs, each from the last goal (the first and the
/// fourth from P4).
const LEGS: [(&str, f64, f64, f64); 6] = [
    ("campus: out of the lot", 73.0, -38.0, 45.0),
    ("campus: along the road", 165.0, -111.0, -40.0),
    ("campus: round the bend", 139.0, -190.0, 109.0),
    ("university: onto University Drive", 87.7, -72.6, -67.4),
    ("university: down University Drive", 139.9, -196.4, -67.0),
    ("university: round the bend south", 169.0, -337.4, -129.0),
];

/// m between the replans of a drive.
const REPLAN_EVERY: f64 = 10.0;
/// m: a stop line this near the driven path is passed.
const STOP_NEAR: f64 = 1.5;

/// Each leg's start and goal.
fn legs() -> Vec<(&'static str, Pose, Pose)> {
    let mut from = scenes::CAMPUS_START;
    LEGS.iter()
        .enumerate()
        .map(|(i, &(name, x, y, deg))| {
            if i == 3 {
                from = scenes::CAMPUS_START;
            }
            let goal = Pose::new(x, y, deg.to_radians());
            let leg = (name, from, goal);
            from = goal;
            leg
        })
        .collect()
}

/// How a plan was made, as a word, and as one letter.
fn how(h: &How) -> (String, char) {
    match h {
        How::Lane(m) => (format!("lane {m:.0}"), 'L'),
        How::Pass(m, _) => (format!("pass {m:.0}"), 'L'),
        How::Lattice(why) => (
            format!("lattice ({})", why.word()),
            why.word().chars().next().unwrap_or('?'),
        ),
    }
}

/// What a drive came to.
#[derive(Default)]
struct Drive {
    metres: f64,
    plans: String,
    turned: f64,
    tight: f64,
    stops: Vec<(f64, f64)>,
}

/// Drive from `start` to `goal`, replanning every [`REPLAN_EVERY`] m.
fn drive(router: &LaneRouter, planner: &Planner, grid: &Grid, start: &Pose, goal: &Pose) -> Drive {
    let mut d = Drive::default();
    let mut here = *start;
    let sharpest = 1.02 / planner.turning_radius();
    for _ in 0..400 {
        let Ok(p) = router.plan(planner, grid, &here, goal, &|| false) else {
            d.plans.push('!');
            break;
        };
        d.plans.push(how(&p.how).1);
        let mut walked = 0.0;
        let mut next = p.plan.poses.last().copied().unwrap_or(here);
        for w in p.plan.poses.windows(2) {
            let ds = (w[1].x - w[0].x).hypot(w[1].y - w[0].y);
            let turn = wrap(w[1].yaw - w[0].yaw).abs();
            walked += ds;
            d.turned += turn;
            if ds > 1e-6 && turn / ds > sharpest {
                d.tight += ds;
            }
            for &(sx, sy) in &p.stops {
                let near = (w[1].x - sx).hypot(w[1].y - sy) < STOP_NEAR;
                if near && !d.stops.iter().any(|q| (q.0 - sx).hypot(q.1 - sy) < 3.0) {
                    d.stops.push((sx, sy));
                }
            }
            if walked >= REPLAN_EVERY {
                next = w[1];
                break;
            }
        }
        d.metres += walked;
        here = next;
        if (here.x - goal.x).hypot(here.y - goal.y) < 1.0 {
            break;
        }
    }
    d
}

fn main() -> Result<(), String> {
    let mut args = std::env::args().skip(1);
    let (Some(osm), Some(lanes)) = (args.next(), args.next()) else {
        return Err("usage: lanelets <campus.osm> <lanes.yaml>".into());
    };
    let read = |p: &str| std::fs::read_to_string(p).map_err(|e| format!("{p}: {e}"));
    let map = LaneletMap::from_osm(&read(&osm)?, Origin::default()).map_err(|e| e.to_string())?;
    let lanelets = LaneRouter::from_lanelets(map, LaneSettings::default());
    let yaml: serde_json::Value =
        serde_yaml_ng::from_str(&read(&lanes)?).map_err(|e| e.to_string())?;
    let roads = LaneRouter::new(roads_from_json(&yaml)?, LaneSettings::default());
    let grid = scenes::campus_area((-60.0, -420.0), (260.0, 60.0))?;
    let planner = scenes::planner(true);
    let radius = planner.turning_radius();
    let line = |r: &LaneRouter, from: &Pose, goal: &Pose| {
        r.lane_line(from, goal, radius).map_or("-".into(), |l| {
            let turned: f64 = l.windows(2).map(|w| wrap(w[1].yaw - w[0].yaw).abs()).sum();
            format!("{:.0} m {:.0} deg", length(&l), turned.to_degrees())
        })
    };
    let first = |r: &LaneRouter, from: &Pose, goal: &Pose| {
        r.plan(&planner, &grid, from, goal, &|| false)
            .map_or_else(|e| format!("no path: {e}"), |p| how(&p.how).0)
    };
    println!("The first plan: the lane line (m, degrees turned), and the path");
    println!(
        "{:34} {:>16} {:>16}  {:18} {:18}",
        "leg", "lanes.yaml", "Lanelet2", "lanes.yaml", "Lanelet2"
    );
    for (name, from, goal) in legs() {
        println!(
            "{name:34} {:>16} {:>16}  {:18} {:18}",
            line(&roads, &from, &goal),
            line(&lanelets, &from, &goal),
            first(&roads, &from, &goal),
            first(&lanelets, &from, &goal)
        );
    }
    println!();
    println!(
        "A drive, replanned every {REPLAN_EVERY} m: m driven, degrees turned, m tighter than \
         the car, stop lines, the plans"
    );
    for (name, from, goal) in legs() {
        for (map, router) in [("lanes.yaml", &roads), ("Lanelet2", &lanelets)] {
            let d = drive(router, &planner, &grid, &from, &goal);
            println!(
                "{name:34} {map:10} {:5.0} m {:5.0} deg {:4.1} m {} stops  {}",
                d.metres,
                d.turned.to_degrees(),
                d.tight,
                d.stops.len(),
                d.plans
            );
        }
    }
    Ok(())
}
