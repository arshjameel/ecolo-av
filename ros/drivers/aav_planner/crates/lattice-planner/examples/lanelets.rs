//! The route level on the campus, Lanelet2 against `lanes.yaml` (Ben, 1 Dec: "lanelet2 can
//! we optimize, why is it slower"), no ROS. For each leg of the campus and University Drive
//! tours (`tools/controller_compare.py`'s TOURS):
//!
//! - the first plan: the lane line's length on each map and how the planner makes the path;
//! - a drive: plan, go [`REPLAN_EVERY`] m along the plan, plan again from there (as the
//!   navigator replans while the car drives). The metres driven, each plan's way (`L` lane,
//!   else the lattice and why: `o` off the map, `s` short, `d` a detour), the degrees the
//!   driven path turns, the metres of it tighter than the car turns, its kinks (a step
//!   turning more than [`KINK`]), the stop lines passed; and the lane line alone (the map's
//!   own part, before any lattice): from the first pose of the drive on the lanes to the
//!   goal, its metres, the metres tighter than the car, its kinks. With `--spots`, where
//!   each tight stretch of the Lanelet2 drive is (x, y, m, its tightest radius; 2 Dec,
//!   the joins).
//! - with `--tiles=DIR` (a tiles folder with `lanes/`, `lanes_from:=tiles`, 2 Dec): each
//!   drive again on the tiles' lanes, loaded as it goes; whether every plan's path, route and
//!   stop lines are the `.osm`'s, and the most chunks held.
//!
//! ```sh
//! cargo run --release -p lattice-planner --example lanelets -- \
//!   maps/campus/campus.osm maps/campus/lanes.yaml [--spots] [--tiles=maps/campus/chunks]
//! ```

use costmap::Grid;
use lanelet_map::{LaneletMap, Origin};
use lattice_planner::curves::wrap;
use lattice_planner::lane::{roads_from_json, How, LaneRouter, LaneSettings};
use lattice_planner::tiled::TiledLanes;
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
/// rad: one step of the path turning more than this is a kink (the lane line's points are
/// 0.25 m apart: at the car's radius a step turns 4 degrees).
const KINK: f64 = 12.0 * std::f64::consts::PI / 180.0;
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

/// How a line bends: its metres, those tighter than the car, its kinks, and where.
#[derive(Default)]
struct Bends {
    metres: f64,
    tight: f64,
    kinks: usize,
    /// Each tight stretch: where it starts (x, y), its metres, its tightest radius.
    spots: Vec<(f64, f64, f64, f64)>,
}

impl Bends {
    /// Count one step from `a` to `b`, `sharpest` (1/m) the most the car turns; return how
    /// far it turns (rad).
    fn step(&mut self, a: &Pose, b: &Pose, sharpest: f64) -> f64 {
        let ds = (b.x - a.x).hypot(b.y - a.y);
        let turn = wrap(b.yaw - a.yaw).abs();
        self.metres += ds;
        self.kinks += usize::from(turn > KINK);
        if ds > 1e-6 && turn / ds > sharpest {
            self.tight += ds;
            match self.spots.last_mut() {
                Some(s) if (s.0 - a.x).hypot(s.1 - a.y) < s.2 + 2.0 * ds => {
                    s.2 += ds;
                    s.3 = s.3.min(ds / turn);
                }
                _ => self.spots.push((a.x, a.y, ds, ds / turn)),
            }
        }
        turn
    }

    /// A whole line's.
    fn of(line: &[Pose], sharpest: f64) -> Self {
        let mut b = Self::default();
        for w in line.windows(2) {
            b.step(&w[0], &w[1], sharpest);
        }
        b
    }
}

/// What a drive came to.
#[derive(Default)]
struct Drive {
    path: Bends,
    plans: String,
    turned: f64,
    /// The lane line from the drive's first pose on the lanes.
    line: Option<Bends>,
    stops: Vec<(f64, f64)>,
}

/// Drive from `start` to `goal`, replanning every [`REPLAN_EVERY`] m.
fn drive(router: &LaneRouter, planner: &Planner, grid: &Grid, start: &Pose, goal: &Pose) -> Drive {
    let mut d = Drive::default();
    let mut here = *start;
    let sharpest = 1.02 / planner.turning_radius();
    for _ in 0..400 {
        if d.line.is_none() {
            d.line = router
                .lane_line(&here, goal, planner.turning_radius())
                .map(|l| Bends::of(&l, sharpest));
        }
        let Ok(p) = router.plan(planner, grid, &here, goal, &|| false) else {
            d.plans.push('!');
            break;
        };
        d.plans.push(how(&p.how).1);
        let walked_before = d.path.metres;
        let mut next = p.plan.poses.last().copied().unwrap_or(here);
        for w in p.plan.poses.windows(2) {
            d.turned += d.path.step(&w[0], &w[1], sharpest);
            for &(sx, sy) in &p.stops {
                let near = (w[1].x - sx).hypot(w[1].y - sy) < STOP_NEAR;
                if near && !d.stops.iter().any(|q| (q.0 - sx).hypot(q.1 - sy) < 3.0) {
                    d.stops.push((sx, sy));
                }
            }
            if d.path.metres - walked_before >= REPLAN_EVERY {
                next = w[1];
                break;
            }
        }
        here = next;
        if (here.x - goal.x).hypot(here.y - goal.y) < 1.0 {
            break;
        }
    }
    d
}

fn main() -> Result<(), String> {
    let (flags, files): (Vec<String>, Vec<String>) =
        std::env::args().skip(1).partition(|a| a.starts_with("--"));
    let spots = flags.iter().any(|f| f == "--spots");
    let [osm, lanes] = files.as_slice() else {
        return Err("usage: lanelets <campus.osm> <lanes.yaml> [--spots] [--tiles=DIR]".into());
    };
    let read = |p: &str| std::fs::read_to_string(p).map_err(|e| format!("{p}: {e}"));
    let map = LaneletMap::from_osm(&read(osm)?, Origin::default()).map_err(|e| e.to_string())?;
    let lanelets = LaneRouter::from_lanelets(map, LaneSettings::default());
    let yaml: serde_json::Value =
        serde_yaml_ng::from_str(&read(lanes)?).map_err(|e| e.to_string())?;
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
         the car, kinks, stop lines, the plans"
    );
    for (name, from, goal) in legs() {
        for (map, router) in [("lanes.yaml", &roads), ("Lanelet2", &lanelets)] {
            let d = drive(router, &planner, &grid, &from, &goal);
            println!(
                "{name:34} {map:10} {:5.0} m {:5.0} deg {:4.1} m {:3} kinks {} stops  {}",
                d.path.metres,
                d.turned.to_degrees(),
                d.path.tight,
                d.path.kinks,
                d.stops.len(),
                d.plans
            );
            let none = Bends::default();
            let line = d.line.as_ref().unwrap_or(&none);
            println!(
                "{:34} {:10} {:5.0} m of lane line, {:4.1} m tighter, {} kinks",
                "", "", line.metres, line.tight, line.kinks
            );
            if spots && map == "Lanelet2" {
                for (what, b) in [("path", &d.path), ("line", line)] {
                    for (x, y, m, r) in &b.spots {
                        println!(
                            "{:34}   {what} tight at ({x:6.1}, {y:6.1}): {m:4.1} m, radius {r:4.2} m",
                            ""
                        );
                    }
                }
            }
        }
    }
    if let Some(dir) = flags.iter().find_map(|f| f.strip_prefix("--tiles=")) {
        same_on_tiles(&lanelets, dir, &planner, &grid)?;
    }
    Ok(())
}

/// Each leg's drive on the tiles' lanes against the `.osm`'s: every plan the same?
fn same_on_tiles(
    osm: &LaneRouter,
    dir: &str,
    planner: &Planner,
    grid: &Grid,
) -> Result<(), String> {
    let tiles = TiledLanes::open(std::path::Path::new(dir)).map_err(|e| e.to_string())?;
    let tiled = LaneRouter::from_tiles(tiles, LaneSettings::default());
    println!();
    println!("The same drives on the tiles' lanes ({dir}), loaded as they go");
    for (name, from, goal) in legs() {
        let (mut at, mut plans, mut same, mut most) = (from, 0, 0, 0);
        for _ in 0..200 {
            let a = osm.plan(planner, grid, &at, &goal, &|| false);
            let b = tiled.plan(planner, grid, &at, &goal, &|| false);
            most = most.max(tiled.tiles().map_or(0, |t| t.held().len()));
            plans += 1;
            let (Ok(a), Ok(b)) = (a, b) else { break };
            if a.how == b.how
                && a.plan.poses == b.plan.poses
                && a.route == b.route
                && a.stops == b.stops
            {
                same += 1;
            }
            let Some(next) = ahead(&a.plan.poses, REPLAN_EVERY) else {
                break;
            };
            at = next;
        }
        println!("{name:34} {same}/{plans} plans the same, at most {most} chunks held");
    }
    Ok(())
}

/// The pose `metres` along a path; None if it is shorter.
fn ahead(path: &[Pose], metres: f64) -> Option<Pose> {
    let mut walked = 0.0;
    path.windows(2).find_map(|w| {
        walked += (w[1].x - w[0].x).hypot(w[1].y - w[0].y);
        (walked >= metres).then_some(w[1])
    })
}
