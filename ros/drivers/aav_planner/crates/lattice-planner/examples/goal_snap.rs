//! The swerve near the goal, with and without the goal snap (`goal_snap:=line`): the
//! proving ground's straight on an empty map (origin (-200, -100) m, 0.25 m cells). A
//! table: the plan's worst distance from the car's line in the last 15 m before the goal.
//!
//! `cargo run --release -p lattice-planner --example goal_snap`

use std::f64::consts::PI;

use costmap::cost::FREE;
use costmap::Grid;
use lattice_planner::{scenes, GoalSnap, Planner, Pose, Settings};

/// (the leg, the car's x, y and yaw, the goal's y): east 40 m to (10, y) facing east;
/// west to (-95, y) facing west, as the league's straight drives it (from about x = 9.8).
const CASES: [(&str, f64, f64, f64, f64); 11] = [
    ("east 40 m", -30.0, 0.0, 0.0, 0.0),
    ("east 40 m", -30.0, 0.24, 0.0, 0.0),
    ("east 40 m", -30.0, -0.01, 0.0, 0.0),
    ("east 40 m", -30.0, -0.1, 0.0, 0.0),
    ("east 40 m", -30.0, 0.3, 0.0, 0.0),
    ("east 40 m", -30.0, -0.01, 0.0, -0.01),
    ("east 40 m", -30.0, -0.3, 0.0, -0.3),
    ("east 40 m", -30.0, 0.74, 0.0, 0.74),
    ("west 105 m", 9.84, 0.0, PI, 0.0),
    ("west 105 m", 9.84, -0.09, -3.119, 0.0),
    ("west 55 m", -40.0, 0.0, PI, 0.0),
];

fn main() {
    let grid = Grid::new((-200.0, -100.0), scenes::RESOLUTION, 1600, 800, FREE);
    let planners: Vec<Planner> = [GoalSnap::Off, GoalSnap::Line]
        .into_iter()
        .map(|goal_snap| {
            let settings = Settings {
                goal_snap,
                ..Settings::default()
            };
            Planner::new(
                scenes::lattice(),
                settings,
                &scenes::outline(),
                Some(&scenes::inflation()),
            )
        })
        .collect();
    println!("| leg | car at | goal y | off: worst (m) | line: worst (m) | line: ends at y |");
    println!("|---|---|---:|---:|---:|---:|");
    for (what, sx, sy, yaw, gy) in CASES {
        let start = Pose::new(sx, sy, yaw);
        let goal = if what.starts_with("east") {
            Pose::new(10.0, gy, 0.0)
        } else {
            Pose::new(-95.0, gy, PI)
        };
        let row: Vec<(f64, f64)> = planners
            .iter()
            .map(|p| {
                let plan = p.plan(&grid, &start, &goal, &|| false).expect("a plan");
                let worst = plan
                    .poses
                    .iter()
                    .filter(|q| (q.x - goal.x).abs() <= 15.0)
                    .map(|q| (q.y - start.y).abs())
                    .fold(0.0, f64::max);
                (worst, plan.poses.last().map_or(f64::NAN, |q| q.y))
            })
            .collect();
        println!(
            "| {what} | ({sx:.2}, {sy:.2}, {:.1} deg) | {gy:.2} | {:.2} | {:.2} | {:.2} |",
            yaw.to_degrees(),
            row[0].0,
            row[1].0,
            row[1].1
        );
    }
    // The lot tour (`measure controllers --tours lot`): each leg's length, both ways, from
    // the last goal; and from a car a little off it (the car is never quite there).
    let lot = scenes::map("example_lot").expect("the example lot's map");
    println!();
    println!("| lot leg | car off by (m) | off: length (m) | line: length (m) |");
    println!("|---|---:|---:|---:|");
    for shift in [0.0, -0.1, 0.15] {
        let mut from = Pose::new(0.0, 0.0, 0.0);
        for (name, x, y, heading) in scenes::LOT_TOUR {
            let goal = Pose::new(x, y, heading.to_radians());
            let start = Pose::new(from.x, from.y + shift, from.yaw);
            let lengths: Vec<f64> = planners
                .iter()
                .map(|p| {
                    p.plan(&lot, &start, &goal, &|| false)
                        .map_or(f64::NAN, |plan| lattice_planner::length(&plan.poses))
                })
                .collect();
            println!(
                "| {name} | {shift:.2} | {:.1} | {:.1} |",
                lengths[0], lengths[1]
            );
            from = goal;
        }
    }
}
