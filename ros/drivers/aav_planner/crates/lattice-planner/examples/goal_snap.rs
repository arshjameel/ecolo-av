//! The swerve near the goal, with and without the goal snap (`goal_snap:=line`): the
//! proving ground's straight on an empty map (origin -100 m, 0.25 m cells), the car 40 m
//! before the goal at (10, y), each start beside it. A table: the plan's worst distance
//! from the start's line in the last 15 m.
//!
//! `cargo run --release -p lattice-planner --example goal_snap`

use costmap::cost::FREE;
use costmap::Grid;
use lattice_planner::{scenes, GoalSnap, Planner, Pose, Settings};

/// (start y, goal y), m.
const CASES: [(f64, f64); 10] = [
    (0.0, 0.0),
    (0.24, 0.0),
    (-0.01, 0.0),
    (-0.1, 0.0),
    (0.3, 0.0),
    (0.5, 0.0),
    (0.1, 0.1),
    (-0.01, -0.01),
    (-0.3, -0.3),
    (0.74, 0.74),
];

fn main() {
    let grid = Grid::new((-100.0, -100.0), scenes::RESOLUTION, 800, 800, FREE);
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
    println!("| start y | goal y | off: worst (m) | line: worst (m) | line: ends at y |");
    println!("|---:|---:|---:|---:|---:|");
    for (sy, gy) in CASES {
        let start = Pose::new(-30.0, sy, 0.0);
        let goal = Pose::new(10.0, gy, 0.0);
        let row: Vec<(f64, f64)> = planners
            .iter()
            .map(|p| {
                let plan = p.plan(&grid, &start, &goal, &|| false).expect("a plan");
                let worst = plan
                    .poses
                    .iter()
                    .filter(|q| q.x >= goal.x - 15.0)
                    .map(|q| (q.y - sy).abs())
                    .fold(0.0, f64::max);
                (worst, plan.poses.last().map_or(f64::NAN, |q| q.y))
            })
            .collect();
        println!(
            "| {sy:.2} | {gy:.2} | {:.2} | {:.2} | {:.2} |",
            row[0].0, row[1].0, row[1].1
        );
    }
}
