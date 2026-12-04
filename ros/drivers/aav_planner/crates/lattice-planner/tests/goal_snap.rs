//! The goal snap (`goal_snap:=line`) on the swerve it is for: the proving ground's
//! straight, its goal at (10, 0) on a cell edge (the map's origin -100 m, 0.25 m cells),
//! the car 40 m back and a little to one side (docs/history/league-results-2026-11-29.md, "The
//! swerve near the goal").

use costmap::cost::FREE;
use costmap::Grid;
use lattice_planner::{scenes, GoalSnap, Planner, Pose, Settings};

/// The empty map round the straight: 200 x 200 m from (-100, -100), 0.25 m cells.
fn road() -> Grid {
    Grid::new((-100.0, -100.0), scenes::RESOLUTION, 800, 800, FREE)
}

fn planner(snap: GoalSnap) -> Planner {
    let settings = Settings {
        goal_snap: snap,
        ..Settings::default()
    };
    Planner::new(
        scenes::lattice(),
        settings,
        &scenes::outline(),
        Some(&scenes::inflation()),
    )
}

/// m: how far the plan strays from the start's line (y = `start_y`) in its last 15 m, to
/// the goal at (10, 0).
fn swerve(snap: GoalSnap, start_y: f64) -> f64 {
    swerve_to(snap, start_y, 0.0)
}

/// The same, to the goal at (10, `goal_y`).
fn swerve_to(snap: GoalSnap, start_y: f64, goal_y: f64) -> f64 {
    let grid = road();
    let start = Pose::new(-30.0, start_y, 0.0);
    let goal = Pose::new(10.0, goal_y, 0.0);
    let plan = planner(snap)
        .plan(&grid, &start, &goal, &|| false)
        .expect("a plan on an empty road");
    plan.poses
        .iter()
        .filter(|p| p.x >= goal.x - 15.0)
        .map(|p| (p.y - start_y).abs())
        .fold(0.0, f64::max)
}

#[test]
fn off_the_start_one_side_of_the_edge_swerves() {
    // Nav2's way, as measured: a start 1 cm below the edge swerves; on or above it doesn't.
    assert!(
        swerve(GoalSnap::Off, -0.01) > 0.5,
        "the swerve is gone: re-measure"
    );
    assert!(swerve(GoalSnap::Off, 0.0) < 0.05);
    assert!(swerve(GoalSnap::Off, 0.24) < 0.05);
    assert!(swerve(GoalSnap::Off, 0.3) > 0.5);
}

#[test]
fn with_the_snap_a_start_within_a_cell_drives_straight() {
    for y in [-0.01, 0.0, 0.24, -0.2] {
        let s = swerve(GoalSnap::Line, y);
        assert!(s < 0.05, "start y = {y}: {s:.2} m off its line");
    }
}

#[test]
fn a_goal_on_the_start_line_past_half_a_cell_swerves_unless_the_estimate_is_matched() {
    // The second cause: Nav2's estimate measures from the node's cell corner to the goal's
    // exact point, so a goal 0.6-0.96 of a cell across its row reads as a row over.
    for y in [-0.01, -0.3, 0.74] {
        assert!(
            swerve_to(GoalSnap::Off, y, y) > 0.5,
            "off, y = {y}: re-measure"
        );
        let s = swerve_to(GoalSnap::Line, y, y);
        assert!(s < 0.05, "line, y = {y}: {s:.2} m off its line");
    }
    for y in [0.0, 0.1] {
        assert!(swerve_to(GoalSnap::Off, y, y) < 0.05, "off, y = {y}");
    }
}

#[test]
fn more_than_a_cell_off_is_a_lane_change_the_snap_leaves_alone() {
    // 0.3 m beside: not snapped, so the plan is the lattice's own (the off case's).
    let (off, line) = (swerve(GoalSnap::Off, 0.3), swerve(GoalSnap::Line, 0.3));
    assert!((off - line).abs() < 1e-9, "off {off:.3}, line {line:.3}");
}

#[test]
fn the_long_west_leg_the_car_off_its_bin_drives_its_bin_straight() {
    // The league's west leg, 105 m: the search's straight moves hop over the goal's cell,
    // and an S wins even with the car on the goal's line; the car 1.3 degrees off west
    // has its line along the bin. With the snap: the straight line itself.
    use std::f64::consts::PI;
    let grid = Grid::new((-200.0, -100.0), scenes::RESOLUTION, 1600, 800, FREE);
    let goal = Pose::new(-95.0, 0.0, PI);
    let worst = |snap, start: Pose| {
        let plan = planner(snap)
            .plan(&grid, &start, &goal, &|| false)
            .expect("a plan");
        let w = plan
            .poses
            .iter()
            .filter(|q| q.x <= goal.x + 15.0)
            .map(|q| (q.y - start.y).abs())
            .fold(0.0, f64::max);
        (w, plan.iterations)
    };
    let on_line = Pose::new(9.84, 0.0, PI);
    assert!(
        worst(GoalSnap::Off, on_line).0 > 0.5,
        "the hop is gone: re-measure"
    );
    for start in [on_line, Pose::new(9.84, -0.09, -3.119)] {
        let (w, iterations) = worst(GoalSnap::Line, start);
        assert!(
            w < 0.01 && iterations == 0,
            "{start:?}: {w:.2} m, {iterations} iterations"
        );
    }
}

#[test]
fn a_box_on_the_line_still_goes_to_the_search() {
    use costmap::cost::LETHAL;
    let mut grid = road();
    // A box 1 m square on the line, 20 m ahead.
    for cx in 360..364 {
        for cy in 398..402 {
            grid.set(cx, cy, LETHAL);
        }
    }
    let start = Pose::new(-30.0, -0.01, 0.0);
    let plan = planner(GoalSnap::Line)
        .plan(&grid, &start, &Pose::new(10.0, 0.0, 0.0), &|| false)
        .expect("a way round");
    assert!(plan.iterations > 0, "the straight went through the box");
}

#[test]
fn a_plan_the_snap_leaves_alone_is_nav2s_own() {
    // The lot tour's turns: no goal faces the car's way, so each plan is the off one,
    // pose for pose (the estimate too is Nav2's unless the goal was snapped).
    let lot = scenes::map("example_lot").expect("the example lot's map");
    let (off, line) = (planner(GoalSnap::Off), planner(GoalSnap::Line));
    let mut from = Pose::new(0.0, 0.0, 0.0);
    for (name, x, y, heading) in scenes::LOT_TOUR {
        let goal = Pose::new(x, y, heading.to_radians());
        let a = off.plan(&lot, &from, &goal, &|| false).expect("a plan");
        let b = line.plan(&lot, &from, &goal, &|| false).expect("a plan");
        assert_eq!(a.raw, b.raw, "{name}");
        from = goal;
    }
}

#[test]
fn the_hand_made_maps_plan_as_before_with_the_snap() {
    let p = planner(GoalSnap::Line);
    for scene in scenes::all() {
        let r = p.plan(&scene.grid, &scene.start, &scene.goal, &|| false);
        assert_eq!(r.is_ok(), scene.forward_ok, "{}: {:?}", scene.name, r.err());
    }
}

#[test]
fn the_plan_ends_on_the_start_line_beside_the_asked_goal() {
    let grid = road();
    let start = Pose::new(-30.0, -0.01, 0.0);
    let goal = Pose::new(10.0, 0.0, 0.0);
    let p = planner(GoalSnap::Line);
    let aim = p.aim(&grid, &start, &goal).expect("cells match");
    assert!((aim.x - 10.0).abs() < 1e-9 && (aim.y + 0.01).abs() < 1e-9);
    let end = *p
        .plan(&grid, &start, &goal, &|| false)
        .expect("a plan")
        .poses
        .last()
        .expect("poses");
    assert!(
        (end.x - goal.x).hypot(end.y - goal.y) < scenes::RESOLUTION,
        "{end:?}"
    );
    // Through poses: the next leg starts where this one ended, so no jump between legs.
    let goals = [goal, Pose::new(30.0, 0.0, 0.0)];
    let through = p
        .plan_through(&grid, &start, &goals, &|| false)
        .expect("a plan");
    let worst_step = through
        .poses
        .windows(2)
        .map(|w| (w[1].x - w[0].x).hypot(w[1].y - w[0].y))
        .fold(0.0, f64::max);
    assert!(worst_step < 0.5, "a jump of {worst_step:.2} m");
    let worst = through
        .poses
        .iter()
        .map(|q| (q.y + 0.01).abs())
        .fold(0.0, f64::max);
    assert!(worst < 0.05, "{worst:.2} m off the line through both legs");
}
