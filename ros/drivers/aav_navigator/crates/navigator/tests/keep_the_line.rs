//! Keep the line (`replan_from:=path`, 29 Nov): a replan for the same goal starts on the
//! old path, ahead of the car, against a pretend planner and follower.

use navigator::{Command, Mission, Navigator, PlanError, Pose, ReplanFrom, Settings};

const GOAL: Pose = Pose::new(30.0, 0.0, 0.0);

fn plan_start(out: &[Command]) -> (u64, Option<Pose>) {
    out.iter()
        .find_map(|c| match c {
            Command::Plan { token, start, .. } => Some((*token, *start)),
            _ => None,
        })
        .unwrap_or_else(|| panic!("no plan in {out:?}"))
}

fn follow_path(out: &[Command]) -> Vec<Pose> {
    out.iter()
        .find_map(|c| match c {
            Command::Follow { path, .. } => Some(path.clone()),
            _ => None,
        })
        .unwrap_or_else(|| panic!("no follow in {out:?}"))
}

/// A path along x from `from` to the goal's x, at `y`, a pose every 0.5 m.
fn along(from: f64, y: f64) -> Vec<Pose> {
    let n = ((GOAL.x - from) / 0.5).round() as usize;
    (0..=n)
        .map(|i| Pose::new(from + i as f64 * 0.5, y, 0.0))
        .collect()
}

/// No follower here to give feedback: its silence never counts.
fn quiet() -> Settings {
    Settings {
        follow_timeout: f64::INFINITY,
        ..Settings::default()
    }
}

fn keeping_the_line() -> Settings {
    Settings {
        replan_from: ReplanFrom::Path,
        ..quiet()
    }
}

/// The goal started and its first plan (from the car) followed; then the car `car_y` m
/// off at x = 8 when the path is 10 s old (`keep_path_age`): the replan.
fn drifted(nav: &mut Navigator, car_y: f64) -> Vec<Command> {
    nav.start(1, Mission::ToPose(GOAL), 0.0);
    let (t, start) = plan_start(&nav.tick(0.0, Some(&Pose::default())));
    assert_eq!(start, None, "a new goal plans from the car");
    nav.planned(t, Ok(along(0.0, 0.0)), 0.1);
    nav.tick(10.5, Some(&Pose::new(8.0, car_y, 0.0)))
}

#[test]
fn replan_from_the_path_starts_ahead_on_the_old_line() {
    let mut nav = Navigator::new(keeping_the_line());
    let (t, start) = plan_start(&drifted(&mut nav, 0.4));
    let start = start.expect("a start on the old path");
    assert!((start.x - 10.0).abs() < 1e-9 && start.y.abs() < 1e-12);
    // The follower gets the old line from beside the car, then the new plan.
    let path = follow_path(&nav.planned(t, Ok(along(10.0, 0.0)), 10.6));
    assert!((path[0].x - 8.0).abs() < 1e-9 && path[0].y == 0.0);
    assert!(path.windows(2).all(|w| w[1].x > w[0].x));
    assert_eq!(path.last(), Some(&GOAL));
}

#[test]
fn replan_from_the_car_is_the_default() {
    let mut nav = Navigator::new(quiet());
    assert_eq!(plan_start(&drifted(&mut nav, 0.4)).1, None);
}

#[test]
fn far_from_the_old_path_plans_from_the_car() {
    let mut nav = Navigator::new(keeping_the_line());
    assert_eq!(plan_start(&drifted(&mut nav, 2.0)).1, None);
}

#[test]
fn a_blocked_old_path_plans_from_the_car() {
    let mut nav = Navigator::new(keeping_the_line());
    nav.start(1, Mission::ToPose(GOAL), 0.0);
    let (t, _) = plan_start(&nav.tick(0.0, Some(&Pose::default())));
    nav.planned(t, Ok(along(0.0, 0.0)), 0.1);
    let car = Pose::new(4.0, 0.3, 0.0);
    let (made, _) = nav.path_to_check(5.0, Some(&car)).expect("a kept path");
    nav.path_checked(made, false);
    assert_eq!(plan_start(&nav.tick(5.0, Some(&car))).1, None);
}

#[test]
fn a_refused_start_on_the_path_plans_from_the_car_at_once() {
    let mut nav = Navigator::new(keeping_the_line());
    let (t, start) = plan_start(&drifted(&mut nav, 0.4));
    assert!(start.is_some());
    let out = nav.planned(
        t,
        Err((PlanError::StartOccupied, "start occupied".into())),
        10.6,
    );
    assert!(out.is_empty(), "no recovery for it: {out:?}");
    let (t2, start) = plan_start(&nav.tick(10.7, Some(&Pose::new(8.1, 0.4, 0.0))));
    assert_eq!(start, None);
    // That plan, from the car, answered: the next replan may keep the line again.
    nav.planned(t2, Ok(along(8.1, 0.4)), 10.8);
    let (_, start) = plan_start(&nav.tick(21.0, Some(&Pose::new(15.0, 0.6, 0.0))));
    assert!(start.is_some_and(|s| (s.y - 0.4).abs() < 1e-9));
}

#[test]
fn a_plan_that_loops_to_keep_the_line_is_dropped_for_one_from_the_car() {
    let mut nav = Navigator::new(keeping_the_line());
    let (t, start) = plan_start(&drifted(&mut nav, 0.4));
    assert!(start.is_some());
    // From the start on the line, a loop of 6 m more than the old path's 22 m left.
    let mut looped = along(10.0, 0.0);
    looped.splice(
        30..30,
        [Pose::new(25.0, 3.0, 1.5), Pose::new(25.0, 0.0, -1.5)],
    );
    let out = nav.planned(t, Ok(looped), 10.6);
    assert!(out.is_empty(), "the old path is kept: {out:?}");
    let (_, start) = plan_start(&nav.tick(10.7, Some(&Pose::new(8.1, 0.4, 0.0))));
    assert_eq!(start, None);
}

#[test]
fn a_through_goal_already_passed_by_the_start_plans_from_the_car() {
    // Through two poses; the first 1.5 m past the car, inside the 2 m lead.
    let first = Pose::new(9.5, 0.0, 0.0);
    let mut nav = Navigator::new(Settings {
        pass_radius: 0.5,
        ..keeping_the_line()
    });
    nav.start(1, Mission::ThroughPoses(vec![first, GOAL]), 0.0);
    let (t, _) = plan_start(&nav.tick(0.0, Some(&Pose::default())));
    nav.planned(t, Ok(along(0.0, 0.0)), 0.1);
    let (_, start) = plan_start(&nav.tick(3.5, Some(&Pose::new(8.0, 0.3, 0.0))));
    assert_eq!(start, None);
}
