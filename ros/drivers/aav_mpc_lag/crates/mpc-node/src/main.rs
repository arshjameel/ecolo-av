//! mpc_lag_rs: the one MPC (docs/designs/2026-12-03_one-mpc.md), in controller_server's
//! FollowPath place: the lag-aware MPC with the smoothed line, the sideways jerk's cost,
//! the trajectory's speed, the barriers and the steering's deadband always on. A
//! challenger to mppi_lag (tracker:=mpc_lag_rs).
//!
//! Action      follow_path                 nav2_msgs/action/FollowPath: the navigator's, a new
//!                                         goal each time the planner replans (the newest
//!                                         replaces the last without a stop)
//! Subscribes  localization/odom/local     nav_msgs/Odometry (odom_topic): the pose in odom
//!                                         and the speed
//!             /tf                         tf2_msgs/TFMessage: map -> odom. Held, and moved
//!                                         toward the newest at most map_correction_speed m/s
//!                                         and map_correction_turn_rate rad/s (TODO 186:
//!                                         follow in odom, correct slowly); each new map path
//!                                         comes into odom by the held one, and the running
//!                                         path moves with it. map_correction false (the
//!                                         launch's map_correction:=newest) or rates 0: the
//!                                         newest, once a path
//!             /world/trajectory           aav_interfaces/Trajectory (trajectory_topic; empty:
//!                                         off; the launch's reference:=path empties it),
//!                                         map: while fresh (road_ahead_timeout), its planned
//!                                         speed from the car's foot on it is the speed the
//!                                         MPC plans for along the horizon, in the cruise's
//!                                         place (forward stretches; the line followed stays
//!                                         the path's), and its accel at the foot goes in the
//!                                         car command. Stale or empty: the cruise, as before
//!                                         (logged once on each change)
//!             /safety/ghost/marker        visualization_msgs/Marker (barriers.topic, empty:
//!                                         not subscribed; the launch's ghost:=true sets
//!                                         it): the ghost, a keep-out circle
//!             /world/things               aav_interfaces/Things (barriers.things_topic): what
//!                                         the lidar sees (things:=true); the nearest
//!                                         barriers.things_max, each a keep-out circle
//! Publishes   cmd_vel_nav                 geometry_msgs/TwistStamped, at rate_hz while a path
//!                                         runs: (its set speed, v tan(steer) / wheelbase), to
//!                                         Nav2's velocity smoother, collision_monitor, then
//!                                         /drivers/nav/cmd_vel
//!             car_topic ('' = none; navigation.launch.py car_command:=true: /drivers/nav/follower/car_cmd)
//!                                         ackermann_msgs/AckermannDriveStamped, beside each
//!                                         twist with its stamp: the speed and the MPC's own
//!                                         steering angle (held through a stop; 1 Dec); while
//!                                         it tracks a trajectory, its acceleration at the foot
//!                                         (else 0; ego ignores it until step 4)
//!             drivers/nav/track/status    diagnostic_msgs/DiagnosticStatus, every tick: the
//!                                         same keys as the Python mpc_lag had
//!             drivers/nav/lag_aware       std_msgs/Bool, reliable, transient local, depth 1:
//!                                         true while a path runs (it models the lags itself,
//!                                         so ego's lead stays off), false when it ends, at
//!                                         start and at exit
//! Serves      nothing else; calls nothing.
//! Parameters  read once at start (config/mpc_lag_rs.yaml, and navigation.launch.py's
//!             vehicle.mpc_lag_rs_params: nav2.yaml, vehicle.yaml, ego.yaml): see the README.
//!
//! Reversing  (TODO 213) a path is cut at its cusps (mpc-lag's `gears`): a backwards
//!             stretch is given to the MPC mirrored (the car turned round, its speed and
//!             steering negated) and driven backwards at max_reverse_speed at most (0: a
//!             path that reverses is refused, INVALID_PATH). The car is held at 0 within
//!             0.3 m of a cusp; the next stretch is taken once it stands there (under
//!             0.05 m/s), or after standing 2 s within 1.5 m. The goal is checked on the
//!             last stretch only; the progress check starts again at each stretch.
//!
//! Corridor   (Ben, 26 Nov; a challenger, off unless corridor.lane_map is set: the
//!             launch's mpc_lag_corridor:=true) the lane map (a lanes.yaml, read once at
//!             start) gives each forward stretch the room each side to its lane's two
//!             lines, less half the car (corridor.half_width, vehicle.yaml's) and
//!             corridor.margin; e_y is costed only outside it. No lane there, or
//!             backwards: the ±tube. The status gains corridor_left_m, corridor_right_m.
//!
//! Calm       always on (config/mpc_lag_rs.yaml): mpc_lag.reference smooth, the path
//!             smoothed over +-mpc_lag.smooth_window m (2.0) before the MPC follows it, so
//!             a lattice's small steps don't steer; mpc_lag.lateral_jerk (0.03), a cost on
//!             the sideways jerk along the plan.
//!
//! Barriers   always on: each thing heard is a keep-out circle (its width, the car's
//!             barriers.body_radius and barriers.margin) the plan may only creep up to,
//!             and a stop asked while there is still room. Forward stretches only. The
//!             status gains barrier_m, barrier_slack_m2, barrier_stop.
//!
//! navigation.launch.py tracker:=mpc_lag_rs starts it in mppi_lag's place. Everything
//! after cmd_vel_nav is unchanged. The maths is the `mpc-lag` crate (`Geared`); the map
//! correction and Nav2's goal and progress checks are `mppi-lag`'s (aav_mppi_lag); this
//! file only moves messages.

use std::{
    f64::consts::PI,
    sync::Arc,
    time::{Duration, Instant},
};

use anyhow::{bail, Context as _, Result};
use car_model::ActuatorConfig;
use ego_core::stop_law::{StopCurve, INPUT_DELAY};
use futures::channel::oneshot;
use mpc_lag::{
    wrap, Command as MpcCommand, CuspRules, Direction, Frame, Geared, Keep, Lanes, Limits, MpcLag,
    Observed, Reference, Rules, Settings,
};
use mppi_lag::follower::{GoalCheck, ProgressCheck};
use mppi_lag::map_correction::{into_map, into_odom, Correction};
use mppi_lag::{MapCorrection, Pose, SlewLimits, Trajectory, TrajectoryPoint};
use rclrs::*;
use ros_env::aav_interfaces::msg::{Things as ThingsMsg, Trajectory as TrajectoryMsg};
use ros_env::ackermann_msgs::msg::{AckermannDrive, AckermannDriveStamped};
use ros_env::builtin_interfaces::msg::Time;
use ros_env::diagnostic_msgs::msg::{DiagnosticStatus, KeyValue};
use ros_env::geometry_msgs::msg::{Quaternion, Twist, TwistStamped, Vector3};
use ros_env::nav2_msgs::action::{FollowPath, FollowPath_Feedback, FollowPath_Result};
use ros_env::nav_msgs::msg::{Odometry, Path as PathMsg};
use ros_env::std_msgs::msg::{Bool, Header};
use ros_env::tf2_msgs::msg::TFMessage;
use ros_env::visualization_msgs::msg::Marker;
use spine_core::speed_loop::SpeedLoopProfile;

/// The name on the status topic and in the launch's `tracker:=`.
const TRACKER: &str = "mpc_lag_rs";

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node(TRACKER)?;

    let (config, _params) = Config::declare(&node)?;
    let mpc = MpcLag::new(config.limits, config.car, config.settings)
        .map_err(|e| anyhow::anyhow!("mpc_lag: {e}"))?;
    let mut mpc = Geared::new(mpc, config.max_reverse_speed, CuspRules::default());
    let calm = &config.settings;
    log_info!(
        node.logger(),
        "the line {:?}; the sideways jerk's weight {}; the steering's deadband {} rad; \
         barriers from {}",
        calm.reference,
        calm.lateral_jerk,
        config.car.steer_deadband,
        config.barriers.as_ref().map_or("nothing".to_string(), |b| {
            format!("'{}' and '{}'", b.topic, b.things_topic)
        })
    );
    // The corridor (corridor.lane_map set): the lane map's lines, read once.
    if let Some((file, keep)) = config.corridor.as_ref() {
        let lanes = Lanes::load(file, *keep)
            .map_err(|e| anyhow::anyhow!("corridor.lane_map {file}: {e}"))?;
        log_info!(
            node.logger(),
            "the corridor: {} roads from {file}; {} m kept from each line (half the car {} m, \
             margin {} m); elsewhere the ±{} m tube",
            lanes.roads(),
            keep.half_width + keep.margin,
            keep.half_width,
            keep.margin,
            config.settings.tube
        );
        mpc.set_lanes(Some(lanes));
    }

    // Latched: true while a path runs, so ego's lead doesn't cancel the lags twice.
    let lag_pub = node.create_publisher::<Bool>(
        config
            .lag_aware_topic
            .as_str()
            .keep_last(1)
            .reliable()
            .transient_local(),
    )?;
    lag_pub.publish(Bool { data: false })?;
    let lag_pub_at_exit = lag_pub.clone();

    log_info!(
        node.logger(),
        "the lag-aware MPC (Rust) follows Nav2's paths at {} Hz, up to {} m/s; {} ticks \
         ahead; dead time {:?} ticks; done within {} m and {} rad; {}",
        config.rate_hz,
        config.settings.cruise,
        config.settings.horizon,
        mpc.mpc().dead_ticks(),
        config.xy_goal_tolerance,
        config.yaw_goal_tolerance,
        if config.max_reverse_speed > 0.0 {
            format!("backwards up to {} m/s", config.max_reverse_speed)
        } else {
            "forward only".to_string()
        }
    );
    let core = Core {
        lag_pub,
        lag_on: false,
        cmd: node.create_publisher(config.cmd_topic.as_str())?,
        car: if config.car_topic.is_empty() {
            None
        } else {
            Some(node.create_publisher(config.car_topic.as_str())?)
        },
        status: node.create_publisher(config.status_topic.as_str())?,
        clock: node.get_clock(),
        logger: node.logger().clone(),
        goal: GoalCheck::new(config.xy_goal_tolerance, config.yaw_goal_tolerance),
        progress: ProgressCheck::new(
            config.progress_radius,
            config.progress_angle,
            config.progress_time,
        ),
        mpc,
        steer: 0.0,
        odom: None,
        map_to_odom: None,
        correction: MapCorrection::new(config.map_correction),
        corrected: None,
        things: Vec::new(),
        seen: Vec::new(),
        trajectory: None,
        tracking: false,
        accel: 0.0,
        job: None,
        next_id: 0,
        last_tick: None,
        missed: 0,
        loop_max: 0.0,
        config: config.clone(),
    };

    let worker = node.create_worker(core);
    let _odom = worker
        .create_subscription(config.odom_topic.as_str(), |s: &mut Core, msg: Odometry| {
            s.on_odom(&msg)
        })?;
    let _tf = worker.create_subscription("/tf", |s: &mut Core, msg: TFMessage| s.on_tf(&msg))?;
    // The round things to keep off: the ghost's markers (barriers.topic) and what the
    // lidar sees (barriers.things_topic); an empty name reads nothing.
    let barriers = config.barriers.as_ref();
    let _markers = match barriers.filter(|b| !b.topic.is_empty()) {
        Some(b) => Some(
            worker.create_subscription(b.topic.as_str(), |s: &mut Core, msg: Marker| {
                s.on_marker(&msg)
            })?,
        ),
        None => None,
    };
    let _seen = match barriers.filter(|b| !b.things_topic.is_empty()) {
        Some(b) => Some(
            worker
                .create_subscription(b.things_topic.as_str(), |s: &mut Core, msg: ThingsMsg| {
                    s.on_things(&msg)
                })?,
        ),
        None => None,
    };
    // The trajectory's speed (step 3; navigation.launch.py names the topic only with
    // reference:=trajectory).
    let _trajectory = if config.trajectory_topic.is_empty() {
        None
    } else {
        Some(worker.create_subscription(
            config.trajectory_topic.as_str(),
            |s: &mut Core, msg: TrajectoryMsg| s.on_trajectory(&msg),
        )?)
    };
    let period = Duration::from_secs_f64(1.0 / config.rate_hz);
    let _tick = worker.create_timer_repeating(period.node_time(), |s: &mut Core| s.tick())?;

    let goals = worker.clone();
    let _server = node.create_action_server::<FollowPath, _>(
        "follow_path",
        move |requested: RequestedGoal<FollowPath>| {
            let worker = goals.clone();
            async move {
                let goal = requested.accept().execute();
                let path = goal.goal().path.clone();
                let feedback = goal.feedback_publisher();
                let (done, finished) = oneshot::channel();
                let id = worker
                    .run(move |s: &mut Core| s.start(&path, done, feedback))
                    .await
                    .unwrap_or(u64::MAX);
                let result = |code: u16| FollowPath_Result {
                    error_code: code,
                    ..Default::default()
                };
                match goal.until_cancel_requested(finished).await {
                    Ok(Ok(Finish::Succeeded)) => {
                        goal.succeeded_with(result(FollowPath_Result::NONE))
                    }
                    Ok(Ok(Finish::Aborted(code))) => goal.aborted_with(result(code)),
                    // Replaced by a newer path, or the node is going away.
                    Ok(Err(_)) => goal.aborted_with(result(FollowPath_Result::NONE)),
                    Err(_) => {
                        let _ = worker.run(move |s: &mut Core| s.cancel(id)).await;
                        goal.begin_cancelling()
                            .cancelled_with(result(FollowPath_Result::NONE))
                    }
                }
            }
        },
    )?;

    // Ctrl-C, or launch stopping us: stop spinning, and exit cleanly.
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    // Going away: no lag-aware driver any more.
    lag_pub_at_exit.publish(Bool { data: false })?;
    Ok(())
}

/// How a path ended, sent from the tick to the action's task.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Finish {
    Succeeded,
    Aborted(u16),
}

/// One FollowPath goal.
/// A round thing to keep off, as its marker said it.
struct Thing {
    key: (String, i32),
    /// It stands in the map (moved into odom by the held map -> odom) or in odom.
    in_map: bool,
    x: f64,
    y: f64,
    /// m across.
    width: f64,
}

struct Job {
    id: u64,
    done: oneshot::Sender<Finish>,
    feedback: FeedbackPublisher<FollowPath>,
    started: f64,
    /// The path came in map: it moves as the held map -> odom moves.
    in_map: bool,
}

/// The worker's payload: the tracker, what it has heard, and what it publishes with.
struct Core {
    config: Config,
    /// `/drivers/nav/lag_aware`, and what it last said.
    lag_pub: Publisher<Bool>,
    lag_on: bool,
    cmd: Publisher<TwistStamped>,
    /// The car command beside each twist (`car_topic`), or none.
    car: Option<Publisher<AckermannDriveStamped>>,
    status: Publisher<DiagnosticStatus>,
    clock: Clock,
    logger: Logger,
    goal: GoalCheck,
    progress: ProgressCheck,
    /// The MPC, forward and back.
    mpc: Geared,
    /// rad: the last steering sent.
    steer: f64,
    /// (pose, speed, when) from odometry.
    odom: Option<(Pose, f64, f64)>,
    /// map -> odom: odom's pose in map, and when.
    map_to_odom: Option<(Pose, f64)>,
    /// The held map -> odom (TODO 186), slewed toward `map_to_odom`.
    correction: MapCorrection,
    /// When the held map -> odom last moved on (this node's clock).
    corrected: Option<f64>,
    /// The round things heard on barriers.topic: (namespace, id), the frame, x, y, m across.
    things: Vec<Thing>,
    /// The things the lidar sees now (barriers.things_topic), each as a round thing: the
    /// latest list replaces the last.
    seen: Vec<Thing>,
    /// The trajectory in its own frame (map), its frame, and when it arrived.
    trajectory: Option<(Trajectory, String, f64)>,
    /// The last tick tracked a fresh trajectory's speed (the status's `trajectory`).
    tracking: bool,
    /// m/s²: the trajectory's acceleration at the car's foot, for the car command (0
    /// when not tracking one).
    accel: f64,
    job: Option<Job>,
    next_id: u64,
    last_tick: Option<f64>,
    missed: u64,
    loop_max: f64,
}

fn yaw_of(q: &Quaternion) -> f64 {
    (2.0 * (q.w * q.z + q.x * q.y)).atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z))
}

fn seconds(t: &Time) -> f64 {
    f64::from(t.sec) + f64::from(t.nanosec) * 1e-9
}

impl Core {
    /// Say on `lag_aware` whether a path is running (only when it changes).
    fn set_lag_aware(&mut self, on: bool) {
        if on != self.lag_on {
            self.lag_on = on;
            if let Err(e) = self.lag_pub.publish(Bool { data: on }) {
                log_error!(&self.logger, "lag_aware: {e}");
            }
        }
    }

    fn now(&self) -> f64 {
        self.clock.now().nsec as f64 * 1e-9
    }

    fn stamp(&self) -> Time {
        self.clock.now().to_ros_msg().unwrap_or_default()
    }

    fn on_odom(&mut self, msg: &Odometry) {
        let p = &msg.pose.pose;
        let pose = Pose::new(p.position.x, p.position.y, yaw_of(&p.orientation));
        let speed = msg.twist.twist.linear.x;
        if [pose.x, pose.y, pose.yaw, speed]
            .iter()
            .all(|v| v.is_finite())
        {
            self.odom = Some((pose, speed, self.now()));
        }
    }

    /// A marker on barriers.topic: a thing placed, moved or taken away.
    fn on_marker(&mut self, msg: &Marker) {
        let key = (msg.ns.clone(), msg.id);
        self.things.retain(|t| t.key != key);
        if msg.action == Marker::DELETEALL {
            self.things.clear();
        }
        // ADD is MODIFY too (both 0).
        if msg.action != Marker::ADD {
            return;
        }
        let frame = msg.header.frame_id.trim_start_matches('/');
        let in_map = frame == self.config.map_frame;
        let (p, width) = (&msg.pose.position, msg.scale.x.max(msg.scale.y));
        if !(in_map || frame == self.config.odom_frame)
            || !(p.x.is_finite() && p.y.is_finite() && width.is_finite() && width > 0.0)
        {
            log_warn!(
                &self.logger,
                "a thing in frame '{frame}', {width} m across: not kept (only {} or {})",
                self.config.map_frame,
                self.config.odom_frame
            );
            return;
        }
        self.things.push(Thing {
            key,
            in_map,
            x: p.x,
            y: p.y,
            width,
        });
    }

    /// The things the lidar sees (aav_interfaces/Things): each a round thing, as wide as
    /// its box is long or wide. A list in another frame than map or odom is not kept.
    fn on_things(&mut self, msg: &ThingsMsg) {
        let frame = msg.header.frame_id.trim_start_matches('/');
        let in_map = frame == self.config.map_frame;
        if !(in_map || frame == self.config.odom_frame) {
            log_warn!(
                self.logger.throttle(Duration::from_secs(5)),
                "things in frame '{frame}': not kept (only {} or {})",
                self.config.map_frame,
                self.config.odom_frame
            );
            self.seen.clear();
            return;
        }
        self.seen = msg
            .things
            .iter()
            .filter_map(|t| {
                let (x, y) = (f64::from(t.x), f64::from(t.y));
                let width = f64::from(t.length.max(t.width));
                (x.is_finite() && y.is_finite() && width.is_finite() && width > 0.0).then(|| {
                    Thing {
                        key: ("things".to_string(), i32::try_from(t.id).unwrap_or(-1)),
                        in_map,
                        x,
                        y,
                        width,
                    }
                })
            })
            .collect();
    }

    /// The things in odom now, each with the car's own radius and the margin: for the MPC.
    /// The ghost's, and the nearest `barriers.things_max` of what the lidar sees.
    fn fence(&mut self) {
        let Some(b) = self.config.barriers.as_ref() else {
            return;
        };
        let held = self
            .correction
            .held()
            .or(self.map_to_odom.map(|(pose, _)| pose));
        let car = self.odom.map(|(pose, _, _)| pose);
        let mut near: Vec<&Thing> = self.seen.iter().collect();
        if let Some(car) = car {
            near.sort_by(|a, b| {
                let gap = |t: &Thing| (t.x - car.x).hypot(t.y - car.y) - t.width / 2.0;
                gap(a).total_cmp(&gap(b))
            });
        }
        near.truncate(b.things_max);
        let things: Vec<(f64, f64, f64)> = self
            .things
            .iter()
            .chain(near)
            .filter_map(|t| {
                let radius = t.width / 2.0 + b.body_radius + b.margin;
                if !t.in_map {
                    return Some((t.x, t.y, radius));
                }
                // No map -> odom yet: a thing of the map can't be placed.
                let p = into_odom(&Pose::new(t.x, t.y, 0.0), &held?);
                Some((p.x, p.y, radius))
            })
            .collect();
        self.mpc.set_things(b.rules, &things);
    }

    /// The trajectory: keep it as it came; `None` if empty or not one (arrays of
    /// different lengths, a number that isn't).
    fn on_trajectory(&mut self, msg: &TrajectoryMsg) {
        let n = msg.x.len();
        let same = [&msg.y, &msg.speed, &msg.accel, &msg.time]
            .iter()
            .all(|a| a.len() == n);
        let points = (0..n).map(|i| TrajectoryPoint {
            x: f64::from(msg.x[i]),
            y: f64::from(msg.y[i]),
            speed: f64::from(msg.speed[i]),
            accel: f64::from(msg.accel[i]),
            time: f64::from(msg.time[i]),
        });
        let frame = msg.header.frame_id.trim_start_matches('/').to_string();
        self.trajectory = if same {
            Trajectory::new(points).map(|t| (t, frame, self.now()))
        } else {
            None
        };
    }

    /// The speed to plan for along the horizon from a fresh trajectory, and its accel at
    /// the car's foot; `None`: no fresh one, or the car can't be put in its frame.
    fn speed_reference(&self, now: f64) -> Option<(Vec<f64>, f64)> {
        let (trajectory, frame, heard) = self.trajectory.as_ref()?;
        if now - heard > self.config.road_ahead_timeout {
            return None;
        }
        let (car, _, _) = self.odom?;
        let car = if frame.is_empty() || *frame == self.config.odom_frame {
            car
        } else if *frame == self.config.map_frame {
            // The held map -> odom while a map path runs (the path moves with it), else
            // the newest; none or stale: can't be placed.
            let (newest, stamp) = self.map_to_odom?;
            if now - stamp > self.config.transform_tolerance + 1.0 {
                return None;
            }
            let in_map = self.job.as_ref().is_some_and(|j| j.in_map);
            let held = self.correction.held().filter(|_| in_map);
            into_map(&car, &held.unwrap_or(newest))
        } else {
            log_warn!(
                self.logger.throttle(Duration::from_secs(5)),
                "the trajectory is in {frame}, not {} or {}: ignored",
                self.config.map_frame,
                self.config.odom_frame
            );
            return None;
        };
        let foot = trajectory.foot(car.x, car.y);
        let s = &self.config.settings;
        // The MPC's model has the lags in it: the speed planned, no lead.
        let reference = trajectory.reference(foot.time, s.period, s.horizon, 0.0);
        Some((reference.speeds, foot.accel))
    }

    /// Hand the MPC this tick's speed reference (or none), and say when tracking starts
    /// or stops.
    fn track_trajectory(&mut self, now: f64) {
        if self.config.trajectory_topic.is_empty() {
            return;
        }
        let found = self.speed_reference(now);
        let tracking = found.is_some();
        if tracking != self.tracking {
            if tracking {
                log_info!(&self.logger, "tracking the trajectory's speed");
            } else {
                log_warn!(
                    &self.logger,
                    "no fresh trajectory on {}: the cruise ({} m/s) as the speed reference",
                    self.config.trajectory_topic,
                    self.config.settings.cruise
                );
            }
            self.tracking = tracking;
        }
        let (reference, accel) = found.map_or((None, 0.0), |(r, a)| (Some(r), a));
        // Forward stretches only (`Geared`): backwards, no acceleration either.
        self.accel = if self.mpc.direction() == Direction::Forward {
            accel
        } else {
            0.0
        };
        self.mpc.set_speed_reference(reference);
    }

    fn on_tf(&mut self, msg: &TFMessage) {
        let odom = self.config.odom_frame.as_str();
        for t in &msg.transforms {
            if t.header.frame_id.trim_start_matches('/') == self.config.map_frame
                && t.child_frame_id.trim_start_matches('/') == odom
            {
                let r = &t.transform;
                let pose = Pose::new(r.translation.x, r.translation.y, yaw_of(&r.rotation));
                self.map_to_odom = Some((pose, seconds(&t.header.stamp)));
            }
        }
    }

    /// A new FollowPath goal: its path into odom, then follow it. Returns the job's id.
    fn start(
        &mut self,
        msg: &PathMsg,
        done: oneshot::Sender<Finish>,
        feedback: FeedbackPublisher<FollowPath>,
    ) -> u64 {
        let id = self.next_id;
        self.next_id += 1;
        let in_map = match self.path_in_odom(msg).and_then(|(poses, in_map)| {
            self.mpc
                .follow(&poses)
                .map(|()| in_map)
                .map_err(|e| (FollowPath_Result::INVALID_PATH, e.to_string()))
        }) {
            Ok(in_map) => in_map,
            Err((code, why)) => {
                log_warn!(&self.logger, "FollowPath refused: {why}");
                let _ = done.send(Finish::Aborted(code));
                return id;
            }
        };
        if let Some(old) = self.job.take() {
            // The planner replanned: the newest path carries on, with no stop between.
            drop(old.done);
        } else {
            self.goal.reset();
            self.progress.reset();
            self.missed = 0;
            self.loop_max = 0.0;
            self.last_tick = None;
            // The car was held since the last path: start the estimate from it as measured.
            self.mpc.forget();
        }
        self.corrected = Some(self.now());
        self.set_lag_aware(true);
        self.job = Some(Job {
            id,
            done,
            feedback,
            started: self.now(),
            in_map,
        });
        id
    }

    /// The goal's poses in odom, and whether they came in map. A map path comes by the held
    /// map -> odom while one runs (none: the newest, which is then held).
    fn path_in_odom(&mut self, msg: &PathMsg) -> Result<(Vec<mpc_lag::Pose>, bool), (u16, String)> {
        let mut poses: Vec<Pose> = msg
            .poses
            .iter()
            .map(|s| {
                let p = &s.pose;
                Pose::new(p.position.x, p.position.y, yaw_of(&p.orientation))
            })
            .collect();
        let frame = msg.header.frame_id.trim_start_matches('/');
        let in_map = !frame.is_empty() && frame != self.config.odom_frame;
        if in_map {
            if frame != self.config.map_frame {
                return Err((
                    FollowPath_Result::TF_ERROR,
                    format!(
                        "a path in {frame}: only {} or {}",
                        self.config.map_frame, self.config.odom_frame
                    ),
                ));
            }
            let Some((odom_in_map, stamp)) = self.map_to_odom else {
                return Err((FollowPath_Result::TF_ERROR, "no map -> odom yet".into()));
            };
            let age = self.now() - stamp;
            if age > self.config.transform_tolerance + 1.0 {
                return Err((
                    FollowPath_Result::TF_ERROR,
                    format!("map -> odom is {age:.1} s old"),
                ));
            }
            let driving = self.job.as_ref().is_some_and(|j| j.in_map);
            let frame = self.correction.for_new_path(odom_in_map, driving);
            poses = poses.iter().map(|p| into_odom(p, &frame)).collect();
            self.set_lanes_frame(Some(frame));
        } else {
            // A path in odom: the lane map's through the held map -> odom, if any.
            let held = self
                .correction
                .held()
                .or(self.map_to_odom.map(|(pose, _)| pose));
            self.set_lanes_frame(held);
        }
        Ok((poses.iter().map(|p| (p.x, p.y, p.yaw)).collect(), in_map))
    }

    /// Where odom is in the map, for the corridor of the path about to be followed.
    fn set_lanes_frame(&mut self, odom_in_map: Option<Pose>) {
        self.mpc.set_frame(odom_in_map.map(|p| Frame {
            x: p.x,
            y: p.y,
            yaw: p.yaw,
        }));
    }

    fn cancel(&mut self, id: u64) {
        if self.job.as_ref().is_some_and(|j| j.id == id) {
            self.job = None;
            self.publish(0.0, 0.0, 0.0);
            self.set_lag_aware(false);
        }
    }

    fn finish(&mut self, finish: Finish, why: &str) {
        self.publish(0.0, 0.0, 0.0);
        self.set_lag_aware(false);
        if let Some(job) = self.job.take() {
            if finish != Finish::Succeeded {
                log_warn!(&self.logger, "FollowPath failed: {why}");
            }
            let _ = job.done.send(finish);
        }
    }

    fn tick(&mut self) {
        let started = Instant::now();
        let now = self.now();
        let period = 1.0 / self.config.rate_hz;
        let Some(job) = self.job.as_ref() else {
            return;
        };
        if let Some(last) = self.last_tick {
            let late = ((now - last) / period).round() as i64 - 1;
            self.missed += late.max(0) as u64;
        }
        self.last_tick = Some(now);
        let odom = self
            .odom
            .filter(|(_, _, when)| now - when <= self.config.odom_timeout);
        let Some((pose, speed, _)) = odom else {
            if self.odom.is_none() && now - job.started <= self.config.odom_timeout {
                return; // a goal can arrive before the first odometry
            }
            let why = format!("no odometry on {}", self.config.odom_topic);
            return self.finish(Finish::Aborted(FollowPath_Result::UNKNOWN), &why);
        };
        self.correct(now);
        if self.mpc.advance(pose.x, pose.y, speed, now) {
            // At a cusp: the next stretch, the other way, from a stop.
            self.progress.reset();
            log_info!(
                &self.logger,
                "at a cusp: now {}",
                match self.mpc.direction() {
                    Direction::Forward => "forward",
                    Direction::Backward => "backwards",
                }
            );
        }
        let Some((gx, gy, gyaw)) = self.mpc.goal() else {
            return;
        };
        // Only on the last stretch: a three-point turn may pass near its own goal.
        if self.mpc.on_last() && self.goal.done(&pose, &Pose::new(gx, gy, gyaw)) {
            return self.finish(Finish::Succeeded, "at the goal");
        }
        if self.progress.stuck(&pose, now) {
            let why = format!(
                "moved under {} m in {} s",
                self.config.progress_radius, self.config.progress_time
            );
            return self.finish(
                Finish::Aborted(FollowPath_Result::FAILED_TO_MAKE_PROGRESS),
                &why,
            );
        }
        let seen = Observed {
            x: pose.x,
            y: pose.y,
            yaw: pose.yaw,
            v: speed,
            steer: self.steer,
        };
        self.fence();
        self.track_trajectory(now);
        let cmd = match self.mpc.step(&seen, period) {
            Ok(cmd) => cmd,
            Err(e) => {
                let why = format!("the plan: {e}");
                return self.finish(Finish::Aborted(FollowPath_Result::UNKNOWN), &why);
            }
        };
        self.steer = cmd.steer;
        self.publish(
            cmd.speed,
            cmd.speed * cmd.steer.tan() / self.config.limits.wheelbase,
            self.accel,
        );
        let left = self.mpc.left(pose.x, pose.y);
        if let Some(job) = self.job.as_ref() {
            let _ = job.feedback.publish(FollowPath_Feedback {
                distance_to_goal: left.max(0.0) as f32,
                speed: speed as f32,
            });
        }
        let loop_ms = started.elapsed().as_secs_f64() * 1000.0;
        self.loop_max = self.loop_max.max(loop_ms);
        self.report(loop_ms, &pose, left, &cmd);
    }

    /// Move the held map -> odom toward the newest (fresh only), and the running map path
    /// with it (TODO 186). A snap (a relocalisation) is logged.
    fn correct(&mut self, now: f64) {
        let in_map = self.job.as_ref().is_some_and(|j| j.in_map);
        let since = self.corrected.replace(now);
        let (Some((newest, stamp)), Some((car, _, _))) = (self.map_to_odom, self.odom) else {
            return;
        };
        if !in_map || now - stamp > self.config.transform_tolerance + 1.0 {
            return;
        }
        let dt = since.map_or(1.0 / self.config.rate_hz, |t| now - t);
        let Some((correction, shift)) = self.correction.update(newest, &car, dt) else {
            return;
        };
        if let Correction::Snapped { distance, angle } = correction {
            log_warn!(
                &self.logger,
                "map -> odom moved {distance:.2} m and {:.1} degrees at the car: a \
                 relocalisation, taken at once",
                angle.to_degrees()
            );
        }
        self.mpc.move_path(|x, y, yaw| {
            let p = shift.apply(&Pose::new(x, y, yaw));
            (p.x, p.y, p.yaw)
        });
    }

    /// The twist, and beside it (car_topic) the car command with the same stamp and the
    /// MPC's steering angle (the last, through a stop), and `accel` (m/s², the
    /// trajectory's at the foot while tracking one; else 0).
    fn publish(&self, v: f64, w: f64, accel: f64) {
        let header = Header {
            stamp: self.stamp(),
            frame_id: "base_link".into(),
        };
        if let Some(car) = &self.car {
            let msg = AckermannDriveStamped {
                header: header.clone(),
                drive: AckermannDrive {
                    speed: v as f32,
                    steering_angle: self.steer as f32,
                    acceleration: accel as f32,
                    ..Default::default()
                },
            };
            if let Err(e) = car.publish(msg) {
                log_error!(&self.logger, "car command: {e}");
            }
        }
        let msg = TwistStamped {
            header,
            twist: Twist {
                linear: Vector3 {
                    x: v,
                    y: 0.0,
                    z: 0.0,
                },
                angular: Vector3 {
                    x: 0.0,
                    y: 0.0,
                    z: w,
                },
            },
        };
        if let Err(e) = self.cmd.publish(msg) {
            log_error!(&self.logger, "cmd_vel_nav: {e}");
        }
    }

    /// m: how far the held map -> odom puts the car from where the newest puts it (0 with
    /// the correction off, or before both are known).
    fn map_gap(&self) -> f64 {
        let (Some(held), Some((newest, _)), Some((car, _, _))) =
            (self.correction.held(), self.map_to_odom, self.odom)
        else {
            return 0.0;
        };
        into_map(&car, &held).distance(&into_map(&car, &newest))
    }

    fn report(&self, loop_ms: f64, pose: &Pose, left: f64, cmd: &MpcCommand) {
        let period_ms = 1000.0 / self.config.rate_hz;
        let r = &cmd.report;
        // The foot is on the stretch as the MPC sees it: mirrored backwards.
        let backward = self.mpc.direction() == Direction::Backward;
        let yaw = if backward { pose.yaw + PI } else { pose.yaw };
        let (cross, heading) = r
            .foot
            .map_or((0.0, 0.0), |f| (f.cross, wrap(yaw - f.heading)));
        let values = [
            ("tracker", TRACKER.to_string()),
            ("loop_ms", format!("{loop_ms:.3}")),
            ("loop_ms_max", format!("{:.3}", self.loop_max)),
            ("missed_ticks", self.missed.to_string()),
            ("cross_track_m", format!("{cross:.3}")),
            ("heading_error_rad", format!("{heading:.4}")),
            ("steer_rad", format!("{:.4}", cmd.steer)),
            ("speed_mps", format!("{:.3}", cmd.speed)),
            ("left_m", format!("{left:.2}")),
            ("solve_ms", format!("{:.4}", r.solve_ms)),
            ("iterations", r.iterations.to_string()),
            ("solved", u8::from(r.solved).to_string()),
            ("wheels_est_rad", format!("{:.4}", r.wheels_est)),
            ("speed_limit_mps", format!("{:.4}", r.speed_limit)),
            ("feed_forward_rad", format!("{:.4}", r.feed_forward)),
            ("map_gap_m", format!("{:.3}", self.map_gap())),
            ("backwards", u8::from(backward).to_string()),
            ("trajectory", self.tracking.to_string()),
            // The barriers: m to the nearest thing's keep-out edge (nan: none), the rule
            // broken in the plan (m²), and whether the stop rule asked a stop.
            ("barrier_m", format!("{:.3}", r.barrier.unwrap_or(f64::NAN))),
            ("barrier_slack_m2", format!("{:.4}", r.barrier_slack)),
            ("barrier_stop", u8::from(r.barrier_stop).to_string()),
            // The corridor: m each side the car may be off the plan here (nan: none, or
            // no lane known here: the ±tube).
            (
                "corridor_left_m",
                format!("{:.3}", r.room.map_or(f64::NAN, |room| room.left)),
            ),
            (
                "corridor_right_m",
                format!("{:.3}", r.room.map_or(f64::NAN, |room| room.right)),
            ),
        ];
        let msg = DiagnosticStatus {
            level: if loop_ms > period_ms {
                DiagnosticStatus::WARN
            } else {
                DiagnosticStatus::OK
            },
            name: "track".into(),
            message: TRACKER.into(),
            hardware_id: "aav_mpc_lag".into(),
            values: values
                .into_iter()
                .map(|(key, value)| KeyValue {
                    key: key.into(),
                    value,
                })
                .collect(),
        };
        let _ = self.status.publish(msg);
    }
}

/// Everything read from the parameters, once.
#[derive(Debug, Clone)]
struct Config {
    rate_hz: f64,
    odom_topic: String,
    odom_frame: String,
    map_frame: String,
    odom_timeout: f64,
    transform_tolerance: f64,
    cmd_topic: String,
    /// The car command's topic; '' = none.
    car_topic: String,
    /// The trajectory (aav_interfaces/Trajectory), its speed the reference; empty: not
    /// read (the cruise).
    trajectory_topic: String,
    /// s: a trajectory older than this is dropped (it comes at 10 Hz, with the road
    /// ahead; the name is mppi_lag's).
    road_ahead_timeout: f64,
    status_topic: String,
    lag_aware_topic: String,
    xy_goal_tolerance: f64,
    yaw_goal_tolerance: f64,
    progress_radius: f64,
    progress_angle: f64,
    progress_time: f64,
    limits: Limits,
    /// m/s backwards at most; 0: forward only (vehicle.yaml's, with reversing:=true).
    max_reverse_speed: f64,
    car: ActuatorConfig,
    settings: Settings,
    /// How fast the held map -> odom follows the newest (TODO 186).
    map_correction: SlewLimits,
    /// The barriers (barriers.topic set): `None`, the tracker as it always was.
    barriers: Option<Barriers>,
    /// The corridor (corridor.lane_map set): the lanes.yaml, and what is kept from its
    /// lines. `None`: the ±tube everywhere.
    corridor: Option<(String, Keep)>,
}

/// The barriers' settings (`mpc-lag`'s `barrier`).
#[derive(Debug, Clone)]
struct Barriers {
    /// Markers of the round things to keep off (the ghost's: /safety/ghost/marker); empty:
    /// none.
    topic: String,
    /// What the lidar sees (aav_interfaces/Things: /world/things); empty: none.
    things_topic: String,
    /// The most of those held at once, the nearest (each is rows of the QP).
    things_max: usize,
    rules: Rules,
    /// m from the body's point to its farthest corner.
    body_radius: f64,
    /// m kept clear beyond that.
    margin: f64,
}

/// The parameters' handles: rclrs undeclares a parameter when its handle drops.
struct Declared {
    _handles: Vec<Box<dyn std::any::Any>>,
}

struct Declarer<'a> {
    node: &'a Node,
    handles: Vec<Box<dyn std::any::Any>>,
}

impl Declarer<'_> {
    fn number(&mut self, name: &str, default: f64) -> Result<f64> {
        let p = self
            .node
            .declare_parameter(name)
            .default(default)
            .read_only()
            .with_context(|| format!("parameter {name} (a float)"))?;
        let value = p.get();
        self.handles.push(Box::new(p));
        if !value.is_finite() && !(name == "progress_angle" && value == f64::INFINITY) {
            bail!("{name}:={value}: not a number");
        }
        Ok(value)
    }

    fn count(&mut self, name: &str, default: usize) -> Result<usize> {
        let p = self
            .node
            .declare_parameter(name)
            .default(default as i64)
            .read_only()
            .with_context(|| format!("parameter {name} (an integer)"))?;
        let value: i64 = p.get();
        self.handles.push(Box::new(p));
        usize::try_from(value).with_context(|| format!("{name}:={value}: must be 0 or more"))
    }

    fn flag(&mut self, name: &str, default: bool) -> Result<bool> {
        let p = self
            .node
            .declare_parameter(name)
            .default(default)
            .read_only()
            .with_context(|| format!("parameter {name} (true or false)"))?;
        let value = p.get();
        self.handles.push(Box::new(p));
        Ok(value)
    }

    fn text(&mut self, name: &str, default: &str) -> Result<String> {
        let p = self
            .node
            .declare_parameter::<Arc<str>>(name)
            .default(default.into())
            .read_only()
            .with_context(|| format!("parameter {name} (text)"))?;
        let value = p.get().to_string();
        self.handles.push(Box::new(p));
        Ok(value)
    }

    fn numbers(&mut self, name: &str, default: &[f64]) -> Result<Vec<f64>> {
        let p = self
            .node
            .declare_parameter::<Arc<[f64]>>(name)
            .default(default.into())
            .read_only()
            .with_context(|| format!("parameter {name} (a list of floats)"))?;
        let value = p.get().to_vec();
        self.handles.push(Box::new(p));
        Ok(value)
    }
}

impl Config {
    fn declare(node: &Node) -> Result<(Self, Declared)> {
        let mut d = Declarer {
            node,
            handles: Vec::new(),
        };
        // vehicle.yaml's actuators (vehicle.mpc_lag_rs_params; dead times 0 while unset).
        let a = ActuatorConfig::default();
        let car = ActuatorConfig {
            max_accel: d.number("actuators.max_accel", a.max_accel)?,
            throttle_deadband: d.number("actuators.throttle_deadband", a.throttle_deadband)?,
            throttle_lag: d.number("actuators.throttle_lag", a.throttle_lag)?,
            max_brake: d.number("actuators.max_brake", a.max_brake)?,
            brake_lag: d.number("actuators.brake_lag", a.brake_lag)?,
            drag: d.number("actuators.drag", a.drag)?,
            steer_rate: d.number("actuators.steer_rate", a.steer_rate)?,
            steer_lag: d.number("actuators.steer_lag", a.steer_lag)?,
            steer_offset: d.number("actuators.steer_offset", a.steer_offset)?,
            steer_deadband: d.number("actuators.steer_deadband", a.steer_deadband)?,
            throttle_dead_time: d.number("actuators.throttle_dead_time", 0.0)?,
            brake_dead_time: d.number("actuators.brake_dead_time", 0.0)?,
            steer_dead_time: d.number("actuators.steer_dead_time", 0.0)?,
            ..a
        };
        let limits = Limits {
            wheelbase: d.number("wheelbase", 1.561)?,
            max_steer: d.number("max_steering_angle", 0.5)?,
            max_steer_rate: d.number("max_steering_rate", 0.6)?,
        };
        let rate_hz = d.number("rate_hz", 20.0)?;
        if rate_hz <= 0.0 {
            bail!("rate_hz:={rate_hz}: must be above 0");
        }
        // The plan's own gains: config/mpc_lag_rs.yaml (first the Python mpc_lag's).
        let s = Settings::default();
        let q = d.numbers("mpc_lag.q", &s.q)?;
        let q: [f64; 3] = q.as_slice().try_into().with_context(|| {
            format!("mpc_lag.q: three weights (e_y, e_theta, wheels), not {q:?}")
        })?;
        let loop_name = d.text("mpc_lag.speed_loop", s.speed_loop.name())?;
        let speed_loop: SpeedLoopProfile = loop_name
            .parse()
            .map_err(|e| anyhow::anyhow!("mpc_lag.speed_loop:={loop_name}: {e}"))?;
        // The line it follows: smooth over +-smooth_window m (the one MPC's default), or raw.
        let reference_name = d.text("mpc_lag.reference", s.reference.name())?;
        let window = d.number("mpc_lag.smooth_window", mpc_lag::smooth::WINDOW)?;
        let reference = Reference::from_name(&reference_name, window)
            .with_context(|| format!("mpc_lag.reference:={reference_name}: raw or smooth"))?;
        let settings = Settings {
            cruise: d.number("cruise_speed", s.cruise)?,
            accel: d.number("acceleration", s.accel)?,
            decel: d.number("deceleration", s.decel)?,
            max_brake: d.number("max_brake", s.max_brake)?,
            lateral_accel: d.number("lateral_accel", s.lateral_accel)?,
            period: 1.0 / rate_hz,
            horizon: d.count("mpc_lag.horizon", s.horizon)?,
            q,
            tube: d.number("mpc_lag.tube", s.tube)?,
            r: d.number("mpc_lag.r", s.r)?,
            r_rate: d.number("mpc_lag.r_rate", s.r_rate)?,
            q_speed: d.number("mpc_lag.q_speed", s.q_speed)?,
            r_speed: d.number("mpc_lag.r_speed", s.r_speed)?,
            lateral_jerk: d.number("mpc_lag.lateral_jerk", s.lateral_jerk)?,
            reference,
            w_slack: d.number("mpc_lag.w_slack", s.w_slack)?,
            terminal: d.number("mpc_lag.terminal", s.terminal)?,
            latency: d.number("mpc_lag.latency", s.latency)?,
            speed_loop,
            substeps: d.count("mpc_lag.substeps", s.substeps)?,
            max_iter: d.count("mpc_lag.max_iter", s.max_iter)?,
            rho: d.number("mpc_lag.rho", s.rho)?,
            sqp: d.count("mpc_lag.sqp", s.sqp)?,
        };
        if !d.flag("stamped", true)? {
            bail!("stamped:=false: this node sends TwistStamped only (nav2.yaml's enable_stamped_cmd_vel)");
        }
        // `map_correction` (the launch file's switch, never in the yaml: a node's own file
        // wins over the launch's values) false: the old way, whatever the rates say.
        let m = SlewLimits::default();
        let slew = d.flag("map_correction", false)?;
        let speed = d.number("map_correction_speed", m.speed)?;
        let map_correction = SlewLimits {
            speed: if slew { speed } else { 0.0 },
            turn_rate: d.number("map_correction_turn_rate", m.turn_rate)?,
            snap_distance: d.number("map_correction_snap_distance", m.snap_distance)?,
            snap_angle: d.number("map_correction_snap_angle", m.snap_angle)?,
        };
        // The barriers: on; off only with both topics empty. The ghost's marker (empty unless
        // the launch's ghost:=true names it) and what the lidar sees (only with things:=true).
        let topic = d.text("barriers.topic", "")?;
        let things_topic = d.text("barriers.things_topic", "/world/things")?;
        let things_max = d.count("barriers.things_max", 8)?;
        let gamma = d.number("barriers.gamma", 0.05)?;
        let ahead = d.number("barriers.ahead", 0.8)?;
        let body_radius = d.number("barriers.body_radius", 1.12)?;
        let margin = d.number("barriers.margin", 0.2)?;
        let jerk = d.number("barriers.stop_jerk", 2.0)?;
        let barriers = if topic.is_empty() && things_topic.is_empty() {
            None
        } else {
            // The one stopping law, as ego builds it: this car's brake and speed loop.
            let stop = StopCurve::from_car_model(
                &car,
                settings.decel,
                jerk,
                INPUT_DELAY,
                Some(&speed_loop.config()),
            )
            .map_err(|e| anyhow::anyhow!("barriers: the stopping law: {e}"))?;
            let rules = Rules {
                gamma,
                ahead,
                ..Rules::new(stop)
            };
            if !(rules.valid() && body_radius > 0.0 && margin >= 0.0) {
                bail!("barriers: gamma in (0, 1], body_radius above 0, margin 0 or more");
            }
            Some(Barriers {
                topic,
                things_topic,
                things_max,
                rules,
                body_radius,
                margin,
            })
        };
        // The corridor: off unless corridor.lane_map is set (navigation.launch.py's
        // mpc_lag_corridor:=true sets it, and half_width from vehicle.yaml).
        let lane_map = d.text("corridor.lane_map", "")?;
        let keep = Keep {
            half_width: d.number("corridor.half_width", 0.0)?,
            margin: d.number("corridor.margin", 0.2)?,
        };
        let corridor = if lane_map.is_empty() {
            None
        } else {
            if !(keep.valid() && keep.half_width > 0.0) {
                bail!("corridor: half_width above 0 (half the car), margin 0 or more");
            }
            Some((lane_map, keep))
        };
        let config = Self {
            rate_hz,
            odom_topic: d.text("odom_topic", "/localization/odom/local")?,
            odom_frame: d.text("odom_frame", "odom")?,
            map_frame: d.text("map_frame", "map")?,
            odom_timeout: d.number("odom_timeout", 1.0)?,
            transform_tolerance: d.number("transform_tolerance", 0.5)?,
            cmd_topic: d.text("cmd_topic", "cmd_vel_nav")?,
            car_topic: d.text("car_topic", "")?,
            trajectory_topic: d.text("trajectory_topic", "/world/trajectory")?,
            road_ahead_timeout: d.number("road_ahead_timeout", 0.5)?,
            status_topic: d.text("status_topic", "/drivers/nav/track/status")?,
            lag_aware_topic: d.text("lag_aware_topic", "/drivers/nav/lag_aware")?,
            xy_goal_tolerance: d.number("xy_goal_tolerance", 1.0)?,
            yaw_goal_tolerance: d.number("yaw_goal_tolerance", 0.75)?,
            progress_radius: d.number("progress_radius", 0.5)?,
            progress_angle: d.number("progress_angle", 0.5)?,
            progress_time: d.number("progress_time", 10.0)?,
            limits,
            max_reverse_speed: d.number("max_reverse_speed", 0.0)?.max(0.0),
            car,
            settings,
            map_correction,
            barriers,
            corridor,
        };
        Ok((
            config,
            Declared {
                _handles: d.handles,
            },
        ))
    }
}
