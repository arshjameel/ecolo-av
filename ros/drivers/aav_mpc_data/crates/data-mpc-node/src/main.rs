//! mpc_data: the data-driven MPC (DeePC), in the follower's FollowPath place. A challenger
//! beside aav_mpc_lag, chosen only by navigation.launch.py tracker:=mpc_data.
//!
//! Outside the capstone's scope: Ben Woodhead's own research, toward his MASc thesis. Not a
//! team deliverable, and nothing in the stack turns it on.
//!
//! Action      follow_path                 nav2_msgs/action/FollowPath: the navigator's, a new
//!                                         goal each time the planner replans (the newest
//!                                         replaces the last without a stop)
//! Subscribes  localization/odom/local     nav_msgs/Odometry (odom_topic): the pose in odom
//!                                         and the speed
//!             /tf                         tf2_msgs/TFMessage: map -> odom. Held, and moved
//!                                         toward the newest at most map_correction_speed m/s
//!                                         and map_correction_turn_rate rad/s (TODO 186); each
//!                                         new map path comes into odom by the held one, and
//!                                         the running path moves with it
//! Publishes   cmd_vel_nav                 geometry_msgs/TwistStamped, at 1 / mpc_data.period
//!                                         while a path runs: (its set speed,
//!                                         v tan(steer) / wheelbase), to the velocity smoother
//!             drivers/nav/track/status    diagnostic_msgs/DiagnosticStatus, every tick: the
//!                                         keys aav_track's followers use, and the data's
//!                                         (mode, columns, excitation, slack)
//! Serves      nothing else; calls nothing. It doesn't say /drivers/nav/lag_aware: it has no
//!             model of the lags, so ego's lead stays on (the data sees the car with it).
//! Parameters  read once at start (config/mpc_data.yaml, and navigation.launch.py's
//!             vehicle.mpc_data_params: nav2.yaml, vehicle.yaml, ego.yaml): see the README.
//!
//! Forward only: vehicle.FORWARD_ONLY_TRACKERS refuses it with reversing:=true. When the
//! data stops being rich enough it stops the car (data-mpc's tracker says why), and warns.
//! The maths is the `data-mpc` crate; the map correction and Nav2's goal and progress
//! checks are `mppi-lag`'s (aav_mppi_lag); this file only moves messages.

use std::{
    sync::Arc,
    time::{Duration, Instant},
};

use anyhow::{bail, Context as _, Result};
use data_mpc::deepc::{Horizon, Weights};
use data_mpc::{Command as MpcCommand, DataMpc, Limits, Mode, Observed, Settings};
use futures::channel::oneshot;
use mpc_lag::Path;
use mppi_lag::follower::{GoalCheck, ProgressCheck};
use mppi_lag::map_correction::{into_map, into_odom, Correction};
use mppi_lag::{MapCorrection, Pose, SlewLimits};
use rclrs::*;
use ros_env::builtin_interfaces::msg::Time;
use ros_env::diagnostic_msgs::msg::{DiagnosticStatus, KeyValue};
use ros_env::geometry_msgs::msg::{Quaternion, Twist, TwistStamped, Vector3};
use ros_env::nav2_msgs::action::{FollowPath, FollowPath_Feedback, FollowPath_Result};
use ros_env::nav_msgs::msg::{Odometry, Path as PathMsg};
use ros_env::std_msgs::msg::Header;
use ros_env::tf2_msgs::msg::TFMessage;

/// The name on the status topic and in the launch's `tracker:=`.
const TRACKER: &str = "mpc_data";

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node(TRACKER)?;

    let (config, _params) = Config::declare(&node)?;
    let mpc = DataMpc::new(config.limits, config.settings)
        .map_err(|e| anyhow::anyhow!("mpc_data: {e}"))?;
    let s = &config.settings;
    log_info!(
        node.logger(),
        "the data-driven MPC (DeePC; research, off by default) follows paths every {} s, up \
         to {} m/s; {} samples back, {} ahead, {} kept; forward only",
        s.period,
        s.cruise,
        s.horizon.past,
        s.horizon.future,
        s.window
    );
    let core = Core {
        cmd: node.create_publisher(config.cmd_topic.as_str())?,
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
        odom: None,
        map_to_odom: None,
        correction: MapCorrection::new(config.map_correction),
        corrected: None,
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
    let period = Duration::from_secs_f64(config.settings.period);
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
    Ok(())
}

/// How a path ended, sent from the tick to the action's task.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Finish {
    Succeeded,
    Aborted(u16),
}

/// One FollowPath goal.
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
    cmd: Publisher<TwistStamped>,
    status: Publisher<DiagnosticStatus>,
    clock: Clock,
    logger: Logger,
    goal: GoalCheck,
    progress: ProgressCheck,
    mpc: DataMpc,
    /// (pose, speed, when) from odometry.
    odom: Option<(Pose, f64, f64)>,
    /// map -> odom: odom's pose in map, and when.
    map_to_odom: Option<(Pose, f64)>,
    /// The held map -> odom (TODO 186), slewed toward `map_to_odom`.
    correction: MapCorrection,
    /// When the held map -> odom last moved on (this node's clock).
    corrected: Option<f64>,
    job: Option<Job>,
    next_id: u64,
    last_tick: Option<f64>,
    /// Ticks late since the path came, by the node's clock.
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
        let made = self.path_in_odom(msg).and_then(|(poses, in_map)| {
            Path::new(&poses)
                .map(|path| (path, in_map))
                .map_err(|e| (FollowPath_Result::INVALID_PATH, e.to_string()))
        });
        let (path, in_map) = match made {
            Ok(made) => made,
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
            self.loop_max = 0.0;
            self.missed = 0;
            self.last_tick = None;
            // A new drive after a stand: a new stretch of data, the speed from the car.
            self.mpc.forget();
        }
        self.mpc.follow(path);
        self.corrected = Some(self.now());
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
    #[allow(clippy::type_complexity)]
    fn path_in_odom(
        &mut self,
        msg: &PathMsg,
    ) -> Result<(Vec<(f64, f64, f64)>, bool), (u16, String)> {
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
        }
        // A path that reverses can't be followed: forward only.
        let backwards = poses.windows(2).any(|w| {
            let (dx, dy) = (w[1].x - w[0].x, w[1].y - w[0].y);
            let length = dx.hypot(dy);
            length > 1e-3 && dx * w[0].yaw.cos() + dy * w[0].yaw.sin() < -0.5 * length
        });
        if backwards {
            return Err((
                FollowPath_Result::INVALID_PATH,
                "a path that reverses: mpc_data drives forward only".into(),
            ));
        }
        Ok((poses.iter().map(|p| (p.x, p.y, p.yaw)).collect(), in_map))
    }

    fn cancel(&mut self, id: u64) {
        if self.job.as_ref().is_some_and(|j| j.id == id) {
            self.job = None;
            self.publish(0.0, 0.0);
        }
    }

    fn finish(&mut self, finish: Finish, why: &str) {
        self.publish(0.0, 0.0);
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
        if self.job.is_none() {
            return;
        }
        let period = self.config.settings.period;
        if let Some(last) = self.last_tick {
            let late = ((now - last) / period).round() as i64 - 1;
            self.missed += late.max(0) as u64;
        }
        self.last_tick = Some(now);
        let Some(job) = self.job.as_ref() else {
            return;
        };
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
        let Some(left) = self.mpc.left(pose.x, pose.y) else {
            return;
        };
        let (gx, gy, gyaw) = self.goal_pose();
        if self.goal.done(&pose, &Pose::new(gx, gy, gyaw)) {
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
        };
        let cmd = match self.mpc.step(&seen) {
            Ok(cmd) => cmd,
            Err(e) => {
                let why = format!("the plan: {e}");
                return self.finish(Finish::Aborted(FollowPath_Result::UNKNOWN), &why);
            }
        };
        if cmd.report.fell_back {
            let e = cmd.report.excitation;
            log_warn!(
                &self.logger,
                "the data is not rich enough (rank check: {} windows for {} rows, ratio {:.1e} \
                 under {:.1e}): stopping the car, then learning again",
                e.columns,
                e.rows,
                e.ratio,
                self.config.settings.min_excitation
            );
        }
        self.publish(
            cmd.speed,
            cmd.speed * cmd.steer.tan() / self.config.limits.wheelbase,
        );
        if let Some(job) = self.job.as_ref() {
            let _ = job.feedback.publish(FollowPath_Feedback {
                distance_to_goal: left.max(0.0) as f32,
                speed: speed as f32,
            });
        }
        let loop_ms = started.elapsed().as_secs_f64() * 1000.0;
        self.loop_max = self.loop_max.max(loop_ms);
        self.report(loop_ms, left, &cmd);
    }

    /// The path's last pose, from the tracker's path.
    fn goal_pose(&self) -> (f64, f64, f64) {
        self.mpc.path().map_or((f64::NAN, f64::NAN, 0.0), |p| {
            let (x, y) = p.end();
            (x, y, p.goal_yaw())
        })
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
        let dt = since.map_or(self.config.settings.period, |t| now - t);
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

    fn publish(&self, v: f64, w: f64) {
        let msg = TwistStamped {
            header: Header {
                stamp: self.stamp(),
                frame_id: "base_link".into(),
            },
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

    /// m: how far the held map -> odom puts the car from where the newest puts it.
    fn map_gap(&self) -> f64 {
        let (Some(held), Some((newest, _)), Some((car, _, _))) =
            (self.correction.held(), self.map_to_odom, self.odom)
        else {
            return 0.0;
        };
        into_map(&car, &held).distance(&into_map(&car, &newest))
    }

    fn report(&self, loop_ms: f64, left: f64, cmd: &MpcCommand) {
        let period_ms = 1000.0 * self.config.settings.period;
        let r = &cmd.report;
        let values = [
            ("tracker", TRACKER.to_string()),
            ("loop_ms", format!("{loop_ms:.3}")),
            ("loop_ms_max", format!("{:.3}", self.loop_max)),
            ("missed_ticks", self.missed.to_string()),
            ("cross_track_m", format!("{:.3}", r.cross)),
            ("heading_error_rad", format!("{:.4}", r.heading)),
            ("steer_rad", format!("{:.4}", cmd.steer)),
            ("speed_mps", format!("{:.3}", cmd.speed)),
            ("left_m", format!("{left:.2}")),
            ("solve_ms", format!("{:.4}", r.solve_ms)),
            ("iterations", r.iterations.to_string()),
            ("solved", u8::from(r.solved).to_string()),
            ("speed_limit_mps", format!("{:.4}", r.speed_ref)),
            ("feed_forward_rad", format!("{:.4}", r.feed_forward)),
            ("map_gap_m", format!("{:.3}", self.map_gap())),
            ("backwards", "0".to_string()),
            // The data: what it is doing, how rich its inputs are, how well it fits.
            ("data_mode", r.mode.name().to_string()),
            ("data_samples", r.samples.to_string()),
            ("data_columns", r.excitation.columns.to_string()),
            ("data_excitation", format!("{:.3e}", r.excitation.ratio)),
            ("data_slack", format!("{:.4}", r.slack)),
            (
                "data_predicted_cross_m",
                format!("{:.3}", r.predicted_cross),
            ),
        ];
        let warn = loop_ms > period_ms || r.mode == Mode::Stopping;
        let msg = DiagnosticStatus {
            level: if warn {
                DiagnosticStatus::WARN
            } else {
                DiagnosticStatus::OK
            },
            name: "track".into(),
            message: TRACKER.into(),
            hardware_id: "aav_mpc_data".into(),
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
    odom_topic: String,
    odom_frame: String,
    map_frame: String,
    odom_timeout: f64,
    transform_tolerance: f64,
    cmd_topic: String,
    status_topic: String,
    xy_goal_tolerance: f64,
    yaw_goal_tolerance: f64,
    progress_radius: f64,
    progress_angle: f64,
    progress_time: f64,
    limits: Limits,
    settings: Settings,
    /// How fast the held map -> odom follows the newest (TODO 186).
    map_correction: SlewLimits,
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

    fn numbers<const N: usize>(&mut self, name: &str, default: [f64; N]) -> Result<[f64; N]> {
        let p = self
            .node
            .declare_parameter::<Arc<[f64]>>(name)
            .default(default.as_slice().into())
            .read_only()
            .with_context(|| format!("parameter {name} (a list of floats)"))?;
        let value = p.get().to_vec();
        self.handles.push(Box::new(p));
        value
            .as_slice()
            .try_into()
            .with_context(|| format!("{name}: {N} numbers, not {value:?}"))
    }
}

impl Config {
    fn declare(node: &Node) -> Result<(Self, Declared)> {
        let mut d = Declarer {
            node,
            handles: Vec::new(),
        };
        let limits = Limits {
            wheelbase: d.number("wheelbase", 1.561)?,
            max_steer: d.number("max_steering_angle", 0.5)?,
            max_steer_rate: d.number("max_steering_rate", 0.6)?,
        };
        // Its own settings: config/mpc_data.yaml (data-mpc's defaults otherwise).
        let s = Settings::default();
        let w = Weights::default();
        let weights = Weights {
            q: d.numbers("mpc_data.q", w.q)?,
            r: d.numbers("mpc_data.r", w.r)?,
            r_rate: d.number("mpc_data.r_rate", w.r_rate)?,
            terminal: d.number("mpc_data.terminal", w.terminal)?,
            lambda_g: d.number("mpc_data.lambda_g", w.lambda_g)?,
            lambda_y: d.number("mpc_data.lambda_y", w.lambda_y)?,
        };
        let max_iter = d.count("mpc_data.max_iter", s.max_iter as usize)?;
        let settings = Settings {
            period: d.number("mpc_data.period", s.period)?,
            cruise: d.number("cruise_speed", s.cruise)?,
            accel: d.number("acceleration", s.accel)?,
            decel: d.number("deceleration", s.decel)?,
            lateral_accel: d.number("lateral_accel", s.lateral_accel)?,
            horizon: Horizon {
                past: d.count("mpc_data.past", s.horizon.past)?,
                future: d.count("mpc_data.future", s.horizon.future)?,
            },
            order: d.count("mpc_data.order", s.order)?,
            window: d.count("mpc_data.window", s.window)?,
            weights,
            min_excitation: d.number("mpc_data.min_excitation", s.min_excitation)?,
            dither: d.numbers("mpc_data.dither", s.dither)?,
            learn_speed: d.number("mpc_data.learn_speed", s.learn_speed)?,
            learn_gains: d.numbers("mpc_data.learn_gains", s.learn_gains)?,
            record_speed: d.number("mpc_data.record_speed", s.record_speed)?,
            split_jump: d.numbers("mpc_data.split_jump", s.split_jump)?,
            max_iter: u32::try_from(max_iter).context("mpc_data.max_iter: too big")?,
        };
        if !settings.valid() {
            bail!("mpc_data.*: a setting out of its range (data-mpc's Settings::valid)");
        }
        if !d.flag("stamped", true)? {
            bail!("stamped:=false: this node sends TwistStamped only");
        }
        // `map_correction` (the launch file's switch, never in the yaml) false: the newest.
        let m = SlewLimits::default();
        let slew = d.flag("map_correction", false)?;
        let speed = d.number("map_correction_speed", m.speed)?;
        let map_correction = SlewLimits {
            speed: if slew { speed } else { 0.0 },
            turn_rate: d.number("map_correction_turn_rate", m.turn_rate)?,
            snap_distance: d.number("map_correction_snap_distance", m.snap_distance)?,
            snap_angle: d.number("map_correction_snap_angle", m.snap_angle)?,
        };
        let config = Self {
            odom_topic: d.text("odom_topic", "/localization/odom/local")?,
            odom_frame: d.text("odom_frame", "odom")?,
            map_frame: d.text("map_frame", "map")?,
            odom_timeout: d.number("odom_timeout", 1.0)?,
            transform_tolerance: d.number("transform_tolerance", 0.5)?,
            cmd_topic: d.text("cmd_topic", "cmd_vel_nav")?,
            status_topic: d.text("status_topic", "/drivers/nav/track/status")?,
            xy_goal_tolerance: d.number("xy_goal_tolerance", 1.0)?,
            yaw_goal_tolerance: d.number("yaw_goal_tolerance", 0.75)?,
            progress_radius: d.number("progress_radius", 0.5)?,
            progress_angle: d.number("progress_angle", 0.5)?,
            progress_time: d.number("progress_time", 10.0)?,
            limits,
            settings,
            map_correction,
        };
        Ok((
            config,
            Declared {
                _handles: d.handles,
            },
        ))
    }
}
