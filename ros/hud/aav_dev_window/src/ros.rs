//! The ROS side of the developer window: the node `dev_window`, on its own thread, turning
//! each message into an [`Update`]. Never reads the lidar's point cloud: the car makes the
//! cubes.
//!
//! Subscribes: the cubes, the road, both odometries, NDT's pose and status, the scene's picture,
//! `/rosout`, `/plan`,
//! `/map`, the costmap, `/system/source`, `/vehicle/status`, the output gate, the
//! watchdog, and the squiggly line's four, all base_link: `/ego/trace` (Path),
//! `/ego/plan_ahead` (Path), `/ego/stop_point` (PoseStamped), `/ego/ahead`
//! (DiagnosticStatus); the road ahead, map (`aav_interfaces/RoadAhead`); the things
//! near the car, odom (`aav_interfaces/Things`, named by the camera); the street route,
//! map (`/drivers/nav/route/path`, Path, latched); the local costmap, odom
//! (`/drivers/nav/costmap/local`); the ghost (`/safety/ghost/marker`, Marker) and the
//! barrier's keep-out circle (`/drivers/nav/track/barrier_watch/keep_out`, Marker,
//! latched); the stop zone's box (`/safety/stop_zone/box`, PolygonStamped) and state
//! (`/safety/stop_zone/state`, CollisionMonitorState) (`config/dev_window.yaml`).
//! For the PLOTS, EVENTS, DIAGNOSTICS and CAR tabs and the map's Radar layer (28 Nov):
//! `/control/cmd_vel` (TwistStamped), `/vehicle/steering` (ActuatorState),
//! `/safety/sensor_watchdog/lock` (Bool), `/system/sensor_mux/state` (SourceCheck),
//! `/drivers/nav/behaviour/state` (DiagnosticStatus), `/diagnostics` (DiagnosticArray),
//! `/sensors/radar/points` and `/perception/radar/clusters` (PointCloud2, radar_link),
//! `/tf_static` (TFMessage, latched).
//! Publishes, only with `--developer`: `/goal_pose`, `/safety/estop` (only ever true).
//! Calls, only with `--developer` and every sensor SIM: `/navigate_to_pose/_action/cancel_goal`
//! (action_msgs/CancelGoal, every goal: CANCEL THE GOAL) and `/track/set_parameters`
//! (rcl_interfaces/SetParameters, `tracker`: SWAP, TODO 114). Serves nothing.

use std::{
    sync::atomic::{AtomicU64, Ordering},
    sync::{
        mpsc::{self, Receiver, SyncSender},
        Arc, Mutex, PoisonError,
    },
    thread,
    time::{Duration, Instant},
};

use debug_core::{
    cloud::{CloudView, Field},
    cubes::{CubeScan, Metres},
    frames::{frame_name, Stamp, StaticFrames},
    localization_health::Verdict,
    ndt::NdtStatus,
    poses::PoseBuffer,
    scan::ScanError,
    state::{Localizer, Source, Update as DebugUpdate},
    track::TrackStatus,
    voxels::{self, VoxelSettings, VoxelStatus},
    words,
};
use hud_core::{
    ahead::{StopMark, Summary},
    estop::{EstopButton, PERIOD},
    heartbeat::{Frames, Heartbeat},
    origin::{Announcement, Entry, Origin},
    picture::Picture,
    things::Thing,
    units::{Fraction, MetresPerSecond, Radians},
    vehicle::{Faults, Mode, VehicleStatus},
};
use map_core::{
    geom::{Point, Pose, Quaternion},
    grid::{Grid, GridInfo},
};
use nav_core::{
    marker::{self, MarkerParts},
    zone::ZoneAction,
};
use rclrs::*;
use ros_env::aav_interfaces::msg::{
    ActuatorState, DataSource, RoadAhead as RoadAheadMsg, SourceCheck, Things,
    VehicleStatus as VehicleStatusMsg, WheelSpeeds,
};
use ros_env::action_msgs::srv::{CancelGoal, CancelGoal_Request, CancelGoal_Response};
use ros_env::builtin_interfaces::msg::Time;
use ros_env::diagnostic_msgs::msg::{DiagnosticArray, DiagnosticStatus};
use ros_env::geometry_msgs::msg::{
    PolygonStamped, Pose as PoseMsg, PoseStamped, PoseWithCovarianceStamped, TwistStamped,
};
use ros_env::nav2_msgs::msg::CollisionMonitorState;
use ros_env::nav2_msgs::msg::ParticleCloud;
use ros_env::nav_msgs::msg::{OccupancyGrid, Odometry, Path};
use ros_env::rcl_interfaces::msg::{Log, Parameter, ParameterType, ParameterValue};
use ros_env::rcl_interfaces::srv::{SetParameters, SetParameters_Request, SetParameters_Response};
use ros_env::sensor_msgs::msg::{Image, PointCloud2};
use ros_env::sensor_msgs::msg::{Imu, NavSatFix};
use ros_env::std_msgs::msg::{Bool, String as StringMsg, UInt64};
use ros_env::tf2_msgs::msg::TFMessage;
use ros_env::visualization_msgs::msg::Marker;
use serde::Deserialize;

use crate::{
    car_frames::StaticTransform,
    diagnostics::{DiagLevel, Status},
    events::{self, Channel},
    feed::{Feed, Level, RoadAhead, Update},
    plots::Signal,
    radar,
};
use cloud_view::{CloudError, Datatype};

const NODE_NAME: &str = "dev_window";
/// The frame the cubes are made in.
const BASE: &str = "base_link";
/// How many updates may wait for the window. More are dropped: the window is stuck.
const QUEUE: usize = 512;
/// The most cubes kept from one cloud: the nearest stay.
const MAX_CUBES: usize = 100_000;
/// One cube's edge, metres: `aav_voxels`' size.
const CUBE_SIZE: f64 = 0.25;
/// The word ROS uses to keep discovery on this computer.
const LOCALHOST: &str = "LOCALHOST";

/// Every topic's name (`config/dev_window.yaml`).
#[derive(Debug, Deserialize)]
struct Topics {
    cubes: String,
    road: String,
    local_odom: String,
    global_odom: String,
    picture: String,
    ndt_pose: String,
    ndt_status: String,
    log: String,
    plan: String,
    map: String,
    costmap: String,
    source: String,
    status: String,
    gate: String,
    watchdog: String,
    driving: String,
    goal: String,
    estop: String,
    cancel_goal: String,
    track_parameters: String,
    screen_alive: String,
    trace: String,
    plan_ahead: String,
    stop_point: String,
    ahead: String,
    road_ahead: String,
    things: String,
    route: String,
    local_costmap: String,
    ghost: String,
    keep_out: String,
    stop_box: String,
    stop_state: String,
    // The world view's pages (wrap-up step 4): the debug screen's topics.
    tf: String,
    imu: String,
    gps: String,
    wheels: String,
    wheel_odom: String,
    truth: String,
    amcl: String,
    amcl_particles: String,
    health: String,
    voxels_status: String,
    track_status: String,
    // What Foxglove's layouts and `pixi run view` showed (28 Nov).
    cmd_vel: String,
    steering: String,
    watchdog_lock: String,
    sensor_mux: String,
    behaviour: String,
    diagnostics: String,
    radar_points: String,
    radar_clusters: String,
    tf_static: String,
}

/// The most a fast sensor's row is sent a second: a row needs only its freshness and its
/// newest words, and the IMU's 200 Hz would crowd the window's queue.
const ROW_GAP: Duration = Duration::from_millis(100);

/// The most a plotted topic is sent a second: 20 points a second draws a smooth line.
const PLOT_GAP: Duration = Duration::from_millis(50);

/// Lets one message through each `gap`: the rest are dropped.
struct Throttle {
    gap: Duration,
    last: Mutex<Option<Instant>>,
}

impl Throttle {
    fn new(gap: Duration) -> Self {
        Self {
            gap,
            last: Mutex::new(None),
        }
    }

    /// Whether this message goes on.
    fn due(&self) -> bool {
        let now = Instant::now();
        let mut last = self.last.lock().unwrap_or_else(PoisonError::into_inner);
        if last.is_some_and(|t| now.saturating_duration_since(t) < self.gap) {
            return false;
        }
        *last = Some(now);
        true
    }
}

/// A row of the SENSORS page.
fn heard(source: Source, detail: String) -> Update {
    Update::Debug(DebugUpdate::Heard { source, detail })
}

/// A localizer's pose, in the frame its message says (the debug state checks it).
fn estimate(who: Localizer, frame: &str, p: &PoseMsg) -> Update {
    Update::Debug(DebugUpdate::Pose {
        who,
        pose: pose(p),
        frame: frame.to_owned(),
        speed: None,
    })
}

/// A DiagnosticStatus's key-value pairs, as debug-core reads them.
fn values(m: &DiagnosticStatus) -> impl Iterator<Item = (&str, &str)> {
    m.values
        .iter()
        .map(|kv| (kv.key.as_str(), kv.value.as_str()))
}

/// A Marker as the view's line on the ground; `None` when it is deleted or not drawn.
fn marker_outline(m: &Marker) -> Option<marker::Outline> {
    let points: Vec<(f64, f64)> = m.points.iter().map(|p| (p.x, p.y)).collect();
    marker::outline(&MarkerParts {
        frame_id: &m.header.frame_id,
        shape: marker::Shape::from_code(m.type_),
        action: marker::Action::from_code(m.action),
        pose: pose(&m.pose),
        scale: (m.scale.x, m.scale.y),
        points: &points,
        rgb: [m.color.r, m.color.g, m.color.b],
    })
}

/// A radar point: x and y in its cloud's frame, and its cluster number if the cloud has them.
type RadarPoint = ([f64; 2], Option<u32>);

/// A radar cloud's x and y (its own frame), with each point's `cluster` number if it has
/// one (`aav_radar_clusters`' cloud does).
fn radar_xy(m: &PointCloud2) -> Result<Vec<RadarPoint>, CloudError> {
    let cloud = view(m);
    let x = cloud.column("x", &Datatype::FLOATS)?;
    let y = cloud.column("y", &Datatype::FLOATS)?;
    let cluster = cloud.optional_column("cluster", &Datatype::ALL)?;
    Ok(cloud
        .points()?
        .map(|p| {
            let id = cluster.as_ref().map(|c| c.read(p) as u32);
            ([x.read(p), y.read(p)], id)
        })
        .collect())
}

/// A DiagnosticStatus as the DIAGNOSTICS tab keeps it.
fn status(m: &DiagnosticStatus) -> Status {
    Status {
        name: m.name.clone(),
        hardware_id: m.hardware_id.clone(),
        level: DiagLevel::from_ros(m.level),
        message: m.message.clone(),
        values: values(m)
            .map(|(k, v)| (k.to_owned(), v.to_owned()))
            .collect(),
    }
}

/// A Path's points, as they are (base_link for the squiggly line's two).
fn path_points(m: &Path) -> Vec<(f64, f64)> {
    m.poses
        .iter()
        .map(|p| (p.pose.position.x, p.pose.position.y))
        .collect()
}

/// The two commands, which exist only in developer mode.
struct Commands {
    goal: Publisher<PoseStamped>,
    estop: Publisher<Bool>,
    cancel: Client<CancelGoal>,
    track: Client<SetParameters>,
    /// Where the services' answers go: the console.
    tx: SyncSender<Update>,
}

/// The node, seen from the window.
pub struct RosFeed {
    updates: Mutex<Receiver<Update>>,
    /// Newest-only: a slow window gets the newest picture, not a backlog.
    picture: Arc<Mutex<Option<Picture>>>,
    commands: Option<Commands>,
    /// How many frames have reached the screen, for the heartbeat.
    drawn: Arc<AtomicU64>,
    estop: Mutex<EstopButton>,
    local: bool,
}

impl RosFeed {
    /// Starts the node. Without `developer`, no publisher exists at all.
    pub fn start(developer: bool) -> Result<Self, String> {
        let local =
            std::env::var("ROS_AUTOMATIC_DISCOVERY_RANGE").is_ok_and(|range| range == LOCALHOST);
        let (ready_tx, ready_rx) = mpsc::channel();
        let (tx, updates) = mpsc::sync_channel(QUEUE);
        let picture = Arc::new(Mutex::new(None));
        let shared = Arc::clone(&picture);
        let drawn = Arc::new(AtomicU64::new(0));
        let frames = Arc::clone(&drawn);
        thread::Builder::new()
            .name("ros".into())
            .spawn(move || {
                if let Err(e) = spin(developer, tx, shared, frames, ready_tx.clone()) {
                    let _ = ready_tx.send(Err(format!("{e:#}")));
                    eprintln!("dev_window: the ROS node stopped: {e:#}");
                }
            })
            .map_err(|e| e.to_string())?;
        let commands = ready_rx
            .recv()
            .map_err(|_| "the ROS thread ended before the node was up".to_owned())?
            .map_err(|e| format!("starting the ROS node (is ROS sourced?): {e}"))?;
        Ok(Self {
            updates: Mutex::new(updates),
            picture,
            commands,
            drawn,
            estop: Mutex::new(EstopButton::default()),
            local,
        })
    }
}

impl Feed for RosFeed {
    fn label(&self) -> &'static str {
        // Beside the real car (--watch) it must be plain that nothing is sent.
        if self.commands.is_some() {
            "ROS"
        } else {
            "ROS, WATCH ONLY"
        }
    }

    fn drain(&mut self, _now: Instant) -> Vec<Update> {
        let mut updates: Vec<Update> = self
            .updates
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .try_iter()
            .collect();
        let picture = self
            .picture
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .take();
        updates.extend(picture.map(Update::Picture));
        updates
    }

    fn may_command(&self) -> Result<(), String> {
        if self.commands.is_none() {
            return Err("watch only: this run has no --developer".to_owned());
        }
        if !self.local {
            return Err("watch only: ROS isn't kept on this computer".to_owned());
        }
        Ok(())
    }

    fn send_goal(&mut self, goal: Pose) -> Result<(), String> {
        self.may_command()?;
        let commands = self.commands.as_ref().ok_or("no publisher in this run")?;
        let half = goal.yaw / 2.0;
        let mut message = PoseStamped::default();
        message.header.frame_id = "map".into();
        message.pose.position.x = goal.position.x;
        message.pose.position.y = goal.position.y;
        message.pose.orientation.z = half.sin();
        message.pose.orientation.w = half.cos();
        commands.goal.publish(message).map_err(|e| e.to_string())
    }

    fn frame_drawn(&self) {
        self.drawn.fetch_add(1, Ordering::Relaxed);
    }

    fn press_estop(&mut self) -> Result<(), String> {
        self.may_command()?;
        let commands = self.commands.as_ref().ok_or("no publisher in this run")?;
        // The same burst as the HUD's button (hud_core::estop). A true each time, never false.
        let mut button = self.estop.lock().unwrap_or_else(PoisonError::into_inner);
        let start = Instant::now();
        button.press(start);
        let mut step = Duration::ZERO;
        while button.is_sending() {
            if button.poll(start + step).is_some() {
                commands
                    .estop
                    .publish(Bool { data: true })
                    .map_err(|e| e.to_string())?;
            }
            step += PERIOD;
        }
        Ok(())
    }

    fn cancel_goal(&mut self) -> Result<(), String> {
        self.may_command()?;
        let commands = self.commands.as_ref().ok_or("no client in this run")?;
        if !commands
            .cancel
            .service_is_ready()
            .map_err(|e| e.to_string())?
        {
            return Err("no navigator answers (is the stack running?)".to_owned());
        }
        let tx = commands.tx.clone();
        // An empty request (no id, no time) cancels every goal (action_msgs/CancelGoal).
        let promise = commands
            .cancel
            .call_then(
                &CancelGoal_Request::default(),
                move |r: CancelGoal_Response| {
                    send(&tx, cancel_reply(&r));
                },
            )
            .map_err(|e| e.to_string())?;
        // The promise needn't be kept (rclrs): the callback runs when the answer comes.
        drop(promise);
        Ok(())
    }

    fn swap_tracker(&mut self, name: &'static str) -> Result<(), String> {
        self.may_command()?;
        let commands = self.commands.as_ref().ok_or("no client in this run")?;
        if !commands
            .track
            .service_is_ready()
            .map_err(|e| e.to_string())?
        {
            return Err("no track node (start the sim with tracker:=mpc)".to_owned());
        }
        let tx = commands.tx.clone();
        let promise = commands
            .track
            .call_then(&tracker_request(name), move |r: SetParameters_Response| {
                send(&tx, swap_reply(name, &r));
            })
            .map_err(|e| e.to_string())?;
        drop(promise);
        Ok(())
    }
}

/// `tracker := name`, as `ros2 param set /track tracker <name>` sends it.
fn tracker_request(name: &str) -> SetParameters_Request {
    SetParameters_Request {
        parameters: vec![Parameter {
            name: "tracker".into(),
            value: ParameterValue {
                type_: ParameterType::PARAMETER_STRING,
                string_value: name.into(),
                ..Default::default()
            },
        }],
    }
}

/// The track node's answer, for the console.
fn swap_reply(asked: &str, response: &SetParameters_Response) -> Update {
    match response.results.first() {
        Some(r) if r.successful => {
            Update::Log(Level::Info, format!("swapped: {asked} follows now"))
        }
        Some(r) => Update::Log(Level::Warn, format!("not swapped to {asked}: {}", r.reason)),
        None => Update::Log(Level::Warn, format!("not swapped to {asked}: no answer")),
    }
}

/// The navigator's answer to a cancel, for the console.
fn cancel_reply(response: &CancelGoal_Response) -> Update {
    let n = response.goals_canceling.len();
    match response.return_code {
        CancelGoal_Response::ERROR_NONE => Update::Log(
            Level::Info,
            format!("the goal is cancelled ({n} cancelling)"),
        ),
        CancelGoal_Response::ERROR_UNKNOWN_GOAL_ID => {
            Update::Log(Level::Info, "no goal to cancel".to_owned())
        }
        code => Update::Log(Level::Warn, format!("the cancel was refused (code {code})")),
    }
}

fn send(tx: &SyncSender<Update>, update: Update) {
    // Full or closed: the window is stuck or gone, and newer news will follow.
    let _ = tx.try_send(update);
}

fn stamp(t: &Time) -> Stamp {
    Stamp::new(t.sec, t.nanosec)
}

fn pose(p: &PoseMsg) -> Pose {
    let q = &p.orientation;
    Pose::from_ros(
        p.position.x,
        p.position.y,
        Quaternion {
            x: q.x,
            y: q.y,
            z: q.z,
            w: q.w,
        },
    )
}

fn view(m: &PointCloud2) -> CloudView<'_> {
    CloudView {
        fields: m
            .fields
            .iter()
            .map(|f| Field {
                name: &f.name,
                offset: f.offset,
                datatype: f.datatype,
                count: f.count,
            })
            .collect(),
        width: m.width,
        height: m.height,
        point_step: m.point_step,
        row_step: m.row_step,
        is_bigendian: m.is_bigendian,
        data: &m.data,
    }
}

fn grid(m: &OccupancyGrid) -> Result<Grid, String> {
    let info = GridInfo {
        width: m.info.width,
        height: m.info.height,
        resolution: f64::from(m.info.resolution),
        origin: pose(&m.info.origin),
    };
    Grid::new(info, m.header.frame_id.clone(), m.data.clone()).map_err(|e| e.to_string())
}

fn vehicle(m: &VehicleStatusMsg) -> VehicleStatus {
    VehicleStatus {
        mode: Mode::from(m.mode),
        armed: m.armed,
        estop_active: m.estop_active,
        speed: MetresPerSecond(m.speed),
        steering_angle: Radians(m.steering_angle),
        throttle: Fraction::new(m.throttle),
        brake: Fraction::new(m.brake),
        faults: Faults(m.faults),
    }
}

fn announcement(m: &DataSource) -> Announcement {
    Announcement {
        announcer: m.announcer.clone(),
        entries: m
            .sensors
            .iter()
            .map(|e| Entry {
                name: e.name.clone(),
                topic: e.topic.clone(),
                origin: Origin::from(e.source),
            })
            .collect(),
    }
}

/// Moves a cube cloud into odom, with the local EKF's pose at its stamp.
fn place(m: &PointCloud2, poses: &PoseBuffer) -> Result<CubeScan, ScanError> {
    let settings = VoxelSettings {
        size: Metres(CUBE_SIZE),
        max_cubes: MAX_CUBES,
    };
    voxels::place(
        &view(m),
        &m.header.frame_id,
        stamp(&m.header.stamp),
        BASE,
        &StaticFrames::default(),
        poses,
        settings,
    )
}

/// The cubes that wait for the pose at their stamp, one newest cloud of each kind.
#[derive(Default)]
struct Waiting {
    cubes: Option<PointCloud2>,
    road: Option<PointCloud2>,
}

/// One cloud into an update, or back to wait for its pose. Other problems reach the console.
fn try_place(
    cloud: PointCloud2,
    poses: &PoseBuffer,
    wrap: fn(CubeScan) -> Update,
    tx: &SyncSender<Update>,
) -> Option<PointCloud2> {
    match place(&cloud, poses) {
        Ok(scan) => {
            send(tx, wrap(scan));
            None
        }
        Err(e) if e.is_too_new() => Some(cloud),
        Err(e) => {
            send(
                tx,
                Update::Log(Level::Warn, format!("cubes not placed: {e}")),
            );
            None
        }
    }
}

type Ready = Result<Option<Commands>, String>;

/// The ROS thread: makes the node, says it's ready, then spins until the process ends.
fn spin(
    developer: bool,
    tx: SyncSender<Update>,
    picture: Arc<Mutex<Option<Picture>>>,
    frames: Arc<AtomicU64>,
    ready: mpsc::Sender<Ready>,
) -> Result<(), RclrsError> {
    let topics: Topics = match serde_yaml_ng::from_str(include_str!("../config/dev_window.yaml")) {
        Ok(topics) => topics,
        Err(e) => {
            let _ = ready.send(Err(format!("config/dev_window.yaml: {e}")));
            return Ok(());
        }
    };
    let context = Context::new(
        std::iter::once(NODE_NAME.to_owned()),
        InitOptions::default(),
    )?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node(NODE_NAME)?;

    let newest = QoSProfile::topics_default().reliable().keep_last(1);
    let latched = QoSProfile::topics_default()
        .reliable()
        .transient_local()
        .keep_last(1);
    let poses = Arc::new(Mutex::new(PoseBuffer::new(Duration::from_secs(5))));
    let waiting = Arc::new(Mutex::new(Waiting::default()));

    let _local = node.create_subscription(topics.local_odom.as_str().sensor_data_qos(), {
        let (tx, poses, waiting) = (tx.clone(), Arc::clone(&poses), Arc::clone(&waiting));
        let plot = Throttle::new(PLOT_GAP);
        move |m: Odometry| {
            if plot.due() {
                send(
                    &tx,
                    Update::Sample(Signal::EkfSpeed, m.twist.twist.linear.x),
                );
            }
            let p = pose(&m.pose.pose);
            let mut buffer = poses.lock().unwrap_or_else(PoisonError::into_inner);
            buffer.push(stamp(&m.header.stamp), p);
            send(&tx, Update::CarInOdom(p));
            let mut waiting = waiting.lock().unwrap_or_else(PoisonError::into_inner);
            if let Some(cloud) = waiting.cubes.take() {
                waiting.cubes = try_place(cloud, &buffer, Update::Cubes, &tx);
            }
            if let Some(cloud) = waiting.road.take() {
                waiting.road = try_place(cloud, &buffer, Update::Road, &tx);
            }
        }
    })?;
    let _cubes = node.create_subscription(topics.cubes.as_str().qos(newest), {
        let (tx, poses, waiting) = (tx.clone(), Arc::clone(&poses), Arc::clone(&waiting));
        move |m: PointCloud2| {
            let buffer = poses.lock().unwrap_or_else(PoisonError::into_inner);
            let left = try_place(m, &buffer, Update::Cubes, &tx);
            waiting.lock().unwrap_or_else(PoisonError::into_inner).cubes = left;
        }
    })?;
    let _road = node.create_subscription(topics.road.as_str().qos(newest), {
        let (tx, poses, waiting) = (tx.clone(), Arc::clone(&poses), Arc::clone(&waiting));
        move |m: PointCloud2| {
            let buffer = poses.lock().unwrap_or_else(PoisonError::into_inner);
            let left = try_place(m, &buffer, Update::Road, &tx);
            waiting.lock().unwrap_or_else(PoisonError::into_inner).road = left;
        }
    })?;
    let _global = node.create_subscription(topics.global_odom.as_str().sensor_data_qos(), {
        let tx = tx.clone();
        move |m: Odometry| send(&tx, Update::CarInMap(pose(&m.pose.pose)))
    })?;
    let _picture = node.create_subscription(topics.picture.as_str().sensor_data_qos(), {
        let tx = tx.clone();
        move |m: Box<Image>| match Picture::from_image(
            &m.encoding,
            m.width,
            m.height,
            m.step,
            &m.data,
        ) {
            Ok(p) => *picture.lock().unwrap_or_else(PoisonError::into_inner) = Some(p),
            Err(e) => send(&tx, Update::Log(Level::Warn, format!("the picture: {e}"))),
        }
    })?;
    let _ndt_pose = node.create_subscription(topics.ndt_pose.as_str().reliable(), {
        let tx = tx.clone();
        move |m: PoseWithCovarianceStamped| send(&tx, Update::NdtPose(pose(&m.pose.pose)))
    })?;
    let _ndt_status = node.create_subscription(topics.ndt_status.as_str().sensor_data_qos(), {
        let tx = tx.clone();
        move |m: DiagnosticStatus| {
            let values = m
                .values
                .iter()
                .map(|kv| (kv.key.as_str(), kv.value.as_str()));
            send(
                &tx,
                Update::Ndt(NdtStatus::from_message(m.level, &m.message, values)),
            );
        }
    })?;
    let log_qos = QoSProfile::topics_default().reliable().keep_last(100);
    let _log = node.create_subscription(topics.log.as_str().qos(log_qos), {
        let tx = tx.clone();
        move |m: Log| {
            send(
                &tx,
                Update::Log(Level::from_ros(m.level), format!("[{}] {}", m.name, m.msg)),
            )
        }
    })?;
    let _plan = node.create_subscription(topics.plan.as_str().qos(newest), {
        let tx = tx.clone();
        move |m: Path| {
            let points = m
                .poses
                .iter()
                .map(|p| Point::new(p.pose.position.x, p.pose.position.y))
                .collect();
            send(&tx, Update::Plan(points));
        }
    })?;
    let _road_ahead = node.create_subscription(topics.road_ahead.as_str().qos(newest), {
        let tx = tx.clone();
        move |m: RoadAheadMsg| {
            let points: Vec<_> =
                m.x.iter()
                    .zip(&m.y)
                    .zip(&m.heading)
                    .zip(&m.speed_limit)
                    .map(|(((&x, &y), &heading), &limit)| {
                        (
                            f64::from(x),
                            f64::from(y),
                            f64::from(heading),
                            f64::from(limit),
                        )
                    })
                    .collect();
            let stops: Vec<_> = m
                .stops
                .iter()
                .map(|s| (f64::from(s.along), s.reason.clone()))
                .collect();
            let road =
                RoadAhead::from_parts(&points, f64::from(m.spacing), f64::from(m.end), &stops);
            send(&tx, Update::RoadAhead(road));
        }
    })?;
    let _things = node.create_subscription(topics.things.as_str().qos(newest), {
        let tx = tx.clone();
        move |m: Things| {
            let things = m
                .things
                .iter()
                .map(|t| Thing {
                    id: t.id,
                    name: t.kind.clone(),
                    x: f64::from(t.x),
                    y: f64::from(t.y),
                    vx: f64::from(t.vx),
                    vy: f64::from(t.vy),
                    length: f64::from(t.length),
                    width: f64::from(t.width),
                    height: f64::from(t.height),
                    coasting: t.coasting,
                })
                .collect();
            send(&tx, Update::Things(things));
        }
    })?;
    let _route = node.create_subscription(topics.route.as_str().qos(latched), {
        let tx = tx.clone();
        move |m: Path| {
            let points = m
                .poses
                .iter()
                .map(|p| Point::new(p.pose.position.x, p.pose.position.y))
                .collect();
            send(&tx, Update::Route(points));
        }
    })?;
    let _map = node.create_subscription(topics.map.as_str().qos(latched), {
        let tx = tx.clone();
        move |m: Box<OccupancyGrid>| match grid(&m) {
            Ok(g) => send(&tx, Update::Map(g)),
            Err(e) => send(&tx, Update::Log(Level::Warn, format!("the map: {e}"))),
        }
    })?;
    let _costmap = node.create_subscription(topics.costmap.as_str().qos(latched), {
        let tx = tx.clone();
        move |m: Box<OccupancyGrid>| match grid(&m) {
            Ok(g) => send(&tx, Update::Costmap(g)),
            Err(e) => send(&tx, Update::Log(Level::Warn, format!("the costmap: {e}"))),
        }
    })?;
    let _local_costmap = node.create_subscription(topics.local_costmap.as_str().qos(newest), {
        let tx = tx.clone();
        move |m: Box<OccupancyGrid>| match grid(&m) {
            Ok(g) => send(&tx, Update::LocalCostmap(g)),
            Err(e) => send(
                &tx,
                Update::Log(Level::Warn, format!("the local costmap: {e}")),
            ),
        }
    })?;
    let _ghost = node.create_subscription(topics.ghost.as_str().qos(newest), {
        let tx = tx.clone();
        move |m: Marker| send(&tx, Update::Ghost(marker_outline(&m)))
    })?;
    let _keep_out = node.create_subscription(topics.keep_out.as_str().qos(latched), {
        let tx = tx.clone();
        move |m: Marker| send(&tx, Update::KeepOut(marker_outline(&m)))
    })?;
    let _stop_box = node.create_subscription(topics.stop_box.as_str().qos(newest), {
        let tx = tx.clone();
        move |m: PolygonStamped| {
            let corners = m
                .polygon
                .points
                .iter()
                .map(|p| (f64::from(p.x), f64::from(p.y)))
                .collect();
            send(&tx, Update::StopBox(m.header.frame_id, corners));
        }
    })?;
    let _stop_state = node.create_subscription(topics.stop_state.as_str().qos(newest), {
        let tx = tx.clone();
        move |m: CollisionMonitorState| {
            send(
                &tx,
                Update::StopAction(ZoneAction::from_code(m.action_type)),
            );
        }
    })?;
    let _source = node.create_subscription(topics.source.as_str().qos(latched), {
        let tx = tx.clone();
        move |m: DataSource| send(&tx, Update::Origin(announcement(&m)))
    })?;
    let _status = node.create_subscription(topics.status.as_str().sensor_data_qos(), {
        let tx = tx.clone();
        move |m: VehicleStatusMsg| send(&tx, Update::Vehicle(vehicle(&m)))
    })?;
    let _gate = node.create_subscription(topics.gate.as_str().sensor_data_qos(), {
        let tx = tx.clone();
        move |m: StringMsg| send(&tx, Update::Gate(m.data))
    })?;
    let _watchdog = node.create_subscription(topics.watchdog.as_str().sensor_data_qos(), {
        let tx = tx.clone();
        move |m: StringMsg| send(&tx, Update::Watchdog(m.data))
    })?;
    let _driving = node.create_subscription(topics.driving.as_str().sensor_data_qos(), {
        let tx = tx.clone();
        move |m: DiagnosticStatus| send(&tx, Update::Driving(m.message))
    })?;
    // The squiggly line: all four in base_link, 10 Hz (aav_ego's ego and look_ahead).
    let _trace = node.create_subscription(topics.trace.as_str().qos(newest), {
        let tx = tx.clone();
        move |m: Path| send(&tx, Update::Trace(path_points(&m)))
    })?;
    let _plan_ahead = node.create_subscription(topics.plan_ahead.as_str().qos(newest), {
        let tx = tx.clone();
        move |m: Path| send(&tx, Update::PlanAhead(path_points(&m)))
    })?;
    let _stop_point = node.create_subscription(topics.stop_point.as_str().qos(newest), {
        let tx = tx.clone();
        move |m: PoseStamped| {
            let p = pose(&m.pose);
            send(
                &tx,
                Update::StopPoint(StopMark {
                    x: p.position.x,
                    y: p.position.y,
                    yaw: p.yaw,
                }),
            );
        }
    })?;
    let _ahead = node.create_subscription(topics.ahead.as_str().qos(newest), {
        let tx = tx.clone();
        move |m: DiagnosticStatus| {
            let values = m
                .values
                .iter()
                .map(|kv| (kv.key.as_str(), kv.value.as_str()));
            send(
                &tx,
                Update::Ahead(Summary::from_status(m.level, &m.message, values)),
            );
        }
    })?;

    // The world view's pages (wrap-up step 4): what the debug screen read. Listened to only.
    let _tf = node.create_subscription(topics.tf.as_str().qos(log_qos), {
        let (tx, throttle) = (tx.clone(), Throttle::new(ROW_GAP));
        move |m: TFMessage| {
            let found = m.transforms.iter().find(|t| {
                frame_name(&t.header.frame_id) == "map" && frame_name(&t.child_frame_id) == "odom"
            });
            if let Some(t) = found.filter(|_| throttle.due()) {
                let (at, q) = (&t.transform.translation, &t.transform.rotation);
                let q = Quaternion {
                    x: q.x,
                    y: q.y,
                    z: q.z,
                    w: q.w,
                };
                let odom_in_map = Pose::from_ros(at.x, at.y, q);
                send(&tx, Update::Debug(DebugUpdate::MapToOdom(odom_in_map)));
            }
        }
    })?;
    let _imu = node.create_subscription(topics.imu.as_str().sensor_data_qos(), {
        let (tx, throttle) = (tx.clone(), Throttle::new(ROW_GAP));
        move |m: Imu| {
            if throttle.due() {
                send(&tx, heard(Source::Imu, words::imu(m.angular_velocity.z)));
            }
        }
    })?;
    let _gps = node.create_subscription(topics.gps.as_str().sensor_data_qos(), {
        let tx = tx.clone();
        move |m: NavSatFix| {
            let c = &m.position_covariance;
            send(
                &tx,
                heard(Source::Gps, words::gps(m.status.status, c[0], c[4])),
            );
        }
    })?;
    let _wheels = node.create_subscription(topics.wheels.as_str().sensor_data_qos(), {
        let (tx, throttle) = (tx.clone(), Throttle::new(ROW_GAP));
        move |m: WheelSpeeds| {
            if throttle.due() {
                let speeds = [m.front_left, m.front_right, m.rear_left, m.rear_right];
                send(&tx, heard(Source::Wheels, words::wheels(speeds)));
            }
        }
    })?;
    let _wheel_odom = node.create_subscription(topics.wheel_odom.as_str().sensor_data_qos(), {
        let (tx, throttle, plot) = (tx.clone(), Throttle::new(ROW_GAP), Throttle::new(PLOT_GAP));
        move |m: Odometry| {
            let v = m.twist.twist.linear.x;
            if plot.due() {
                send(&tx, Update::Sample(Signal::WheelSpeed, v));
            }
            if throttle.due() {
                send(&tx, heard(Source::WheelOdom, words::speed(v)));
            }
        }
    })?;
    let _truth = node.create_subscription(topics.truth.as_str().sensor_data_qos(), {
        let (tx, throttle) = (tx.clone(), Throttle::new(ROW_GAP));
        move |m: Odometry| {
            if throttle.due() {
                let who = Localizer::Truth;
                send(&tx, estimate(who, &m.header.frame_id, &m.pose.pose));
            }
        }
    })?;
    let _amcl = node.create_subscription(topics.amcl.as_str().reliable(), {
        let tx = tx.clone();
        move |m: PoseWithCovarianceStamped| {
            let who = Localizer::Amcl;
            send(&tx, estimate(who, &m.header.frame_id, &m.pose.pose));
        }
    })?;
    let _particles =
        node.create_subscription(topics.amcl_particles.as_str().sensor_data_qos(), {
            let tx = tx.clone();
            move |m: ParticleCloud| {
                let poses = m.particles.iter().map(|p| pose(&p.pose)).collect();
                let frame = m.header.frame_id;
                send(&tx, Update::Debug(DebugUpdate::Particles { poses, frame }));
            }
        })?;
    let _health = node.create_subscription(topics.health.as_str().sensor_data_qos(), {
        let tx = tx.clone();
        move |m: StringMsg| {
            let verdict = Verdict::parse(&m.data);
            send(&tx, Update::Debug(DebugUpdate::LocalizationHealth(verdict)));
        }
    })?;
    let _voxels_status =
        node.create_subscription(topics.voxels_status.as_str().sensor_data_qos(), {
            let tx = tx.clone();
            move |m: DiagnosticStatus| {
                let status = VoxelStatus::from_message(m.level, &m.message, values(&m));
                send(&tx, Update::Debug(DebugUpdate::VoxelsStatus(status)));
            }
        })?;
    let _track_status =
        node.create_subscription(topics.track_status.as_str().sensor_data_qos(), {
            let tx = tx.clone();
            move |m: DiagnosticStatus| {
                let status = TrackStatus::from_values(&m.message, values(&m));
                send(&tx, Update::Debug(DebugUpdate::Track(status)));
            }
        })?;

    // What Foxglove's layouts and `pixi run view` showed (28 Nov). Listened to only.
    let _cmd_vel = node.create_subscription(topics.cmd_vel.as_str().sensor_data_qos(), {
        let (tx, plot) = (tx.clone(), Throttle::new(PLOT_GAP));
        move |m: TwistStamped| {
            if plot.due() {
                send(&tx, Update::Sample(Signal::CommandSpeed, m.twist.linear.x));
            }
        }
    })?;
    let _steering = node.create_subscription(topics.steering.as_str().sensor_data_qos(), {
        let (tx, plot) = (tx.clone(), Throttle::new(PLOT_GAP));
        move |m: ActuatorState| {
            if plot.due() {
                let command = f64::from(m.command);
                send(&tx, Update::Sample(Signal::SteeringCommand, command));
                let measured = f64::from(m.measured);
                send(&tx, Update::Sample(Signal::SteeringMeasured, measured));
            }
        }
    })?;
    let _watchdog_lock =
        node.create_subscription(topics.watchdog_lock.as_str().sensor_data_qos(), {
            let tx = tx.clone();
            move |m: Bool| {
                let (level, words) = events::lock_words(m.data);
                let words = words.to_owned();
                send(&tx, Update::State(Channel::WatchdogLock, level, words));
            }
        })?;
    let _sensor_mux = node.create_subscription(topics.sensor_mux.as_str().sensor_data_qos(), {
        let tx = tx.clone();
        move |m: SourceCheck| {
            let (level, words) = events::sensor_mux_words(m.ok, &m.problems, &m.doubts);
            send(&tx, Update::State(Channel::SensorMux, level, words));
        }
    })?;
    let _behaviour = node.create_subscription(topics.behaviour.as_str().sensor_data_qos(), {
        let tx = tx.clone();
        move |m: DiagnosticStatus| {
            let value = |key: &str| values(&m).find(|(k, _)| *k == key).map(|(_, v)| v);
            let words = events::behaviour_words(value("state"), value("reason"), &m.message);
            let level = events::diagnostic_level(m.level);
            send(&tx, Update::State(Channel::Behaviour, level, words));
        }
    })?;
    let _diagnostics = node.create_subscription(topics.diagnostics.as_str().qos(log_qos), {
        let tx = tx.clone();
        move |m: DiagnosticArray| {
            let statuses = m.status.iter().map(status).collect();
            send(&tx, Update::Diagnostics(statuses));
        }
    })?;
    let radar_mount = match radar::mount() {
        Ok(mount) => mount,
        Err(e) => {
            let why = format!("the radar's mount (vehicle.yaml): {e}; drawn at base_link");
            send(&tx, Update::Log(Level::Warn, why));
            radar::Mount::BASE
        }
    };
    let _radar_points =
        node.create_subscription(topics.radar_points.as_str().sensor_data_qos(), {
            let tx = tx.clone();
            move |m: PointCloud2| match radar_xy(&m) {
                Ok(read) => {
                    let mount = radar_mount.for_frame(&m.header.frame_id);
                    let xy: Vec<_> = read.into_iter().map(|(p, _)| p).collect();
                    send(&tx, Update::RadarPoints(radar::points(mount, &xy)));
                }
                Err(e) => send(&tx, Update::Log(Level::Warn, format!("the radar: {e}"))),
            }
        })?;
    let _radar_clusters =
        node.create_subscription(topics.radar_clusters.as_str().sensor_data_qos(), {
            let tx = tx.clone();
            move |m: PointCloud2| match radar_xy(&m) {
                Ok(read) => {
                    let mount = radar_mount.for_frame(&m.header.frame_id);
                    let with_id: Vec<_> = read
                        .into_iter()
                        .map(|(p, id)| (p, id.unwrap_or(0)))
                        .collect();
                    send(&tx, Update::RadarClusters(radar::clusters(mount, &with_id)));
                }
                Err(e) => send(
                    &tx,
                    Update::Log(Level::Warn, format!("the radar clusters: {e}")),
                ),
            }
        })?;
    // Latched, one message from each sender (robot_state_publisher, static publishers).
    let static_qos = QoSProfile::topics_default()
        .reliable()
        .transient_local()
        .keep_last(100);
    let _tf_static = node.create_subscription(topics.tf_static.as_str().qos(static_qos), {
        let tx = tx.clone();
        move |m: TFMessage| {
            let transforms: Vec<StaticTransform> = m
                .transforms
                .iter()
                .map(|t| {
                    let (at, q) = (&t.transform.translation, &t.transform.rotation);
                    (
                        t.header.frame_id.clone(),
                        t.child_frame_id.clone(),
                        [at.x, at.y, at.z],
                        Quaternion {
                            x: q.x,
                            y: q.y,
                            z: q.z,
                            w: q.w,
                        },
                    )
                })
                .collect();
            send(&tx, Update::StaticFrames(transforms));
        }
    })?;

    let commands = if developer {
        let estop_qos = QoSProfile::topics_default().reliable().keep_last(10);
        Some(Commands {
            goal: node.create_publisher(topics.goal.as_str())?,
            estop: node.create_publisher(topics.estop.as_str().qos(estop_qos))?,
            cancel: node.create_client::<CancelGoal>(topics.cancel_goal.as_str())?,
            track: node.create_client::<SetParameters>(topics.track_parameters.as_str())?,
            tx: tx.clone(),
        })
    } else {
        None
    };
    // The window's heartbeat: hud-core's rule, so it stops if the drawing does.
    let _alive = if developer {
        let alive: Publisher<UInt64> = node.create_publisher(topics.screen_alive.as_str())?;
        let mut heartbeat = Heartbeat::default();
        Some(
            node.create_timer_repeating(Duration::from_millis(10), move || {
                let drawn = Frames(frames.load(Ordering::Relaxed));
                if let Some(Frames(count)) = heartbeat.poll(Instant::now(), drawn) {
                    let _ = alive.publish(UInt64 { data: count });
                }
            })?,
        )
    } else {
        None
    };
    if ready.send(Ok(commands)).is_err() {
        return Ok(());
    }
    executor.spin(SpinOptions::default()).first_error()
}
