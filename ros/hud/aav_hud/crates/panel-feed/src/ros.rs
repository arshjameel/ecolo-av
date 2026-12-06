//! The ROS side of the hardware panel: the node `hw_panel`, spun by rclrs on its own
//! thread, as the HUD's. Or a listener ([`RosSource::listen`], the Orin's web page): the
//! same subscriptions under its own name, **no publisher and no timer that sends**, and
//! once a second the graph's topics, their types and publishers ([`RosSource::topics`])
//! and its nodes ([`RosSource::nodes`]); and, if asked, when each of a few more topics
//! arrived ([`Watch`], [`RosSource::heard`]: the web page's NODES view).
//! Or the web page's driver ([`RosSource::listen_and_drive`], `aav_web --drive`, D1): the
//! listener, plus the buttons' command and the E-STOP under the same rules below (no
//! alive count, no calibration request).
//!
//! Callbacks turn each message into a panel_core `Update`, sent over a channel. The
//! other way, the window hands over two things: the frame count and the buttons' latest
//! command. A 10 ms timer on the ROS thread does the sending:
//!
//! - the buttons' command, through hud-core's `Heartbeat`: at most 10 a second, and only
//!   while the frame count rises, so a frozen window sends nothing and twist_mux (0.5 s)
//!   and ego (0.3 s) stop the car;
//! - the E-STOP's burst (hud-core's `EstopButton`): true 5 times, never false;
//! - the calibration page's request (limp, jog, off), at the same beat and under the same
//!   rule: the bridge drops it after 0.5 s without one, so a frozen window ends it.
//!
//! QoS:
//! - the lidar, the radar and the camera: best effort, keep last 1 (only counted);
//! - `/system/source` and the no-timeout lock: reliable, transient local, depth 1
//!   (latched);
//! - `/safety/estop`, both ways: reliable, depth 10, as the backends;
//! - the buttons' command and `/control/cmd_vel`: reliable, depth 10 (twist_mux's);
//! - the calibration request and the bridge's line: reliable, depth 10 (the bridge's);
//! - everything else: best effort (SensorDataQoS), which takes reliable publishers too
//!   (the GRAPHS page's ego, mux, link_frame and uplink_health among them).
//!
//! The command's stamp is left at 0: twist_mux and ego go by arrival, and ego warns only
//! about a stamp that is set and far from its clock (sim time in Ravensim).

use std::{
    collections::{HashMap, VecDeque},
    sync::{
        atomic::{AtomicBool, AtomicU64, Ordering},
        mpsc::{self, Receiver, SyncSender, TrySendError},
        Arc, Mutex, PoisonError,
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

use anyhow::{anyhow, Context as _, Result};
use hud_core::{
    estop::EstopButton,
    gps::{Fix, RawFix},
    heartbeat::{Frames, Heartbeat},
    origin::{Announcement, Entry, Origin},
    state::Battery,
    units::{Fraction, MetresPerSecond, Radians},
    vehicle::{Faults, Mode, VehicleStatus},
};
use panel_core::{
    buttons::Command,
    calibration::{FirmwareState, Raw, Request},
    config::{Count, Number, PanelConfig, Topic, NODE_NAME},
    graphs::{Drive, PiFrame, UplinkHealth as Health},
    state::{Actuator, ImuReading, Row, Update, Wheels},
};
use rclrs::*;
use ros_env::aav_interfaces::msg::{
    ActuatorRaw, ActuatorState, DataSource, LinkFrame, SteeringCalibration, UplinkHealth,
    VehicleStatus as VehicleStatusMsg, WheelSpeeds,
};
use ros_env::ackermann_msgs::msg::AckermannDriveStamped;
use ros_env::geometry_msgs::msg::{Twist, TwistStamped, Vector3};
use ros_env::nav_msgs::msg::{OccupancyGrid, Odometry};
use ros_env::sensor_msgs::msg::{BatteryState, Image, Imu, NavSatFix, PointCloud2};
use ros_env::std_msgs::msg::{Bool, Header, String as StringMsg, UInt64};

/// How many updates may wait for the screen. More are dropped: the screen is stuck.
const QUEUE: usize = 512;
/// How often the ROS thread sends.
const TICK: Duration = Duration::from_millis(10);

/// What the window shares with the ROS thread.
struct Shared {
    /// The frames the window has drawn.
    frames: AtomicU64,
    /// The buttons' latest command (None: send nothing).
    command: Mutex<Option<Command>>,
    /// The calibration page's latest request (None: send nothing).
    calibration: Mutex<Option<Request>>,
    estop_presses: AtomicU64,
    stopped: AtomicBool,
    /// A listener's view of the graph, refreshed once a second (None until the first).
    topics: Mutex<Option<Vec<TopicSeen>>>,
    /// The nodes on the graph, by name, with the topics.
    nodes: Mutex<Option<Vec<String>>>,
    /// A listener's watched topics: when each message came, the last [`HEARD_KEPT`].
    heard: Mutex<HashMap<String, VecDeque<Instant>>>,
}

/// How many arrivals a watched topic keeps.
pub const HEARD_KEPT: usize = 64;

/// A topic a listener only times (no message is kept): the web page's NODES view.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Watch {
    /// Its name.
    pub topic: String,
    /// Its type.
    pub kind: WatchKind,
}

/// The types a listener can time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WatchKind {
    /// `nav_msgs/Odometry`, best effort.
    Odometry,
    /// `nav_msgs/OccupancyGrid`, latched (reliable, transient local, depth 1), as `/map`.
    LatchedGrid,
}

/// One topic on the graph, as a listener saw it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TopicSeen {
    /// Its name.
    pub name: String,
    /// Its types (more than one is a mistake somewhere).
    pub types: Vec<String>,
    /// How many publishers it has.
    pub publishers: usize,
    /// The nodes that publish it.
    pub publisher_nodes: Vec<String>,
}

/// What the node is: the panel's, which sends the buttons; a listener, which never sends;
/// or the web page's driver: a listener that sends the buttons and the E-STOP too (D1).
#[derive(Debug, Clone)]
enum Role {
    Panel,
    Listener(String, Vec<Watch>),
    WebDriver(String, Vec<Watch>),
}

/// How often a listener reads the graph.
const GRAPH_EVERY: Duration = Duration::from_secs(1);

/// The node, seen from the screen.
pub struct RosSource {
    updates: Receiver<Update>,
    shared: Arc<Shared>,
    executor: Arc<ExecutorCommands>,
    thread: Option<JoinHandle<()>>,
}

/// What the ROS thread hands back once the node is up.
type Ready = Result<(PanelConfig, Arc<ExecutorCommands>)>;

impl RosSource {
    /// Starts the node on its own thread and waits until it's up. `args` is the whole
    /// command line: ROS reads what follows `--ros-args`.
    pub fn start(args: Vec<String>, config: PanelConfig) -> Result<(Self, PanelConfig)> {
        Self::start_as(args, config, Role::Panel)
    }

    /// A listener named `name`: the panel's subscriptions, no publisher at all, and the
    /// graph's topics once a second; `watch`: more topics, only timed. Read only: the
    /// buttons and the e-stop it is handed go nowhere.
    pub fn listen(
        args: Vec<String>,
        config: PanelConfig,
        name: &str,
        watch: Vec<Watch>,
    ) -> Result<(Self, PanelConfig)> {
        Self::start_as(args, config, Role::Listener(name.to_owned(), watch))
    }

    /// A listener named `name` that also drives (the web page's Drive tab, D1): the
    /// listener's subscriptions and graph, plus the buttons' command (only while
    /// [`DataSource::frame_drawn`] keeps being called, hud-core's heartbeat) and the
    /// E-STOP's burst. No alive count, no calibration request.
    ///
    /// [`DataSource::frame_drawn`]: crate::source::DataSource::frame_drawn
    pub fn listen_and_drive(
        args: Vec<String>,
        config: PanelConfig,
        name: &str,
        watch: Vec<Watch>,
    ) -> Result<(Self, PanelConfig)> {
        Self::start_as(args, config, Role::WebDriver(name.to_owned(), watch))
    }

    /// The graph's nodes, by name, as last read (a listener only; None before the first).
    pub fn nodes(&self) -> Option<Vec<String>> {
        self.shared
            .nodes
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone()
    }

    /// When each watched topic's messages came (the last [`HEARD_KEPT`]); a topic not yet
    /// heard has none.
    pub fn heard(&self) -> HashMap<String, Vec<Instant>> {
        self.shared
            .heard
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .iter()
            .map(|(k, v)| (k.clone(), v.iter().copied().collect()))
            .collect()
    }

    /// The graph's topics, as last read (a listener only; None before the first read,
    /// and always for the panel's node).
    pub fn topics(&self) -> Option<Vec<TopicSeen>> {
        self.shared
            .topics
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone()
    }

    fn start_as(args: Vec<String>, config: PanelConfig, role: Role) -> Result<(Self, PanelConfig)> {
        let (ready_tx, ready_rx) = mpsc::channel::<Ready>();
        let (update_tx, updates) = mpsc::sync_channel(QUEUE);
        let shared = Arc::new(Shared {
            frames: AtomicU64::new(0),
            command: Mutex::new(None),
            calibration: Mutex::new(None),
            estop_presses: AtomicU64::new(0),
            stopped: AtomicBool::new(false),
            topics: Mutex::new(None),
            nodes: Mutex::new(None),
            heard: Mutex::new(HashMap::new()),
        });
        let thread = {
            let shared = Arc::clone(&shared);
            thread::Builder::new().name("ros".into()).spawn(move || {
                let mut ready = Some(ready_tx);
                if let Err(e) = spin(args, config, &role, update_tx, &shared, &mut ready) {
                    match ready.take() {
                        Some(r) => {
                            let _ = r.send(Err(e));
                        }
                        None => eprintln!("hw_panel: the ROS node stopped: {e:#}"),
                    }
                }
                shared.stopped.store(true, Ordering::SeqCst);
            })?
        };
        let (config, executor) = ready_rx
            .recv()
            .map_err(|_| anyhow!("the ROS thread ended before the node was up"))?
            .context("starting the ROS node (is ROS sourced? try tools/ros.sh, or --demo)")?;
        {
            let shared = Arc::clone(&shared);
            let executor = Arc::clone(&executor);
            // One handler a process: a second node (only the tests make one) shares it.
            match ctrlc::set_handler(move || {
                shared.stopped.store(true, Ordering::SeqCst);
                executor.halt_spinning();
            }) {
                Ok(()) | Err(ctrlc::Error::MultipleHandlers) => {}
                Err(e) => return Err(e.into()),
            }
        }
        let source = Self {
            updates,
            shared,
            executor,
            thread: Some(thread),
        };
        Ok((source, config))
    }
}

impl crate::source::DataSource for RosSource {
    fn label(&self) -> &'static str {
        "ROS"
    }

    fn drain(&mut self, _now: Instant) -> Vec<Update> {
        self.updates.try_iter().collect()
    }

    fn press_estop(&mut self) {
        self.shared.estop_presses.fetch_add(1, Ordering::SeqCst);
    }

    fn frame_drawn(&mut self, command: Option<Command>, calibration: Option<Request>) {
        *self
            .shared
            .command
            .lock()
            .unwrap_or_else(PoisonError::into_inner) = command;
        *self
            .shared
            .calibration
            .lock()
            .unwrap_or_else(PoisonError::into_inner) = calibration;
        self.shared.frames.fetch_add(1, Ordering::Relaxed);
    }

    fn has_stopped(&self) -> bool {
        self.shared.stopped.load(Ordering::SeqCst)
    }
}

impl Drop for RosSource {
    fn drop(&mut self) {
        self.executor.halt_spinning();
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// The ROS thread: makes the node, says it's ready, then spins until halted.
fn spin(
    args: Vec<String>,
    config: PanelConfig,
    role: &Role,
    tx: SyncSender<Update>,
    shared: &Arc<Shared>,
    ready: &mut Option<mpsc::Sender<Ready>>,
) -> Result<()> {
    let context = Context::new(args, InitOptions::default())?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node(match role {
        Role::Panel => NODE_NAME,
        Role::Listener(name, _) | Role::WebDriver(name, _) => name.as_str(),
    })?;
    let (_params, config) = Params::declare(&node, config)?;
    let topic = |t: Topic| config.topic(t).to_owned();
    let latched = QoSProfile::topics_default()
        .reliable()
        .transient_local()
        .keep_last(1);
    let reliable10 = QoSProfile::topics_default().reliable().keep_last(10);
    let newest = QoSProfile::sensor_data_default().keep_last(1);

    let _vehicle =
        node.create_subscription(topic(Topic::VehicleStatus).as_str().sensor_data_qos(), {
            let tx = tx.clone();
            move |m: VehicleStatusMsg| send(&tx, Update::Vehicle(vehicle(&m)))
        })?;
    let actuator = |t: Topic, wrap: fn(Actuator) -> Update| {
        let tx = tx.clone();
        node.create_subscription(
            topic(t).as_str().sensor_data_qos(),
            move |m: ActuatorState| {
                send(
                    &tx,
                    wrap(Actuator {
                        command: m.command,
                        measured: m.measured,
                    }),
                )
            },
        )
    };
    let _steering = actuator(Topic::Steering, Update::Steering)?;
    let _throttle = actuator(Topic::Throttle, Update::Throttle)?;
    let _brake = actuator(Topic::Brake, Update::Brake)?;
    let _wheels = node.create_subscription(topic(Topic::Wheels).as_str().sensor_data_qos(), {
        let tx = tx.clone();
        move |m: WheelSpeeds| {
            send(
                &tx,
                Update::Wheels(Wheels {
                    front_left: m.front_left,
                    front_right: m.front_right,
                    rear_left: m.rear_left,
                    rear_right: m.rear_right,
                }),
            )
        }
    })?;
    let _imu = node.create_subscription(topic(Topic::Imu).as_str().sensor_data_qos(), {
        let tx = tx.clone();
        move |m: Imu| {
            let (a, g) = (&m.linear_acceleration, &m.angular_velocity);
            send(
                &tx,
                Update::Imu(ImuReading {
                    accel: [a.x, a.y, a.z],
                    gyro: [g.x, g.y, g.z],
                }),
            )
        }
    })?;
    let _gps = node.create_subscription(topic(Topic::Gps).as_str().sensor_data_qos(), {
        let tx = tx.clone();
        move |m: NavSatFix| send(&tx, Update::Gps(fix(&m)))
    })?;
    let _lidar = node.create_subscription(topic(Topic::Lidar).as_str().qos(newest), {
        let tx = tx.clone();
        move |_: PointCloud2| send(&tx, Update::Counted(Row::Lidar))
    })?;
    let _radar = node.create_subscription(topic(Topic::Radar).as_str().qos(newest), {
        let tx = tx.clone();
        move |_: PointCloud2| send(&tx, Update::Counted(Row::Radar))
    })?;
    let _camera = node.create_subscription(topic(Topic::Camera).as_str().qos(newest), {
        let tx = tx.clone();
        move |_: Box<Image>| send(&tx, Update::Counted(Row::Camera))
    })?;
    let _battery = node.create_subscription(topic(Topic::Battery).as_str().sensor_data_qos(), {
        let tx = tx.clone();
        move |m: BatteryState| {
            let b = Battery::from_message(m.voltage, m.percentage, m.current);
            send(&tx, Update::Battery(b))
        }
    })?;
    let _source = node.create_subscription(topic(Topic::Source).as_str().qos(latched), {
        let tx = tx.clone();
        move |m: DataSource| send(&tx, Update::Source(announcement(&m)))
    })?;
    let _estop_in = node.create_subscription(topic(Topic::Estop).as_str().qos(reliable10), {
        let tx = tx.clone();
        move |m: Bool| send(&tx, Update::Estop(m.data))
    })?;
    let _control = node.create_subscription(topic(Topic::Control).as_str().qos(reliable10), {
        let tx = tx.clone();
        move |m: TwistStamped| {
            let c = Command {
                speed: m.twist.linear.x,
                yaw_rate: m.twist.angular.z,
            };
            send(&tx, Update::Mux(c))
        }
    })?;
    let _geofence =
        node.create_subscription(topic(Topic::GeofenceLock).as_str().sensor_data_qos(), {
            let tx = tx.clone();
            move |m: Bool| send(&tx, Update::GeofenceLock(m.data))
        })?;
    let _no_timeout =
        node.create_subscription(topic(Topic::NoTimeoutLock).as_str().qos(latched), {
            let tx = tx.clone();
            move |m: Bool| send(&tx, Update::NoTimeoutLock(m.data))
        })?;

    let _raw = node.create_subscription(topic(Topic::SteeringRaw).as_str().sensor_data_qos(), {
        let tx = tx.clone();
        move |m: ActuatorRaw| {
            let raw = Raw {
                position: m.valid.then_some(m.position),
                state: FirmwareState::from_byte(m.calibration),
            };
            send(&tx, Update::SteeringRaw(raw))
        }
    })?;
    let _cal_line =
        node.create_subscription(topic(Topic::CalibrationLine).as_str().qos(reliable10), {
            let tx = tx.clone();
            move |m: StringMsg| send(&tx, Update::CalibrationLine(m.data))
        })?;

    // The GRAPHS page: read only.
    let drive = |m: &AckermannDriveStamped| Drive {
        stamp_ns: stamp_ns(&m.header),
        speed: f64::from(m.drive.speed),
        steering: f64::from(m.drive.steering_angle),
    };
    let _ego = node.create_subscription(topic(Topic::EgoCommand).as_str().sensor_data_qos(), {
        let tx = tx.clone();
        move |m: AckermannDriveStamped| send(&tx, Update::EgoCommand(drive(&m)))
    })?;
    let _car = node.create_subscription(topic(Topic::CarCommand).as_str().sensor_data_qos(), {
        let tx = tx.clone();
        move |m: AckermannDriveStamped| send(&tx, Update::CarCommand(drive(&m)))
    })?;
    // In a simulator the output mux sends the same command here instead (it sends one or
    // the other): the GRAPHS page's mux hop, there too (TODO 286a).
    let _sim = node.create_subscription(topic(Topic::SimCommand).as_str().sensor_data_qos(), {
        let tx = tx.clone();
        move |m: AckermannDriveStamped| send(&tx, Update::CarCommand(drive(&m)))
    })?;
    let _link = node.create_subscription(topic(Topic::LinkFrame).as_str().sensor_data_qos(), {
        let tx = tx.clone();
        move |m: LinkFrame| {
            let f = PiFrame {
                version: m.version,
                counter: m.counter,
                check: m.check,
                armed: m.armed,
                estop: m.estop,
                steering: f64::from(m.steering),
                speed: f64::from(m.speed),
                accel: f64::from(m.accel),
                written: m.written,
                write_errors: m.write_errors,
            };
            send(&tx, Update::LinkFrame(f))
        }
    })?;
    let _uplink =
        node.create_subscription(topic(Topic::UplinkHealth).as_str().sensor_data_qos(), {
            let tx = tx.clone();
            move |m: UplinkHealth| {
                let h = Health {
                    fresh: m.fresh,
                    frames: m.frames,
                    lost: m.lost,
                    bad: m.bad,
                };
                send(&tx, Update::UplinkHealth(h))
            }
        })?;

    // The panel's publishers and its sending timer; a listener has neither (it only
    // reads the graph); the web page's driver (D1) has the buttons and the E-STOP, and
    // the listener's graph timer.
    // A listener's watched topics: only timed.
    let watch = match role {
        Role::Panel => &[][..],
        Role::Listener(_, w) | Role::WebDriver(_, w) => w.as_slice(),
    };
    let _watched = watch
        .iter()
        .map(|w| watch_topic(&node, shared, w, latched))
        .collect::<Result<Vec<_>>>()?;

    let _timers: Vec<Timer> = match role {
        Role::Panel => vec![sending_timer(&node, shared, &tx, &config, true)?],
        Role::Listener(..) => vec![graph_timer(&node, shared)?],
        Role::WebDriver(..) => vec![
            sending_timer(&node, shared, &tx, &config, false)?,
            graph_timer(&node, shared)?,
        ],
    };

    if let Some(r) = ready.take() {
        r.send(Ok((config, Arc::clone(executor.commands()))))
            .map_err(|_| anyhow!("the window closed while the node started"))?;
    }
    // rcl_wait can wake for a timer a moment before the timer counts as ready and then
    // say RCL_RET_TIMEOUT (seen 29 Nov: aav_web stopped after a few minutes, its 10 ms
    // sending timer on). That is no failure: spin again. Halted (Ctrl-C): no errors, stop.
    loop {
        let errors = executor.spin(SpinOptions::default());
        if errors.is_empty() || shared.stopped.load(Ordering::SeqCst) {
            return Ok(());
        }
        if let Some(e) = errors.into_iter().find(|e| !is_timeout(e)) {
            return Err(e.into());
        }
    }
}

/// rcl's "the wait timed out", which a wait with no timeout of its own can still give.
fn is_timeout(e: &RclrsError) -> bool {
    matches!(
        e,
        RclrsError::RclError {
            code: RclReturnCode::Timeout,
            ..
        }
    )
}

/// The sending timer: the buttons' command under hud-core's heartbeat and the E-STOP's
/// burst; with `panel`, also the window's alive count and the calibration page's request
/// (the hardware panel's). The web page's driver (`panel` false) sends only the buttons
/// and the E-STOP, through the same rules.
fn sending_timer(
    node: &Node,
    shared: &Arc<Shared>,
    tx: &SyncSender<Update>,
    config: &PanelConfig,
    panel: bool,
) -> Result<Timer> {
    let topic = |t: Topic| config.topic(t).to_owned();
    let reliable10 = QoSProfile::topics_default().reliable().keep_last(10);
    let tx = tx.clone();
    let estop_pub: Publisher<Bool> =
        node.create_publisher(topic(Topic::Estop).as_str().qos(reliable10))?;
    // The panel's window says it draws, and sends the calibration page's request; the web
    // page's driver sends neither.
    let alive_pub: Option<Publisher<UInt64>> = panel
        .then(|| node.create_publisher(topic(Topic::ScreenAlive).as_str().qos(reliable10)))
        .transpose()?;
    let buttons_pub: Publisher<TwistStamped> =
        node.create_publisher(topic(Topic::Buttons).as_str().qos(reliable10))?;
    let calibration_pub: Option<Publisher<SteeringCalibration>> = panel
        .then(|| node.create_publisher(topic(Topic::SteeringCalibration).as_str().qos(reliable10)))
        .transpose()?;
    Ok(node.create_timer_repeating(TICK, {
        let node = Arc::clone(node);
        let shared = Arc::clone(shared);
        let mut heartbeat = Heartbeat::default();
        let mut button = EstopButton::default();
        let mut presses_seen = 0;
        let mut failed = false;
        let mut cal_failed = false;
        move || {
            let now = Instant::now();
            // The buttons: only while the window draws.
            let drawn = Frames(shared.frames.load(Ordering::Relaxed));
            if let Some(Frames(count)) = heartbeat.poll(now, drawn) {
                if let Some(alive) = &alive_pub {
                    let _ = alive.publish(UInt64 { data: count });
                }
                let command = *shared
                    .command
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner);
                if let Some(c) = command {
                    match buttons_pub.publish(twist(c)) {
                        Ok(()) => failed = false,
                        Err(e) if !failed => {
                            failed = true;
                            log_error!(node.logger(), "the buttons' command wasn't published: {e}");
                        }
                        Err(_) => {}
                    }
                }
                let calibration = *shared
                    .calibration
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner);
                if let (Some(r), Some(calibration_pub)) = (calibration, &calibration_pub) {
                    match calibration_pub.publish(steering_calibration(r)) {
                        Ok(()) => cal_failed = false,
                        Err(e) if !cal_failed => {
                            cal_failed = true;
                            log_error!(
                                node.logger(),
                                "the calibration request wasn't published: {e}"
                            );
                        }
                        Err(_) => {}
                    }
                }
            }
            // The E-STOP: true 5 times, never false.
            let presses = shared.estop_presses.load(Ordering::SeqCst);
            if presses != presses_seen {
                presses_seen = presses;
                log_warn!(
                    node.logger(),
                    "e-stop pressed on {}: publishing true",
                    if panel {
                        "the hardware panel"
                    } else {
                        "the web page"
                    }
                );
                button.press(now);
            }
            if button.poll(now).is_some() {
                let sent = match estop_pub.publish(Bool { data: true }) {
                    Ok(()) => Some(estop_pub.get_subscription_count().unwrap_or(0)),
                    Err(e) => {
                        log_error!(node.logger(), "the e-stop wasn't published: {e}");
                        None
                    }
                };
                send(&tx, Update::EstopSent(sent));
            }
        }
    })?)
}

/// A listener's timer: once a second, the graph's topics, their types and publishers,
/// and its nodes.
fn graph_timer(node: &Node, shared: &Arc<Shared>) -> Result<Timer> {
    let reader = Arc::clone(node);
    let shared = Arc::clone(shared);
    Ok(node.create_timer_repeating(GRAPH_EVERY, move || {
        let Ok(names) = reader.get_topic_names_and_types() else {
            return;
        };
        let mut seen: Vec<TopicSeen> = names
            .into_iter()
            .map(|(name, types)| {
                let mut by: Vec<String> = reader
                    .get_publishers_info_by_topic(&name)
                    .map(|info| info.into_iter().map(|i| i.node_name).collect())
                    .unwrap_or_default();
                by.sort();
                TopicSeen {
                    publishers: by.len(),
                    publisher_nodes: by,
                    name,
                    types,
                }
            })
            .collect();
        seen.sort_by(|a, b| a.name.cmp(&b.name));
        let mut nodes: Vec<String> = reader
            .get_node_names()
            .map(|n| n.into_iter().map(|n| n.name).collect())
            .unwrap_or_default();
        nodes.sort();
        nodes.dedup();
        *shared.topics.lock().unwrap_or_else(PoisonError::into_inner) = Some(seen);
        *shared.nodes.lock().unwrap_or_else(PoisonError::into_inner) = Some(nodes);
    })?)
}

/// What a watched topic's subscription is: one of two message types.
/// Kept only to stay subscribed.
enum Watched {
    Odometry { _sub: Subscription<Odometry> },
    Grid { _sub: Subscription<OccupancyGrid> },
}

/// A watched topic's subscription: each message's arrival, kept; the message dropped.
fn watch_topic(
    node: &Node,
    shared: &Arc<Shared>,
    w: &Watch,
    latched: QoSProfile,
) -> Result<Watched> {
    let arrived = {
        let shared = Arc::clone(shared);
        let topic = w.topic.clone();
        move || {
            let mut heard = shared.heard.lock().unwrap_or_else(PoisonError::into_inner);
            let times = heard.entry(topic.clone()).or_default();
            if times.len() == HEARD_KEPT {
                times.pop_front();
            }
            times.push_back(Instant::now());
        }
    };
    Ok(match w.kind {
        WatchKind::Odometry => Watched::Odometry {
            _sub: node
                .create_subscription(w.topic.as_str().sensor_data_qos(), move |_: Odometry| {
                    arrived()
                })?,
        },
        WatchKind::LatchedGrid => Watched::Grid {
            _sub: node.create_subscription(
                w.topic.as_str().qos(latched),
                move |_: Box<OccupancyGrid>| arrived(),
            )?,
        },
    })
}

/// Sends one update to the screen; drops it if the screen is far behind.
fn send(tx: &SyncSender<Update>, update: Update) {
    match tx.try_send(update) {
        Ok(()) | Err(TrySendError::Full(_)) | Err(TrySendError::Disconnected(_)) => {}
    }
}

/// A header's stamp in ns (0: none), to pair ego's command with the mux's.
fn stamp_ns(h: &Header) -> u64 {
    let secs = u64::try_from(h.stamp.sec).unwrap_or(0);
    secs * 1_000_000_000 + u64::from(h.stamp.nanosec)
}

/// The buttons' command as twist_mux takes it: base_link, stamp 0 (see the module's notes).
fn twist(c: Command) -> TwistStamped {
    TwistStamped {
        header: Header {
            frame_id: "base_link".into(),
            ..Default::default()
        },
        twist: Twist {
            linear: Vector3 {
                x: c.speed,
                y: 0.0,
                z: 0.0,
            },
            angular: Vector3 {
                x: 0.0,
                y: 0.0,
                z: c.yaw_rate,
            },
        },
    }
}

/// The calibration page's request as the bridge takes it (stamp 0: it goes by arrival).
fn steering_calibration(r: Request) -> SteeringCalibration {
    let (mode, target) = match r {
        Request::Off => (SteeringCalibration::MODE_OFF, 0),
        Request::Limp => (SteeringCalibration::MODE_LIMP, 0),
        Request::Jog(target) => (SteeringCalibration::MODE_JOG, target),
    };
    SteeringCalibration {
        header: Header::default(),
        mode,
        target,
    }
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

fn fix(m: &NavSatFix) -> Fix {
    Fix::from(RawFix {
        status: m.status.status,
        latitude: m.latitude,
        longitude: m.longitude,
        altitude: m.altitude,
        position_covariance: m.position_covariance,
        position_covariance_type: m.position_covariance_type,
    })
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

/// The node's parameters: each topic's name, the numbers and the theme. Read once.
struct Params {
    _names: Vec<ReadOnlyParameter<Arc<str>>>,
    _numbers: Vec<ReadOnlyParameter<f64>>,
    _counts: Vec<ReadOnlyParameter<i64>>,
    _easter_egg: ReadOnlyParameter<bool>,
}

impl Params {
    /// Declares them, with `config` (config/hw_panel.yaml) as the defaults, and returns
    /// the settings as ROS has them (a --params-file or -p wins).
    fn declare(node: &Node, mut config: PanelConfig) -> Result<(Self, PanelConfig)> {
        let mut names = Vec::new();
        for t in Topic::ALL {
            let p = node
                .declare_parameter::<Arc<str>>(t.parameter())
                .default(config.topic(t).into())
                .read_only()?;
            config.set_topic(t, p.get().to_string());
            names.push(p);
        }
        let theme = node
            .declare_parameter::<Arc<str>>("theme")
            .default(config.theme.as_str().into())
            .read_only()?;
        config.theme = theme.get().parse()?;
        names.push(theme);
        let esp32 = node
            .declare_parameter::<Arc<str>>("esp32_url")
            .default(config.esp32_url.as_str().into())
            .read_only()?;
        config.esp32_url = esp32.get().to_string();
        names.push(esp32);
        let mut numbers = Vec::new();
        for n in Number::ALL {
            let p = node
                .declare_parameter(n.parameter())
                .default(config.number(n))
                .read_only()?;
            config.set_number(n, p.get());
            numbers.push(p);
        }
        let mut counts = Vec::new();
        for c in Count::ALL {
            let p = node
                .declare_parameter(c.parameter())
                .default(i64::from(config.count(c)))
                .read_only()?;
            config.set_count(c, p.get())?;
            counts.push(p);
        }
        let easter_egg = node
            .declare_parameter("easter_egg")
            .default(config.easter_egg)
            .read_only()?;
        config.easter_egg = easter_egg.get();
        config.validate()?;
        let params = Self {
            _names: names,
            _numbers: numbers,
            _counts: counts,
            _easter_egg: easter_egg,
        };
        Ok((params, config))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::source::DataSource as _;
    use std::sync::atomic::AtomicUsize;

    /// A listener (the web page's) publishes nothing of its own: only what every rclrs
    /// node has (`/rosout`, `/parameter_events`). It reads the graph: within a few
    /// seconds its topics list has a talker's topic, with its type and one publisher.
    /// Needs ROS sourced; this computer only, on ROS_DOMAIN_ID (95 unless set).
    #[test]
    fn a_listener_publishes_nothing_and_reads_the_graph() -> Result<()> {
        if std::env::var_os("ROS_DOMAIN_ID").is_none() {
            std::env::set_var("ROS_DOMAIN_ID", "95");
        }
        std::env::set_var("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST");
        let name = format!("web_listener_test_{}", std::process::id());
        let odom = format!("/{name}/odom");
        let watch = vec![Watch {
            topic: odom.clone(),
            kind: WatchKind::Odometry,
        }];
        let (listener, _) =
            RosSource::listen(vec![name.clone()], PanelConfig::default(), &name, watch)?;

        let context = Context::default_from_env()?;
        let mut executor = context.create_basic_executor();
        let talker_name = format!("{name}_talker");
        let talker = executor.create_node(talker_name.as_str())?;
        let said = format!("/{name}/said");
        let publisher: Publisher<Bool> = talker.create_publisher(said.as_str())?;
        let odom_out: Publisher<Odometry> = talker.create_publisher(odom.as_str())?;
        let mut seen = None;
        for _ in 0..50 {
            let _ = publisher.publish(Bool { data: true });
            let _ = odom_out.publish(Odometry::default());
            executor.spin(SpinOptions::default().timeout(Duration::from_millis(100)));
            seen = listener
                .topics()
                .and_then(|t| t.into_iter().find(|t| t.name == said));
            let heard = listener.heard().get(&odom).is_some_and(|t| !t.is_empty());
            if seen.is_some() && heard {
                break;
            }
        }
        let seen = seen.expect("the listener's graph never had the talker's topic");
        assert_eq!(seen.types, vec!["std_msgs/msg/Bool".to_owned()]);
        assert_eq!(seen.publishers, 1);
        assert_eq!(seen.publisher_nodes, vec![talker_name.clone()]);
        let nodes = listener.nodes().expect("the graph's nodes");
        assert!(
            nodes.contains(&talker_name) && nodes.contains(&name),
            "{nodes:?}"
        );
        assert!(
            listener.heard().get(&odom).is_some_and(|t| !t.is_empty()),
            "the watched topic was never timed"
        );

        let its_own: Vec<String> = talker
            .get_publisher_names_and_types_by_node(&name, "/")?
            .into_keys()
            .filter(|t| t != "/rosout" && t != "/parameter_events")
            .collect();
        assert!(its_own.is_empty(), "the listener publishes {its_own:?}");
        Ok(())
    }

    /// The web page's driver (D1) publishes only the buttons' command and the e-stop: no
    /// alive count, no calibration request; and the command only while it is fed.
    /// Needs ROS sourced; this computer only, on ROS_DOMAIN_ID (95 unless set).
    #[test]
    fn the_web_driver_publishes_only_the_buttons_and_the_estop() -> Result<()> {
        if std::env::var_os("ROS_DOMAIN_ID").is_none() {
            std::env::set_var("ROS_DOMAIN_ID", "95");
        }
        std::env::set_var("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST");
        let name = format!("web_driver_test_{}", std::process::id());
        let buttons = format!("/{name}/buttons");
        let mut config = PanelConfig::default();
        config.set_topic(Topic::Buttons, buttons.clone());
        config.set_topic(Topic::Estop, format!("/{name}/estop"));
        let (mut driver, config) =
            RosSource::listen_and_drive(vec![name.clone()], config, &name, Vec::new())?;

        let context = Context::default_from_env()?;
        let mut executor = context.create_basic_executor();
        let ear = executor.create_node(format!("{name}_ear").as_str())?;
        let heard = Arc::new(AtomicUsize::new(0));
        let _sub = ear.create_subscription(buttons.as_str().reliable().keep_last(10), {
            let heard = Arc::clone(&heard);
            move |_: TwistStamped| {
                heard.fetch_add(1, Ordering::SeqCst);
            }
        })?;
        let go = Command {
            speed: 0.3,
            yaw_rate: 0.0,
        };
        // Fed every 5 ms for 2 s, as aav_web's loop: about 10 commands a second.
        for _ in 0..400 {
            driver.frame_drawn(Some(go), None);
            executor.spin(SpinOptions::default().timeout(Duration::from_millis(5)));
        }
        let fed = heard.load(Ordering::SeqCst);
        assert!((10..=25).contains(&fed), "{fed} commands in 2 s");
        // Not fed: nothing more.
        executor.spin(SpinOptions::default().timeout(Duration::from_millis(500)));
        let settled = heard.load(Ordering::SeqCst);
        executor.spin(SpinOptions::default().timeout(Duration::from_millis(1000)));
        assert_eq!(heard.load(Ordering::SeqCst), settled, "sent while not fed");

        let mut its_own: Vec<String> = ear
            .get_publisher_names_and_types_by_node(&name, "/")?
            .into_keys()
            .filter(|t| t != "/rosout" && t != "/parameter_events")
            .collect();
        its_own.sort();
        let mut expected = vec![buttons, config.topic(Topic::Estop).to_owned()];
        expected.sort();
        assert_eq!(its_own, expected);
        Ok(())
    }

    /// The real node, as twist_mux would hear it: no command before the window draws;
    /// the buttons' command (and the calibration request, as the bridge would hear it)
    /// at about 10 Hz while it draws; none once it stops drawing, even with a command
    /// still held; and an E-STOP press is five trues, never false.
    /// Needs ROS sourced; runs on this computer only, on ROS_DOMAIN_ID (95 unless set),
    /// with topics of its own.
    #[test]
    fn sends_only_while_the_window_draws_and_the_estop_is_five_trues() -> Result<()> {
        if std::env::var_os("ROS_DOMAIN_ID").is_none() {
            std::env::set_var("ROS_DOMAIN_ID", "95");
        }
        std::env::set_var("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST");
        let prefix = format!("/hw_panel_test_{}", std::process::id());
        let (buttons, estop) = (format!("{prefix}/buttons"), format!("{prefix}/estop"));
        let mut config = PanelConfig::default();
        config.set_topic(Topic::Buttons, buttons.clone());
        config.set_topic(Topic::Estop, estop.clone());
        let cal_topic = format!("{prefix}/steering_calibration");
        config.set_topic(Topic::SteeringCalibration, cal_topic.clone());
        let (mut panel, _) = RosSource::start(vec!["hw_panel".into()], config)?;

        let context = Context::default_from_env()?;
        let mut executor = context.create_basic_executor();
        let listener = executor.create_node("hw_panel_test_listener")?;
        let commands = Arc::new(Mutex::new(Vec::<f64>::new()));
        let _sub = listener.create_subscription(buttons.as_str().reliable().keep_last(10), {
            let commands = Arc::clone(&commands);
            move |m: TwistStamped| {
                commands
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner)
                    .push(m.twist.linear.x)
            }
        })?;
        let requests = Arc::new(Mutex::new(Vec::<(u8, u16)>::new()));
        let _cal_sub =
            listener.create_subscription(cal_topic.as_str().reliable().keep_last(10), {
                let requests = Arc::clone(&requests);
                move |m: SteeringCalibration| {
                    requests
                        .lock()
                        .unwrap_or_else(PoisonError::into_inner)
                        .push((m.mode, m.target))
                }
            })?;
        let (trues, falses) = (Arc::new(AtomicUsize::new(0)), Arc::new(AtomicUsize::new(0)));
        let _estop_sub =
            listener.create_subscription(estop.as_str().reliable().keep_last(10), {
                let (trues, falses) = (Arc::clone(&trues), Arc::clone(&falses));
                move |m: Bool| {
                    let n = if m.data { &trues } else { &falses };
                    n.fetch_add(1, Ordering::SeqCst);
                }
            })?;
        let count = || {
            commands
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .len()
        };
        let spin = |executor: &mut Executor, ms| {
            executor.spin(SpinOptions::default().timeout(Duration::from_millis(ms)));
        };

        spin(&mut executor, 1500);
        assert_eq!(count(), 0, "a command before the first frame");

        // Draw at about 30 fps for 2 s, holding 0.3 m/s.
        let held = Command::from_steering(0.3, 0.0, 1.57);
        let end = Instant::now() + Duration::from_secs(2);
        while Instant::now() < end {
            panel.frame_drawn(Some(held), Some(Request::Jog(2000)));
            spin(&mut executor, 33);
        }
        let drawing = count();
        assert!((15..=21).contains(&drawing), "{drawing} commands in 2 s");
        assert!(commands
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .iter()
            .all(|&v| (v - 0.3).abs() < 1e-9));

        // The calibration request goes at the same beat, as the bridge reads it.
        let asked = requests
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();
        assert!(
            (15..=21).contains(&asked.len()),
            "{} requests in 2 s",
            asked.len()
        );
        assert!(asked
            .iter()
            .all(|&r| r == (SteeringCalibration::MODE_JOG, 2000)));

        // The window freezes with the command still held: nothing more goes out.
        spin(&mut executor, 1000);
        let after = requests
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .len();
        assert!(after <= asked.len() + 1, "requests after the freeze");
        assert!(
            count() <= drawing + 1,
            "{} after the window froze",
            count() - drawing
        );

        panel.press_estop();
        let deadline = Instant::now() + Duration::from_secs(3);
        while trues.load(Ordering::SeqCst) < 5 && Instant::now() < deadline {
            spin(&mut executor, 100);
        }
        spin(&mut executor, 1000);
        assert_eq!(trues.load(Ordering::SeqCst), 5);
        assert_eq!(falses.load(Ordering::SeqCst), 0);
        Ok(())
    }

    /// The GRAPHS page's topics reach the window as updates: ego's and the mux's
    /// commands with their stamps, a frame the Pi wrote, the uplink's health. Needs ROS
    /// sourced; this computer only, ROS_DOMAIN_ID (95 unless set), topics of its own.
    #[test]
    fn the_graphs_topics_arrive_as_updates() -> Result<()> {
        use ros_env::ackermann_msgs::msg::AckermannDrive;
        use ros_env::builtin_interfaces::msg::Time;
        if std::env::var_os("ROS_DOMAIN_ID").is_none() {
            std::env::set_var("ROS_DOMAIN_ID", "95");
        }
        std::env::set_var("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST");
        let prefix = format!("/hw_panel_graphs_test_{}", std::process::id());
        let mut config = PanelConfig::default();
        for t in [
            Topic::EgoCommand,
            Topic::CarCommand,
            Topic::LinkFrame,
            Topic::UplinkHealth,
        ] {
            config.set_topic(t, format!("{prefix}/{}", t.parameter()));
        }
        let (mut panel, config) = RosSource::start(vec!["hw_panel".into()], config)?;
        let context = Context::default_from_env()?;
        let executor = context.create_basic_executor();
        let talker = executor.create_node("hw_panel_graphs_test_talker")?;
        let ego: Publisher<AckermannDriveStamped> =
            talker.create_publisher(config.topic(Topic::EgoCommand))?;
        let link: Publisher<LinkFrame> = talker.create_publisher(config.topic(Topic::LinkFrame))?;
        let uplink: Publisher<UplinkHealth> =
            talker.create_publisher(config.topic(Topic::UplinkHealth))?;
        let mut got = Vec::new();
        let deadline = Instant::now() + Duration::from_secs(10);
        while Instant::now() < deadline && got.len() < 3 {
            let mut cmd = AckermannDriveStamped::default();
            cmd.header.stamp = Time {
                sec: 12,
                nanosec: 5,
            };
            cmd.drive = AckermannDrive {
                steering_angle: 0.25,
                speed: 0.5,
                ..Default::default()
            };
            ego.publish(cmd)?;
            link.publish(LinkFrame {
                version: 2,
                counter: 41,
                check: 17,
                steering: -0.1,
                speed: 0.3,
                written: 12040,
                ..Default::default()
            })?;
            uplink.publish(UplinkHealth {
                fresh: true,
                frames: 7,
                lost: 1,
                bad: 2,
                ..Default::default()
            })?;
            std::thread::sleep(Duration::from_millis(100));
            for u in panel.drain(Instant::now()) {
                let kind = std::mem::discriminant(&u);
                if !got
                    .iter()
                    .any(|g: &Update| std::mem::discriminant(g) == kind)
                {
                    got.push(u);
                }
            }
        }
        let ego = got.iter().find_map(|u| match u {
            Update::EgoCommand(d) => Some(*d),
            _ => None,
        });
        assert_eq!(
            ego,
            Some(Drive {
                stamp_ns: 12_000_000_005,
                speed: 0.5,
                steering: 0.25,
            })
        );
        let frame = got.iter().find_map(|u| match u {
            Update::LinkFrame(f) => Some(*f),
            _ => None,
        });
        assert!(
            frame.is_some_and(|f| (f.counter, f.check, f.written) == (41, 17, 12040)),
            "{frame:?}"
        );
        assert!(got.iter().any(|u| matches!(
            u,
            Update::UplinkHealth(Health {
                fresh: true,
                frames: 7,
                lost: 1,
                bad: 2
            })
        )));
        Ok(())
    }
}
