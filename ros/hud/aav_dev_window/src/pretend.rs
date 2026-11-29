//! Pretend data, as a drop-in for ROS: a walled lot, a car driving a loop, cubes, a camera
//! picture and log lines, through the same [`Feed`] and updates. No Bevy, no ROS, so its
//! tests run anywhere.

use std::{f64::consts::TAU, time::Instant};

use debug_core::{
    cubes::{Band, Cube, CubeScan, Metres},
    frames::Stamp,
    localization_health::Verdict,
    ndt::{MapCells, NdtStatus},
    state::{Localizer, Source, Update as DebugUpdate},
    track::TrackStatus,
    voxels::VoxelStatus,
    words,
};
use hud_core::{
    origin::{Announcement, Entry, Origin},
    picture::Picture,
    things::Thing,
    units::{Fraction, MetresPerSecond, Radians},
    vehicle::{Faults, Mode, VehicleStatus},
};
use map_core::{
    geom::{Point, Pose},
    grid::{Grid, GridInfo},
};

use nav_core::{
    marker::{self, Action, MarkerParts, Outline, Shape},
    zone::ZoneAction,
};

use crate::{
    car_frames,
    diagnostics::{DiagLevel, Status},
    events::{self, Channel},
    feed::{self, Feed, Level, RoadAhead, Update},
    plots::Signal,
    radar::{self, Mount},
};

/// A straight piece of wall on the map, metres.
pub type Wall = (Point, Point);

/// The picture's size: what Gazebo's chase camera sends today.
pub const PICTURE_WIDTH: u32 = 640;
pub const PICTURE_HEIGHT: u32 = 360;

/// The lot's walls: the outside with a gap, a building and a row of parked cars.
pub fn walls() -> Vec<Wall> {
    let p = Point::new;
    vec![
        (p(0.0, 0.0), p(50.0, 0.0)),
        (p(50.0, 0.0), p(50.0, 40.0)),
        (p(50.0, 40.0), p(0.0, 40.0)),
        (p(0.0, 40.0), p(0.0, 14.0)),
        (p(0.0, 10.0), p(0.0, 0.0)),
        (p(19.0, 20.0), p(31.0, 20.0)),
        (p(31.0, 20.0), p(31.0, 30.0)),
        (p(31.0, 30.0), p(19.0, 30.0)),
        (p(19.0, 30.0), p(19.0, 20.0)),
        (p(38.0, 7.0), p(38.0, 33.0)),
    ]
}

/// The street route: out of the lot's gap and 200 m along a street to the east, then
/// north (the coarse chunks follow it, `--chunks`).
pub fn route() -> Vec<Point> {
    let p = Point::new;
    vec![
        p(10.0, 12.0),
        p(0.0, 12.0),
        p(-6.0, 12.0),
        p(-6.0, -10.0),
        p(200.0, -10.0),
        p(200.0, 120.0),
    ]
}

/// The car at `t` seconds: a slow loop inside the lot, at about 1 m/s.
pub fn car_at(t: f64) -> Pose {
    const RADIUS: f64 = 9.0;
    let angle = t / RADIUS;
    Pose::new(
        10.0 + RADIUS * angle.cos(),
        12.0 + RADIUS * angle.sin(),
        (angle + TAU / 4.0).rem_euclid(TAU),
    )
}

/// The debug screen's news at `t`, for the world view's pages (wrap-up step 4): every
/// sensor's row, map -> odom, the truth, AMCL a little off with its particles, the health
/// checks (a WARN for 3 s in every 12), the voxels node's and the tracker's status.
pub fn debug_news(t: f64, car_map: Pose) -> Vec<DebugUpdate> {
    let pose = |who, pose, frame: &str| DebugUpdate::Pose {
        who,
        pose,
        frame: frame.to_owned(),
        speed: None,
    };
    let heard = |source, detail: String| DebugUpdate::Heard { source, detail };
    let (x, y, yaw) = (car_map.position.x, car_map.position.y, car_map.yaw);
    // AMCL wanders round the truth, up to 0.4 m.
    let amcl = Pose::new(
        x + 0.4 * (t * 0.7).sin(),
        y + 0.25 * (t * 0.5).cos(),
        yaw + 0.03,
    );
    let particles = (0..300)
        .map(|i| {
            let (a, b, c) = (noise(i, 7), noise(i, 8), noise(i, 9));
            Pose::new(
                amcl.position.x + f64::from(a - 0.5) * 1.6,
                amcl.position.y + f64::from(b - 0.5) * 1.6,
                amcl.yaw + f64::from(c - 0.5) * 0.4,
            )
        })
        .collect();
    let health = if t % 12.0 > 9.0 {
        "WARN gyro_bias WARN: the IMU's yaw rate drifts 0.6 deg/s while still"
    } else {
        "OK"
    };
    vec![
        DebugUpdate::MapToOdom(Pose::new(ODOM_SHIFT.0, ODOM_SHIFT.1, 0.0)),
        pose(Localizer::Truth, Pose::new(x - 0.05, y + 0.03, yaw), "map"),
        pose(Localizer::Amcl, amcl, "map"),
        DebugUpdate::Particles {
            poses: particles,
            frame: "map".to_owned(),
        },
        heard(Source::Imu, words::imu(0.35 * (t * 0.4).sin())),
        heard(Source::Gps, words::gps(0, 2.25, 2.0)),
        heard(
            Source::Wheels,
            words::wheels([1.0, 1.02, f32::NAN, f32::NAN]),
        ),
        heard(Source::WheelOdom, words::speed(1.01)),
        DebugUpdate::LocalizationHealth(Verdict::parse(health)),
        DebugUpdate::VoxelsStatus(VoxelStatus::from_message(
            0,
            "road fitted",
            [
                ("cubes", "412"),
                ("ground_cubes", "1630"),
                ("ms", "4.2"),
                ("points", "28800"),
            ],
        )),
        DebugUpdate::Track(TrackStatus::from_values(
            "mppi_lag",
            [
                ("cross_track_m", "0.04"),
                ("loop_ms", "1.8"),
                ("left_m", "14.0"),
                ("missed_ticks", "0"),
            ],
        )),
    ]
}

/// A repeatable number in 0..1 for a cube.
fn noise(i: u32, salt: u32) -> f32 {
    let mut x = i.wrapping_mul(2_654_435_761) ^ salt.wrapping_mul(805_459_861);
    x ^= x >> 15;
    x = x.wrapping_mul(2_246_822_519);
    x ^= x >> 13;
    x as f32 / u32::MAX as f32
}

/// Cube `i`'s centre, relative to the car: x and y up to 30 m away, z up to 3 m.
pub fn cube_offset(i: u32) -> [f32; 3] {
    [
        (noise(i, 1) - 0.5) * 60.0,
        (noise(i, 2) - 0.5) * 60.0,
        noise(i, 3) * 3.0,
    ]
}

/// One rgb8 frame at `t` seconds, as a camera message carries it: sky, road, moving posts.
pub fn picture_at(t: f64) -> Vec<u8> {
    let (width, height) = (PICTURE_WIDTH as usize, PICTURE_HEIGHT as usize);
    let shift = (t * 40.0) as usize;
    let mut data = Vec::with_capacity(width * height * 3);
    for y in 0..height {
        for x in 0..width {
            let pixel: [u8; 3] = if y < height * 2 / 5 {
                [190, 195, 200]
            } else if (x + shift) % 160 < 14 && y < height * 3 / 5 {
                [80, 45, 30]
            } else {
                let shade = 70 + (y * 60 / height) as u8;
                [shade, shade, shade]
            };
            data.extend_from_slice(&pixel);
        }
    }
    data
}

/// Log line number `n`, as the console will get them from `/rosout`.
pub fn log_line(n: u32) -> (Level, String) {
    match n % 9 {
        4 => (
            Level::Warn,
            format!("[controller_server] running late, {} ms", 40 + n % 30),
        ),
        8 => (
            Level::Error,
            "[sensor_watchdog] pretend: GPS stale for 0.6 s".to_owned(),
        ),
        k if k % 2 == 0 => (
            Level::Info,
            format!("[ndt] matched, score {:.2}", 2.5 + f64::from(n % 7) * 0.05),
        ),
        _ => (
            Level::Info,
            format!("[voxels] {} cubes, 6 ms", 900 + n % 60),
        ),
    }
}

/// Where odom sits on the map, as a real run's isn't the same either.
const ODOM_SHIFT: (f64, f64) = (0.5, -0.3);
/// Below this height a cube counts as road: `debug_hud.yaml`'s `ground_height`.
const GROUND_HEIGHT: f64 = 0.25;
/// The cubes' edge, metres: `aav_voxels`' size.
pub const CUBE_SIDE: f32 = 0.25;
/// The pretend grids' cell, metres.
const CELL: f64 = 0.25;
/// Nav2's danger halo round a wall, metres.
const HALO: f64 = 1.5;

/// The distance from `p` to a piece of wall.
fn to_wall(p: Point, (a, b): Wall) -> f64 {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let k = (((p.x - a.x) * dx + (p.y - a.y) * dy) / (dx * dx + dy * dy)).clamp(0.0, 1.0);
    p.distance(Point::new(a.x + k * dx, a.y + k * dy)).0
}

/// A grid of the lot, each cell's value from its distance to the nearest wall.
fn lot_grid(value: impl Fn(f64) -> i8) -> Option<Grid> {
    const WIDTH: u32 = 220;
    const HEIGHT: u32 = 180;
    const MARGIN: f64 = 2.5;
    let walls = walls();
    let mut cells = Vec::with_capacity((WIDTH * HEIGHT) as usize);
    for row in 0..HEIGHT {
        for column in 0..WIDTH {
            let p = Point::new(
                (f64::from(column) + 0.5) * CELL - MARGIN,
                (f64::from(row) + 0.5) * CELL - MARGIN,
            );
            let nearest = walls
                .iter()
                .map(|w| to_wall(p, *w))
                .fold(f64::MAX, f64::min);
            cells.push(value(nearest));
        }
    }
    let info = GridInfo {
        width: WIDTH,
        height: HEIGHT,
        resolution: CELL,
        origin: Pose::new(-MARGIN, -MARGIN, 0.0),
    };
    Grid::new(info, "map".to_owned(), cells).ok()
}

/// The lot as NDT's map would see it.
pub fn ndt_cells() -> MapCells {
    let points = walls().into_iter().flat_map(|(a, b)| {
        (0..=200).flat_map(move |step| {
            let k = f64::from(step) / 200.0;
            [0.5, 1.5].map(|z| [a.x + (b.x - a.x) * k, a.y + (b.y - a.y) * k, z])
        })
    });
    MapCells::from_points(points, 1.0)
}

/// A pretend road ahead (`/world/road_ahead`): from the gate east along the lot's lower
/// lane, slowing to a stop for the goal, as the behaviour planner draws it.
pub fn road_ahead() -> RoadAhead {
    const SPACING: f64 = 1.0;
    const LENGTH: u32 = 30;
    const TOP: f64 = 2.5;
    let points: Vec<_> = (0..=LENGTH)
        .map(|i| {
            let along = f64::from(i) * SPACING;
            let to_end = f64::from(LENGTH) * SPACING - along;
            // The stopping law's shape: v = sqrt(2 a d), a = 0.5 m/s², capped.
            let limit = (2.0 * 0.5 * to_end).sqrt().min(TOP);
            (2.0 + along, 10.0, 0.0, limit)
        })
        .collect();
    let end = f64::from(LENGTH) * SPACING;
    RoadAhead::from_parts(&points, SPACING, end, &[(end, "goal".to_owned())])
}

/// Pretend ROS.
pub struct PretendFeed {
    started: Instant,
    cubes: u32,
    sent_once: bool,
    next_scan: f64,
    next_picture: f64,
    next_slow: f64,
    next_line: u32,
    next_ahead: f64,
    plan: Option<Point>,
}

/// The PLOTS tab's samples at `t`: the command swings round 1 m/s, the wheels follow it
/// 0.4 s late, the local EKF reads the wheels a little noisily; the steering command
/// swings and the actuator follows it 0.3 s late.
pub fn samples_at(t: f64) -> Vec<Update> {
    let command = |t: f64| 1.0 + 0.3 * (t / 3.0).sin();
    let steer = |t: f64| 0.15 + 0.1 * (t / 2.0).sin();
    let wobble = 0.03 * f64::from(noise((t * 10.0) as u32, 5) - 0.5);
    vec![
        Update::Sample(Signal::CommandSpeed, command(t)),
        Update::Sample(Signal::WheelSpeed, command(t - 0.4)),
        Update::Sample(Signal::EkfSpeed, command(t - 0.4) + wobble),
        Update::Sample(Signal::SteeringCommand, steer(t)),
        Update::Sample(Signal::SteeringMeasured, steer(t - 0.3)),
    ]
}

/// Whether the pretend watchdog's lock is on at `t`: 2 s in every 20.
fn pretend_locked(t: f64) -> bool {
    t % 20.0 > 18.0
}

/// The EVENTS tab's states at `t`: the output mux waits its first 2 s, the watchdog
/// locks 2 s in 20 (nobody drives then), behaviour goes round a stop sign every 16 s.
pub fn states_at(t: f64) -> Vec<Update> {
    let locked = pretend_locked(t);
    let (level, words) = events::lock_words(locked);
    let gate = if t < 2.0 {
        "WAIT - settling for 2 s after all clear"
    } else {
        "OPEN - sim: every source SIM"
    };
    let driving = if locked {
        "nobody; held: nav by sensors 30"
    } else {
        "nav (20)"
    };
    let behaviour = match (t % 16.0) as u32 {
        0..=7 => ("DRIVE", "", Level::Info),
        8..=10 => ("APPROACH", "sign", Level::Info),
        11..=13 => ("STOPPED", "sign", Level::Warn),
        _ => ("GO", "sign", Level::Info),
    };
    let (sensor_level, sensor_words) = events::sensor_mux_words(true, &[], &[]);
    vec![
        Update::State(Channel::WatchdogLock, level, words.to_owned()),
        Update::State(Channel::SensorMux, sensor_level, sensor_words),
        Update::State(
            Channel::Behaviour,
            behaviour.2,
            events::behaviour_words(Some(behaviour.0), Some(behaviour.1), ""),
        ),
        Update::Gate(gate.to_owned()),
        Update::Driving(driving.to_owned()),
    ]
}

/// The DIAGNOSTICS tab's statuses at `t`, as the watchdog, twist_mux, the EKF and a
/// camera stream send them; the GPS one WARNs while the pretend lock is on.
pub fn diagnostics_at(t: f64) -> Vec<Status> {
    let status = |name: &str, level, message: &str, values: &[(&str, &str)]| Status {
        name: name.to_owned(),
        hardware_id: String::new(),
        level,
        message: message.to_owned(),
        values: values
            .iter()
            .map(|(k, v)| ((*k).to_owned(), (*v).to_owned()))
            .collect(),
    };
    let gps = if pretend_locked(t) {
        status(
            "sensor_watchdog: gps",
            DiagLevel::Error,
            "STALE: nothing for 2.3 s (more than 2 s)",
            &[("rate_hz", "0.0"), ("longest_gap_s", "2.30")],
        )
    } else {
        status(
            "sensor_watchdog: gps",
            DiagLevel::Ok,
            "OK: 10.0 Hz, longest gap 0.11 s",
            &[("rate_hz", "10.0"), ("longest_gap_s", "0.11")],
        )
    };
    vec![
        status(
            "sensor_watchdog: imu",
            DiagLevel::Ok,
            "OK: 200.0 Hz, longest gap 0.01 s",
            &[("rate_hz", "200.0"), ("longest_gap_s", "0.01")],
        ),
        gps,
        status(
            "sensor_watchdog: wheels",
            DiagLevel::Ok,
            "OK: 50.0 Hz, longest gap 0.03 s",
            &[
                ("rate_hz", "50.0"),
                ("longest_gap_s", "0.03"),
                ("speed_gap", "0.04"),
                ("turn_gap", "0.01"),
            ],
        ),
        // twist_mux's own shape: one status, a value for each input and lock.
        status(
            "twist_mux: Twist mux status",
            DiagLevel::Ok,
            "ok",
            &[
                (
                    "velocity topics.keyboard",
                    " masked (listening to /drivers/keyboard/cmd_vel @ 0.500000s with priority #90)",
                ),
                (
                    "velocity topics.nav",
                    " masked (listening to /drivers/nav/cmd_vel @ 0.500000s with priority #20)",
                ),
                (
                    "lock locks.estop",
                    " free (listening to /safety/estop @ 0.000000s with priority #255)",
                ),
                (
                    "lock locks.sensors",
                    " free (listening to /safety/sensor_watchdog/lock @ 1.000000s with priority #30)",
                ),
                ("current priority", "20"),
            ],
        ),
        status("ekf_local: odometry", DiagLevel::Ok, "OK", &[]),
        status(
            "camera_stream - front_left",
            DiagLevel::Warn,
            "under half the frame rate",
            &[("fps_in", "12.0"), ("fps_out", "11.8"), ("dropped", "3")],
        ),
    ]
}

/// The radar at `t`, in base_link: two clusters ahead (a car, a person drifting across)
/// and three stray points, as `aav_radar_clusters` would send them.
pub fn radar_at(t: f64) -> (Vec<(f64, f64)>, Vec<radar::Cluster>) {
    let drift = 1.5 * (t / 4.0).sin();
    let car = [[14.0, -2.0], [14.3, -1.4], [14.1, -2.6], [14.6, -2.1]];
    let person = [[8.0, drift], [8.2, drift + 0.2], [7.9, drift - 0.1]];
    let stray = [[5.0, 4.0], [20.0, 6.0], [11.0, -6.0]];
    let in_cloud: Vec<([f64; 2], u32)> = car
        .iter()
        .map(|&p| (p, 0))
        .chain(person.iter().map(|&p| (p, 1)))
        .collect();
    let all: Vec<[f64; 2]> = in_cloud.iter().map(|&(p, _)| p).chain(stray).collect();
    (
        radar::points(Mount::BASE, &all),
        radar::clusters(Mount::BASE, &in_cloud),
    )
}

/// The squiggly line's four updates at `t` seconds (`hud_core::ahead::pretend`), base_link.
pub fn ahead_at(t: f64) -> Vec<Update> {
    let ahead = hud_core::ahead::pretend(std::time::Duration::from_secs_f64(t.max(0.0)));
    let mut updates = vec![Update::Trace(ahead.trace), Update::PlanAhead(ahead.plan)];
    updates.extend(ahead.stop.map(Update::StopPoint));
    updates.extend(ahead.summary.map(Update::Ahead));
    updates
}

/// The pretend things at `t` seconds, round the car (odom): a person crossing 6 m ahead,
/// a stop sign by the road, a car further on and a box no camera has named. They ride
/// along with the car, so they stay in view.
pub fn things_at(t: f64, car: Pose) -> Vec<Thing> {
    let thing = |id, name: &str, at: (f64, f64), (length, width, height)| {
        let p = feed::from_base(car, at);
        Thing {
            id,
            name: name.to_owned(),
            x: p.x,
            y: p.y,
            length,
            width,
            height,
            ..Thing::default()
        }
    };
    let walk = (t / 12.0 * TAU).sin() * 3.0;
    vec![
        thing(3, "person", (6.0, walk), (0.5, 0.5, 1.7)),
        thing(7, "stop sign", (9.0, -2.5), (0.3, 0.3, 2.1)),
        thing(9, "car", (16.0, 1.5), (4.0, 1.8, 1.5)),
        thing(4, "unknown", (4.0, 3.0), (0.6, 0.6, 0.5)),
    ]
}

impl PretendFeed {
    pub fn new(cubes: u32) -> Self {
        Self {
            started: Instant::now(),
            cubes,
            sent_once: false,
            next_scan: 0.0,
            next_picture: 0.0,
            next_slow: 0.0,
            next_line: 0,
            next_ahead: 0.0,
            plan: None,
        }
    }

    fn scan(&self, car: Pose) -> (CubeScan, CubeScan) {
        let snap = |v: f32| (v / CUBE_SIDE).round() * CUBE_SIDE;
        let (mut high, mut road) = (Vec::new(), Vec::new());
        for i in 0..self.cubes {
            let [x, y, z] = cube_offset(i);
            let band = Band::of(Metres(f64::from(z)), Metres(GROUND_HEIGHT));
            let centre = [
                snap(car.position.x as f32 + x),
                snap(car.position.y as f32 + y),
                snap(z),
            ];
            let cube = Cube { centre, band };
            if band == Band::Ground {
                road.push(cube);
            } else {
                high.push(cube);
            }
        }
        let scan = |cubes| CubeScan {
            stamp: Stamp::new(0, 0),
            car,
            cubes,
            size: CUBE_SIDE,
            ..Default::default()
        };
        (scan(high), scan(road))
    }
}

/// The pretend stop zone's box, base_link: from the front bumper ahead.
const STOP_BOX: [(f64, f64); 4] = [(1.8, -0.7), (4.8, -0.7), (4.8, 0.7), (1.8, 0.7)];

/// A pretend ghost beside where the car will be 4 s in, and a keep-out circle round it,
/// as `aav_ghost` and `pixi run barrier-watch` send them.
pub fn ghost_and_keep_out() -> (Option<Outline>, Option<Outline>) {
    let near = car_at(4.0);
    let at = nav_core::body::from_pose(near, 0.0, 3.0);
    let ghost = MarkerParts {
        frame_id: "map",
        shape: Shape::Cylinder,
        action: Action::Add,
        pose: Pose::new(at.x, at.y, 0.0),
        scale: (0.5, 0.5),
        points: &[],
        rgb: [0.7, 0.3, 1.0],
    };
    let keep_out = MarkerParts {
        // A pretend keep-out circle, 3.2 m across.
        scale: (3.2, 3.2),
        ..ghost.clone()
    };
    (marker::outline(&ghost), marker::outline(&keep_out))
}

impl Feed for PretendFeed {
    fn label(&self) -> &'static str {
        "PRETEND"
    }

    fn drain(&mut self, now: Instant) -> Vec<Update> {
        let t = now.saturating_duration_since(self.started).as_secs_f64();
        let mut updates = Vec::new();
        let car_map = car_at(t);
        let car_odom = Pose::new(
            car_map.position.x - ODOM_SHIFT.0,
            car_map.position.y - ODOM_SHIFT.1,
            car_map.yaw,
        );
        updates.push(Update::CarInMap(car_map));
        updates.push(Update::CarInOdom(car_odom));
        if !self.sent_once {
            self.sent_once = true;
            let occupied = |d: f64| if d < CELL { 100 } else { 0 };
            let cost = |d: f64| {
                if d < CELL {
                    100
                } else if d < HALO {
                    (70.0 * (1.0 - d / HALO)) as i8 + 10
                } else {
                    0
                }
            };
            updates.extend(lot_grid(occupied).map(Update::Map));
            updates.push(Update::RoadAhead(road_ahead()));
            // The car's frames, as robot_state_publisher sends them from vehicle.yaml.
            if let Ok(mounts) = car_frames::vehicle_mounts() {
                updates.push(Update::StaticFrames(car_frames::as_static(&mounts)));
            }
            updates.push(Update::Route(route()));
            updates.extend(lot_grid(cost).map(Update::Costmap));
            let (ghost, keep_out) = ghost_and_keep_out();
            updates.push(Update::Ghost(ghost));
            updates.push(Update::KeepOut(keep_out));
            updates.push(Update::Origin(Announcement {
                announcer: "pretend".to_owned(),
                entries: vec![Entry {
                    name: "everything".to_owned(),
                    topic: "/pretend".to_owned(),
                    origin: Origin::Sim,
                }],
            }));
        }
        if t >= self.next_scan {
            self.next_scan = t + 0.1;
            let (high, road) = self.scan(car_odom);
            updates.push(Update::Cubes(high));
            updates.push(Update::Road(road));
        }
        if t >= self.next_picture {
            self.next_picture = t + 0.1;
            let picture = Picture::from_image(
                "rgb8",
                PICTURE_WIDTH,
                PICTURE_HEIGHT,
                PICTURE_WIDTH * 3,
                &picture_at(t),
            );
            updates.extend(picture.ok().map(Update::Picture));
        }
        if t >= self.next_ahead {
            // ego and look_ahead send theirs at 10 Hz.
            self.next_ahead = t + 0.1;
            updates.extend(ahead_at(t));
            // things sends at 10 Hz too.
            updates.push(Update::Things(things_at(t, car_odom)));
            // The plots' topics and the radar: 10 Hz here.
            updates.extend(samples_at(t));
            let (points, clusters) = radar_at(t);
            updates.push(Update::RadarPoints(points));
            updates.push(Update::RadarClusters(clusters));
            // The stop zone's box rides with the car; it says STOP for a second in six.
            updates.push(Update::StopBox("base_link".to_owned(), STOP_BOX.to_vec()));
            updates.push(Update::StopAction(ZoneAction::from_code(u8::from(
                t % 6.0 > 5.0,
            ))));
        }
        if t >= self.next_slow {
            self.next_slow = t + 0.5;
            let (level, line) = log_line(self.next_line);
            self.next_line = self.next_line.wrapping_add(1);
            updates.push(Update::Log(level, line));
            updates.extend(debug_news(t, car_map).into_iter().map(Update::Debug));
            updates.push(Update::Ndt(NdtStatus::from_message(
                0,
                "TRACKING",
                [
                    ("score_per_point", "2.67"),
                    ("match_ms", "2.5"),
                    ("overlap", "1.0"),
                ],
            )));
            updates.push(Update::NdtPose(Pose::new(
                car_map.position.x + 0.09,
                car_map.position.y,
                car_map.yaw,
            )));
            updates.extend(states_at(t));
            updates.push(Update::Diagnostics(diagnostics_at(t)));
            updates.push(Update::Watchdog("OK".to_owned()));
            updates.push(Update::Vehicle(VehicleStatus {
                mode: Mode::from(0),
                armed: true,
                estop_active: false,
                speed: MetresPerSecond(1.0),
                steering_angle: Radians(0.0),
                throttle: Fraction::new(0.2),
                brake: Fraction::new(0.0),
                faults: Faults(0),
            }));
        }
        if let Some(goal) = self.plan {
            updates.push(Update::Plan(vec![car_map.position, goal]));
        }
        updates
    }

    fn may_command(&self) -> Result<(), String> {
        Ok(())
    }

    fn send_goal(&mut self, goal: Pose) -> Result<(), String> {
        self.plan = Some(goal.position);
        Ok(())
    }

    fn press_estop(&mut self) -> Result<(), String> {
        Err("pretend data: there is no e-stop to set".to_owned())
    }

    fn cancel_goal(&mut self) -> Result<(), String> {
        self.plan = None;
        Ok(())
    }

    fn swap_tracker(&mut self, name: &'static str) -> Result<(), String> {
        Err(format!("pretend data: no track node to swap to {name}"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_pretend_feed_fills_the_new_tabs() {
        let mut feed = PretendFeed::new(10);
        let updates = feed.drain(Instant::now());
        assert!(updates.iter().any(|u| matches!(u, Update::Sample(..))));
        assert!(updates.iter().any(|u| matches!(u, Update::State(..))));
        assert!(updates
            .iter()
            .any(|u| matches!(u, Update::Diagnostics(d) if !d.is_empty())));
        assert!(updates
            .iter()
            .any(|u| matches!(u, Update::RadarClusters(c) if c.len() == 2)));
        assert!(updates
            .iter()
            .any(|u| matches!(u, Update::StaticFrames(f) if f.len() >= 4)));
    }

    #[test]
    fn the_pretend_lock_stops_the_driver_and_the_gps() {
        let locked = states_at(19.0);
        assert!(locked
            .iter()
            .any(|u| matches!(u, Update::Driving(d) if d.starts_with("nobody"))));
        let gps = diagnostics_at(19.0)
            .into_iter()
            .find(|s| s.name.ends_with("gps"))
            .map(|s| s.level);
        assert_eq!(gps, Some(DiagLevel::Error));
        assert_eq!(
            diagnostics_at(1.0)
                .into_iter()
                .find(|s| s.name.ends_with("gps"))
                .map(|s| s.level),
            Some(DiagLevel::Ok)
        );
    }

    #[test]
    fn the_car_stays_inside_the_lot() {
        for second in 0..600 {
            let car = car_at(f64::from(second));
            assert!((0.0..=50.0).contains(&car.position.x));
            assert!((0.0..=40.0).contains(&car.position.y));
        }
    }

    #[test]
    fn a_cube_is_the_same_every_time() {
        assert_eq!(cube_offset(7), cube_offset(7));
        assert_ne!(cube_offset(7), cube_offset(8));
    }

    #[test]
    fn cubes_stay_in_their_box() {
        for i in 0..1000 {
            let [x, y, z] = cube_offset(i);
            assert!(x.abs() <= 30.0 && y.abs() <= 30.0);
            assert!((0.0..=3.0).contains(&z));
        }
    }

    #[test]
    fn a_picture_has_every_byte_a_message_would() {
        let expected = (PICTURE_WIDTH * PICTURE_HEIGHT * 3) as usize;
        assert_eq!(picture_at(1.5).len(), expected);
    }

    #[test]
    fn the_shared_reader_accepts_the_pretend_picture() {
        let picture = hud_core::picture::Picture::from_image(
            "rgb8",
            PICTURE_WIDTH,
            PICTURE_HEIGHT,
            PICTURE_WIDTH * 3,
            &picture_at(0.0),
        );
        assert!(picture.is_ok());
    }

    #[test]
    fn the_first_drain_has_a_map_and_a_picture() {
        let mut feed = PretendFeed::new(100);
        let updates = feed.drain(Instant::now());
        assert!(updates.iter().any(|u| matches!(u, Update::Map(_))));
        assert!(updates.iter().any(|u| matches!(u, Update::Picture(_))));
        assert!(updates.iter().any(|u| matches!(u, Update::Cubes(_))));
    }

    #[test]
    fn the_first_drain_has_the_road_ahead_ending_at_the_goal() {
        let mut feed = PretendFeed::new(10);
        let updates = feed.drain(Instant::now());
        let road = updates
            .iter()
            .find_map(|u| match u {
                Update::RoadAhead(r) => Some(r.clone()),
                _ => None,
            })
            .expect("a road ahead");
        assert_eq!(road.line.len(), 31);
        let (end, heading) = road.end.expect("an end");
        assert!((end.x - 32.0).abs() < 1e-9 && heading.abs() < 1e-9);
        assert_eq!(road.stops.len(), 1);
        assert_eq!(road.stops[0].1, "goal");
        assert!(road.top_speed() > 2.4);
    }

    #[test]
    fn the_first_drain_has_the_squiggly_line() {
        let mut feed = PretendFeed::new(10);
        let updates = feed.drain(Instant::now());
        assert!(updates
            .iter()
            .any(|u| matches!(u, Update::Trace(t) if t.len() == 21)));
        assert!(updates.iter().any(|u| matches!(u, Update::PlanAhead(_))));
        assert!(updates.iter().any(|u| matches!(u, Update::StopPoint(_))));
        assert!(updates.iter().any(|u| matches!(u, Update::Ahead(_))));
    }

    #[test]
    fn the_pretend_trace_bends_left_mid_loop() {
        let trace = ahead_at(6.0)
            .into_iter()
            .find_map(|u| match u {
                Update::Trace(t) => Some(t),
                _ => None,
            })
            .expect("a trace");
        assert!(trace.last().is_some_and(|p| p.1 > 0.05));
    }

    #[test]
    fn the_pretend_things_are_named_and_ahead_of_the_car() {
        let car = car_at(5.0);
        let things = things_at(5.0, car);
        let named =
            hud_core::things::named_ahead(&things, (car.position.x, car.position.y, car.yaw), 30.0);
        let labels: Vec<_> = named.iter().map(|(t, _)| t.label()).collect();
        assert_eq!(labels, vec!["person 3", "stop sign 7", "car 9"]);
        assert!(things.iter().any(|t| !t.is_named()));
    }

    #[test]
    fn a_wall_is_occupied_on_the_grid() {
        let grid = lot_grid(|d| if d < CELL { 100 } else { 0 }).expect("a good grid");
        assert_eq!(
            crate::feed::refusal(Point::new(25.0, 0.0), Some(&grid)),
            Some("that spot is occupied")
        );
        assert_eq!(
            crate::feed::refusal(Point::new(10.0, 12.0), Some(&grid)),
            None
        );
    }

    #[test]
    fn the_log_has_every_level() {
        let levels: Vec<Level> = (0..9).map(|n| log_line(n).0).collect();
        assert!(levels.contains(&Level::Info));
        assert!(levels.contains(&Level::Warn));
        assert!(levels.contains(&Level::Error));
    }
}
