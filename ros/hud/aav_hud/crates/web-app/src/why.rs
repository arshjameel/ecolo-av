//! The NODES view's "why": for a node or a topic in trouble, the likely cause and the next
//! check, from one small table ([`RULES`]). No ROS here.
//!
//! A rule is about one topic or node of `docs/interfaces.yaml` (a test checks each name
//! is there) and one [`Trouble`]; `*` is the fall-back for any name. Each says the cause
//! and the check in a line or two, and the section of the testing guide to read
//! (`docs/try-the-car.md`; a test checks each section is there). `{topic}` in a check
//! becomes the topic's name.

use serde::Serialize;

/// What is wrong with a node or a topic.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum Trouble {
    /// The node isn't on the graph, and its topics have no publisher.
    NodeMissing,
    /// The profile needs the topic, and nothing publishes it.
    NoPublisher,
    /// Published with a type the contract doesn't give.
    WrongType,
    /// A publisher, but not one message since the page started.
    NeverHeard,
    /// Messages came, then stopped.
    Stale,
    /// Slower than the contract's floor (`drop_in: min_hz`).
    Slow,
    /// The GPS sends, but `status: -1`: no fix.
    NoFix,
    /// A fix, but its spread is large.
    PoorFix,
    /// The ESP32's uplink counts bad or lost frames.
    LinkErrors,
}

impl Trouble {
    /// Every trouble, for the tests (each has a fall-back).
    #[cfg(test)]
    pub const ALL: [Self; 9] = [
        Self::NodeMissing,
        Self::NoPublisher,
        Self::WrongType,
        Self::NeverHeard,
        Self::Stale,
        Self::Slow,
        Self::NoFix,
        Self::PoorFix,
        Self::LinkErrors,
    ];

    /// Only a warning, not a problem: a rate under the contract's floor (in a simulator the
    /// world may run slower than real time, and every rate with it).
    #[must_use]
    pub fn is_warning(self) -> bool {
        matches!(self, Self::Slow)
    }

    /// The words on the page.
    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            Self::NodeMissing => "not running",
            Self::NoPublisher => "no publisher",
            Self::WrongType => "wrong type",
            Self::NeverHeard => "nothing heard",
            Self::Stale => "stopped",
            Self::Slow => "too slow",
            Self::NoFix => "no fix",
            Self::PoorFix => "poor fix",
            Self::LinkErrors => "link errors",
        }
    }
}

/// The testing guide's sections the rules point at.
const NEVER: &str = "docs/try-the-car.md#7-when-a-screen-says-never";
const GPS_LIDAR: &str = "docs/try-the-car.md#11-when-the-gps-or-the-lidar-isnt-working";
const WEB: &str = "docs/try-the-car.md#2-the-web-pages";
const HARDWARE: &str = "docs/hardware-debug.md#layer-2-by-hand-through-the-pi";

/// One row of the table.
#[derive(Debug, Clone, Copy)]
pub struct Rule {
    /// The topic or node it is about; `*`: any.
    pub about: &'static str,
    /// When it applies.
    pub trouble: Trouble,
    /// The likely cause.
    pub cause: &'static str,
    /// The next check: a command, and what to read in it.
    pub check: &'static str,
    /// The guide's section.
    pub guide: &'static str,
}

const fn rule(
    about: &'static str,
    trouble: Trouble,
    cause: &'static str,
    check: &'static str,
    guide: &'static str,
) -> Rule {
    Rule {
        about,
        trouble,
        cause,
        check,
        guide,
    }
}

use Trouble::{
    LinkErrors, NeverHeard, NoFix, NoPublisher, NodeMissing, PoorFix, Slow, Stale, WrongType,
};

/// The table: the specific rules first, then the fall-backs (`*`).
pub const RULES: &[Rule] = &[
    // --- the GPS: the u-blox on the localization Pi -> /sensors/gps/fix ---
    rule("/sensors/gps/fix", NoPublisher,
        "The GPS driver isn't running, or not on this ROS domain: the 2025-26 one ran under Humble on its own Pi (/aav/gps/fix, domain 0).",
        "ros2 topic list | grep gps; pixi run bash tools/net_map.sh; on the Pi: systemctl --user status aav-car",
        GPS_LIDAR),
    rule("/sensors/gps/fix", NeverHeard,
        "A publisher, but no fix message: the driver can't read the receiver (the cable, the udev rule, or another driver has the port).",
        "on the Pi: ~/aav-jazzy/aav.sh tools/car_listen.sh (is /dev/aav/gps there, or held?)",
        GPS_LIDAR),
    rule("/sensors/gps/fix", Stale,
        "Fixes came, then stopped: the driver died or the receiver was unplugged.",
        "ros2 topic hz /sensors/gps/fix; the driver's log on the localization Pi",
        GPS_LIDAR),
    rule("/sensors/gps/fix", NoFix,
        "status -1: no fix. Indoors, no sky view, or the antenna; a cold start outside can take minutes.",
        "ros2 topic echo --once /sensors/gps/fix (status.status); wait outside with open sky",
        GPS_LIDAR),
    rule("/sensors/gps/fix", PoorFix,
        "A fix with a big spread: buildings (multipath) or a bad antenna place.",
        "ros2 topic echo /sensors/gps/fix for 2 min, parked: lat/lon wander? position_covariance big (0 = unknown)",
        GPS_LIDAR),
    rule("/sensors/gps/fix", Slow,
        "Fewer fixes than the floor: the receiver's rate (ublox_gps.yaml, about 1 Hz on the car) or the link.",
        "ros2 topic hz /sensors/gps/fix; ros2 topic info -v /sensors/gps/fix (QoS)",
        GPS_LIDAR),
    rule("navsat_transform", NodeMissing,
        "navsat_transform isn't running: the GPS never reaches the global EKF.",
        "ros2 node list | grep navsat; the localization launch's log",
        GPS_LIDAR),
    rule("/localization/gps/odom", NeverHeard,
        "navsat_transform waits for a datum and a good fix: no fix yet, lat/lon 0 or NaN, or a wrong datum in navsat.yaml.",
        "ros2 topic echo --once /sensors/gps/fix; its log: \"more than 20d from N pole\"",
        GPS_LIDAR),
    rule("/localization/gps/odom", Stale,
        "navsat_transform stopped: the fix went away, or became no fix.",
        "the /sensors/gps/fix row; ros2 topic hz /localization/gps/odom",
        GPS_LIDAR),
    // --- the lidar: the Velodyne (UDP 2368) -> packets -> points, 10 Hz, lidar_link ---
    rule("/sensors/lidar/packets", NoPublisher,
        "The lidar driver isn't running, or the 2025-26 driver still holds UDP port 2368.",
        "on the Orin: ~/aav-jazzy/aav.sh tools/car_listen.sh; the lidar's cable and power",
        GPS_LIDAR),
    rule("/sensors/lidar/points", NoPublisher,
        "No cloud node: on the car the packets-to-points node isn't running; in a simulator, the simulator.",
        "ros2 topic hz /sensors/lidar/packets; our stack's log",
        GPS_LIDAR),
    rule("/sensors/lidar/points", NeverHeard,
        "A publisher, but no clouds: no packets from the lidar (cable, power, or the 2025-26 driver on port 2368).",
        "ros2 topic hz /sensors/lidar/packets; on the Orin: ~/aav-jazzy/aav.sh tools/car_listen.sh",
        GPS_LIDAR),
    rule("/sensors/lidar/points", Slow,
        "Under 10 Hz: the network, or the Orin busy.",
        "pixi run drop-in; on the Orin: tegrastats",
        GPS_LIDAR),
    rule("robot_state_publisher", NodeMissing,
        "No description: lidar_link, gps_link and imu_link are missing, so no screen can place the points or the fix.",
        "ros2 run tf2_ros tf2_echo base_link lidar_link",
        GPS_LIDAR),
    // --- the IMU: the driver -> data_raw -> the Madgwick filter -> data ---
    rule("/sensors/imu/data", NoPublisher,
        "The Madgwick filter isn't running, so the EKFs get no IMU.",
        "ros2 node list | grep imu; ros2 topic hz /sensors/imu/data_raw",
        NEVER),
    rule("/sensors/imu/data", NeverHeard,
        "The filter runs but gets no raw IMU: the IMU's driver or its cable.",
        "ros2 topic hz /sensors/imu/data_raw; the IMU driver's log",
        NEVER),
    rule("/sensors/imu/data", Slow,
        "Under the floor (45 Hz): the IMU's rate setting, or a busy computer.",
        "ros2 topic hz /sensors/imu/data_raw /sensors/imu/data",
        NEVER),
    rule("/sensors/imu/data_raw", NoPublisher,
        "The IMU's driver isn't running, or can't open its serial port.",
        "ros2 node list; the driver's log",
        NEVER),
    // --- the wheels and the car ---
    rule("/vehicle/odom", NoPublisher,
        "No wheel odometry: the bridge to the car (or the simulator's adapter) isn't running.",
        "ros2 topic hz /vehicle/odom; the bridge's log; the Car tab",
        NEVER),
    rule("/vehicle/wheels", NeverHeard,
        "No wheel speeds: the wheel sensors' Arduino (CAN 0x200, 0x201) or the bridge that reads them.",
        "ros2 topic hz /vehicle/wheels; candump on the Orin",
        HARDWARE),
    rule("legacy_uart_bridge", NodeMissing,
        "The Motor Pi's bridge isn't running: no link to the ESP32, so nothing reaches the steering, throttle or brake.",
        "on the Motor Pi: ~/aav-jazzy/aav.sh car motor_pi, and its log; the Hops tab",
        HARDWARE),
    rule("/vehicle/esp32/uplink_health", LinkErrors,
        "The ESP32's frames arrive bad or lost: a loose UART wire, the ground, or a baud rate that differs.",
        "the Hops tab's counts; the ESP32's page (/status); the wire between the Motor Pi and the ESP32",
        HARDWARE),
    rule("/vehicle/esp32/uplink_health", Stale,
        "The ESP32 stopped sending: it restarted, lost power, or its wire came off.",
        "the ESP32's page; its USB log: pixi run esp first-check",
        WEB),
    // --- the EKFs: odom -> base_link (local), map -> odom (global) ---
    rule("ekf_local", NodeMissing,
        "ekf_local isn't running: no odom -> base_link, so nothing knows how the car moves.",
        "the localization launch's log; ros2 run tf2_ros tf2_echo odom base_link",
        NEVER),
    rule("/localization/odom/local", NeverHeard,
        "ekf_local runs but says nothing: no IMU or wheel odometry reaches it.",
        "ros2 topic hz /sensors/imu/data /vehicle/odom",
        NEVER),
    rule("ekf_global", NodeMissing,
        "ekf_global isn't running: no map -> odom, so the map, the plan and the goal have no place.",
        "the localization launch's log; ros2 run tf2_ros tf2_echo map odom",
        NEVER),
    rule("/localization/odom/global", NeverHeard,
        "ekf_global waits for navsat_transform's /localization/gps/odom: no fix, or no datum.",
        "the GPS rows; ros2 topic hz /localization/gps/odom",
        GPS_LIDAR),
    // --- the navigation map ---
    rule("map_server", NodeMissing,
        "map_server isn't running (it runs on the Orin): no navigation map.",
        "the launch's log: is the map file there?; ros2 topic info -v /map",
        NEVER),
    rule("/map", NeverHeard,
        "/map is latched (transient local) and big: a volatile reader never gets it, and over WiFi it can take seconds.",
        "ros2 topic echo --once --qos-durability transient_local /map --field info",
        NEVER),
    // --- the fall-backs ---
    rule("*", NodeMissing,
        "Not on the graph: not started, stopped, or on another ROS domain.",
        "ros2 node list; its launch's log; pixi run doctor (this laptop's domain)",
        NEVER),
    rule("*", NoPublisher,
        "Nothing publishes it: the node that should is missing, or publishes under another name.",
        "ros2 topic info -v {topic}",
        NEVER),
    rule("*", WrongType,
        "Published with another type: an old driver, or a message that changed.",
        "ros2 topic info -v {topic}; the type in docs/interfaces.yaml",
        NEVER),
    rule("*", NeverHeard,
        "A publisher, but not one message yet: a QoS mismatch, or it waits for its own input.",
        "ros2 topic hz {topic}; ros2 topic info -v {topic} (QoS)",
        NEVER),
    rule("*", Stale,
        "Messages came, then stopped: the publisher hangs, or lost its own input.",
        "ros2 topic hz {topic}; the publisher's log",
        NEVER),
    rule("*", Slow,
        "Slower than the contract's floor; in a simulator the world may run slower than real time (camera lockstep).",
        "ros2 topic hz {topic}; pixi run drop-in",
        NEVER),
    rule("*", NoFix,
        "The receiver has no fix.",
        "ros2 topic echo --once {topic} (status.status)",
        GPS_LIDAR),
    rule("*", PoorFix,
        "The fix's spread is large.",
        "ros2 topic echo {topic} (position_covariance)",
        GPS_LIDAR),
    rule("*", LinkErrors,
        "Frames arrive bad or lost.",
        "the Hops tab's counts",
        HARDWARE),
];

/// One finding: the trouble, what the page saw, and the rule's words.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Hint {
    /// The trouble.
    pub trouble: Trouble,
    /// Only a warning (amber), not a problem (red).
    pub warning: bool,
    /// Its words.
    pub label: &'static str,
    /// What the page saw, with its numbers (may be empty).
    pub seen: String,
    /// The likely cause.
    pub cause: &'static str,
    /// The next check, `{topic}` filled in.
    pub check: String,
    /// The guide's section.
    pub guide: &'static str,
}

/// The rule for `about` (a topic or a node) and `trouble`: its own, or the fall-back.
#[must_use]
pub fn rule_for(about: &str, trouble: Trouble) -> &'static Rule {
    RULES
        .iter()
        .find(|r| r.trouble == trouble && r.about == about)
        .or_else(|| {
            RULES
                .iter()
                .find(|r| r.trouble == trouble && r.about == "*")
        })
        // Every trouble has a fall-back (a test checks), so this is never reached.
        .unwrap_or(&RULES[RULES.len() - 1])
}

/// The hint for `about` and `trouble`; `seen` is what the page saw.
#[must_use]
pub fn hint(about: &str, trouble: Trouble, seen: String) -> Hint {
    let r = rule_for(about, trouble);
    Hint {
        trouble,
        warning: trouble.is_warning(),
        label: trouble.label(),
        seen,
        cause: r.cause,
        check: r.check.replace("{topic}", about),
        guide: r.guide,
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use super::*;
    use crate::contract::Contract;

    #[test]
    fn every_trouble_has_a_fall_back() {
        for t in Trouble::ALL {
            let r = rule_for("/no/such/topic", t);
            assert_eq!((r.about, r.trouble), ("*", t), "{t:?}");
        }
    }

    #[test]
    fn a_specific_rule_wins_over_the_fall_back() {
        let h = hint("/sensors/gps/fix", Trouble::NoFix, "status -1".into());
        assert!(h.cause.contains("sky"), "{}", h.cause);
        assert_eq!(h.guide, GPS_LIDAR);
        assert_eq!(h.label, "no fix");
        let h = hint("/sensors/gps/fix", Trouble::NoPublisher, String::new());
        assert!(h.cause.contains("Humble") && h.check.contains("net_map"));
        // No rule of its own: the fall-back, with the topic filled in.
        let h = hint("/vehicle/battery", Trouble::NoPublisher, String::new());
        assert_eq!(h.check, "ros2 topic info -v /vehicle/battery");
    }

    #[test]
    fn each_rule_is_short_and_said_once() {
        let mut seen = HashSet::new();
        for r in RULES {
            assert!(
                seen.insert((r.about, r.trouble)),
                "{} {:?} twice",
                r.about,
                r.trouble
            );
            assert!(r.cause.len() <= 160, "{}: cause too long", r.about);
            assert!(r.check.len() <= 140, "{}: check too long", r.about);
            assert!(!r.cause.is_empty() && !r.check.is_empty());
        }
    }

    /// Every name a rule is about is a topic of the contract or a node that publishes one.
    #[test]
    fn every_rule_is_about_the_contract() {
        let text = include_str!("../../../../../../docs/interfaces.yaml");
        let c = Contract::from_yaml(text).expect("reads");
        for r in RULES.iter().filter(|r| r.about != "*") {
            let known = if r.about.starts_with('/') {
                c.rule(r.about).is_some()
            } else {
                c.publishes(r.about)
            };
            assert!(known, "{}: not in docs/interfaces.yaml", r.about);
        }
    }

    /// Every guide link points at a section that is there.
    #[test]
    fn every_guide_section_is_there() {
        let docs = [
            (
                "docs/try-the-car.md",
                include_str!("../../../../../../docs/try-the-car.md"),
            ),
            (
                "docs/hardware-debug.md",
                include_str!("../../../../../../docs/hardware-debug.md"),
            ),
        ];
        for r in RULES {
            let (file, anchor) = r.guide.split_once('#').expect("a section");
            let (_, text) = docs
                .iter()
                .find(|(f, _)| *f == file)
                .unwrap_or_else(|| panic!("{file}: not a known guide"));
            let found = text
                .lines()
                .filter_map(|l| l.strip_prefix('#'))
                .map(|h| slug(h.trim_start_matches('#').trim()))
                .any(|s| s == anchor);
            assert!(found, "{}: no section #{anchor} in {file}", r.about);
        }
    }

    /// A heading's anchor, as GitHub and the docs build make it.
    fn slug(heading: &str) -> String {
        heading
            .to_lowercase()
            .chars()
            .filter(|c| c.is_alphanumeric() || *c == ' ' || *c == '-' || *c == '_')
            .map(|c| if c == ' ' { '-' } else { c })
            .collect()
    }
}
