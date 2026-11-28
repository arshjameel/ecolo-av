//! The CAR tab (28 Nov, what `pixi run view`'s RViz showed): every frame `/tf_static`
//! hangs under base_link (the lidar, the cameras, the radar, the IMU, the GPS...), with
//! its place and heading, beside `vehicle.yaml`'s own numbers, so the mounts can be
//! checked against photos of the car. No Bevy, no egui, no ROS, tested.

use std::collections::{BTreeMap, BTreeSet};

use debug_core::frames::{frame_name, StaticFrames, Transform3};
use map_core::geom::Quaternion;
use serde::Deserialize;

/// The car's own frame.
pub const BASE: &str = "base_link";
/// Closer than this (m, rad), `/tf_static` and `vehicle.yaml` agree.
pub const AGREE_WITHIN: f64 = 0.01;

/// One frame on the car, in base_link.
#[derive(Clone, Debug, PartialEq)]
pub struct Mount {
    pub name: String,
    /// Where it is: x forward, y left, z up (m).
    pub xyz: [f64; 3],
    /// Roll, pitch and yaw (rad, + left for yaw).
    pub rpy: [f64; 3],
}

impl Mount {
    /// A sensor: its frame's name ends in `_link`, and it isn't a wheel or the body.
    pub fn is_sensor(&self) -> bool {
        let n = self.name.as_str();
        n.ends_with("_link")
            && !n.contains("wheel")
            && !n.contains("steering")
            && !matches!(n, "chassis_link" | "chassis")
    }

    fn from_transform(name: &str, t: &Transform3) -> Self {
        let r = &t.rotation;
        // ZYX (yaw, pitch, roll), as tf2's getRPY.
        let pitch = (-r[2][0]).clamp(-1.0, 1.0).asin();
        let roll = r[2][1].atan2(r[2][2]);
        let yaw = r[1][0].atan2(r[0][0]);
        Self {
            name: name.to_owned(),
            xyz: t.translation,
            rpy: [roll, pitch, yaw],
        }
    }

    /// How far it is from `other`: the larger of the metres apart and the radians turned.
    pub fn gap(&self, other: &Mount) -> f64 {
        let metres = (0..3)
            .map(|i| (self.xyz[i] - other.xyz[i]).powi(2))
            .sum::<f64>()
            .sqrt();
        let turn = (0..3)
            .map(|i| angle_gap(self.rpy[i], other.rpy[i]))
            .fold(0.0, f64::max);
        metres.max(turn)
    }
}

/// The smallest turn between two angles (rad).
fn angle_gap(a: f64, b: f64) -> f64 {
    let d = (a - b).rem_euclid(std::f64::consts::TAU);
    d.min(std::f64::consts::TAU - d)
}

/// A `/tf_static` transform, as the node copies it: parent, child, translation, rotation.
pub type StaticTransform = (String, String, [f64; 3], Quaternion);

/// Every frame `/tf_static` has joined to base_link, in base_link, by name.
#[derive(Clone, Debug, Default)]
pub struct CarFrames {
    frames: StaticFrames,
    children: BTreeSet<String>,
}

impl CarFrames {
    /// One `/tf_static` message's transforms (it is latched: each sender sends its whole
    /// set once).
    pub fn apply(&mut self, transforms: &[StaticTransform]) {
        for (parent, child, xyz, q) in transforms {
            self.frames
                .insert(parent, child, Transform3::from_ros(*xyz, *q));
            self.children.insert(frame_name(child).to_owned());
        }
    }

    /// Each frame joined to base_link, by name; those not joined yet are left out.
    pub fn mounts(&self) -> Vec<Mount> {
        self.children
            .iter()
            .filter(|name| name.as_str() != BASE)
            .filter_map(|name| {
                let t = self.frames.lookup(BASE, name).ok()?;
                Some(Mount::from_transform(name, &t))
            })
            .collect()
    }
}

/// `vehicle.yaml`'s sensor mounts (`sensors:`), by name: the only place car
/// measurements live.
pub fn vehicle_mounts() -> Result<Vec<Mount>, String> {
    #[derive(Deserialize)]
    struct File {
        sensors: BTreeMap<String, Link>,
    }
    #[derive(Deserialize)]
    struct Link {
        xyz: [f64; 3],
        #[serde(default)]
        rpy: [f64; 3],
    }
    let text = include_str!("../../../bringup/aav_description/config/vehicle.yaml");
    serde_yaml_ng::from_str::<File>(text)
        .map(|file| {
            file.sensors
                .into_iter()
                .map(|(name, link)| Mount {
                    name,
                    xyz: link.xyz,
                    rpy: link.rpy,
                })
                .collect()
        })
        .map_err(|e| e.to_string())
}

/// What a sensor's row says about `vehicle.yaml`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Agreement {
    /// Within [`AGREE_WITHIN`].
    Agrees,
    /// Off by this much (m or rad): the URDF or the running robot_state_publisher is old.
    Differs(f64),
    /// Not in `vehicle.yaml`'s sensors.
    NotInFile,
}

/// A frame from `/tf_static` against `vehicle.yaml`'s numbers for it.
pub fn agreement(mount: &Mount, file: &[Mount]) -> Agreement {
    match file.iter().find(|m| m.name == mount.name) {
        None => Agreement::NotInFile,
        Some(m) => match mount.gap(m) {
            gap if gap <= AGREE_WITHIN => Agreement::Agrees,
            gap => Agreement::Differs(gap),
        },
    }
}

/// `vehicle.yaml`'s mounts as `/tf_static` would send them (base_link the parent of
/// each): what robot_state_publisher sends from the URDF. For pretend data.
pub fn as_static(mounts: &[Mount]) -> Vec<StaticTransform> {
    mounts
        .iter()
        .map(|m| {
            (
                BASE.to_owned(),
                m.name.clone(),
                m.xyz,
                quaternion_from_rpy(m.rpy),
            )
        })
        .collect()
}

/// A rotation from roll, pitch, yaw (rad), as tf2's setRPY.
pub fn quaternion_from_rpy([roll, pitch, yaw]: [f64; 3]) -> Quaternion {
    let (sr, cr) = (roll / 2.0).sin_cos();
    let (sp, cp) = (pitch / 2.0).sin_cos();
    let (sy, cy) = (yaw / 2.0).sin_cos();
    Quaternion {
        x: sr * cp * cy - cr * sp * sy,
        y: cr * sp * cy + sr * cp * sy,
        z: cr * cp * sy - sr * sp * cy,
        w: cr * cp * cy + sr * sp * sy,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn none() -> Quaternion {
        Quaternion {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            w: 1.0,
        }
    }

    #[test]
    fn a_chain_is_followed_to_base_link() {
        let mut car = CarFrames::default();
        car.apply(&[
            (
                "base_link".into(),
                "chassis".into(),
                [1.0, 0.0, 0.5],
                none(),
            ),
            (
                "chassis".into(),
                "lidar_link".into(),
                [0.0, 0.0, 1.0],
                none(),
            ),
            ("map".into(), "elsewhere".into(), [5.0, 0.0, 0.0], none()),
        ]);
        let mounts = car.mounts();
        let lidar = mounts
            .iter()
            .find(|m| m.name == "lidar_link")
            .expect("lidar");
        assert_eq!(lidar.xyz, [1.0, 0.0, 1.5]);
        // Not joined to base_link: left out.
        assert!(mounts.iter().all(|m| m.name != "elsewhere"));
    }

    #[test]
    fn roll_pitch_and_yaw_come_back() {
        let rpy = [0.1, -0.2, 3.0];
        let mut car = CarFrames::default();
        car.apply(&[(
            "base_link".into(),
            "camera_rear_link".into(),
            [0.0; 3],
            quaternion_from_rpy(rpy),
        )]);
        let got = car.mounts()[0].rpy;
        for i in 0..3 {
            assert!((got[i] - rpy[i]).abs() < 1e-9, "{got:?}");
        }
    }

    #[test]
    fn the_file_has_the_cars_sensors() {
        let mounts = vehicle_mounts().expect("vehicle.yaml has sensors");
        for name in ["lidar_link", "radar_link", "imu_link", "gps_link"] {
            assert!(mounts.iter().any(|m| m.name == name), "{name}");
        }
    }

    #[test]
    fn the_files_own_frames_agree_with_it() {
        let file = vehicle_mounts().expect("vehicle.yaml");
        let mut car = CarFrames::default();
        car.apply(&as_static(&file));
        let mounts = car.mounts();
        assert_eq!(mounts.len(), file.len());
        assert!(mounts
            .iter()
            .all(|m| agreement(m, &file) == Agreement::Agrees));
    }

    #[test]
    fn a_moved_sensor_differs_and_a_new_one_is_not_in_the_file() {
        let file = vec![Mount {
            name: "radar_link".into(),
            xyz: [1.8, 0.0, 0.45],
            rpy: [0.0; 3],
        }];
        let moved = Mount {
            xyz: [1.9, 0.0, 0.45],
            ..file[0].clone()
        };
        assert!(
            matches!(agreement(&moved, &file), Agreement::Differs(g) if (g - 0.1).abs() < 1e-9)
        );
        let new = Mount {
            name: "other_link".into(),
            ..moved
        };
        assert_eq!(agreement(&new, &file), Agreement::NotInFile);
    }

    #[test]
    fn a_turn_past_a_half_is_the_short_way() {
        assert!((angle_gap(3.1, -3.1) - (std::f64::consts::TAU - 6.2)).abs() < 1e-9);
    }

    #[test]
    fn wheels_and_the_body_are_not_sensors() {
        let m = |name: &str| Mount {
            name: name.into(),
            xyz: [0.0; 3],
            rpy: [0.0; 3],
        };
        assert!(m("lidar_link").is_sensor());
        assert!(!m("front_left_wheel_link").is_sensor());
        assert!(!m("front_left_steering_link").is_sensor());
    }
}
