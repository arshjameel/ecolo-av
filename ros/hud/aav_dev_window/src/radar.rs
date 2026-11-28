//! The radar on the map (28 Nov, what `radar_rviz:=true` showed in RViz): its points and
//! its clusters, moved from the radar's frame into base_link. No Bevy, no egui, no ROS,
//! tested.
//!
//! | Drawn | From |
//! |---|---|
//! | a small dot each point | `/sensors/radar/points` (PointCloud2, radar_link) |
//! | each cluster's points, in its colour, and a box round them | `/perception/radar/clusters` (PointCloud2, radar_link, its `cluster` field; `aav_radar_clusters`) |

use std::collections::BTreeMap;

use serde::Deserialize;

/// The radar's place on the car, flat: where it is in base_link and which way it looks.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mount {
    pub x: f64,
    pub y: f64,
    /// Its heading from the car's x axis, rad (+ left).
    pub yaw: f64,
}

impl Mount {
    /// The car's own frame: for a cloud already in base_link.
    pub const BASE: Mount = Mount {
        x: 0.0,
        y: 0.0,
        yaw: 0.0,
    };

    /// A point in the radar's frame, in base_link (seen from above).
    pub fn to_base(self, [x, y]: [f64; 2]) -> (f64, f64) {
        let (sin, cos) = self.yaw.sin_cos();
        (self.x + x * cos - y * sin, self.y + x * sin + y * cos)
    }

    /// The mount for a cloud's frame: base_link as it is, anything else as the radar's.
    #[cfg_attr(not(feature = "ros"), allow(dead_code))]
    pub fn for_frame(self, frame: &str) -> Mount {
        if frame.trim_start_matches('/') == "base_link" {
            Mount::BASE
        } else {
            self
        }
    }
}

/// The radar's mount, from `vehicle.yaml`: the only place car measurements live.
#[cfg_attr(not(feature = "ros"), allow(dead_code))]
pub fn mount() -> Result<Mount, String> {
    #[derive(Deserialize)]
    struct File {
        sensors: Sensors,
    }
    #[derive(Deserialize)]
    struct Sensors {
        radar_link: Link,
    }
    #[derive(Deserialize)]
    struct Link {
        xyz: [f64; 3],
        rpy: [f64; 3],
    }
    let text = include_str!("../../../bringup/aav_description/config/vehicle.yaml");
    serde_yaml_ng::from_str::<File>(text)
        .map(|file| {
            let link = file.sensors.radar_link;
            Mount {
                x: link.xyz[0],
                y: link.xyz[1],
                yaw: link.rpy[2],
            }
        })
        .map_err(|e| e.to_string())
}

/// One cluster, in base_link.
#[derive(Clone, Debug, PartialEq)]
pub struct Cluster {
    /// Its number in the cloud (`cluster`), for its colour.
    pub id: u32,
    pub points: Vec<(f64, f64)>,
    /// The box round it: the least x and y, and the most.
    pub min: (f64, f64),
    pub max: (f64, f64),
}

/// The clusters in a cloud: its points (radar frame) with each one's cluster number.
pub fn clusters(mount: Mount, points: &[([f64; 2], u32)]) -> Vec<Cluster> {
    let mut by_id: BTreeMap<u32, Vec<(f64, f64)>> = BTreeMap::new();
    for &(p, id) in points
        .iter()
        .filter(|(p, _)| p.iter().all(|v| v.is_finite()))
    {
        by_id.entry(id).or_default().push(mount.to_base(p));
    }
    by_id
        .into_iter()
        .map(|(id, points)| {
            let fold = |pick: fn(f64, f64) -> f64, start: f64| {
                points.iter().fold((start, start), |(ax, ay), &(x, y)| {
                    (pick(ax, x), pick(ay, y))
                })
            };
            Cluster {
                id,
                min: fold(f64::min, f64::INFINITY),
                max: fold(f64::max, f64::NEG_INFINITY),
                points,
            }
        })
        .collect()
}

/// A cloud's points (radar frame) in base_link; rays that hit nothing are left out.
pub fn points(mount: Mount, points: &[[f64; 2]]) -> Vec<(f64, f64)> {
    points
        .iter()
        .filter(|p| p.iter().all(|v| v.is_finite()))
        .map(|&p| mount.to_base(p))
        .collect()
}

/// A cluster's colour, by its number: six that read on the dark map.
pub fn cluster_rgb(id: u32) -> [u8; 3] {
    const COLOURS: [[u8; 3]; 6] = [
        [255, 120, 80],
        [255, 210, 60],
        [120, 230, 120],
        [90, 200, 255],
        [210, 140, 255],
        [255, 130, 200],
    ];
    COLOURS[id as usize % COLOURS.len()]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_radar_is_on_the_front_of_the_car() {
        let m = mount().expect("vehicle.yaml has the radar's mount");
        assert!(m.x > 1.0, "{m:?}");
    }

    #[test]
    fn a_point_ahead_of_the_radar_is_ahead_of_the_car() {
        let m = Mount {
            x: 1.8,
            y: 0.0,
            yaw: 0.0,
        };
        assert_eq!(m.to_base([5.0, 1.0]), (6.8, 1.0));
        // Turned left a quarter: its x is the car's y.
        let turned = Mount {
            yaw: std::f64::consts::FRAC_PI_2,
            ..m
        };
        let (x, y) = turned.to_base([2.0, 0.0]);
        assert!((x - 1.8).abs() < 1e-9 && (y - 2.0).abs() < 1e-9);
    }

    #[test]
    fn a_base_link_cloud_is_not_moved() {
        let m = Mount {
            x: 1.8,
            y: 0.0,
            yaw: 0.0,
        };
        assert_eq!(m.for_frame("base_link"), Mount::BASE);
        assert_eq!(m.for_frame("radar_link"), m);
    }

    #[test]
    fn clusters_are_grouped_and_boxed() {
        let found = clusters(
            Mount::BASE,
            &[
                ([1.0, 0.0], 0),
                ([2.0, 1.0], 0),
                ([9.0, -1.0], 3),
                ([f64::NAN, 0.0], 3),
            ],
        );
        assert_eq!(found.len(), 2);
        assert_eq!(found[0].min, (1.0, 0.0));
        assert_eq!(found[0].max, (2.0, 1.0));
        assert_eq!(found[1].id, 3);
        assert_eq!(found[1].points, vec![(9.0, -1.0)]);
    }

    #[test]
    fn rays_that_hit_nothing_are_left_out() {
        let p = points(Mount::BASE, &[[1.0, 1.0], [f64::INFINITY, 0.0]]);
        assert_eq!(p, vec![(1.0, 1.0)]);
    }

    #[test]
    fn cluster_colours_repeat() {
        assert_eq!(cluster_rgb(0), cluster_rgb(6));
        assert_ne!(cluster_rgb(0), cluster_rgb(1));
    }
}
