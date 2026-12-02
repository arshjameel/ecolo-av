//! A save's chunks get every layer (map-tiles, `docs/map-tiles.md`): the labels as the
//! `objects` layer and, when the folder has a lane map, its `lanes` layer.
//!
//! ```text
//!  labels (map frame) ─▶ object_of ─▶ chunks/objects/i_j.yaml
//!  <map>/lanes.osm    ─▶ copied    ─▶ <out>/lanes.osm ─▶ chunks/lanes/i_j.osm, road_graph
//! ```
//!
//! The lane map is copied as it is: it is in the map frame, placed by its datum (from
//! OpenStreetMap or drawn on the street map), not moved with the drive.
//!
//! And the other way: [`MapFolder::from_tiles`] opens some chunks of a tiles folder (the
//! campus's) as a map to look at and edit, their costmap as the 2D map and their NDT
//! points as NDT's.

use std::collections::BTreeSet;
use std::fs;
use std::path::{Path, PathBuf};

use lanelet_map::Origin;
use map_chunks::{ChunkKey, Detail};
use map_tiles::write::{write_layers, Sources};
use map_tiles::{all_at, Layer, Object, ObjectClass, ObjectSource, Tiles};
use serde_yaml_ng::{Mapping, Value};

use crate::folder::{Cell, Grid2d, LoadError, MapFolder};
use crate::geom::Point;
use crate::labels::{Label, LabelClass, LabelSource};

impl MapFolder {
    /// Some chunks of a tiles folder as a map: the costmap (0.25 m cells if the folder has
    /// them, else 1 m) as the 2D map, NDT's points, no path, no labels. `placed:` says
    /// `tiles`, with the manifest's datum, so the street map lines up.
    ///
    /// # Errors
    ///
    /// [`LoadError`]: no manifest, none of the chunks there, or a chunk that can't be read.
    pub fn from_tiles(dir: &Path, keys: &BTreeSet<ChunkKey>) -> Result<Self, LoadError> {
        let manifest = dir.join(map_tiles::manifest::FILE);
        let bad = |why: String| LoadError::Bad(manifest.clone(), why);
        let tiles = Tiles::open(dir).map_err(|e| bad(e.to_string()))?;
        let detail = if tiles.manifest().has(Layer::Fine) {
            Detail::Fine
        } else {
            Detail::Coarse
        };
        let loaded = tiles
            .load(&all_at(keys.iter().copied(), detail))
            .map_err(|e| bad(e.to_string()))?;
        let (Some(i0), Some(i1), Some(j0), Some(j1)) = (
            keys.iter().map(|k| k.i).min(),
            keys.iter().map(|k| k.i).max(),
            keys.iter().map(|k| k.j).min(),
            keys.iter().map(|k| k.j).max(),
        ) else {
            return Err(bad("no chunks asked for".into()));
        };
        let grid = tiles.manifest().grid;
        let side = grid.cells_per_side(detail);
        let width = (i1 - i0 + 1) as usize * side;
        let height = (j1 - j0 + 1) as usize * side;
        let mut cells = vec![Cell::Unknown; width * height];
        for (key, chunk) in loaded.costmap.iter().flatten() {
            if chunk.detail != detail {
                continue;
            }
            let (col0, row0) = ((key.i - i0) as usize * side, (key.j - j0) as usize * side);
            for (row, line) in chunk.cells().chunks(side).enumerate() {
                let start = (row0 + row) * width + col0;
                for (cell, &v) in cells[start..start + side].iter_mut().zip(line) {
                    *cell = Cell::from_ros(v);
                }
            }
        }
        let points: Vec<_> = loaded
            .ndt
            .into_iter()
            .flatten()
            .flat_map(|(_, p)| p)
            .collect();
        if points.is_empty() && cells.iter().all(|c| *c == Cell::Unknown) {
            return Err(bad(format!(
                "nothing in chunks {i0}_{j0} to {i1}_{j1}: try --around nearer the map"
            )));
        }
        let corner = grid.corner(ChunkKey::new(i0, j0));
        let mut placed = Mapping::new();
        placed.insert("method".into(), "tiles".into());
        if let Some([lat, lon]) = tiles.manifest().datum {
            placed.insert(
                "datum".into(),
                Value::Sequence(vec![lat.into(), lon.into()]),
            );
        }
        let mut yaml = Mapping::new();
        yaml.insert("placed".into(), Value::Mapping(placed));
        Ok(Self {
            dir: dir.to_path_buf(),
            points,
            ndt_yaml: yaml.clone(),
            grid: Grid2d {
                origin: Point::new(corner.x, corner.y),
                resolution: detail.cell(),
                width,
                height,
                cells,
            },
            grid_yaml: yaml,
            path: Vec::new(),
            labels: Vec::new(),
        })
    }
}

/// The lane map's file name, if a map folder has one.
pub const LANE_MAP: &str = "lanes.osm";

/// A label as a static object: its box's corners as the outline.
#[must_use]
pub fn object_of(label: &Label) -> Object {
    Object {
        id: u64::from(label.id),
        class: match label.class {
            LabelClass::Tree => ObjectClass::Tree,
            LabelClass::Building => ObjectClass::Building,
            LabelClass::ParkedCar => ObjectClass::ParkedCar,
            LabelClass::Pole => ObjectClass::Pole,
            LabelClass::Other => ObjectClass::Other,
        },
        ring: label.region.corners().map(|p| [p.x, p.y]).to_vec(),
        height_m: None,
        band_m: label.band.map(|b| [b.min_m, b.max_m]),
        source: match label.source {
            LabelSource::Person => ObjectSource::Person,
            LabelSource::Camera => ObjectSource::Camera,
            LabelSource::Passes => ObjectSource::Passes,
        },
    }
}

/// The folder's lane map: `lanes.osm`, else its only `.osm` file.
#[must_use]
pub fn lane_map_in(dir: &Path) -> Option<PathBuf> {
    let named = dir.join(LANE_MAP);
    if named.is_file() {
        return Some(named);
    }
    let osm: Vec<PathBuf> = fs::read_dir(dir)
        .ok()?
        .filter_map(Result::ok)
        .map(|e| e.path())
        .filter(|p| p.is_file() && p.extension().is_some_and(|e| e == "osm"))
        .collect();
    match osm.as_slice() {
        [only] => Some(only.clone()),
        _ => None,
    }
}

/// Write the objects (and the lanes, with a lane map) into `<dir>/chunks/`, which must
/// already have its `chunks.yaml`. The lane map is copied into `dir` as `lanes.osm` and
/// named in the manifest as the road graph. Returns how many chunk files each wrote
/// (objects, lanes).
///
/// # Errors
///
/// Why a layer couldn't be written, in words.
pub fn write_tile_layers(
    dir: &Path,
    labels: &[Label],
    lane_map: Option<&Path>,
    datum: Option<[f64; 2]>,
) -> Result<(usize, usize), String> {
    let objects: Vec<Object> = labels.iter().map(object_of).collect();
    let lanes = match lane_map {
        Some(from) => {
            let to = dir.join(LANE_MAP);
            fs::copy(from, &to).map_err(|e| format!("{}: {e}", to.display()))?;
            Some(fs::read_to_string(&to).map_err(|e| format!("{}: {e}", to.display()))?)
        }
        None => None,
    };
    let origin = datum.map_or_else(Origin::default, |[lat, lon]| Origin { lat, lon });
    let manifest = write_layers(
        &dir.join("chunks"),
        &Sources {
            lanes: lanes.as_deref().map(|text| (text, origin)),
            stops: None,
            objects: Some(&objects),
            road_graph: lanes.is_some().then(|| Path::new("..").join(LANE_MAP)),
            datum,
        },
    )
    .map_err(|e| e.to_string())?;
    let count = |layer| manifest.layers.get(&layer).copied().unwrap_or(0);
    Ok((
        count(map_tiles::Layer::Objects),
        count(map_tiles::Layer::Lanes),
    ))
}

/// How a line of the lanes layer is drawn.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Stroke {
    /// A solid painted line: no lane change over it.
    Solid,
    /// A dashed painted line: a lane change allowed.
    Dashed,
    /// A kerb.
    Curb,
    /// A stop line.
    StopLine,
    /// The middle of a lane, the way it is driven (where routes run).
    Centre,
}

/// The stop line's half length across the road (m), for a stop with no line drawn.
pub const STOP_HALF: f64 = 1.75;

/// What the editor draws of some chunks' lanes, stops and objects, in the map frame.
#[derive(Debug, Clone, Default)]
pub struct TileView {
    /// Each lane line and centre line, with how it is drawn.
    pub lines: Vec<(Stroke, Vec<Point>)>,
    /// Each stop: its bar across the road.
    pub stops: Vec<[Point; 2]>,
    /// The static objects.
    pub objects: Vec<Object>,
}

impl TileView {
    /// The lanes, stops and objects of these chunks (none of a layer the folder hasn't).
    ///
    /// # Errors
    ///
    /// Why the chunks couldn't be read, in words.
    pub fn load(tiles: &Tiles, keys: &BTreeSet<ChunkKey>) -> Result<Self, String> {
        let loaded = tiles
            .load(&all_at(keys.iter().copied(), Detail::Coarse))
            .map_err(|e| e.to_string())?;
        let mut view = Self {
            objects: loaded.objects.unwrap_or_default(),
            stops: loaded
                .stops
                .unwrap_or_default()
                .iter()
                .map(stop_bar)
                .collect(),
            lines: Vec::new(),
        };
        if let Some(map) = loaded.lanes {
            let to = |p: &lanelet_map::Point| Point::new(p.x, p.y);
            view.lines
                .extend(map.drawn_lines().into_iter().filter_map(|line| {
                    let stroke = match line.kind {
                        lanelet_map::LineKind::Paint { dashed: true } => Stroke::Dashed,
                        lanelet_map::LineKind::Paint { dashed: false } => Stroke::Solid,
                        lanelet_map::LineKind::Curb => Stroke::Curb,
                        lanelet_map::LineKind::StopLine => Stroke::StopLine,
                        _ => return None,
                    };
                    Some((stroke, line.points.iter().map(to).collect()))
                }));
            view.lines.extend(
                map.lanelets()
                    .map(|l| (Stroke::Centre, l.centre.iter().map(to).collect())),
            );
        }
        Ok(view)
    }
}

/// A stop's bar: across the way the traffic drives, through its middle.
#[must_use]
pub fn stop_bar(stop: &map_tiles::Stop) -> [Point; 2] {
    let (s, c) = stop.heading.sin_cos();
    let (dx, dy) = (-s * STOP_HALF, c * STOP_HALF);
    [
        Point::new(stop.x - dx, stop.y - dy),
        Point::new(stop.x + dx, stop.y + dy),
    ]
}

/// The chunks within `reach` of the chunk holding `around`, if the folder has more than
/// `most`; else every chunk it has. The editor opens this much of a big folder.
#[must_use]
pub fn keys_to_open(tiles: &Tiles, around: Point, reach: i32, most: usize) -> BTreeSet<ChunkKey> {
    let all = tiles.all_keys();
    if all.len() <= most {
        return all;
    }
    let centre = tiles
        .manifest()
        .grid
        .key_at(map_chunks::Point::new(around.x, around.y));
    centre.around(reach).filter(|k| all.contains(k)).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::{HeightBand, Region};

    #[test]
    fn a_stop_bar_lies_across_the_road() {
        let stop = map_tiles::Stop {
            x: 10.0,
            y: 5.0,
            heading: std::f64::consts::FRAC_PI_2, // driving north
            road: String::new(),
        };
        let [a, b] = stop_bar(&stop);
        assert!((a.y - 5.0).abs() < 1e-9 && (b.y - 5.0).abs() < 1e-9);
        assert!(((b.x - a.x).abs() - 2.0 * STOP_HALF).abs() < 1e-9);
    }

    #[test]
    fn a_label_becomes_an_object() {
        let label = Label {
            id: 7,
            class: LabelClass::ParkedCar,
            region: Region {
                centre_m: [51.0, 15.0],
                size_m: [3.0, 32.0],
                yaw_rad: 0.0,
            },
            band: Some(HeightBand::new(0.0, 2.0)),
            source: LabelSource::Person,
            confidence: None,
            seen_in: Vec::new(),
        };
        let object = object_of(&label);
        assert_eq!(object.id, 7);
        assert_eq!(object.class, ObjectClass::ParkedCar);
        assert_eq!(object.source, ObjectSource::Person);
        assert_eq!(object.band_m, Some([0.0, 2.0]));
        assert_eq!(object.ring.len(), 4);
        assert!(object.ring.contains(&[49.5, -1.0]) && object.ring.contains(&[52.5, 31.0]));
    }
}
