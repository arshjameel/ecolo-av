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

use std::fs;
use std::path::{Path, PathBuf};

use lanelet_map::Origin;
use map_tiles::write::{write_layers, Sources};
use map_tiles::{Object, ObjectClass, ObjectSource};

use crate::labels::{Label, LabelClass, LabelSource};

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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::{HeightBand, Region};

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
