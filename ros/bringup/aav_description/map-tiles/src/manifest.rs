//! `chunks.yaml`: the grid, and which layers the folder holds.
//!
//! ```yaml
//! version: 2                    # 1 (or left out): costmap and NDT only, as map-chunks writes
//! origin: [-900.0, -900.0]      # chunk (0, 0)'s lower-left corner, m, map frame
//! size: 64                      # one chunk's edge, m
//! fine: 625                     # kept for version 1's readers
//! coarse: 625
//! layers: {fine: 625, coarse: 625, ndt: 412, lanes: 98, stops: 21, objects: 377}
//! datum: [45.386, -75.696]      # optional: where the map frame sits on the Earth
//! road_graph: ../campus.osm     # optional: the whole Lanelet2 map, for routing
//! ```
//!
//! A version 1 file (no `version`, no `layers`) reads as the layers whose folders exist.

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

use map_chunks::{Grid, Point};
use serde::{Deserialize, Serialize};

use crate::{Layer, TileError};

/// The manifest's file name in a tiles folder.
pub const FILE: &str = "chunks.yaml";

/// `chunks.yaml`, read.
#[derive(Debug, Clone, PartialEq)]
pub struct Manifest {
    /// The format's version: 1 (costmap and NDT) or 2 (every layer).
    pub version: u32,
    /// The chunks' grid.
    pub grid: Grid,
    /// The layers present, each with how many chunk files it has.
    pub layers: BTreeMap<Layer, usize>,
    /// Where the map frame's origin is on the Earth (latitude, longitude, degrees).
    pub datum: Option<[f64; 2]>,
    /// The whole Lanelet2 map, for routing: relative to the folder, or absolute.
    pub road_graph: Option<PathBuf>,
}

/// The file as written.
#[derive(Debug, Serialize, Deserialize)]
struct Raw {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    version: Option<u32>,
    origin: [f64; 2],
    size: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    fine: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    coarse: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    layers: Option<BTreeMap<Layer, usize>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    datum: Option<[f64; 2]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    road_graph: Option<PathBuf>,
}

impl Manifest {
    /// The version this crate writes, and the newest it reads.
    pub const VERSION: u32 = 2;

    /// A manifest with no layers yet.
    #[must_use]
    pub fn new(grid: Grid) -> Self {
        Self {
            version: Self::VERSION,
            grid,
            layers: BTreeMap::new(),
            datum: None,
            road_graph: None,
        }
    }

    /// Read `<dir>/chunks.yaml`. A version 1 file lists the layers whose folders exist.
    ///
    /// # Errors
    ///
    /// [`TileError`]: no file, a bad one, a bad grid, or a version newer than this reads.
    pub fn read(dir: &Path) -> Result<Self, TileError> {
        let path = dir.join(FILE);
        let text = fs::read_to_string(&path).map_err(|e| TileError::Io(path.clone(), e))?;
        let raw: Raw = serde_yaml_ng::from_str(&text)
            .map_err(|e| TileError::Bad(path.clone(), e.to_string()))?;
        let version = raw.version.unwrap_or(1);
        if version > Self::VERSION {
            return Err(TileError::Bad(
                path,
                format!("version {version}: this reads {} and older", Self::VERSION),
            ));
        }
        let grid = Grid::new(Point::new(raw.origin[0], raw.origin[1]), raw.size)
            .map_err(|e| TileError::Bad(path, e.to_string()))?;
        let layers = match raw.layers {
            Some(layers) => layers,
            None => Layer::ALL
                .into_iter()
                .filter(|layer| dir.join(layer.dir()).is_dir())
                .map(|layer| (layer, count_files(&dir.join(layer.dir()))))
                .collect(),
        };
        Ok(Self {
            version,
            grid,
            layers,
            datum: raw.datum,
            road_graph: raw.road_graph,
        })
    }

    /// Write `<dir>/chunks.yaml`, as version 2 (`fine` and `coarse` kept for version 1's
    /// readers).
    ///
    /// # Errors
    ///
    /// [`TileError::Io`] if it can't be written.
    pub fn write(&self, dir: &Path) -> Result<(), TileError> {
        let origin = self.grid.origin();
        let raw = Raw {
            version: Some(Self::VERSION),
            origin: [origin.x, origin.y],
            size: self.grid.size(),
            fine: self.layers.get(&Layer::Fine).copied(),
            coarse: self.layers.get(&Layer::Coarse).copied(),
            layers: Some(self.layers.clone()),
            datum: self.datum,
            road_graph: self.road_graph.clone(),
        };
        let body = serde_yaml_ng::to_string(&raw)
            .map_err(|e| TileError::Bad(dir.join(FILE), e.to_string()))?;
        let text = format!(
            "# RavenTiles: the map in fixed chunks, every layer of a chunk named i_j\n\
             # (map-tiles; docs/map-tiles.md). fine/ coarse/ .pgm, ndt/ .pcd, lanes/ .osm,\n\
             # stops/ and objects/ .yaml. layers: each layer and its number of chunk files.\n{body}"
        );
        let path = dir.join(FILE);
        fs::write(&path, text).map_err(|e| TileError::Io(path, e))
    }

    /// Does the folder hold this layer?
    #[must_use]
    pub fn has(&self, layer: Layer) -> bool {
        self.layers.contains_key(&layer)
    }

    /// The road graph's path, from the folder.
    #[must_use]
    pub fn road_graph_in(&self, dir: &Path) -> Option<PathBuf> {
        self.road_graph.as_ref().map(|p| dir.join(p))
    }
}

/// How many files a folder holds (0 if it can't be read).
fn count_files(dir: &Path) -> usize {
    fs::read_dir(dir).map_or(0, |entries| {
        entries
            .filter_map(Result::ok)
            .filter(|e| e.path().is_file())
            .count()
    })
}
