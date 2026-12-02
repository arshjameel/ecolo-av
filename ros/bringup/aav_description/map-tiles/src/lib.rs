//! RavenTiles with every layer (Ben, 1 Dec: "a route format that includes costmaps, ndt,
//! roads, lane marking, static objects, etc all together that is chunked and loaded as we
//! go"). No ROS. The page: `docs/map-tiles.md`.
//!
//! ```text
//!  <tiles>/
//!  ├── chunks.yaml        the manifest: version 2, the grid, the layers, datum, road graph
//!  ├── fine/i_j.pgm       costmap, 0.25 m cells        (map-chunks)
//!  ├── coarse/i_j.pgm     costmap, 1 m cells           (map-chunks)
//!  ├── ndt/i_j.pcd        NDT's points                 (ndt-core)
//!  ├── lanes/i_j.osm      the lanelets touching the chunk, whole: Lanelet2's own format
//!  ├── stops/i_j.yaml     the stop lines whose middle is in it
//!  └── objects/i_j.yaml   the static objects touching it: class, outline, height
//! ```
//!
//! - [`Manifest`]: `chunks.yaml`. A version 1 file (map-chunks' own) still reads: its
//!   layers are the folders there.
//! - [`Tiles::load`]: every layer of the chunks wanted ([`map_chunks::wanted`]), the lanes
//!   joined by id into one [`lanelet_map::LaneletMap`].
//! - [`write`]: the lanes, stops and objects layers written beside the costmap and NDT.
//!
//! Units: metres and radians, in the map frame (REP-103).
// The Rust API Guidelines, kept (TODO 176): every public item documented, its errors
// too, and a pure function's value never dropped.
#![warn(missing_docs, clippy::missing_errors_doc, clippy::must_use_candidate)]

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;
use std::fs::{self, File};
use std::io;
use std::path::{Path, PathBuf};

use lanelet_map::{LaneletMap, Origin};
use map_chunks::files::{read_chunk, FileError};
use map_chunks::{ChunkKey, Detail, OccupancyChunk};
use serde::{Deserialize, Serialize};

pub mod geom;
pub mod items;
pub mod lanes;
pub mod manifest;
pub mod write;

pub use items::{Object, ObjectClass, ObjectSource, Stop};
pub use manifest::Manifest;

/// One layer of a tile: each is a folder of files named `i_j`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Layer {
    /// The costmap, 0.25 m cells (`.pgm`).
    Fine,
    /// The costmap, 1 m cells (`.pgm`).
    Coarse,
    /// NDT's points (`.pcd`).
    Ndt,
    /// The lanelets touching the chunk: lane lines, their kinds, rules (`.osm`).
    Lanes,
    /// The stop lines (`.yaml`).
    Stops,
    /// The static objects (`.yaml`).
    Objects,
}

impl Layer {
    /// Every layer, in the manifest's order.
    pub const ALL: [Self; 6] = [
        Self::Fine,
        Self::Coarse,
        Self::Ndt,
        Self::Lanes,
        Self::Stops,
        Self::Objects,
    ];

    /// Its folder.
    #[must_use]
    pub fn dir(self) -> &'static str {
        match self {
            Self::Fine => "fine",
            Self::Coarse => "coarse",
            Self::Ndt => "ndt",
            Self::Lanes => "lanes",
            Self::Stops => "stops",
            Self::Objects => "objects",
        }
    }

    /// Its files' extension.
    #[must_use]
    pub fn extension(self) -> &'static str {
        match self {
            Self::Fine | Self::Coarse => "pgm",
            Self::Ndt => "pcd",
            Self::Lanes => "osm",
            Self::Stops | Self::Objects => "yaml",
        }
    }

    /// The file of one chunk of this layer.
    #[must_use]
    pub fn path(self, dir: &Path, key: ChunkKey) -> PathBuf {
        dir.join(self.dir())
            .join(format!("{key}.{}", self.extension()))
    }
}

impl fmt::Display for Layer {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.dir())
    }
}

/// Why tiles couldn't be read or written.
#[derive(Debug)]
pub enum TileError {
    /// A file couldn't be read or written.
    Io(PathBuf, io::Error),
    /// A file isn't what it should be.
    Bad(PathBuf, String),
    /// The lanes: a map that can't be read or two that don't agree.
    Lanes(String),
    /// A costmap chunk.
    Costmap(FileError),
}

impl fmt::Display for TileError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(path, e) => write!(f, "{}: {e}", path.display()),
            Self::Bad(path, why) => write!(f, "{}: {why}", path.display()),
            Self::Lanes(why) => write!(f, "the lanes: {why}"),
            Self::Costmap(e) => write!(f, "the costmap: {e}"),
        }
    }
}

impl std::error::Error for TileError {}

/// Every layer of the chunks loaded. A layer is `None` when the folder hasn't got it; a
/// chunk with no file in a layer it has adds nothing (nothing there).
#[derive(Debug, Default)]
pub struct Loaded {
    /// The costmap chunks, each at the detail wanted (the other if that one isn't here).
    pub costmap: Option<BTreeMap<ChunkKey, OccupancyChunk>>,
    /// NDT's points, by chunk.
    pub ndt: Option<BTreeMap<ChunkKey, Vec<ndt_core::Point>>>,
    /// The lanelets touching the chunks, joined into one map with its routing graph.
    pub lanes: Option<LaneletMap>,
    /// The stop lines.
    pub stops: Option<Vec<Stop>>,
    /// The static objects, each once.
    pub objects: Option<Vec<Object>>,
}

/// A tiles folder, opened.
#[derive(Debug, Clone)]
pub struct Tiles {
    dir: PathBuf,
    manifest: Manifest,
}

impl Tiles {
    /// Open a tiles folder: read its `chunks.yaml`.
    ///
    /// # Errors
    ///
    /// [`TileError`] if the manifest can't be read.
    pub fn open(dir: &Path) -> Result<Self, TileError> {
        Ok(Self {
            dir: dir.to_path_buf(),
            manifest: Manifest::read(dir)?,
        })
    }

    /// The folder.
    #[must_use]
    pub fn dir(&self) -> &Path {
        &self.dir
    }

    /// Its manifest.
    #[must_use]
    pub fn manifest(&self) -> &Manifest {
        &self.manifest
    }

    /// Where Lanelet2 points without `local_x`/`local_y` go: the datum, if there is one.
    #[must_use]
    pub fn origin(&self) -> Origin {
        self.manifest
            .datum
            .map_or_else(Origin::default, |[lat, lon]| Origin { lat, lon })
    }

    /// The chunks with a file in this layer.
    #[must_use]
    pub fn keys(&self, layer: Layer) -> BTreeSet<ChunkKey> {
        let Ok(entries) = fs::read_dir(self.dir.join(layer.dir())) else {
            return BTreeSet::new();
        };
        entries
            .filter_map(Result::ok)
            .filter_map(|e| {
                let name = e.file_name().into_string().ok()?;
                let stem = name.strip_suffix(&format!(".{}", layer.extension()))?;
                parse_key(stem)
            })
            .collect()
    }

    /// Every chunk with a file in any layer the manifest lists.
    #[must_use]
    pub fn all_keys(&self) -> BTreeSet<ChunkKey> {
        self.manifest
            .layers
            .keys()
            .flat_map(|&layer| self.keys(layer))
            .collect()
    }

    /// Every layer of the chunks wanted.
    ///
    /// # Errors
    ///
    /// [`TileError`]: a chunk's file is there but can't be read, or the lanes don't join.
    pub fn load(&self, want: &BTreeMap<ChunkKey, Detail>) -> Result<Loaded, TileError> {
        let has = |layer| self.manifest.has(layer);
        let costmap = (has(Layer::Fine) || has(Layer::Coarse))
            .then(|| self.costmap(want))
            .transpose()?;
        let ndt = has(Layer::Ndt).then(|| self.ndt(want)).transpose()?;
        let lanes = has(Layer::Lanes)
            .then(|| {
                let texts = self.texts(Layer::Lanes, want)?;
                lanes::read(texts.iter().map(String::as_str), self.origin())
            })
            .transpose()?;
        let stops = has(Layer::Stops)
            .then(|| -> Result<Vec<Stop>, TileError> {
                let mut stops = Vec::new();
                for (path, text) in self.files(Layer::Stops, want)? {
                    let file: items::StopsFile = serde_yaml_ng::from_str(&text)
                        .map_err(|e| TileError::Bad(path, e.to_string()))?;
                    stops.extend(file.stops);
                }
                Ok(stops)
            })
            .transpose()?;
        let objects = has(Layer::Objects)
            .then(|| -> Result<Vec<Object>, TileError> {
                let mut by_id = BTreeMap::new();
                for (path, text) in self.files(Layer::Objects, want)? {
                    let file: items::ObjectsFile = serde_yaml_ng::from_str(&text)
                        .map_err(|e| TileError::Bad(path, e.to_string()))?;
                    for object in file.objects {
                        by_id.entry(object.id).or_insert(object);
                    }
                }
                Ok(by_id.into_values().collect())
            })
            .transpose()?;
        Ok(Loaded {
            costmap,
            ndt,
            lanes,
            stops,
            objects,
        })
    }

    /// The whole road graph the manifest names, for routing.
    ///
    /// # Errors
    ///
    /// [`TileError`] if it is named but can't be read.
    pub fn road_graph(&self) -> Result<Option<LaneletMap>, TileError> {
        let Some(path) = self.manifest.road_graph_in(&self.dir) else {
            return Ok(None);
        };
        let text = fs::read_to_string(&path).map_err(|e| TileError::Io(path.clone(), e))?;
        LaneletMap::from_osm(&text, self.origin())
            .map(Some)
            .map_err(|e| TileError::Bad(path, e.to_string()))
    }

    fn costmap(
        &self,
        want: &BTreeMap<ChunkKey, Detail>,
    ) -> Result<BTreeMap<ChunkKey, OccupancyChunk>, TileError> {
        let layer_of = |d| match d {
            Detail::Fine => Layer::Fine,
            Detail::Coarse => Layer::Coarse,
        };
        let mut out = BTreeMap::new();
        for (&key, &detail) in want {
            let other = match detail {
                Detail::Fine => Detail::Coarse,
                Detail::Coarse => Detail::Fine,
            };
            let detail = if self.manifest.has(layer_of(detail)) {
                detail
            } else {
                other
            };
            if let Some(chunk) = read_chunk(&self.dir, &self.manifest.grid, key, detail)
                .map_err(TileError::Costmap)?
            {
                out.insert(key, chunk);
            }
        }
        Ok(out)
    }

    fn ndt(
        &self,
        want: &BTreeMap<ChunkKey, Detail>,
    ) -> Result<BTreeMap<ChunkKey, Vec<ndt_core::Point>>, TileError> {
        let mut out = BTreeMap::new();
        for &key in want.keys() {
            let path = Layer::Ndt.path(&self.dir, key);
            let file = match File::open(&path) {
                Ok(file) => file,
                Err(e) if e.kind() == io::ErrorKind::NotFound => continue,
                Err(e) => return Err(TileError::Io(path, e)),
            };
            let points =
                ndt_core::pcd::read(file).map_err(|e| TileError::Bad(path, e.to_string()))?;
            out.insert(key, points);
        }
        Ok(out)
    }

    /// One chunk's file in a text layer (lanes, stops, objects), as written; `None` when
    /// the chunk has nothing in that layer. For a reader that keeps chunks as it goes
    /// (the planner's `lanes_from:=tiles`) and joins them itself ([`lanes::read`]).
    ///
    /// # Errors
    ///
    /// [`TileError::Io`] if the file is there but can't be read.
    pub fn text(&self, layer: Layer, key: ChunkKey) -> Result<Option<String>, TileError> {
        let path = layer.path(&self.dir, key);
        match fs::read_to_string(&path) {
            Ok(text) => Ok(Some(text)),
            Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(None),
            Err(e) => Err(TileError::Io(path, e)),
        }
    }

    /// The text of each wanted chunk's file in a layer, with its path; no file, no entry.
    fn files(
        &self,
        layer: Layer,
        want: &BTreeMap<ChunkKey, Detail>,
    ) -> Result<Vec<(PathBuf, String)>, TileError> {
        let mut out = Vec::new();
        for &key in want.keys() {
            if let Some(text) = self.text(layer, key)? {
                out.push((layer.path(&self.dir, key), text));
            }
        }
        Ok(out)
    }

    fn texts(
        &self,
        layer: Layer,
        want: &BTreeMap<ChunkKey, Detail>,
    ) -> Result<Vec<String>, TileError> {
        Ok(self
            .files(layer, want)?
            .into_iter()
            .map(|(_, text)| text)
            .collect())
    }
}

/// `i_j` (a file's stem) as a chunk.
#[must_use]
pub fn parse_key(stem: &str) -> Option<ChunkKey> {
    let (i, j) = stem.split_once('_')?;
    Some(ChunkKey::new(i.parse().ok()?, j.parse().ok()?))
}

/// Every chunk in `keys` wanted at `detail`: to load a whole area, not round a car.
#[must_use]
pub fn all_at(
    keys: impl IntoIterator<Item = ChunkKey>,
    detail: Detail,
) -> BTreeMap<ChunkKey, Detail> {
    keys.into_iter().map(|key| (key, detail)).collect()
}
