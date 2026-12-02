//! The lane planner's lanes from the map tiles, loaded as the car goes (`lanes_from:=tiles`,
//! a challenger, 2 Dec; Ben, 1 Dec: "chunked and loaded as we go"). No ROS.
//!
//! ```text
//!   chunks.yaml ─ road_graph ─▶ the whole road graph ──▶ the route: which lanelets, where
//!                                                          │ the chunks it crosses and the
//!                                                          │ 3 x 3 round the car, with a
//!                                                          ▼ ring round each
//!   lanes/i_j.osm (only those) ─▶ the lanes near ─────────▶ the line, its stop lines, the room
//!                                                            to pass: from the tiles
//! ```
//!
//! | Step | What |
//! |---|---|
//! | open | the tiles' manifest; their `road_graph` (the whole Lanelet2 map, 3 MB on the campus) read once. A folder with no `lanes/` layer or no road graph is refused, with why: the node then reads the `.osm` whole, as before |
//! | each plan | the route on the whole graph, then [`TiledLanes::load_along`]: the chunks `map_chunks::wanted` gives for the car and that route (the 3 x 3 round the car, every chunk the route crosses, to its end), and a ring round each (so 5 x 5 round the car), each chunk's file read once; the ones no longer wanted (behind) dropped |
//! | the line | the same route's lanelets taken from the tiles: written whole, with their ids, so the line is the one the whole map gives |
//!
//! Why route on the whole graph: the best way to a far goal may leave any strip of chunks
//! picked before routing, and a route on part of the graph would then differ. The whole
//! graph is small; routing on it keeps every route the `.osm`'s.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;
use std::path::Path;
use std::sync::{Mutex, PoisonError};

use lanelet_map::LaneletMap;
use map_chunks::{wanted, ChunkKey, Point};
use map_tiles::{lanes, Layer, TileError, Tiles};

/// Chunks round each chunk of the route, so every lane within reach of the line is there
/// (the room to pass looks a lane or more aside).
const ROUTE_MARGIN: i32 = 1;

/// What one [`TiledLanes::load_along`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Change {
    /// Chunks read from their files.
    pub loaded: usize,
    /// Chunks dropped: no longer round the car or along the route.
    pub dropped: usize,
    /// Chunks held now (with or without lanes).
    pub held: usize,
}

/// The chunks held and the lanes they join into.
#[derive(Debug, Default)]
struct Near {
    /// Each wanted chunk's lanes file; `None`: nothing in it.
    texts: BTreeMap<ChunkKey, Option<String>>,
    /// The held chunks' lanelets, joined by id.
    map: Option<LaneletMap>,
}

/// The whole road graph, and the lanes of the chunks round the car and along its route.
pub struct TiledLanes {
    tiles: Tiles,
    whole: LaneletMap,
    near: Mutex<Near>,
}

impl fmt::Debug for TiledLanes {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("TiledLanes")
            .field("dir", &self.tiles.dir())
            .field("held", &self.held().len())
            .finish_non_exhaustive()
    }
}

impl TiledLanes {
    /// Open a tiles folder: its manifest, and the whole road graph it names.
    ///
    /// # Errors
    ///
    /// [`TileError`]: no manifest; no `lanes/` layer (an old folder: make it again with
    /// `pixi run campus`); no `road_graph`, or one that can't be read.
    pub fn open(dir: &Path) -> Result<Self, TileError> {
        let tiles = Tiles::open(dir)?;
        if !tiles.manifest().has(Layer::Lanes) {
            return Err(TileError::Bad(
                dir.join(map_tiles::manifest::FILE),
                "no lanes layer (an older tiles folder): make it again with pixi run campus".into(),
            ));
        }
        let whole = tiles.road_graph()?.ok_or_else(|| {
            TileError::Bad(
                dir.join(map_tiles::manifest::FILE),
                "no road_graph: routing needs the whole Lanelet2 map".into(),
            )
        })?;
        Ok(Self {
            tiles,
            whole,
            near: Mutex::new(Near::default()),
        })
    }

    /// The folder.
    #[must_use]
    pub fn dir(&self) -> &Path {
        self.tiles.dir()
    }

    /// The whole road graph: routing's.
    #[must_use]
    pub fn whole(&self) -> &LaneletMap {
        &self.whole
    }

    /// The chunks held now.
    #[must_use]
    pub fn held(&self) -> BTreeSet<ChunkKey> {
        self.lock().texts.keys().copied().collect()
    }

    /// Hold the chunks round `car` (3 x 3) and along `route`, each with a ring round it,
    /// reading only the ones not held yet and dropping the rest.
    ///
    /// # Errors
    ///
    /// [`TileError`]: a chunk's file can't be read, or the chunks don't join (two maps in
    /// one folder). What was held stays held.
    pub fn load_along(&self, car: (f64, f64), route: &[(f64, f64)]) -> Result<Change, TileError> {
        let grid = self.tiles.manifest().grid;
        let route: Vec<Point> = route.iter().map(|&(x, y)| Point::new(x, y)).collect();
        let want: BTreeSet<ChunkKey> = wanted(&grid, Point::new(car.0, car.1), &route, f64::MAX)
            .into_keys()
            .flat_map(|key| key.around(ROUTE_MARGIN))
            .collect();
        let mut near = self.lock();
        let dropped = near.texts.keys().filter(|k| !want.contains(k)).count();
        let fresh: Vec<ChunkKey> = want
            .iter()
            .filter(|k| !near.texts.contains_key(k))
            .copied()
            .collect();
        if dropped == 0 && fresh.is_empty() && near.map.is_some() {
            return Ok(Change {
                held: want.len(),
                ..Change::default()
            });
        }
        let mut texts = near.texts.clone();
        texts.retain(|k, _| want.contains(k));
        for &key in &fresh {
            texts.insert(key, self.tiles.text(Layer::Lanes, key)?);
        }
        let map = lanes::read(
            texts.values().flatten().map(String::as_str),
            self.tiles.origin(),
        )?;
        *near = Near {
            texts,
            map: Some(map),
        };
        Ok(Change {
            loaded: fresh.len(),
            dropped,
            held: want.len(),
        })
    }

    /// `f` on the lanes held; `None` before the first load.
    pub fn with_near<R>(&self, f: impl FnOnce(&LaneletMap) -> R) -> Option<R> {
        self.lock().map.as_ref().map(f)
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, Near> {
        // A plan that panicked mid-load left whole values: the next load replaces them.
        self.near.lock().unwrap_or_else(PoisonError::into_inner)
    }
}
