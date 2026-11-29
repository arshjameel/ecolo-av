//! Where grass blades grow (`graphics:=pretty`, TODO 280), with no engine.
//!
//! A [`Lawn`] is a grid over the world, seen from above: in each cell, the topmost surface
//! that faces up. Where that is a grass shape, blades grow at its height; where anything
//! else covers it (a road, a path, a kerb's top, a lot, water, a roof), none do.
//!
//! | Shape | Its name (last part) | Here |
//! |---|---|---|
//! | grass | `grass`, `lawn`, `green` (the campus's OpenStreetMap parks), a green `ground` | blades grow on it |
//! | a tree's crown | `leaves`, `leaf`, `crown` | left out: grass grows under trees |
//! | anything else | | covers the grass under it |
//!
//! The renderer asks [`Lawn::height_at`] once per cell when the world is set; nothing
//! runs per picture. The same world gives the same lawn, so the blades stand in the same
//! places every run.

use std::path::Path;

use crate::geom::Vec3;
use crate::obj::TriMesh;
use crate::world::{Geometry, Look, Shape, SimWorld};
use crate::Surface;

/// The finest cell, m: two a blade's tuft across.
pub const CELL: f64 = 0.5;
/// The most cells along a side (the renderer's limit for one field).
pub const MAX_CELLS: usize = 4096;
/// How far past the last road, path or building the blades still grow, m: the far grass
/// keeps only its grain (the campus's lawn runs on 2.5 km to the horizon).
pub const MARGIN: f64 = 60.0;
/// With nothing but grass in the world: a square this wide round its middle, m.
pub const ALONE: f64 = 200.0;

/// How many blades the cameras draw: only with `graphics:=pretty` said out loud.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Grass {
    /// None: the grass is its picture and grain, as before. The default, and `auto`'s.
    #[default]
    Off,
    /// Every camera, the chase camera too, at full density.
    Full,
    /// The chase camera at full density; the car's cameras at a lighter one, nearer.
    Light,
}

impl Grass {
    /// The choice for a `--graphics` word: blades only when `pretty` is said, never by
    /// `auto` (which is pretty on a GPU, but keeps tests and CI as fast as before).
    #[must_use]
    pub fn for_graphics(said: Option<crate::Graphics>) -> Self {
        if said == Some(crate::Graphics::Pretty) {
            Self::Full
        } else {
            Self::Off
        }
    }
}

impl std::fmt::Display for Grass {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::Off => "off",
            Self::Full => "full",
            Self::Light => "light",
        })
    }
}

/// A word that isn't `off`, `full` or `light`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UnknownGrass(pub String);

impl std::fmt::Display for UnknownGrass {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "grass {:?}: say off, full or light", self.0)
    }
}

impl std::error::Error for UnknownGrass {}

impl std::str::FromStr for Grass {
    type Err = UnknownGrass;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s {
            "off" => Ok(Self::Off),
            "full" => Ok(Self::Full),
            "light" => Ok(Self::Light),
            other => Err(UnknownGrass(other.to_owned())),
        }
    }
}

/// What a shape does to the grass.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    /// Blades grow on its top.
    Lawn,
    /// It covers what's under it.
    Cover,
    /// Not seen from above: a tree's crown.
    Skip,
}

impl Role {
    /// A shape's role from its own name (its last part) and look.
    #[must_use]
    pub fn of(name: &str, look: &Look) -> Self {
        let own = name
            .rsplit('/')
            .find(|part| !part.is_empty() && *part != "visual")
            .unwrap_or("")
            .to_ascii_lowercase();
        if ["leaves", "leaf", "crown"].iter().any(|w| own.contains(w)) {
            return Self::Skip;
        }
        // The campus's pictures don't matter here: only what the shape is.
        let plain = Look {
            texture: None,
            ..look.clone()
        };
        if own == "green" || Surface::guess(&own, &plain) == Surface::Grass {
            Self::Lawn
        } else {
            Self::Cover
        }
    }
}

/// Why a lawn can't be made.
#[derive(Debug)]
pub enum LawnError {
    /// A mesh's OBJ file couldn't be read.
    Mesh(String),
}

impl std::fmt::Display for LawnError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Mesh(why) => write!(f, "a mesh for the grass: {why}"),
        }
    }
}

impl std::error::Error for LawnError {}

/// The grid of where grass grows, in the map frame.
#[derive(Clone, Debug)]
pub struct Lawn {
    /// The south-west corner (x, y), m.
    pub corner: [f64; 2],
    /// One cell's side, m.
    pub cell: f64,
    /// Cells along x.
    pub width: usize,
    /// Cells along y.
    pub height: usize,
    /// Each cell's grass height (m, map z), row by row from the south; NaN: no grass.
    pub tops: Vec<f32>,
}

/// Two lawns are the same when every cell is: NaN (no grass) equals NaN here.
impl PartialEq for Lawn {
    fn eq(&self, other: &Self) -> bool {
        self.corner == other.corner
            && self.cell == other.cell
            && self.width == other.width
            && self.height == other.height
            && self
                .tops
                .iter()
                .map(|z| z.to_bits())
                .eq(other.tops.iter().map(|z| z.to_bits()))
    }
}

/// One triangle in the map frame, with its role.
struct Facet {
    corners: [[f64; 3]; 3],
    lawn: bool,
}

impl Lawn {
    /// The lawn of a world: `None` when it has no grass.
    ///
    /// # Errors
    ///
    /// A mesh file that can't be read.
    pub fn of(world: &SimWorld) -> Result<Option<Self>, LawnError> {
        let mut facets = Vec::new();
        for shape in &world.shapes {
            let role = Role::of(&shape.name, &shape.look);
            if role == Role::Skip {
                continue;
            }
            for corners in triangles(shape)? {
                if faces_up(&corners) {
                    facets.push(Facet {
                        corners,
                        lawn: role == Role::Lawn,
                    });
                }
            }
        }
        Ok(Self::from_facets(&facets))
    }

    fn from_facets(facets: &[Facet]) -> Option<Self> {
        let lawn = bounds(facets.iter().filter(|f| f.lawn))?;
        let reach = match bounds(facets.iter().filter(|f| !f.lawn)) {
            Some(b) => [b[0] - MARGIN, b[1] - MARGIN, b[2] + MARGIN, b[3] + MARGIN],
            None => {
                let (cx, cy) = ((lawn[0] + lawn[2]) / 2.0, (lawn[1] + lawn[3]) / 2.0);
                let h = ALONE / 2.0;
                [cx - h, cy - h, cx + h, cy + h]
            }
        };
        let b = [
            lawn[0].max(reach[0]),
            lawn[1].max(reach[1]),
            lawn[2].min(reach[2]),
            lawn[3].min(reach[3]),
        ];
        if b[2] <= b[0] || b[3] <= b[1] {
            return None;
        }
        let side = (b[2] - b[0]).max(b[3] - b[1]);
        let cell = CELL.max(side / MAX_CELLS as f64);
        let width = (((b[2] - b[0]) / cell).ceil() as usize).clamp(1, MAX_CELLS);
        let height = (((b[3] - b[1]) / cell).ceil() as usize).clamp(1, MAX_CELLS);
        let mut top = vec![f64::NEG_INFINITY; width * height];
        let mut grass = vec![false; width * height];
        // Lawn first, then what covers it: on a tie (a path laid on the grass), the cover wins.
        for pass in [true, false] {
            for f in facets.iter().filter(|f| f.lawn == pass) {
                raster(f, b[0], b[1], cell, width, height, |i, z| {
                    if z > top[i] || (!pass && z >= top[i] - 1e-3) {
                        top[i] = z;
                        grass[i] = pass;
                    }
                });
            }
        }
        let tops = top
            .iter()
            .zip(&grass)
            .map(|(&z, &g)| if g { z as f32 } else { f32::NAN })
            .collect();
        Some(Self {
            corner: [b[0], b[1]],
            cell,
            width,
            height,
            tops,
        })
    }

    /// Metres across (x) and along (y).
    #[must_use]
    pub fn size(&self) -> [f64; 2] {
        [
            self.width as f64 * self.cell,
            self.height as f64 * self.cell,
        ]
    }

    /// Its middle (x, y), m.
    #[must_use]
    pub fn centre(&self) -> [f64; 2] {
        let [w, h] = self.size();
        [self.corner[0] + w / 2.0, self.corner[1] + h / 2.0]
    }

    /// The grass's height at a point of the map (m), or `None` where none grows.
    #[must_use]
    pub fn height_at(&self, x: f64, y: f64) -> Option<f32> {
        let col = ((x - self.corner[0]) / self.cell).floor();
        let row = ((y - self.corner[1]) / self.cell).floor();
        if col < 0.0 || row < 0.0 {
            return None;
        }
        let (col, row) = (col as usize, row as usize);
        if col >= self.width || row >= self.height {
            return None;
        }
        let z = self.tops[row * self.width + col];
        (!z.is_nan()).then_some(z)
    }

    /// How much of the grid grows grass, 0 to 1.
    #[must_use]
    pub fn share(&self) -> f64 {
        let n = self.tops.iter().filter(|z| !z.is_nan()).count();
        n as f64 / self.tops.len().max(1) as f64
    }
}

/// Up or down: a ground, a top or a roof, not a wall.
fn faces_up(c: &[[f64; 3]; 3]) -> bool {
    let u = sub(c[1], c[0]);
    let v = sub(c[2], c[0]);
    let n = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
    len > 0.0 && n[2].abs() / len > 0.3
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// The box round some triangles: west, south, east, north.
fn bounds<'a>(facets: impl Iterator<Item = &'a Facet>) -> Option<[f64; 4]> {
    facets
        .flat_map(|f| f.corners)
        .fold(None, |b: Option<[f64; 4]>, p| {
            Some(match b {
                None => [p[0], p[1], p[0], p[1]],
                Some([w, s, e, n]) => [w.min(p[0]), s.min(p[1]), e.max(p[0]), n.max(p[1])],
            })
        })
}

/// Every cell whose middle a triangle covers, seen from above, with the triangle's height
/// there.
fn raster(
    f: &Facet,
    west: f64,
    south: f64,
    cell: f64,
    width: usize,
    height: usize,
    mut put: impl FnMut(usize, f64),
) {
    let [a, b, c] = f.corners;
    let det = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1]);
    if det.abs() < 1e-12 {
        return;
    }
    let range = |lo: f64, hi: f64, origin: f64, n: usize| {
        let first = ((lo - origin) / cell - 0.5).ceil().max(0.0) as usize;
        let last = ((hi - origin) / cell - 0.5).floor();
        let last = if last < 0.0 {
            None
        } else {
            Some((last as usize).min(n - 1))
        };
        last.filter(|&l| l >= first).map(|l| first..=l)
    };
    let (lo_x, hi_x) = (a[0].min(b[0]).min(c[0]), a[0].max(b[0]).max(c[0]));
    let (lo_y, hi_y) = (a[1].min(b[1]).min(c[1]), a[1].max(b[1]).max(c[1]));
    let (Some(cols), Some(rows)) = (
        range(lo_x, hi_x, west, width),
        range(lo_y, hi_y, south, height),
    ) else {
        return;
    };
    for row in rows {
        let y = south + (row as f64 + 0.5) * cell;
        for col in cols.clone() {
            let x = west + (col as f64 + 0.5) * cell;
            let l1 = ((b[1] - c[1]) * (x - c[0]) + (c[0] - b[0]) * (y - c[1])) / det;
            let l2 = ((c[1] - a[1]) * (x - c[0]) + (a[0] - c[0]) * (y - c[1])) / det;
            let l3 = 1.0 - l1 - l2;
            let eps = -1e-9;
            if l1 >= eps && l2 >= eps && l3 >= eps {
                put(row * width + col, l1 * a[2] + l2 * b[2] + l3 * c[2]);
            }
        }
    }
}

/// A shape's triangles in the map frame. Cylinders and octagons (posts, signs) give none:
/// they stand, they don't cover.
fn triangles(shape: &Shape) -> Result<Vec<[[f64; 3]; 3]>, LawnError> {
    let local: Vec<[[f64; 3]; 3]> = match shape.geometry {
        Geometry::Plane { x, y } => {
            let (hx, hy) = (x / 2.0, y / 2.0);
            let q = [
                [-hx, -hy, 0.0],
                [hx, -hy, 0.0],
                [hx, hy, 0.0],
                [-hx, hy, 0.0],
            ];
            vec![[q[0], q[1], q[2]], [q[0], q[2], q[3]]]
        }
        Geometry::Cuboid { x, y, z } => {
            let (hx, hy, hz) = (x / 2.0, y / 2.0, z / 2.0);
            [hz, -hz]
                .iter()
                .flat_map(|&z| {
                    let q = [[-hx, -hy, z], [hx, -hy, z], [hx, hy, z], [-hx, hy, z]];
                    [[q[0], q[1], q[2]], [q[0], q[2], q[3]]]
                })
                .collect()
        }
        Geometry::Mesh { ref file, scale } => mesh(file, scale)?,
        Geometry::Cylinder { .. } | Geometry::Octagon { .. } => Vec::new(),
    };
    Ok(local
        .into_iter()
        .map(|t| {
            t.map(|p| {
                let w = shape.pose.apply(Vec3::new(p[0], p[1], p[2]));
                [w.x, w.y, w.z]
            })
        })
        .collect())
}

fn mesh(file: &Path, scale: [f64; 3]) -> Result<Vec<[[f64; 3]; 3]>, LawnError> {
    let text = std::fs::read_to_string(file)
        .map_err(|e| LawnError::Mesh(format!("{}: {e}", file.display())))?;
    let soup = TriMesh::from_obj(&text)
        .map_err(|e| LawnError::Mesh(format!("{}: {e}", file.display())))?
        .scaled(scale.map(|s| s as f32));
    Ok(soup
        .positions
        .as_chunks::<3>()
        .0
        .iter()
        .map(|t| t.map(|p| p.map(f64::from)))
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::Pose;
    use crate::world::looks;

    fn shape(name: &str, geometry: Geometry, xyz: [f64; 3], colour: crate::Rgb) -> Shape {
        Shape {
            name: name.to_owned(),
            geometry,
            pose: Pose::from_xyz_rpy(xyz, [0.0; 3]),
            look: Look {
                colour,
                texture: None,
                normal_map: None,
            },
        }
    }

    #[test]
    fn grass_only_when_pretty_is_said() {
        use crate::Graphics;
        assert_eq!(Grass::for_graphics(Some(Graphics::Pretty)), Grass::Full);
        assert_eq!(Grass::for_graphics(None), Grass::Off, "auto");
        assert_eq!(Grass::for_graphics(Some(Graphics::Simple)), Grass::Off);
        assert_eq!("light".parse(), Ok(Grass::Light));
        assert!("lush".parse::<Grass>().is_err());
        assert_eq!(Grass::Full.to_string(), "full");
    }

    #[test]
    fn roles_from_names() {
        let look = |c| Look {
            colour: c,
            texture: Some("grass.png".into()),
            normal_map: None,
        };
        // The campus's meshes: pictures of their own, and still grass.
        assert_eq!(
            Role::of("campus/link/grass", &look(looks::GRASS)),
            Role::Lawn
        );
        assert_eq!(
            Role::of("campus/link/green", &look(looks::GRASS)),
            Role::Lawn
        );
        assert_eq!(Role::of("ground", &look(looks::GRASS)), Role::Lawn);
        assert_eq!(
            Role::of("campus/link/leaves", &look(looks::GRASS)),
            Role::Skip
        );
        for name in [
            "path", "road", "kerb", "lot", "water", "roof", "rail", "tarmac",
        ] {
            assert_eq!(
                Role::of(&format!("campus/{name}"), &look(looks::TARMAC)),
                Role::Cover
            );
        }
        // A green ground's colour isn't enough on a road.
        assert_eq!(Role::of("road/ground", &look(looks::TARMAC)), Role::Cover);
    }

    /// The test world's way: a grass plane, a road on it, a box on the grass.
    #[test]
    fn grass_grows_beside_the_road_not_on_it() {
        let world = SimWorld {
            sky: looks::SKY,
            ambient: 0.4,
            sun: None,
            shapes: vec![
                shape(
                    "ground",
                    Geometry::Plane { x: 400.0, y: 400.0 },
                    [0.0; 3],
                    looks::GRASS,
                ),
                shape(
                    "tarmac",
                    Geometry::Cuboid {
                        x: 40.0,
                        y: 4.0,
                        z: 0.004,
                    },
                    [0.0, 0.0, 0.002],
                    looks::TARMAC,
                ),
                shape(
                    "box",
                    Geometry::Cuboid {
                        x: 1.0,
                        y: 1.0,
                        z: 1.0,
                    },
                    [5.0, 10.0, 0.5],
                    looks::BRICK,
                ),
                shape(
                    "post",
                    Geometry::Cylinder {
                        radius: 0.05,
                        length: 2.0,
                    },
                    [0.0, -5.0, 1.0],
                    looks::POST,
                ),
            ],
            car: Vec::new(),
        };
        let lawn = Lawn::of(&world).unwrap().unwrap();
        // The road's box and 60 m round it, not the whole 400 m plane.
        let [w, h] = lawn.size();
        assert!(
            (w - 160.0).abs() <= CELL && (h - 132.5).abs() <= CELL,
            "{w} x {h}"
        );
        assert_eq!(lawn.cell, CELL);
        assert_eq!(lawn.height_at(0.0, 0.0), None, "on the road");
        assert_eq!(lawn.height_at(5.0, 10.0), None, "under the box");
        assert_eq!(lawn.height_at(0.0, 5.0), Some(0.0), "beside the road");
        assert_eq!(lawn.height_at(0.0, -5.0), Some(0.0), "round a post");
        assert_eq!(lawn.height_at(500.0, 0.0), None, "past its edge");
        assert!(lawn.share() > 0.95);
        // The same lawn every time.
        assert!(Lawn::of(&world).unwrap() == Some(lawn));
    }

    /// The campus's way: raised grass with a path laid on it, a tree's crown over it.
    #[test]
    fn a_path_on_the_grass_covers_it_a_crown_does_not() {
        let world = SimWorld {
            sky: looks::SKY,
            ambient: 0.4,
            sun: None,
            shapes: vec![
                shape(
                    "campus/grass",
                    Geometry::Plane { x: 50.0, y: 50.0 },
                    [0.0, 0.0, 0.15],
                    looks::GRASS,
                ),
                shape(
                    "campus/path",
                    Geometry::Plane { x: 50.0, y: 2.0 },
                    [0.0, 0.0, 0.154],
                    looks::CONCRETE,
                ),
                shape(
                    "campus/leaves",
                    Geometry::Cuboid {
                        x: 6.0,
                        y: 6.0,
                        z: 4.0,
                    },
                    [10.0, 10.0, 5.0],
                    looks::GRASS,
                ),
            ],
            car: Vec::new(),
        };
        let lawn = Lawn::of(&world).unwrap().unwrap();
        assert_eq!(lawn.height_at(0.0, 0.0), None, "the path");
        assert_eq!(lawn.height_at(0.0, 5.0), Some(0.15));
        assert_eq!(lawn.height_at(10.0, 10.0), Some(0.15), "under the tree");
    }

    #[test]
    fn no_grass_no_lawn() {
        let world = SimWorld {
            sky: looks::SKY,
            ambient: 0.4,
            sun: None,
            shapes: vec![shape(
                "tarmac",
                Geometry::Plane { x: 10.0, y: 10.0 },
                [0.0; 3],
                looks::TARMAC,
            )],
            car: Vec::new(),
        };
        assert_eq!(Lawn::of(&world).unwrap(), None);
    }

    /// Grass alone: a square round its middle.
    #[test]
    fn grass_alone_is_a_square() {
        let world = SimWorld {
            sky: looks::SKY,
            ambient: 0.4,
            sun: None,
            shapes: vec![shape(
                "ground",
                Geometry::Plane {
                    x: 1000.0,
                    y: 1000.0,
                },
                [0.0; 3],
                looks::GRASS,
            )],
            car: Vec::new(),
        };
        let lawn = Lawn::of(&world).unwrap().unwrap();
        assert_eq!(lawn.size(), [ALONE, ALONE]);
        assert_eq!(lawn.centre(), [0.0, 0.0]);
    }
}
