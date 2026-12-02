//! Ben's layout, in egui. Left: the scene, over the console. Right: the debug view of what the
//! lidar sees from the car with NDT's state, the one map you click on, keys and algorithms.

use std::time::Instant;

use bevy::prelude::*;
use bevy_egui::{egui, EguiContexts, EguiTextureHandle};
use debug_core::{
    config::DebugConfig,
    cubes::{Band, CubeScan, Metres},
    flat::{ground_the_flat, FlatRule},
    ndt::{MapCells, NdtStatus},
    orbit::Orbit,
    state::{DebugState, Localizer, Update as DebugUpdate},
    swap::Tracker,
};
use hud_core::{
    ahead::{self, Ahead, PlanSource, Summary, Tone},
    gate::Light,
    origin::Origins,
    things::Thing,
    vehicle::VehicleStatus,
};
use map_core::{
    geom::{Point, Pose},
    grid::{Grid, Palette},
    view::{Mode as MapMode, ScreenPoint, Viewport as MapViewport},
};

use nav_core::{
    body::{self, Body},
    marker::{Frame, Outline},
    scale::{self, ScaleBar},
    trail::Trail,
    zone::StopZone,
};

use crate::{
    car_frames::{self, Agreement, CarFrames},
    chunks,
    diagnostics::{DiagLevel, Diagnostics},
    events::{self, Channel, Events},
    feed::{self, Heard, Level, Update},
    map_nav::{Gesture, MapNav},
    pages::{self, Light as RowLight, Page},
    plots::{self, Plot, Plots},
    radar, set_viewport, CubesCamera, PictureImage, Source,
};

/// Height of the status strip, in points.
const STRIP: f32 = 48.0;
/// The share of the window's width the left column takes.
const LEFT_SHARE: f32 = 0.58;
/// The share of the left column's height the scene takes.
const SCENE_SHARE: f32 = 0.68;
/// The right column, top to bottom: the cubes, then the map; the rest is keys.
const CUBES_SHARE: f32 = 0.34;
const MAP_SHARE: f32 = 0.44;
/// The same while a page (SENSORS, WHERE AM I...) shows: the rest, a third, is the page.
const PAGE_CUBES_SHARE: f32 = 0.32;
const PAGE_MAP_SHARE: f32 = 0.34;
/// A page row's name column, points.
const PAGE_NAME_WIDTH: f32 = 120.0;
/// The driver's view at rest: a little down, as the lidar's eyes are level with a wall's top.
const LOOK_DOWN: [f32; 2] = [0.0, -0.18];
/// The view from the car, top to bottom, radians: wide, as Ben preferred. The wheel zooms.
pub const DRIVER_FOV: f32 = 1.15;
/// Cubes lower than this are the ground's waves, kerbs and grass: not compared with NDT's map.
pub const WAVES_TOP: f32 = 0.45;
/// NDT's picture on the flat map: metres per pixel, and the most pixels a side.
const FOOTPRINT_CELL: f32 = 0.5;
const MAX_FOOTPRINT: usize = 4096;
/// Log lines kept for the console.
const CONSOLE_LINES: usize = 500;
/// The most cubes drawn on the map. A real scan has about 2,000; beyond that it's a blur.
const MAX_MAP_CUBES: usize = 4_000;
/// A wall's colour, on the map and the costmap alike: when they differed, a wall flashed each
/// time Nav2 cleared or sent its costmap again (Ben, 5 Nov).
const WALL: [u8; 3] = [172, 150, 180];
/// The map's colours: a dark floor and walls, with unknown nearly black.
const MAP_COLOURS: Palette = Palette {
    free: [32, 32, 36, 255],
    occupied: [WALL[0], WALL[1], WALL[2], 255],
    unknown: [12, 12, 14, 255],
};
/// The costmap's: the wall's colour, fading out as the danger falls.
const COST_COLOURS: Palette = Palette {
    free: [WALL[0], WALL[1], WALL[2], 0],
    occupied: [WALL[0], WALL[1], WALL[2], 255],
    unknown: [0, 0, 0, 0],
};

/// The cubes view's colours (Ben, 5 Nov): one set of cells, going dark to light purple.
pub const NDT_DARK_RGB: [u8; 3] = [54, 36, 92];
pub const NDT_LIT_RGB: [u8; 3] = [216, 160, 255];
pub const NEW_CUBE_RGB: [u8; 3] = [255, 158, 40];

/// The cubes' height bands, as the debug HUD's legend says them.
pub const BAND_RGB: [[u8; 3]; 6] = [
    [58, 66, 78],
    [34, 96, 128],
    [42, 136, 158],
    [62, 178, 188],
    [116, 212, 212],
    [204, 244, 240],
];
const BAND_LEGEND: [([u8; 3], &str); 6] = [
    (BAND_RGB[0], "ground"),
    (BAND_RGB[1], "< 0.75 m"),
    (BAND_RGB[2], "< 1.25 m"),
    (BAND_RGB[3], "< 1.75 m"),
    (BAND_RGB[4], "< 2.5 m"),
    (BAND_RGB[5], "higher"),
];

/// One painted line of the lane map, on the map.
#[derive(Clone, Debug, PartialEq)]
pub struct LaneLine {
    pub points: Vec<Point>,
    pub look: LaneLook,
}

/// How a lane map's line is drawn.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LaneLook {
    Solid,
    Dashed,
    Stop,
    Curb,
}

/// What's drawn. The defaults are the quiet view Ben asked for.
#[derive(Clone, Copy, Debug)]
pub struct Layers {
    /// The ground's cubes: the road and the lidar's rings on flat raised ground (key G;
    /// off: Ben, 17 Nov, "lets get rid of the waves the lidar made").
    pub ground: bool,
    /// The lane map's lines on the map (`--lanes`; key L).
    pub lanes: bool,
    pub nav2_cubes: bool,
    pub ndt_cubes: bool,
    pub costmap: bool,
    pub ndt_map: bool,
    pub scan: bool,
    pub plan: bool,
    /// The squiggly line: the trace, the plan ahead, the stop bar and their words (key T).
    pub ahead: bool,
    /// The things near the car, each box in its kind's colour, with its name (key K).
    pub things: bool,
    /// The chunks loaded and their saved maps (`--chunks`; key H), and the route.
    pub chunks: bool,
    /// The car's trail on the map: where it has been (key B).
    pub trail: bool,
    /// The local costmap: the window rolling with the car (key J).
    pub local_costmap: bool,
    /// The safety drawings: the ghost, the barrier's keep-out circle, the stop zone's
    /// box and state (key Z).
    pub safety: bool,
    /// The map's grid of round metres (key Q). The scale bar always shows.
    pub grid: bool,
    /// Where each localizer puts the car: EKF global, truth, AMCL and NDT, each in its
    /// colour, in 3D and on the map (key W, "where am I").
    pub localizers: bool,
    /// AMCL's particles, small orange arrows in 3D (key A, as on the debug screen).
    pub particles: bool,
    /// The radar's points and clusters on the map (key X; on: drawn only while heard).
    pub radar: bool,
}

impl Default for Layers {
    fn default() -> Self {
        Self {
            ground: false,
            lanes: true,
            nav2_cubes: false,
            ndt_cubes: false,
            costmap: true,
            ndt_map: true,
            scan: true,
            plan: true,
            ahead: true,
            things: true,
            chunks: true,
            trail: true,
            local_costmap: true,
            safety: true,
            grid: true,
            localizers: true,
            particles: false,
            radar: true,
        }
    }
}

/// Where a click on the map has got to.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub enum Goal {
    #[default]
    None,
    /// Clicked, waiting for DRIVE HERE.
    Picked(Point),
    /// DRIVE HERE pressed, waiting for CONFIRM.
    Armed(Point),
    /// Confirmed: pretend the navigator is driving there.
    Driving(Point),
}

impl Goal {
    fn point(self) -> Option<Point> {
        match self {
            Self::None => None,
            Self::Picked(p) | Self::Armed(p) | Self::Driving(p) => Some(p),
        }
    }
}

/// The corner's tabs: the world view's four pages (wrap-up step 4), what Foxglove's
/// layouts showed (28 Nov: plots, events, diagnostics), then the keys and the algorithms.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Tab {
    Page(Page),
    /// Speed and steering over the last 20 s (`plots`).
    Plots,
    /// Each change of a safety or driving state, newest first (`events`).
    Events,
    /// Every `/diagnostics` status (`diagnostics`).
    Diagnostics,
    /// The car's body and every sensor frame from `/tf_static`, against `vehicle.yaml`
    /// (`car`): what `pixi run view`'s RViz showed.
    Car,
    #[default]
    Keys,
    Algorithms,
}

impl Tab {
    /// From `--page`'s word: a page's (sensors, where, sees, plan), or plots, events,
    /// diagnostics.
    pub fn from_word(word: &str) -> Option<Self> {
        match word {
            "plots" => Some(Self::Plots),
            "events" => Some(Self::Events),
            "diagnostics" => Some(Self::Diagnostics),
            "car" => Some(Self::Car),
            _ => Page::from_word(word).map(Self::Page),
        }
    }

    /// Whether it needs the bigger corner: everything but the keys and the algorithms.
    fn is_tall(self) -> bool {
        !matches!(self, Self::Keys | Self::Algorithms)
    }
}

/// One grid, and its picture once it's been made into a texture.
#[derive(Default)]
struct GridLayer {
    grid: Option<Grid>,
    texture: Option<egui::TextureHandle>,
    fresh: bool,
}

impl GridLayer {
    /// Nav2 sends the whole grid again and again. An unchanged one costs nothing: making a
    /// picture of a campus takes long enough to freeze the window, and makes it flash.
    fn set(&mut self, grid: Grid) {
        if self.grid.as_ref() != Some(&grid) {
            self.grid = Some(grid);
            self.fresh = true;
        }
    }

    /// Paints the grid at its place on the map, making a new texture if it changed.
    fn paint(
        &mut self,
        ui: &egui::Ui,
        name: &str,
        palette: &Palette,
        painter: &egui::Painter,
        to: impl Fn(Point) -> egui::Pos2,
    ) {
        let Some(grid) = &self.grid else { return };
        if self.fresh || self.texture.is_none() {
            let image = egui::ColorImage::from_rgba_unmultiplied(
                [grid.info.width as usize, grid.info.height as usize],
                &grid.to_rgba(palette),
            );
            // The same texture, new contents: a new one would be blank for a frame.
            match &mut self.texture {
                Some(texture) => texture.set(image, egui::TextureOptions::NEAREST),
                None => {
                    self.texture = Some(ui.ctx().load_texture(
                        name,
                        image,
                        egui::TextureOptions::NEAREST,
                    ));
                }
            }
            self.fresh = false;
        }
        if let Some(texture) = &self.texture {
            let bounds = grid.info.bounds();
            let top_left = to(Point::new(bounds.min.x, bounds.max.y));
            let bottom_right = to(Point::new(bounds.max.x, bounds.min.y));
            painter.image(
                texture.id(),
                egui::Rect::from_min_max(top_left, bottom_right),
                egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)),
                egui::Color32::WHITE,
            );
        }
    }
}

impl GridLayer {
    /// Paints a grid that is turned or in another frame: its picture on the four corners
    /// `place` gives for the grid's own corners (`nav_core::body::quad`'s order).
    fn paint_turned(
        &mut self,
        ui: &egui::Ui,
        name: &str,
        palette: &Palette,
        painter: &egui::Painter,
        place: impl Fn(Point) -> egui::Pos2,
    ) {
        let Some(grid) = &self.grid else { return };
        if self.fresh || self.texture.is_none() {
            let image = egui::ColorImage::from_rgba_unmultiplied(
                [grid.info.width as usize, grid.info.height as usize],
                &grid.to_rgba(palette),
            );
            match &mut self.texture {
                Some(texture) => texture.set(image, egui::TextureOptions::NEAREST),
                None => {
                    self.texture = Some(ui.ctx().load_texture(
                        name,
                        image,
                        egui::TextureOptions::NEAREST,
                    ));
                }
            }
            self.fresh = false;
        }
        let Some(texture) = &self.texture else { return };
        let info = &grid.info;
        let corners = body::quad(
            info.origin,
            f64::from(info.width) * info.resolution,
            f64::from(info.height) * info.resolution,
        );
        // The picture's top row is the grid's highest: (0, 1) is cell (0, 0)'s corner.
        let uv = [(0.0, 1.0), (1.0, 1.0), (1.0, 0.0), (0.0, 0.0)];
        let mut mesh = egui::Mesh::with_texture(texture.id());
        for (corner, (u, v)) in corners.into_iter().zip(uv) {
            mesh.vertices.push(egui::epaint::Vertex {
                pos: place(corner),
                uv: egui::pos2(u, v),
                color: egui::Color32::WHITE,
            });
        }
        mesh.indices.extend([0, 1, 2, 0, 2, 3]);
        painter.add(egui::Shape::mesh(mesh));
    }
}

/// Everything the feed has said.
#[derive(Default)]
pub struct WorldNews {
    pub cubes: CubeScan,
    pub road: CubeScan,
    pub car_odom: Pose,
    pub car_map: Pose,
    ndt_index: Option<feed::MapIndex>,
    ndt_picture: Option<egui::TextureHandle>,
    pub ndt: Option<MapCells>,
    /// How the newest cubes sit on NDT's map.
    pub map_match: feed::MapMatch,
    ndt_status: Option<NdtStatus>,
    ndt_pose: Option<Pose>,
    pub picture_size: Option<[u32; 2]>,
    /// The picture's rate and the car's last move, for the scene's title (29 Nov).
    pub scene: crate::scene::SceneWatch,
    pub plan: Vec<Point>,
    /// The road ahead, on the map (drawn with the plan, key P).
    pub road_ahead: feed::RoadAhead,
    /// The lane map's painted lines (`--lanes`, a Lanelet2 .osm), drawn with the road.
    pub lanes: Vec<LaneLine>,
    /// The map's chunks (`--chunks`, a folder with chunks.yaml): those loaded for the car
    /// and its route (`chunks::loaded`, as the planner and NDT load them, TODO 175), each
    /// with its saved map (key H).
    pub chunks: Option<map_chunks::Grid>,
    /// The folder `--chunks` named: the saved maps are read from it as chunks load.
    pub chunk_folder: Option<std::path::PathBuf>,
    saved_maps: chunks::SavedMaps,
    saved_pictures:
        std::collections::BTreeMap<(map_chunks::ChunkKey, map_chunks::Detail), egui::TextureHandle>,
    /// The street route (`/drivers/nav/route/path`, map): the zoomed-out level's line.
    pub route: Vec<Point>,
    /// The squiggly line, in base_link, and when its trace and numbers were last heard.
    pub ahead: Ahead,
    trace_heard: Option<Instant>,
    /// The things near the car (odom), named by the camera, and when they were last heard.
    things: Vec<Thing>,
    things_heard: Option<Instant>,
    /// When the newest plan came: a navigator replans while it drives a goal.
    plan_heard: Option<Instant>,
    summary_heard: Option<Instant>,
    map: GridLayer,
    costmap: GridLayer,
    /// The local costmap, in odom: turned onto the map with the car's two poses.
    local_costmap: GridLayer,
    /// Where the car has been, on the map.
    pub trail: Trail,
    /// The ghost and the barrier's keep-out circle, as lines on the ground.
    pub ghost: Option<Outline>,
    pub keep_out: Option<Outline>,
    /// The stop zone's box and what it does.
    pub zone: StopZone,
    /// The car's body (`vehicle.yaml`), for its outline on the map.
    pub body: Option<Body>,
    origins: Origins,
    vehicle: Option<VehicleStatus>,
    gate: Heard,
    watchdog: Heard,
    /// Who is driving (the command mux's state).
    driving: Heard,
    console: Vec<(Level, String)>,
    /// What the debug screen keeps (debug-core's own state): the world view's pages and
    /// the other localizers (wrap-up step 4).
    pub debug: DebugNews,
    /// The PLOTS tab's lines: speed and steering, the last 20 s.
    pub plots: Plots,
    /// The EVENTS tab: each change of a safety or driving state.
    pub events: Events,
    /// The DIAGNOSTICS tab: every `/diagnostics` status, newest of each.
    pub diagnostics: Diagnostics,
    /// The radar's points and clusters (base_link), and when each was last heard.
    radar_points: Vec<(f64, f64)>,
    radar_points_heard: Option<Instant>,
    radar_clusters: Vec<radar::Cluster>,
    radar_clusters_heard: Option<Instant>,
    /// The CAR tab: every frame `/tf_static` joins to base_link.
    pub car_frames: CarFrames,
    /// `vehicle.yaml`'s sensor mounts, to check `/tf_static` against.
    pub file_mounts: Vec<car_frames::Mount>,
}

/// debug-core's [`DebugState`], with the debug screen's built-in settings.
pub struct DebugNews(pub DebugState);

impl Default for DebugNews {
    fn default() -> Self {
        Self(DebugState::new(&DebugConfig::default()))
    }
}

/// A pose for the debug state, from a topic whose frame the window has already checked.
fn estimate(who: Localizer, pose: Pose) -> DebugUpdate {
    DebugUpdate::Pose {
        who,
        pose,
        frame: String::new(),
        speed: None,
    }
}

impl WorldNews {
    /// The line the coarse chunks follow: the street route if there is one, else the plan.
    pub fn chunk_route(&self) -> &[Point] {
        if self.route.len() >= 2 {
            &self.route
        } else {
            &self.plan
        }
    }

    /// A line for the console, from the window itself.
    pub fn note(&mut self, line: String) {
        self.push_line(Level::Info, line);
    }

    fn push_line(&mut self, level: Level, line: String) {
        self.console.push((level, line));
        if self.console.len() > CONSOLE_LINES {
            let extra = self.console.len() - CONSOLE_LINES;
            self.console.drain(..extra);
        }
    }

    /// Moves the newest cubes onto the map and sees which NDT cells they light.
    fn match_cubes(&mut self) {
        let Some(cells) = &self.ndt else { return };
        // The cubes are in odom; the car's two newest poses say where odom is on the map.
        let (car_odom, car_map) = (self.car_odom, self.car_map);
        let cubes: Vec<[f32; 3]> = self
            .cubes
            .cubes
            .iter()
            .map(|c| {
                let p = feed::odom_to_map([c.centre[0], c.centre[1]], car_odom, car_map);
                [p.x as f32, p.y as f32, c.centre[2]]
            })
            .collect();
        let index = self
            .ndt_index
            .get_or_insert_with(|| feed::MapIndex::new(&cells.centres, cells.size));
        self.map_match = index.match_cubes(&cubes, WAVES_TOP);
    }

    /// The voxels node's cubes on flat raised ground (the lidar's rings on the campus's
    /// grass, a kerb up from the road) become ground, against the newest road
    /// (`debug_core::flat`). Each cube's band starts again from its height, so a newer
    /// road can give one back.
    fn ground_the_waves(&mut self) {
        for c in &mut self.cubes.cubes {
            c.band = Band::of(Metres(f64::from(c.centre[2])), Metres(0.0));
        }
        ground_the_flat(&mut self.cubes.cubes, &self.road.cubes, FlatRule::default());
    }

    /// One piece of news. The picture isn't here: it goes straight into its image.
    pub fn apply(&mut self, update: Update, now: Instant) {
        self.mirror(&update, now);
        match update {
            Update::Cubes(scan) => {
                self.cubes = scan;
                self.ground_the_waves();
                self.match_cubes();
            }
            Update::Road(mut scan) => {
                // The voxels node's road is ground, however high it sits.
                for c in &mut scan.cubes {
                    c.band = Band::Ground;
                }
                self.road = scan;
                self.ground_the_waves();
            }
            Update::CarInOdom(pose) => self.car_odom = pose,
            Update::CarInMap(pose) => {
                self.car_map = pose;
                self.trail.push(pose.position);
            }
            Update::LocalCostmap(grid) => self.local_costmap.set(grid),
            Update::Ghost(outline) => self.ghost = outline,
            Update::KeepOut(outline) => self.keep_out = outline,
            Update::StopBox(frame, corners) => self.zone.set_box(&frame, &corners, now),
            Update::StopAction(action) => self.zone.set_action(action, now),
            Update::Picture(_) => {}
            Update::Log(level, line) => self.push_line(level, line),
            Update::Ndt(status) => self.ndt_status = Some(status),
            Update::NdtPose(pose) => self.ndt_pose = Some(pose),
            Update::Plan(points) => {
                self.plan = points;
                self.plan_heard = Some(now);
            }
            Update::RoadAhead(road) => self.road_ahead = road,
            Update::Map(grid) => self.map.set(grid),
            Update::Costmap(grid) => self.costmap.set(grid),
            Update::Origin(announcement) => self.origins.apply(announcement),
            Update::Vehicle(status) => {
                let (level, words) = events::estop_words(status.estop_active);
                self.events.observe(Channel::Estop, level, words, now);
                self.vehicle = Some(status);
            }
            Update::Gate(text) => {
                let level = events::output_mux_level(&text);
                self.events.observe(Channel::OutputMux, level, &text, now);
                self.gate.set(text, now);
            }
            Update::Watchdog(text) => self.watchdog.set(text, now),
            Update::Driving(text) => {
                let level = events::command_mux_level(&text);
                self.events.observe(Channel::CommandMux, level, &text, now);
                self.driving.set(text, now);
            }
            Update::Trace(points) => {
                self.ahead.trace = points;
                self.trace_heard = Some(now);
            }
            Update::PlanAhead(points) => self.ahead.plan = points,
            Update::StopPoint(stop) => self.ahead.stop = Some(stop),
            Update::Ahead(summary) => {
                self.ahead.summary = Some(summary);
                self.summary_heard = Some(now);
            }
            Update::Things(things) => {
                self.things = things;
                self.things_heard = Some(now);
            }
            Update::Route(points) => self.route = points,
            Update::Debug(news) => self.debug.0.apply(news, now),
            Update::Sample(signal, value) => self.plots.push(signal, now, value),
            Update::State(channel, level, words) => {
                self.events.observe(channel, level, &words, now);
            }
            Update::Diagnostics(statuses) => self.diagnostics.apply(statuses, now),
            Update::RadarPoints(points) => {
                self.radar_points = points;
                self.radar_points_heard = Some(now);
            }
            Update::RadarClusters(clusters) => {
                self.radar_clusters = clusters;
                self.radar_clusters_heard = Some(now);
            }
            Update::StaticFrames(transforms) => self.car_frames.apply(&transforms),
        }
    }

    /// The news the debug state needs too: the car's poses, NDT, the car's status, where
    /// the data comes from, and the costmap's cubes. Each topic is read once.
    fn mirror(&mut self, update: &Update, now: Instant) {
        let debug = &mut self.debug.0;
        let news = match update {
            Update::CarInOdom(pose) => estimate(Localizer::Local, *pose),
            Update::CarInMap(pose) => estimate(Localizer::Global, *pose),
            Update::NdtPose(pose) => estimate(Localizer::Ndt, *pose),
            Update::Ndt(status) => DebugUpdate::Ndt(status.clone()),
            Update::Vehicle(status) => DebugUpdate::Vehicle(*status),
            Update::Origin(announcement) => DebugUpdate::Origin(announcement.clone()),
            Update::Cubes(scan) => {
                debug.set_nav2_cubes(scan.clone(), now);
                return;
            }
            _ => return,
        };
        debug.apply(news, now);
    }

    /// The goal someone else sent (sim-check, the tools, RViz, the map window): the end of a
    /// plan heard within [`GOAL_PLAN_FRESH`]. Every navigator, Nav2's or ours, replans while
    /// it drives (every 1 s to a pose, 3 s through poses) and stops when the goal ends.
    pub fn goal_elsewhere(&self, now: Instant) -> Option<Point> {
        let heard = self.plan_heard?;
        (now.saturating_duration_since(heard) <= GOAL_PLAN_FRESH)
            .then(|| self.plan.last().copied())
            .flatten()
    }

    /// The things while they are fresh; none once `things` has been quiet 2 s.
    pub fn things_now(&self, now: Instant) -> &[Thing] {
        match self.things_heard {
            Some(at) if now.saturating_duration_since(at) <= feed::STALE_AFTER => &self.things,
            _ => &[],
        }
    }

    /// The radar's points and clusters (base_link) while each is fresh: none once quiet 2 s.
    pub fn radar_now(&self, now: Instant) -> (&[(f64, f64)], &[radar::Cluster]) {
        let fresh = |at: Option<Instant>| {
            at.is_some_and(|at| now.saturating_duration_since(at) <= feed::STALE_AFTER)
        };
        (
            if fresh(self.radar_points_heard) {
                &self.radar_points
            } else {
                &[]
            },
            if fresh(self.radar_clusters_heard) {
                &self.radar_clusters
            } else {
                &[]
            },
        )
    }

    /// The squiggly line while ego's trace is fresh, with its numbers while they are.
    pub fn ahead_now(&self, now: Instant) -> Option<Ahead> {
        let fresh = |at: Option<Instant>| {
            at.is_some_and(|at| now.saturating_duration_since(at) <= feed::STALE_AFTER)
        };
        if !fresh(self.trace_heard) {
            return None;
        }
        let mut ahead = self.ahead.clone();
        if !fresh(self.summary_heard) {
            ahead.summary = None;
        }
        Some(ahead)
    }
}

/// How long a plan says a goal is still being driven: more than the slowest replan (3 s).
pub const GOAL_PLAN_FRESH: std::time::Duration = std::time::Duration::from_secs(5);

/// The squiggly line's colours: the plan faint, the trace by how well it keeps to the plan.
pub const AHEAD_PLAN_RGB: [u8; 3] = [150, 156, 164];
pub const AHEAD_NO_PLAN_RGB: [u8; 3] = [245, 245, 245];
pub const AHEAD_STOP_RGB: [u8; 3] = [255, 255, 255];

/// The trace's colour: green, amber or red by the gap; white with no plan or no numbers.
pub fn trace_rgb(summary: Option<&Summary>) -> [u8; 3] {
    match summary {
        Some(s) if s.plan != PlanSource::None && s.gap.is_some() => tone_rgb(s.grade.into()),
        _ => AHEAD_NO_PLAN_RGB,
    }
}

/// A word's colour by its meaning (`hud_core::ahead::Tone`).
pub fn tone_rgb(tone: Tone) -> [u8; 3] {
    match tone {
        Tone::Plain => [235, 235, 235],
        Tone::Good => [45, 210, 110],
        Tone::Warn => [240, 190, 70],
        Tone::Bad => [255, 95, 95],
        Tone::Dim => [150, 150, 150],
    }
}

/// Half the car's width, for the stop bar, metres: the scene's car box is 1.2 m wide.
pub const STOP_BAR_HALF: f64 = 0.6;

/// Whose eyes the main view has.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Eyes {
    /// From the car, looking where it drives: what it sees.
    Driver,
    /// Behind the car and above it, through the debug HUD's `Orbit`: the view that's easiest to
    /// read (Ben, 5 Nov), so the one it opens with.
    #[default]
    Orbit,
}

impl Eyes {
    fn label(self) -> &'static str {
        match self {
            Self::Driver => "FROM THE CAR",
            Self::Orbit => "FROM BEHIND",
        }
    }
}

/// All the window's own state.
#[derive(Resource)]
pub struct UiState {
    pub layers: Layers,
    pub orbit: Orbit,
    /// Whose eyes the main view has.
    pub camera: Eyes,
    /// Driver's view: how far the head is turned and tilted, radians.
    pub look: [f32; 2],
    pub driver_fov: f32,
    /// Where the lidar sits on the car, in base_link: the driver's eyes.
    pub eyes: [f32; 3],
    pub world: WorldNews,
    /// The map panel's view: following the car, the whole map, or free (`map_nav`).
    pub map: MapNav,
    /// Only the status strip and the map panel: the navigation view (`pixi run nav-view`).
    pub map_only: bool,
    /// F was pressed: the map panel follows the car, or shows the whole map, next frame.
    map_follow_key: bool,
    goal: Goal,
    /// The corner's tab: a page, the keys or the algorithms (`--page` starts on a page).
    pub tab: Tab,
    console_floor: Level,
    styled: bool,
    picks: [usize; ALGORITHMS.len()],
}

impl Default for UiState {
    fn default() -> Self {
        Self {
            layers: Layers::default(),
            orbit: Orbit::default(),
            camera: Eyes::default(),
            look: LOOK_DOWN,
            driver_fov: DRIVER_FOV,
            eyes: [0.0, 0.0, 1.5],
            world: WorldNews::default(),
            map: MapNav::default(),
            map_only: false,
            map_follow_key: false,
            goal: Goal::default(),
            tab: Tab::default(),
            console_floor: Level::Info,
            styled: false,
            picks: [0; ALGORITHMS.len()],
        }
    }
}

/// The swap list's rows: today's real choices (`docs/designs/2026-11-04_one-car.md`).
const ALGORITHMS: [(&str, &[&str]); 5] = [
    (
        "Planner",
        &[
            "lattice",
            "hybrid",
            "smac2d",
            "navfn",
            "theta*",
            "diffusion",
        ],
    ),
    ("Follower", &["mppi", "rpp", "mpc", "mpc_full"]),
    (
        "Where am I",
        &["ekf", "ndt", "amcl", "both", "ndt_ekf", "kiss_ekf", "kiss"],
    ),
    ("Obstacles", &["flat scan", "cubes"]),
    ("Speed loop", &["open", "pi", "smooth", "lqi"]),
];

/// The whole window, once a frame.
pub fn draw(
    mut contexts: EguiContexts,
    mut source: ResMut<Source>,
    picture: Res<PictureImage>,
    mut state: ResMut<UiState>,
    window: Single<&Window>,
    mut camera: Single<(&mut Camera, &GlobalTransform), With<CubesCamera>>,
) -> Result {
    let picture_id = contexts.add_image(EguiTextureHandle::Weak(picture.0.id()));
    let ctx = contexts.ctx_mut()?.clone();
    let state = &mut *state;

    if !state.styled {
        apply_style(&ctx);
        state.styled = true;
    }
    read_keys(&ctx, state);

    let whole = ctx.viewport_rect();
    let body = egui::Rect::from_min_max(whole.min + egui::vec2(0.0, STRIP), whole.max);
    let left_width = body.width() * LEFT_SHARE;
    let left = egui::Rect::from_min_size(body.min, egui::vec2(left_width, body.height()));
    let right = egui::Rect::from_min_max(egui::pos2(left.right(), body.top()), body.max);

    let picture_rect = egui::Rect::from_min_size(
        left.min,
        egui::vec2(left.width(), left.height() * SCENE_SHARE),
    );
    let console_rect = egui::Rect::from_min_max(picture_rect.left_bottom(), left.max);
    // A page has more rows than the keys: the corner grows into the map's room.
    let (cubes_share, map_share) = if state.tab.is_tall() {
        (PAGE_CUBES_SHARE, PAGE_MAP_SHARE)
    } else {
        (CUBES_SHARE, MAP_SHARE)
    };
    let cubes_rect = egui::Rect::from_min_size(
        right.min,
        egui::vec2(right.width(), right.height() * cubes_share),
    );
    let map_rect = egui::Rect::from_min_size(
        cubes_rect.left_bottom(),
        egui::vec2(right.width(), right.height() * map_share),
    );
    let corner_rect = egui::Rect::from_min_max(map_rect.left_bottom(), right.max);

    let mut root = egui::Ui::new(
        ctx.clone(),
        "window".into(),
        egui::UiBuilder::new()
            .layer_id(egui::LayerId::background())
            .max_rect(whole),
    );

    let strip_rect = egui::Rect::from_min_size(whole.min, egui::vec2(whole.width(), STRIP));
    let feed = source.0.as_mut();
    panel(&mut root, strip_rect, |ui| status_strip(ui, state, feed));
    if state.map_only {
        // The navigation view: the same strip and the same map panel, alone.
        camera.0.is_active = false;
        panel(&mut root, body, |ui| map_panel(ui, state, feed));
        return Ok(());
    }
    panel(&mut root, picture_rect, |ui| {
        let words = state.world.scene.words(Instant::now());
        picture_panel(ui, picture_id, state.world.picture_size, &words);
    });
    panel(&mut root, console_rect, |ui| console_panel(ui, state));
    cubes_panel(&mut root, cubes_rect, state);
    ndt_line(&root, cubes_rect, &state.world, state.layers.ndt_cubes);
    if state.layers.things {
        let (eyes, at) = (&*camera.0, camera.1);
        thing_names(&root, cubes_rect, &state.world, |p| {
            eyes.world_to_viewport(at, p).ok()
        });
    }
    if state.layers.ahead {
        let now = Instant::now();
        ahead_words(&root, cubes_rect, &state.world, now);
        ahead_inset(&root, cubes_rect, &state.world, now);
    }
    panel(&mut root, map_rect, |ui| map_panel(ui, state, feed));
    panel(&mut root, corner_rect, |ui| corner_panel(ui, state, feed));

    let scale = window.scale_factor();
    let inner = cubes_rect.shrink(1.0);
    set_viewport(
        &mut camera.0,
        UVec2::new((inner.left() * scale) as u32, (inner.top() * scale) as u32),
        UVec2::new(
            (inner.width() * scale) as u32,
            (inner.height() * scale) as u32,
        ),
    );
    Ok(())
}

fn apply_style(ctx: &egui::Context) {
    ctx.set_visuals(egui::Visuals::dark());
    ctx.all_styles_mut(|style| {
        // Big, plain words: the docs' rule for a dyslexic reader holds on screens too.
        for (text, size) in [
            (egui::TextStyle::Body, 16.0),
            (egui::TextStyle::Button, 16.0),
            (egui::TextStyle::Monospace, 14.0),
            (egui::TextStyle::Heading, 19.0),
            (egui::TextStyle::Small, 13.0),
        ] {
            if let Some(font) = style.text_styles.get_mut(&text) {
                font.size = size;
            }
        }
    });
}

fn read_keys(ctx: &egui::Context, state: &mut UiState) {
    if ctx.egui_wants_keyboard_input() {
        return;
    }
    ctx.input(|input| {
        let layers = &mut state.layers;
        for (key, layer) in [
            (egui::Key::G, &mut layers.ground),
            (egui::Key::L, &mut layers.lanes),
            (egui::Key::V, &mut layers.nav2_cubes),
            (egui::Key::N, &mut layers.ndt_cubes),
            (egui::Key::O, &mut layers.costmap),
            (egui::Key::M, &mut layers.ndt_map),
            (egui::Key::S, &mut layers.scan),
            (egui::Key::P, &mut layers.plan),
            (egui::Key::T, &mut layers.ahead),
            (egui::Key::K, &mut layers.things),
            (egui::Key::H, &mut layers.chunks),
            (egui::Key::B, &mut layers.trail),
            (egui::Key::J, &mut layers.local_costmap),
            (egui::Key::Z, &mut layers.safety),
            (egui::Key::Q, &mut layers.grid),
            (egui::Key::W, &mut layers.localizers),
            (egui::Key::A, &mut layers.particles),
            (egui::Key::X, &mut layers.radar),
        ] {
            if input.key_pressed(key) {
                *layer = !*layer;
            }
        }
        if input.key_pressed(egui::Key::C) {
            state.camera = match state.camera {
                Eyes::Driver => Eyes::Orbit,
                Eyes::Orbit => Eyes::Driver,
            };
        }
        if input.key_pressed(egui::Key::F) {
            state.map_follow_key = true;
        }
        if input.key_pressed(egui::Key::R) {
            state.orbit.reset();
            state.look = LOOK_DOWN;
            state.driver_fov = DRIVER_FOV;
        }
    });
}

/// A panel: its own rectangle, a dark background and a thin edge.
fn panel(root: &mut egui::Ui, rect: egui::Rect, add: impl FnOnce(&mut egui::Ui)) {
    root.painter()
        .rect_filled(rect, 0.0, egui::Color32::from_gray(14));
    root.painter().rect_stroke(
        rect,
        0.0,
        egui::Stroke::new(1.0, egui::Color32::from_gray(50)),
        egui::StrokeKind::Inside,
    );
    let mut ui = root.new_child(egui::UiBuilder::new().max_rect(rect.shrink(8.0)));
    ui.set_clip_rect(rect);
    add(&mut ui);
}

fn status_strip(ui: &mut egui::Ui, state: &mut UiState, feed: &mut dyn feed::Feed) {
    let world = &mut state.world;
    let estop_on = world.vehicle.is_some_and(|v| v.estop_active);
    let verdict = feed::verdict(estop_on, &world.gate, &world.watchdog, Instant::now());
    let allowed = feed::command_allowed(feed.may_command(), &world.origins);
    let mut press = false;
    ui.horizontal_centered(|ui| {
        if let Some(banner) = world.origins.banner() {
            pill(
                ui,
                &banner,
                egui::Color32::from_rgb(255, 140, 30),
                egui::Color32::BLACK,
            );
        }
        let light = match verdict.light {
            Light::Go => egui::Color32::from_rgb(45, 210, 110),
            Light::Wait => egui::Color32::from_rgb(240, 190, 70),
            Light::Stop => egui::Color32::from_rgb(235, 70, 70),
            Light::Unknown => egui::Color32::from_gray(150),
        };
        pill(ui, verdict.headline, light, egui::Color32::BLACK);
        ui.label(&verdict.reason);
        ui.label(egui::RichText::new(verdict.hint).color(egui::Color32::from_gray(150)));
        ui.separator();
        // Who is driving, as the map window's debug page says (TODO 247).
        match world.driving.fresh(Instant::now()) {
            Some(who) => ui.label(egui::RichText::new(format!("DRIVING: {who}")).strong()),
            None => {
                ui.label(egui::RichText::new("DRIVING: ?").color(egui::Color32::from_gray(150)))
            }
        };
        ui.separator();
        ui.label(if estop_on { "e-stop ON" } else { "e-stop off" });
        ui.separator();
        ui.label(feed.label());
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let stop = egui::Button::new(
                egui::RichText::new("  E-STOP  ")
                    .strong()
                    .color(egui::Color32::WHITE),
            )
            .fill(egui::Color32::from_rgb(210, 30, 40));
            // It only ever sets the e-stop: clearing is pixi run clear estop.
            let response = ui.add_enabled(allowed.is_ok(), stop);
            press = response.clicked();
            if let Err(why) = &allowed {
                response.on_disabled_hover_text(why);
            }
        });
    });
    if press {
        if let Err(why) = feed.press_estop() {
            world.push_line(Level::Error, format!("e-stop not sent: {why}"));
        }
    }
}

fn pill(ui: &mut egui::Ui, words: &str, fill: egui::Color32, text: egui::Color32) {
    egui::Frame::new()
        .fill(fill)
        .corner_radius(4.0)
        .inner_margin(egui::vec2(10.0, 4.0))
        .show(ui, |ui| {
            ui.label(egui::RichText::new(words).strong().color(text));
        });
}

fn title(ui: &mut egui::Ui, words: &str) {
    ui.label(
        egui::RichText::new(words)
            .strong()
            .color(egui::Color32::from_gray(190)),
    );
}

fn picture_panel(
    ui: &mut egui::Ui,
    picture_id: egui::TextureId,
    size: Option<[u32; 2]>,
    (words, fresh): &(String, crate::scene::Freshness),
) {
    ui.horizontal(|ui| {
        title(ui, "THE SCENE");
        let colour = match fresh {
            crate::scene::Freshness::Live => egui::Color32::from_gray(150),
            _ => egui::Color32::from_rgb(235, 90, 70),
        };
        ui.label(egui::RichText::new(words).color(colour));
    });
    let Some([width, height]) = size else {
        ui.centered_and_justified(|ui| {
            ui.label("no picture yet: is the chase camera on? (chase_camera:=true)");
        });
        return;
    };
    let room = ui.available_size();
    let aspect = width as f32 / height.max(1) as f32;
    let size = if room.x / room.y > aspect {
        egui::vec2(room.y * aspect, room.y)
    } else {
        egui::vec2(room.x, room.x / aspect)
    };
    ui.centered_and_justified(|ui| {
        ui.image(egui::load::SizedTexture::new(picture_id, size));
    });
}

fn console_panel(ui: &mut egui::Ui, state: &mut UiState) {
    ui.horizontal(|ui| {
        title(ui, "CONSOLE");
        ui.selectable_value(&mut state.console_floor, Level::Info, "All");
        ui.selectable_value(&mut state.console_floor, Level::Warn, "Warnings");
        ui.selectable_value(&mut state.console_floor, Level::Error, "Errors");
    });
    egui::ScrollArea::vertical()
        .auto_shrink(false)
        .stick_to_bottom(true)
        .show(ui, |ui| {
            for (level, line) in state
                .world
                .console
                .iter()
                .filter(|(l, _)| *l >= state.console_floor)
            {
                let colour = match level {
                    Level::Info => egui::Color32::from_gray(190),
                    Level::Warn => egui::Color32::from_rgb(240, 190, 70),
                    Level::Error => egui::Color32::from_rgb(255, 95, 95),
                };
                ui.label(egui::RichText::new(line).monospace().color(colour));
            }
        });
}

/// The cubes' panel draws no background: Bevy's 3D camera shows through.
fn cubes_panel(root: &mut egui::Ui, rect: egui::Rect, state: &mut UiState) {
    let response = root.allocate_rect(rect, egui::Sense::click_and_drag());
    let drag = response.drag_delta();
    if response.dragged_by(egui::PointerButton::Primary) {
        match state.camera {
            Eyes::Driver => {
                state.look[0] -= drag.x * 0.005;
                state.look[1] = (state.look[1] - drag.y * 0.005).clamp(-1.2, 1.2);
            }
            Eyes::Orbit => state.orbit.rotate(drag.x * 0.01, drag.y * 0.01),
        }
    }
    if state.camera == Eyes::Orbit && response.dragged_by(egui::PointerButton::Secondary) {
        state.orbit.pan(drag.x * 0.05, drag.y * 0.05);
    }
    if response.hovered() {
        let scroll = root.input(|input| input.smooth_scroll_delta.y);
        if scroll != 0.0 {
            let by = (1.0 - scroll * 0.002).clamp(0.5, 1.5);
            match state.camera {
                Eyes::Driver => state.driver_fov = (state.driver_fov * by).clamp(0.15, 1.4),
                Eyes::Orbit => state.orbit.zoom(by),
            }
        }
    }
    root.painter().rect_stroke(
        rect,
        0.0,
        egui::Stroke::new(1.0, egui::Color32::from_gray(50)),
        egui::StrokeKind::Inside,
    );
    root.painter().text(
        rect.left_top() + egui::vec2(8.0, 6.0),
        egui::Align2::LEFT_TOP,
        format!("WHAT THE LIDAR SEES   {}", state.camera.label()),
        egui::FontId::proportional(16.0),
        egui::Color32::from_gray(210),
    );
}

/// NDT's footprint: (west, south, east, north), metres.
fn footprint_bounds(points: &[[f32; 2]]) -> [f32; 4] {
    points.iter().fold(
        [f32::MAX, f32::MAX, f32::MIN, f32::MIN],
        |[w, s, e, n], [x, y]| [w.min(*x), s.min(*y), e.max(*x), n.max(*y)],
    )
}

/// NDT's footprint as a picture, made once: drawing a campus's dots every frame cost more than
/// the rest of the map together.
fn footprint_image(points: &[[f32; 2]]) -> egui::ColorImage {
    let [west, south, east, north] = footprint_bounds(points);
    let size = |span: f32| ((span / FOOTPRINT_CELL).ceil() as usize + 1).clamp(1, MAX_FOOTPRINT);
    let (width, height) = (size(east - west), size(north - south));
    let mut image = egui::ColorImage::new(
        [width, height],
        vec![egui::Color32::TRANSPARENT; width * height],
    );
    let dot = egui::Color32::from_rgb(205, 165, 245);
    for [x, y] in points {
        let col = (((x - west) / (east - west).max(1.0)) * (width - 1) as f32) as usize;
        let row = (((north - y) / (north - south).max(1.0)) * (height - 1) as f32) as usize;
        image.pixels[row * width + col] = dot;
    }
    image
}

/// What the colours mean, so nobody has to guess.
fn legend(root: &egui::Ui, rect: egui::Rect, world: &WorldNews, ndt_cubes: bool) {
    let rows: &[([u8; 3], &str)] = if ndt_cubes && world.ndt.is_some() {
        &[
            (NDT_DARK_RGB, "NDT's map"),
            (NDT_LIT_RGB, "lidar sees it too"),
            (NEW_CUBE_RGB, "lidar only: not on the map"),
        ]
    } else {
        &BAND_LEGEND
    };
    let mut x = rect.left() + 8.0;
    let y = rect.top() + 50.0;
    for ([r, g, b], words) in rows {
        let square = egui::Rect::from_min_size(egui::pos2(x, y + 2.0), egui::vec2(12.0, 12.0));
        root.painter()
            .rect_filled(square, 2.0, egui::Color32::from_rgb(*r, *g, *b));
        let end = root.painter().text(
            egui::pos2(x + 17.0, y),
            egui::Align2::LEFT_TOP,
            *words,
            egui::FontId::proportional(14.0),
            egui::Color32::from_gray(200),
        );
        x = end.right() + 16.0;
    }
}

/// NDT's state over the cubes: is localization holding, and how far from the EKF?
fn ndt_line(root: &egui::Ui, rect: egui::Rect, world: &WorldNews, ndt_cubes: bool) {
    let mut line = feed::ndt_line(world.ndt_status.as_ref(), world.ndt_pose, world.car_map);
    if let Some(share) = world.map_match.share_on_map(world.cubes.cubes.len()) {
        line.words
            .push_str(&format!("   {:.0}% of cubes on the map", share * 100.0));
    }
    let colour = match line.state {
        feed::NdtLight::Good => egui::Color32::from_rgb(45, 210, 110),
        feed::NdtLight::Poor => egui::Color32::from_rgb(240, 190, 70),
        feed::NdtLight::Lost => egui::Color32::from_rgb(255, 95, 95),
        feed::NdtLight::Off => egui::Color32::from_gray(170),
    };
    root.painter().text(
        rect.left_top() + egui::vec2(8.0, 28.0),
        egui::Align2::LEFT_TOP,
        line.words,
        egui::FontId::proportional(16.0),
        colour,
    );
    legend(root, rect, world, ndt_cubes);
    if world.cubes.cubes.is_empty() {
        root.painter().text(
            rect.center(),
            egui::Align2::CENTER_CENTER,
            "no cubes yet: run with screen_cubes:=true or voxels:=true",
            egui::FontId::proportional(16.0),
            egui::Color32::from_gray(170),
        );
    }
}

fn colour([r, g, b]: [u8; 3]) -> egui::Color32 {
    egui::Color32::from_rgb(r, g, b)
}

/// The squiggly line on a flat view: the plan faint and thin, the trace bold in its grade's
/// colour, the stop bar across the way. `place` puts a base_link point on the screen.
fn paint_ahead(
    painter: &egui::Painter,
    squiggle: &Ahead,
    place: impl Fn((f64, f64)) -> egui::Pos2,
) {
    if squiggle.plan.len() >= 2 {
        let line = squiggle.plan.iter().map(|p| place(*p)).collect();
        painter.add(egui::Shape::line(
            line,
            egui::Stroke::new(2.0, colour(AHEAD_PLAN_RGB)),
        ));
    }
    if squiggle.trace.len() >= 2 {
        let line = squiggle.trace.iter().map(|p| place(*p)).collect();
        let rgb = trace_rgb(squiggle.summary.as_ref());
        painter.add(egui::Shape::line(line, egui::Stroke::new(5.0, colour(rgb))));
    }
    if let Some(stop) = squiggle.stop {
        let (sin, cos) = stop.yaw.sin_cos();
        let end = |side: f64| place((stop.x - side * sin, stop.y + side * cos));
        painter.line_segment(
            [end(STOP_BAR_HALF), end(-STOP_BAR_HALF)],
            egui::Stroke::new(4.0, colour(AHEAD_STOP_RGB)),
        );
    }
}

/// The squiggly line's three lines of words, at the scene's bottom left, on a dark band.
fn ahead_words(root: &egui::Ui, rect: egui::Rect, world: &WorldNews, now: Instant) {
    let squiggle = world.ahead_now(now);
    let summary = squiggle.as_ref().and_then(|s| s.summary.as_ref());
    let lines = ahead::lines(summary);
    let source = summary.map_or("", |s| s.plan.label());
    let size = 18.0;
    let gap = 24.0;
    let height = gap * 4.0 + 8.0;
    let band = egui::Rect::from_min_size(
        egui::pos2(rect.left() + 8.0, rect.bottom() - height - 8.0),
        egui::vec2(250.0, height),
    );
    root.painter()
        .rect_filled(band, 4.0, egui::Color32::from_gray(10));
    let mut y = band.top() + 6.0;
    root.painter().text(
        egui::pos2(band.left() + 8.0, y),
        egui::Align2::LEFT_TOP,
        format!("AHEAD (T)   {source}"),
        egui::FontId::proportional(14.0),
        egui::Color32::from_gray(190),
    );
    y += gap;
    for line in lines.iter().filter(|l| !l.text.is_empty()) {
        root.painter().text(
            egui::pos2(band.left() + 8.0, y),
            egui::Align2::LEFT_TOP,
            &line.text,
            egui::FontId::proportional(size),
            colour(tone_rgb(line.tone)),
        );
        y += gap;
    }
}

/// Metres the inset shows ahead of the rear axle, and behind it.
const INSET_AHEAD: f64 = 8.0;
const INSET_BEHIND: f64 = 1.5;
/// The car's outline in the inset, base_link metres: (rear, front, half width). Only a
/// picture: the scene's car box is the same size.
const INSET_CAR: (f64, f64, f64) = (-0.5, 2.1, 0.6);

/// The squiggly line from above, close up, at the scene's right: at the scene's own scale
/// two seconds of driving is a few pixels. Forward is up; a faint line every 2 m.
fn ahead_inset(root: &egui::Ui, rect: egui::Rect, world: &WorldNews, now: Instant) {
    let Some(squiggle) = world.ahead_now(now) else {
        return;
    };
    let width = 170.0;
    let inset = egui::Rect::from_min_max(
        egui::pos2(rect.right() - width - 8.0, rect.top() + 60.0),
        egui::pos2(rect.right() - 8.0, rect.bottom() - 8.0),
    );
    let painter = root.painter_at(inset);
    painter.rect_filled(inset, 4.0, egui::Color32::from_gray(10));
    let view = ahead::View {
        rect: (inset.left(), inset.top(), inset.width(), inset.height()),
        ahead: INSET_AHEAD,
        behind: INSET_BEHIND,
    };
    let at = |p: (f64, f64)| {
        let (x, y) = view.to_panel(p);
        egui::pos2(x, y)
    };
    for metres in (2..=INSET_AHEAD as i32).step_by(2) {
        let m = f64::from(metres);
        let y = at((m, 0.0)).y;
        painter.line_segment(
            [egui::pos2(inset.left(), y), egui::pos2(inset.right(), y)],
            egui::Stroke::new(1.0, egui::Color32::from_gray(45)),
        );
        painter.text(
            egui::pos2(inset.left() + 4.0, y - 2.0),
            egui::Align2::LEFT_BOTTOM,
            format!("{metres} m"),
            egui::FontId::proportional(12.0),
            egui::Color32::from_gray(140),
        );
    }
    let (rear, front, half) = INSET_CAR;
    painter.rect_stroke(
        egui::Rect::from_two_pos(at((front, half)), at((rear, -half))),
        2.0,
        egui::Stroke::new(1.5, egui::Color32::from_rgb(140, 190, 255)),
        egui::StrokeKind::Middle,
    );
    // painter_at clips to the inset: a line that runs off the top just stops there.
    paint_ahead(&painter, &squiggle, at);
}

fn screen(p: ScreenPoint) -> egui::Pos2 {
    egui::pos2(p.x as f32, p.y as f32)
}

fn map_panel(ui: &mut egui::Ui, state: &mut UiState, feed: &mut dyn feed::Feed) {
    let (mut follow_clicked, mut whole_clicked) = (false, false);
    // Wrapped: a narrow window (the navigation view) gets a second row, not a cut one.
    ui.horizontal_wrapped(|ui| {
        // Only a run that may send says so: --watch beside the real car never does.
        let heading = match feed.may_command() {
            Ok(()) => "THE MAP: click to pick a goal",
            Err(_) => "THE MAP",
        };
        title(ui, heading);
        let mode = state.map.view.mode;
        follow_clicked = ui
            .selectable_label(mode == MapMode::FollowCar, "Follow car (F)")
            .clicked();
        whole_clicked = ui
            .selectable_label(mode == MapMode::WholeMap, "Whole map")
            .clicked();
        let layers = &mut state.layers;
        ui.toggle_value(&mut layers.costmap, "Costmap");
        ui.toggle_value(&mut layers.local_costmap, "Local");
        ui.toggle_value(&mut layers.ndt_map, "NDT");
        ui.toggle_value(&mut layers.scan, "Cubes");
        ui.toggle_value(&mut layers.plan, "Plan");
        ui.toggle_value(&mut layers.ahead, "Ahead");
        ui.toggle_value(&mut layers.things, "Things");
        ui.toggle_value(&mut layers.trail, "Trail");
        ui.toggle_value(&mut layers.safety, "Safety");
        ui.toggle_value(&mut layers.radar, "Radar");
        ui.toggle_value(&mut layers.grid, "Grid");
    });

    let rect = ui.available_rect_before_wrap().intersect(ui.clip_rect());
    let viewport = MapViewport {
        x: f64::from(rect.left()),
        y: f64::from(rect.top()),
        width: f64::from(rect.width()),
        height: f64::from(rect.height()),
    };
    let car = state.world.car_map.position;
    // With chunks, the view starts sized to those loaded (the car's 3 x 3 and the
    // route's): the three levels. The whole map is the static map's box.
    let near = state
        .world
        .chunks
        .as_ref()
        .filter(|_| state.layers.chunks)
        .and_then(|grid| chunks::bounds(&chunks::loaded(grid, car, state.world.chunk_route())));
    let whole = state
        .world
        .map
        .grid
        .as_ref()
        .map(|grid| grid.info.bounds())
        .or(near);

    let response = ui.allocate_rect(rect, egui::Sense::click_and_drag());
    if response.clicked() {
        if let Some(at) = response.interact_pointer_pos() {
            let on_map = state.map.view.to_map(
                ScreenPoint::new(f64::from(at.x), f64::from(at.y)),
                &viewport,
            );
            match feed::refusal(on_map, state.world.map.grid.as_ref()) {
                None => state.goal = Goal::Picked(on_map),
                Some(why) => state
                    .world
                    .push_line(Level::Warn, format!("no goal: {why}")),
            }
        }
    }
    let mut gestures = Vec::new();
    // Any button's drag pans: a Mac's trackpad has no easy right-drag.
    if response.dragged() {
        let drag = response.drag_delta();
        gestures.push(Gesture::Drag {
            dx: f64::from(drag.x),
            dy: f64::from(drag.y),
        });
    }
    if response.hovered() {
        let at = response
            .hover_pos()
            .map(|p| ScreenPoint::new(f64::from(p.x), f64::from(p.y)));
        let (scroll, pinch) = ui.input(|input| (input.smooth_scroll_delta.y, input.zoom_delta()));
        gestures.push(Gesture::Wheel {
            by: f64::from(scroll),
            at,
        });
        gestures.push(Gesture::Pinch {
            factor: f64::from(pinch),
            at,
        });
    }
    if std::mem::take(&mut state.map_follow_key) {
        gestures.push(Gesture::ToggleFollow);
    }
    if follow_clicked {
        gestures.push(Gesture::FollowCar);
    }
    if whole_clicked {
        gestures.push(Gesture::WholeMap);
    }
    for gesture in gestures {
        state.map.apply(gesture, &viewport);
    }
    state.map.frame(car, whole, near, &viewport);

    let painter = ui.painter_at(rect);
    let view = state.map.view;
    let to = |p: Point| screen(view.to_screen(p, &viewport));
    let k = view.scale.0 as f32;
    let layers = state.layers;
    let world = &mut state.world;

    if world.map.grid.is_none() {
        painter.text(
            rect.center(),
            egui::Align2::CENTER_CENTER,
            "waiting for the map",
            egui::FontId::proportional(16.0),
            egui::Color32::from_gray(170),
        );
    }
    world.map.paint(ui, "map", &MAP_COLOURS, &painter, to);
    if layers.costmap {
        world
            .costmap
            .paint(ui, "costmap", &COST_COLOURS, &painter, to);
    }
    if layers.local_costmap {
        let (odom, on_map) = (world.car_odom, world.car_map);
        world
            .local_costmap
            .paint_turned(ui, "local costmap", &LOCAL_COST_COLOURS, &painter, |p| {
                to(Frame::Odom.place(p, odom, on_map))
            });
    }
    if layers.grid {
        paint_grid(&painter, rect, &view, &viewport);
    }
    if layers.ndt_map {
        if let Some(cells) = &world.ndt {
            let texture = world.ndt_picture.get_or_insert_with(|| {
                ui.ctx().load_texture(
                    "ndt_map",
                    footprint_image(&cells.footprint.points),
                    egui::TextureOptions::NEAREST,
                )
            });
            let bounds = footprint_bounds(&cells.footprint.points);
            painter.image(
                texture.id(),
                egui::Rect::from_min_max(
                    to(Point::new(f64::from(bounds[0]), f64::from(bounds[3]))),
                    to(Point::new(f64::from(bounds[2]), f64::from(bounds[1]))),
                ),
                egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)),
                egui::Color32::WHITE,
            );
        }
    }
    if let (true, Some(grid)) = (layers.chunks, world.chunks) {
        paint_chunks(ui, world, &grid, &painter, to);
    }
    if layers.lanes {
        for lane in &world.lanes {
            let (width, colour) = match lane.look {
                LaneLook::Solid => (1.5, egui::Color32::from_rgb(230, 230, 230)),
                LaneLook::Dashed => (1.0, egui::Color32::from_rgb(150, 150, 150)),
                LaneLook::Stop => (3.0, egui::Color32::from_rgb(235, 40, 40)),
                LaneLook::Curb => (2.0, egui::Color32::from_rgb(200, 170, 60)),
            };
            let line: Vec<_> = lane.points.iter().map(|p| to(*p)).collect();
            painter.add(egui::Shape::line(line, egui::Stroke::new(width, colour)));
        }
    }
    let car = world.car_map;
    if layers.scan {
        for cube in world.cubes.cubes.iter().take(MAX_MAP_CUBES) {
            let p = feed::odom_to_map([cube.centre[0], cube.centre[1]], world.car_odom, car);
            painter.circle_filled(to(p), 1.5, egui::Color32::from_rgb(40, 220, 110));
        }
    }
    if layers.things {
        // Each thing: its box (odom, onto the map) in its kind's colour, and its name.
        for thing in world.things_now(Instant::now()) {
            let (hl, hw) = (thing.length / 2.0, thing.width / 2.0);
            let corner = |dx: f64, dy: f64| {
                let odom = [(thing.x + dx) as f32, (thing.y + dy) as f32];
                to(feed::odom_to_map(odom, world.car_odom, car))
            };
            let outline = vec![
                corner(-hl, -hw),
                corner(hl, -hw),
                corner(hl, hw),
                corner(-hl, hw),
                corner(-hl, -hw),
            ];
            let colour = rgba_colour(thing.colour());
            painter.add(egui::Shape::line(outline, egui::Stroke::new(2.0, colour)));
            if thing.is_named() {
                painter.text(
                    corner(0.0, hw),
                    egui::Align2::CENTER_BOTTOM,
                    thing.label(),
                    egui::FontId::proportional(14.0),
                    egui::Color32::WHITE,
                );
            }
        }
    }
    if layers.chunks && world.route.len() >= 2 {
        let line: Vec<_> = world.route.iter().map(|p| to(*p)).collect();
        painter.add(egui::Shape::line(
            line,
            egui::Stroke::new(4.0, egui::Color32::from_rgb(170, 90, 230)),
        ));
    }
    if layers.plan && world.plan.len() >= 2 {
        let line: Vec<_> = world.plan.iter().map(|p| to(*p)).collect();
        painter.add(egui::Shape::line(
            line,
            egui::Stroke::new(2.5, egui::Color32::from_rgb(90, 200, 255)),
        ));
    }
    if layers.plan && world.road_ahead.line.len() >= 2 {
        let top = world.road_ahead.top_speed();
        for pair in world.road_ahead.line.windows(2) {
            let (a, v) = pair[0];
            let (b, _) = pair[1];
            painter.line_segment([to(a), to(b)], egui::Stroke::new(5.0, road_colour(v, top)));
        }
        if let Some((end, heading)) = world.road_ahead.end {
            let (sin, cos) = heading.sin_cos();
            let side = |s: f64| to(Point::new(end.x - 1.5 * s * sin, end.y + 1.5 * s * cos));
            painter.line_segment(
                [side(1.0), side(-1.0)],
                egui::Stroke::new(4.0, egui::Color32::from_rgb(235, 40, 40)),
            );
        }
        for (stop, why) in &world.road_ahead.stops {
            painter.circle_stroke(to(*stop), 6.0, egui::Stroke::new(2.0, egui::Color32::WHITE));
            painter.text(
                to(*stop),
                egui::Align2::LEFT_BOTTOM,
                format!("  {why}"),
                egui::FontId::proportional(13.0),
                egui::Color32::WHITE,
            );
        }
    }
    if layers.trail && world.trail.len() >= 2 {
        let line: Vec<_> = world.trail.points().map(to).collect();
        painter.add(egui::Shape::line(
            line,
            egui::Stroke::new(2.5, colour(TRAIL_RGB)),
        ));
    }
    if layers.safety {
        paint_safety(&painter, world, to);
    }
    if layers.radar {
        paint_radar(&painter, world, |p| to(feed::from_base(car, p)));
    }
    if layers.ahead {
        if let Some(squiggle) = world.ahead_now(Instant::now()) {
            let place = |p: (f64, f64)| to(feed::from_base(car, p));
            paint_ahead(&painter, &squiggle, place);
        }
    }
    if let Some(goal) = state.goal.point() {
        painter.circle_stroke(to(goal), 7.0, egui::Stroke::new(2.5, egui::Color32::YELLOW));
    } else if let Some(goal) = world.goal_elsewhere(Instant::now()) {
        painter.circle_stroke(to(goal), 7.0, egui::Stroke::new(2.5, egui::Color32::GOLD));
    }
    // The car's body, to scale (the footprint), under its arrow.
    if let Some(body) = world.body {
        let line: Vec<_> = body.outline(car).into_iter().map(to).collect();
        painter.add(egui::Shape::line(
            line,
            egui::Stroke::new(1.5, egui::Color32::WHITE),
        ));
    }
    paint_scale(&painter, rect, k);
    // The car as an arrow, big enough to find whatever the zoom.
    let (sin, cos) = car.yaw.sin_cos();
    let reach = f64::from(10.0 / k).max(1.5);
    let nose = Point::new(car.position.x + reach * cos, car.position.y + reach * sin);
    let side = |d: f64| {
        Point::new(
            car.position.x - reach * 0.6 * cos - d * sin,
            car.position.y - reach * 0.6 * sin + d * cos,
        )
    };
    painter.add(egui::Shape::convex_polygon(
        vec![to(nose), to(side(reach * 0.6)), to(side(-reach * 0.6))],
        egui::Color32::from_rgb(140, 190, 255),
        egui::Stroke::new(1.5, egui::Color32::WHITE),
    ));

    if layers.localizers {
        paint_localizers(&painter, &world.debug.0, reach, to);
    }

    let world_goal = state.world.goal_elsewhere(Instant::now());
    goal_buttons(ui, rect, state, feed, world_goal);
}

/// Where the other localizers put the car, on the map (key W): an open arrow each in its
/// colour, `reach` metres long, so a jump between them shows at any zoom. The car's own
/// arrow is EKF global's, so it isn't drawn twice.
fn paint_localizers(
    painter: &egui::Painter,
    debug: &DebugState,
    reach: f64,
    to: impl Fn(Point) -> egui::Pos2,
) {
    for who in [Localizer::Truth, Localizer::Amcl, Localizer::Ndt] {
        let Some(pose) = debug.pose_in_map(who) else {
            continue;
        };
        let (sin, cos) = pose.yaw.sin_cos();
        let at = pose.position;
        let nose = Point::new(at.x + reach * cos, at.y + reach * sin);
        let side = |d: f64| {
            Point::new(
                at.x - reach * 0.6 * cos - d * sin,
                at.y - reach * 0.6 * sin + d * cos,
            )
        };
        let outline = vec![
            to(nose),
            to(side(reach * 0.6)),
            to(side(-reach * 0.6)),
            to(nose),
        ];
        painter.add(egui::Shape::line(
            outline,
            egui::Stroke::new(2.0, localizer_rgb(who)),
        ));
    }
}

/// The car's trail: a warm line, apart from the plan's blue and the trace's green.
const TRAIL_RGB: [u8; 3] = [255, 170, 60];
/// The stop zone's box: white while clear, red while it stops or slows the car.
const ZONE_CLEAR_RGB: [u8; 3] = [235, 235, 235];
const ZONE_ACTS_RGB: [u8; 3] = [255, 60, 60];
/// The local costmap's: amber, so it reads apart from the global costmap's wall colour.
const LOCAL_COST_COLOURS: Palette = Palette {
    free: [255, 190, 60, 0],
    occupied: [255, 190, 60, 200],
    unknown: [0, 0, 0, 0],
};
/// The scale bar is at most this long, and the grid's lines at least this far apart, points.
const SCALE_BAR_MOST: f64 = 140.0;
const GRID_LEAST: f64 = 48.0;

/// The ghost, the barrier's keep-out circle, and the stop zone's box with its state.
fn paint_safety(painter: &egui::Painter, world: &WorldNews, to: impl Fn(Point) -> egui::Pos2) {
    let (odom, on_map) = (world.car_odom, world.car_map);
    let font = egui::FontId::proportional(13.0);
    // The circle's name above it, the ghost's below the ghost: they share a middle.
    for (outline, width, fill, name, side, align) in [
        (
            &world.keep_out,
            2.0,
            false,
            "keep-out",
            1.0,
            egui::Align2::CENTER_BOTTOM,
        ),
        (
            &world.ghost,
            2.5,
            true,
            "ghost",
            -1.0,
            egui::Align2::CENTER_TOP,
        ),
    ] {
        let Some(outline) = outline else { continue };
        let line: Vec<_> = outline.on_map(odom, on_map).map(&to).collect();
        let tint = colour(outline.rgb);
        if fill {
            painter.add(egui::Shape::convex_polygon(
                line.clone(),
                tint.gamma_multiply(0.45),
                egui::Stroke::NONE,
            ));
        }
        painter.add(egui::Shape::line(line, egui::Stroke::new(width, tint)));
        let edge = Point::new(outline.centre.x, outline.centre.y + side * outline.radius());
        painter.text(
            to(Frame::place(outline.frame, edge, odom, on_map)),
            align,
            name,
            font.clone(),
            tint,
        );
    }
    let zone = world.zone.outline(odom, on_map, Instant::now());
    if zone.len() >= 4 {
        let acts = world
            .zone
            .action()
            .is_some_and(nav_core::zone::ZoneAction::acts);
        let tint = colour(if acts { ZONE_ACTS_RGB } else { ZONE_CLEAR_RGB });
        let line: Vec<_> = zone.iter().map(|p| to(*p)).collect();
        if acts {
            painter.add(egui::Shape::convex_polygon(
                line.clone(),
                tint.gamma_multiply(0.25),
                egui::Stroke::NONE,
            ));
        }
        painter.text(
            line[1],
            egui::Align2::LEFT_CENTER,
            format!("  {}", world.zone.words()),
            font,
            tint,
        );
        painter.add(egui::Shape::line(line, egui::Stroke::new(2.0, tint)));
    }
}

/// The radar on the map: a small dot each point; each cluster's points in its colour,
/// with a box round them. `to` places a base_link point.
fn paint_radar(painter: &egui::Painter, world: &WorldNews, to: impl Fn((f64, f64)) -> egui::Pos2) {
    let (points, clusters) = world.radar_now(Instant::now());
    let dot = egui::Color32::from_rgb(255, 150, 60);
    for &p in points {
        painter.circle_filled(to(p), 2.0, dot);
    }
    for cluster in clusters {
        let tint = colour(radar::cluster_rgb(cluster.id));
        for &p in &cluster.points {
            painter.circle_filled(to(p), 3.0, tint);
        }
        let ((x0, y0), (x1, y1)) = (cluster.min, cluster.max);
        let outline = vec![
            to((x0, y0)),
            to((x1, y0)),
            to((x1, y1)),
            to((x0, y1)),
            to((x0, y0)),
        ];
        painter.add(egui::Shape::line(outline, egui::Stroke::new(1.5, tint)));
    }
}

/// The grid: a faint line each round number of metres, the spacing chosen by the zoom.
fn paint_grid(
    painter: &egui::Painter,
    rect: egui::Rect,
    view: &map_core::view::View,
    viewport: &MapViewport,
) {
    let Some(step) = scale::grid_step(view.scale.0, GRID_LEAST) else {
        return;
    };
    let corner =
        |p: egui::Pos2| view.to_map(ScreenPoint::new(f64::from(p.x), f64::from(p.y)), viewport);
    let (a, b) = (corner(rect.left_bottom()), corner(rect.right_top()));
    let stroke = egui::Stroke::new(1.0, egui::Color32::from_white_alpha(22));
    for x in scale::grid_lines(a.x.min(b.x), a.x.max(b.x), step) {
        let at = screen(view.to_screen(Point::new(x, a.y), viewport)).x;
        painter.line_segment(
            [egui::pos2(at, rect.top()), egui::pos2(at, rect.bottom())],
            stroke,
        );
    }
    for y in scale::grid_lines(a.y.min(b.y), a.y.max(b.y), step) {
        let at = screen(view.to_screen(Point::new(a.x, y), viewport)).y;
        painter.line_segment(
            [egui::pos2(rect.left(), at), egui::pos2(rect.right(), at)],
            stroke,
        );
    }
    painter.text(
        rect.right_bottom() + egui::vec2(-10.0, -30.0),
        egui::Align2::RIGHT_BOTTOM,
        format!("grid {}", scale::length_label(step)),
        egui::FontId::proportional(12.0),
        egui::Color32::from_gray(170),
    );
}

/// The scale bar, bottom right: a round length at this zoom (`k` points a metre).
fn paint_scale(painter: &egui::Painter, rect: egui::Rect, k: f32) {
    let Some(bar) = ScaleBar::fit(f64::from(k), SCALE_BAR_MOST) else {
        return;
    };
    let right = rect.right_bottom() + egui::vec2(-10.0, -12.0);
    let left = right - egui::vec2(bar.pixels as f32, 0.0);
    let stroke = egui::Stroke::new(2.0, egui::Color32::WHITE);
    painter.line_segment([left, right], stroke);
    for end in [left, right] {
        painter.line_segment(
            [end - egui::vec2(0.0, 5.0), end + egui::vec2(0.0, 5.0)],
            stroke,
        );
    }
    painter.text(
        egui::pos2((left.x + right.x) / 2.0, right.y - 6.0),
        egui::Align2::CENTER_BOTTOM,
        bar.label(),
        egui::FontId::proportional(13.0),
        egui::Color32::WHITE,
    );
}

/// The two presses a goal needs, over the map's bottom edge. The gates are checked at the
/// last press, against what's true then.
fn goal_buttons(
    ui: &mut egui::Ui,
    map: egui::Rect,
    state: &mut UiState,
    feed: &mut dyn feed::Feed,
    world_goal: Option<Point>,
) {
    let row = egui::Rect::from_min_max(
        egui::pos2(map.left() + 6.0, map.bottom() - 34.0),
        egui::pos2(map.right() - 6.0, map.bottom() - 4.0),
    );
    ui.scope_builder(egui::UiBuilder::new().max_rect(row), |ui| {
        ui.horizontal(|ui| match state.goal {
            Goal::None => match world_goal {
                Some(goal) => {
                    ui.label(format!(
                        "driving to a goal sent elsewhere: x {:.1}, y {:.1}",
                        goal.x, goal.y
                    ));
                }
                None => {
                    ui.label("no goal");
                }
            },
            Goal::Picked(goal) => {
                if ui.button("DRIVE HERE").clicked() {
                    state.goal = Goal::Armed(goal);
                }
                if ui.button("Cancel").clicked() {
                    state.goal = Goal::None;
                }
            }
            Goal::Armed(goal) => {
                if ui.button("CONFIRM").clicked() {
                    state.goal = confirm(state, feed, goal);
                }
                if ui.button("Cancel").clicked() {
                    state.goal = Goal::None;
                }
            }
            Goal::Driving(_) => {
                if ui.button("CANCEL THE GOAL").clicked() {
                    cancel(state, feed);
                }
                if ui.button("Clear the marker").clicked() {
                    state.goal = Goal::None;
                }
            }
        });
    });
}

/// CANCEL THE GOAL: the navigator's goals cancelled, through the same gates as a goal.
fn cancel(state: &mut UiState, feed: &mut dyn feed::Feed) {
    let world = &mut state.world;
    match feed::command_allowed(feed.may_command(), &world.origins)
        .and_then(|()| feed.cancel_goal())
    {
        Ok(()) => {
            world.note("cancel sent: the navigator answers in the console".to_owned());
            state.goal = Goal::None;
        }
        Err(why) => world.push_line(Level::Error, format!("goal not cancelled: {why}")),
    }
}

/// A click and the two presses at once, for `--click-goal`.
pub fn click_and_confirm(state: &mut UiState, feed: &mut dyn feed::Feed, at: Point) {
    match feed::refusal(at, state.world.map.grid.as_ref()) {
        None => state.goal = confirm(state, feed, at),
        Some(why) => state
            .world
            .push_line(Level::Warn, format!("no goal: {why}")),
    }
}

/// The last press: every gate, then the goal.
fn confirm(state: &mut UiState, feed: &mut dyn feed::Feed, at: Point) -> Goal {
    let world = &mut state.world;
    let sent = feed::command_allowed(feed.may_command(), &world.origins)
        .and_then(|()| feed.send_goal(feed::goal_pose(world.car_map, at)));
    match sent {
        Ok(()) => {
            world.note(format!("goal sent: x {:.1}, y {:.1}", at.x, at.y));
            Goal::Driving(at)
        }
        Err(why) => {
            world.push_line(Level::Error, format!("goal not sent: {why}"));
            Goal::None
        }
    }
}

fn corner_panel(ui: &mut egui::Ui, state: &mut UiState, feed: &mut dyn feed::Feed) {
    ui.horizontal_wrapped(|ui| {
        for page in Page::ALL {
            ui.selectable_value(&mut state.tab, Tab::Page(page), page.title());
        }
        ui.separator();
        ui.selectable_value(&mut state.tab, Tab::Plots, "PLOTS");
        ui.selectable_value(&mut state.tab, Tab::Events, "EVENTS");
        ui.selectable_value(&mut state.tab, Tab::Diagnostics, "DIAGNOSTICS");
        ui.selectable_value(&mut state.tab, Tab::Car, "CAR");
        ui.separator();
        ui.selectable_value(&mut state.tab, Tab::Keys, "KEYS");
        ui.selectable_value(&mut state.tab, Tab::Algorithms, "ALGORITHMS");
    });
    ui.separator();
    if state.tab == Tab::Plots {
        // The plots fill the corner: no scrolling.
        plots_tab(ui, &state.world.plots);
        return;
    }
    egui::ScrollArea::vertical()
        .auto_shrink(false)
        .show(ui, |ui| match state.tab {
            Tab::Page(page) => page_tab(ui, page, &state.world),
            Tab::Plots => {}
            Tab::Events => events_tab(ui, &state.world.events),
            Tab::Diagnostics => diagnostics_tab(ui, &state.world.diagnostics),
            Tab::Car => car_tab(ui, &state.world),
            Tab::Keys => keys_tab(ui, state),
            Tab::Algorithms => algorithms_tab(ui, state, feed),
        });
}

/// Each line's colour on the plots: the local EKF in its localizer's blue.
fn signal_colour(signal: plots::Signal) -> egui::Color32 {
    use plots::Signal;
    match signal {
        Signal::WheelSpeed => egui::Color32::from_rgb(255, 194, 26),
        Signal::EkfSpeed => localizer_rgb(Localizer::Local),
        Signal::CommandSpeed | Signal::SteeringCommand => egui::Color32::from_gray(235),
        Signal::SteeringMeasured => egui::Color32::from_rgb(255, 120, 80),
    }
}

/// The PLOTS tab: speed over steering, the last 20 s, now at the right.
fn plots_tab(ui: &mut egui::Ui, plots: &Plots) {
    let now = Instant::now();
    let window = plots::WINDOW.as_secs_f64();
    let height = (ui.available_height() / 2.0 - 28.0).max(60.0);
    for plot in [Plot::Speed, Plot::Steering] {
        ui.horizontal_wrapped(|ui| {
            ui.label(egui::RichText::new(plot.title()).strong());
            for signal in plot.signals() {
                let newest = plots
                    .series(signal)
                    .newest()
                    .map_or("-".to_owned(), |v| format!("{v:.2}"));
                ui.label(
                    egui::RichText::new(format!("■ {} {newest}", signal.label()))
                        .color(signal_colour(signal)),
                );
            }
        });
        egui_plot::Plot::new(plot.title())
            .height(height)
            .include_x(-window)
            .include_x(0.0)
            .include_y(0.0)
            .allow_drag(false)
            .allow_zoom(false)
            .allow_scroll(false)
            .allow_boxed_zoom(false)
            .x_axis_label("seconds before now")
            .show(ui, |plot_ui| {
                for signal in plot.signals() {
                    let points = plots.series(signal).points(now);
                    plot_ui.line(
                        egui_plot::Line::new(signal.label(), points)
                            .color(signal_colour(signal))
                            .width(2.0),
                    );
                }
            });
    }
}

/// A line's colour by its level.
fn level_colour(level: Level) -> egui::Color32 {
    match level {
        Level::Info => egui::Color32::from_rgb(45, 210, 110),
        Level::Warn => egui::Color32::from_rgb(255, 194, 26),
        Level::Error => egui::Color32::from_rgb(255, 95, 95),
    }
}

/// The EVENTS tab: each change, newest first: its time, its channel, what it says now.
fn events_tab(ui: &mut egui::Ui, events: &Events) {
    if events.is_empty() {
        ui.weak("no state heard yet: the watchdog lock, both muxes, the e-stop, behaviour");
        return;
    }
    let now = Instant::now();
    for event in events.newest_first() {
        let at = events.since_start(event).as_secs_f32();
        let ago = now.saturating_duration_since(event.at).as_secs_f32();
        ui.horizontal_top(|ui| {
            ui.label(
                egui::RichText::new(format!("{at:>7.1} s, {ago:>3.0} s ago"))
                    .monospace()
                    .weak(),
            );
            ui.add_sized(
                [PAGE_NAME_WIDTH, 20.0],
                egui::Label::new(egui::RichText::new(event.channel.label()).strong()),
            );
            let words = egui::RichText::new(&event.words).color(level_colour(event.level));
            ui.add(egui::Label::new(words).wrap());
        });
    }
}

/// A frame's short name on the drawings: `lidar_link` is `lidar`.
fn short_name(name: &str) -> &str {
    name.strip_suffix("_link").unwrap_or(name)
}

/// The CAR tab: the car from above and from the side, each sensor frame on it as a
/// numbered dot, then a row each: where `/tf_static` puts it, and whether `vehicle.yaml`
/// agrees.
fn car_tab(ui: &mut egui::Ui, world: &WorldNews) {
    let mounts: Vec<_> = world
        .car_frames
        .mounts()
        .into_iter()
        .filter(car_frames::Mount::is_sensor)
        .collect();
    if mounts.is_empty() {
        ui.weak("no sensor frames on /tf_static yet (robot_state_publisher sends them)");
    }
    // Side by side: from above on the left, from the side on the right.
    let view = CarView::fit(world, &mounts, ui.available_width());
    let (top, side) = ui
        .horizontal_top(|ui| {
            let (top, _) = ui.allocate_exact_size(view.top_size, egui::Sense::hover());
            ui.add_space(CAR_GAP);
            let (side, _) = ui.allocate_exact_size(view.side_size, egui::Sense::hover());
            (top, side)
        })
        .inner;
    view.paint(ui.painter(), world, &mounts, top, side);

    ui.label(egui::RichText::new("from base_link: x forward, y left, z up (m); yaw + left").weak());
    egui::Grid::new("car frames")
        .striped(true)
        .num_columns(8)
        .show(ui, |ui| {
            for head in [
                "frame",
                "x",
                "y",
                "z",
                "roll°",
                "pitch°",
                "yaw°",
                "vehicle.yaml",
            ] {
                ui.label(egui::RichText::new(head).strong());
            }
            ui.end_row();
            for (i, mount) in mounts.iter().enumerate() {
                let name = format!("{} {}", i + 1, short_name(&mount.name));
                ui.label(egui::RichText::new(name).strong().color(mount_colour(i)));
                for v in mount.xyz {
                    ui.label(egui::RichText::new(format!("{v:.2}")).monospace());
                }
                for v in mount.rpy {
                    ui.label(egui::RichText::new(format!("{:.1}", v.to_degrees())).monospace());
                }
                let (words, tint) = match car_frames::agreement(mount, &world.file_mounts) {
                    Agreement::Agrees => ("agrees".to_owned(), level_colour(Level::Info)),
                    Agreement::Differs(gap) => {
                        (format!("DIFFERS by {gap:.2}"), level_colour(Level::Error))
                    }
                    Agreement::NotInFile => ("not in it".to_owned(), level_colour(Level::Warn)),
                };
                ui.label(egui::RichText::new(words).color(tint));
                ui.end_row();
            }
        });
    let missing: Vec<_> = world
        .file_mounts
        .iter()
        .filter(|m| !mounts.iter().any(|n| n.name == m.name))
        .map(|m| short_name(&m.name))
        .collect();
    if !missing.is_empty() && !mounts.is_empty() {
        ui.colored_label(
            level_colour(Level::Warn),
            format!("in vehicle.yaml, not on /tf_static: {}", missing.join(", ")),
        );
    }
}

/// A sensor's colour on the CAR tab, by its row.
fn mount_colour(i: usize) -> egui::Color32 {
    const COLOURS: [[u8; 3]; 8] = [
        [255, 120, 80],
        [255, 210, 60],
        [120, 230, 120],
        [90, 200, 255],
        [210, 140, 255],
        [255, 130, 200],
        [80, 230, 210],
        [235, 235, 235],
    ];
    colour(COLOURS[i % COLOURS.len()])
}

/// The CAR tab's two drawings, to one scale: x to the right in both; y up from above,
/// z up from the side.
struct CarView {
    /// Points a metre.
    k: f32,
    x0: f64,
    y1: f64,
    z1: f64,
    top_size: egui::Vec2,
    side_size: egui::Vec2,
}

/// Room round the car in the drawings, metres.
const CAR_MARGIN: f64 = 0.5;
/// Room under the ground line, metres, so it shows.
const CAR_BELOW: f64 = 0.15;
/// The two drawings' gap, and their most height, points.
const CAR_GAP: f32 = 16.0;
const CAR_HEIGHT: f64 = 240.0;

impl CarView {
    /// Sized to the body, base_link and every sensor, side by side in `width` points.
    fn fit(world: &WorldNews, mounts: &[car_frames::Mount], width: f32) -> Self {
        let outline = car_outline(world);
        let span = |pick: fn(&car_frames::Mount) -> f64, of: fn(&Point) -> f64| {
            outline
                .iter()
                .map(of)
                .chain(mounts.iter().map(pick))
                .chain([0.0])
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), v| {
                    (a.min(v), b.max(v))
                })
        };
        let (x0, x1) = span(|m| m.xyz[0], |p| p.x);
        let (y0, y1) = span(|m| m.xyz[1], |p| p.y);
        let z1 = mounts.iter().map(|m| m.xyz[2]).fold(1.0, f64::max);
        let (x0, x1, y0, y1, z1) = (
            x0 - CAR_MARGIN,
            x1 + CAR_MARGIN,
            y0 - CAR_MARGIN,
            y1 + CAR_MARGIN,
            z1 + CAR_MARGIN,
        );
        // Half the corner each, but never so tall the table goes out of sight.
        let half = f64::from((width - CAR_GAP) / 2.0).max(50.0);
        let k = (half / (x1 - x0))
            .min(CAR_HEIGHT / (y1 - y0))
            .min(CAR_HEIGHT / (z1 + CAR_BELOW)) as f32;
        let across = ((x1 - x0) as f32) * k;
        Self {
            k,
            x0,
            y1,
            z1,
            top_size: egui::vec2(across, ((y1 - y0) as f32) * k),
            side_size: egui::vec2(across, ((z1 + CAR_BELOW) as f32) * k),
        }
    }

    fn paint(
        &self,
        painter: &egui::Painter,
        world: &WorldNews,
        mounts: &[car_frames::Mount],
        top: egui::Rect,
        side: egui::Rect,
    ) {
        let k = self.k;
        let above = |x: f64, y: f64| {
            egui::pos2(
                top.left() + (x - self.x0) as f32 * k,
                top.top() + (self.y1 - y) as f32 * k,
            )
        };
        let beside = |x: f64, z: f64| {
            egui::pos2(
                side.left() + (x - self.x0) as f32 * k,
                side.top() + (self.z1 - z) as f32 * k,
            )
        };
        let body = egui::Stroke::new(1.5, egui::Color32::from_gray(200));
        let faint = egui::Stroke::new(1.0, egui::Color32::from_gray(90));
        let font = egui::FontId::proportional(13.0);
        let grey = egui::Color32::GRAY;
        painter.text(
            top.left_top(),
            egui::Align2::LEFT_TOP,
            "FROM ABOVE",
            font.clone(),
            grey,
        );
        painter.text(
            side.left_top(),
            egui::Align2::LEFT_TOP,
            "FROM THE SIDE",
            font.clone(),
            grey,
        );
        let outline = car_outline(world);
        if outline.len() >= 2 {
            let line: Vec<_> = outline.iter().map(|p| above(p.x, p.y)).collect();
            painter.add(egui::Shape::line(line, body));
            let (back, front) = outline
                .iter()
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(b, f), p| {
                    (b.min(p.x), f.max(p.x))
                });
            // The body's length on the ground: vehicle.yaml has no height for it.
            painter.line_segment([beside(back, 0.0), beside(front, 0.0)], body);
        }
        let ground = beside(0.0, 0.0).y;
        painter.line_segment(
            [
                egui::pos2(side.left(), ground),
                egui::pos2(side.right(), ground),
            ],
            faint,
        );
        // base_link: on the ground under the rear axle.
        let blue = egui::Color32::from_rgb(90, 200, 255);
        let cross = egui::Stroke::new(1.5, blue);
        for centre in [above(0.0, 0.0), beside(0.0, 0.0)] {
            painter.line_segment(
                [centre - egui::vec2(7.0, 0.0), centre + egui::vec2(7.0, 0.0)],
                cross,
            );
            painter.line_segment(
                [centre - egui::vec2(0.0, 7.0), centre + egui::vec2(0.0, 7.0)],
                cross,
            );
        }
        painter.text(
            above(0.0, 0.0) + egui::vec2(4.0, 8.0),
            egui::Align2::LEFT_TOP,
            "base_link",
            font.clone(),
            blue,
        );
        for (i, mount) in mounts.iter().enumerate() {
            let tint = mount_colour(i);
            let [x, y, z] = mount.xyz;
            let number = (i + 1).to_string();
            // Numbers fan out round their dot, so sensors on one spot all read.
            let turn = i as f32 * 1.3;
            let nudge = egui::vec2(turn.cos(), turn.sin()) * 11.0;
            let at = above(x, y);
            painter.circle_filled(at, 4.0, tint);
            let yaw = mount.rpy[2];
            let tip = at + egui::vec2(yaw.cos() as f32, -(yaw.sin() as f32)) * 14.0;
            painter.line_segment([at, tip], egui::Stroke::new(2.0, tint));
            painter.text(
                at + nudge,
                egui::Align2::CENTER_CENTER,
                &number,
                font.clone(),
                tint,
            );
            let high = beside(x, z);
            painter.line_segment([beside(x, 0.0), high], faint);
            painter.circle_filled(high, 4.0, tint);
            painter.text(
                high + nudge,
                egui::Align2::CENTER_CENTER,
                &number,
                font.clone(),
                tint,
            );
        }
    }
}

/// The car's body from above, at base_link (`vehicle.yaml`); none without one.
fn car_outline(world: &WorldNews) -> Vec<Point> {
    world
        .body
        .map(|b| b.outline(Pose::new(0.0, 0.0, 0.0)).to_vec())
        .unwrap_or_default()
}

/// A diagnostics pill: green OK, amber WARN, red ERROR, grey STALE.
fn diag_colours(level: DiagLevel) -> (egui::Color32, egui::Color32) {
    match level {
        DiagLevel::Ok => light_colours(RowLight::Ok),
        DiagLevel::Warn => light_colours(RowLight::Warn),
        DiagLevel::Error => (egui::Color32::from_rgb(200, 40, 40), egui::Color32::WHITE),
        DiagLevel::Stale => light_colours(RowLight::Never),
    }
}

/// The DIAGNOSTICS tab: a row each status: its pill, its name, its message; its values
/// under it (the watchdog's rate and longest gap first).
fn diagnostics_tab(ui: &mut egui::Ui, diagnostics: &Diagnostics) {
    if diagnostics.is_empty() {
        ui.weak("nothing on /diagnostics yet");
        return;
    }
    let now = Instant::now();
    let [ok, warn, error, stale] = diagnostics.counts(now);
    ui.label(format!(
        "{ok} OK · {warn} WARN · {error} ERROR · {stale} STALE"
    ));
    for row in diagnostics.rows(now) {
        let (fill, ink) = diag_colours(row.level);
        ui.horizontal_top(|ui| {
            ui.label(
                egui::RichText::new(format!("{:^5}", row.level.word()))
                    .monospace()
                    .strong()
                    .color(ink)
                    .background_color(fill),
            );
            ui.label(egui::RichText::new(&row.status.name).strong());
            let mut words = row.status.message.clone();
            if row.level == DiagLevel::Stale {
                words.push_str(&format!("  ({:.0} s ago)", row.age.as_secs_f32()));
            }
            ui.add(egui::Label::new(words).wrap());
        });
        let values = row.status.value_words();
        if !values.is_empty() {
            ui.indent(&row.status.name, |ui| {
                ui.add(egui::Label::new(egui::RichText::new(values).small().weak()).wrap());
            });
        }
    }
}

/// One of the world view's pages: a row each, its name, a light, and what it said.
fn page_tab(ui: &mut egui::Ui, page: Page, world: &WorldNews) {
    let now = Instant::now();
    let debug = &world.debug.0;
    let on_map = world
        .map_match
        .share_on_map(world.cubes.cubes.len())
        .map(|share| (share, world.cubes.cubes.len()));
    let extras = pages::Extras {
        on_map,
        things: world.things_now(now).len(),
        driving: world.driving.fresh(now),
        plan: &world.plan,
        car_map: world.car_map,
    };
    let rows = match page {
        Page::Sensors => pages::sensors(debug, now),
        Page::WhereAmI => pages::where_am_i(debug, now),
        Page::WhatItSees => pages::what_it_sees(debug, &extras, now),
        Page::Plan => pages::plan(debug, &extras, now),
    };
    for row in rows {
        let (fill, ink) = light_colours(row.light);
        ui.horizontal_top(|ui| {
            ui.add_sized(
                [PAGE_NAME_WIDTH, 20.0],
                egui::Label::new(egui::RichText::new(row.name).strong()),
            );
            // A fixed-width pill, so the words start in one column.
            let pill = egui::RichText::new(format!("{:^5}", row.light.word()))
                .monospace()
                .strong()
                .color(ink)
                .background_color(fill);
            ui.label(pill);
            let words = egui::RichText::new(row.words);
            ui.add(
                egui::Label::new(match row.light {
                    RowLight::Warn => words.color(egui::Color32::from_rgb(255, 194, 26)),
                    RowLight::Stale | RowLight::Never | RowLight::Off => words.weak(),
                    RowLight::Ok => words,
                })
                .wrap(),
            );
        });
    }
    if page == Page::WhereAmI {
        localizer_legend(ui);
    }
}

/// A row's pill: green OK, amber WARN and STALE, grey NEVER and OFF.
fn light_colours(light: RowLight) -> (egui::Color32, egui::Color32) {
    match light {
        RowLight::Ok => (egui::Color32::from_rgb(30, 140, 70), egui::Color32::WHITE),
        RowLight::Warn | RowLight::Stale => {
            (egui::Color32::from_rgb(255, 194, 26), egui::Color32::BLACK)
        }
        RowLight::Never | RowLight::Off => {
            (egui::Color32::from_gray(60), egui::Color32::from_gray(210))
        }
    }
}

/// Each localizer's colour, as on the debug screen (`hud_core::theme`, Mocha's, the
/// same in every theme): local blue, global green, truth white, AMCL orange, NDT purple.
pub fn localizer_rgb(who: Localizer) -> egui::Color32 {
    let l = hud_core::theme::MOCHA.scene.localizers;
    rgba_colour(match who {
        Localizer::Local => l.local,
        Localizer::Global => l.global,
        Localizer::Truth => l.truth,
        Localizer::Amcl => l.amcl,
        Localizer::Ndt => l.ndt,
    })
}

/// The colours' key, under the WHERE AM I page.
fn localizer_legend(ui: &mut egui::Ui) {
    ui.horizontal_wrapped(|ui| {
        ui.label("Drawn (key W):");
        for who in Localizer::ALL {
            ui.label(egui::RichText::new(format!("■ {}", who.label())).color(localizer_rgb(who)));
        }
    });
}

fn keys_tab(ui: &mut egui::Ui, state: &UiState) {
    let on = |value: bool| if value { "on" } else { "off" };
    let layers = state.layers;
    let rows = [
        (
            "G",
            "the ground: road, and the lidar's rings on raised grass",
            on(layers.ground),
        ),
        ("V", "outline every live cube", on(layers.nav2_cubes)),
        (
            "N",
            "NDT's cells: dark, light when the lidar agrees (off: raw cubes)",
            on(layers.ndt_cubes),
        ),
        ("O", "costmap", on(layers.costmap)),
        ("L", "lane map's lines on the map", on(layers.lanes)),
        ("M", "NDT's map", on(layers.ndt_map)),
        ("S", "cubes on the map", on(layers.scan)),
        ("P", "plan", on(layers.plan)),
        (
            "H",
            "chunks loaded, their saved map; route",
            on(layers.chunks),
        ),
        (
            "T",
            "squiggly line: trace, plan ahead, stop",
            on(layers.ahead),
        ),
        ("B", "the car's trail on the map", on(layers.trail)),
        ("J", "local costmap on the map", on(layers.local_costmap)),
        (
            "Z",
            "ghost, keep-out circle, stop zone's box",
            on(layers.safety),
        ),
        ("Q", "the map's grid of round metres", on(layers.grid)),
        (
            "W",
            "where each localizer puts the car (3D and map)",
            on(layers.localizers),
        ),
        ("A", "AMCL's particles (3D)", on(layers.particles)),
        (
            "X",
            "the radar's points and clusters on the map",
            on(layers.radar),
        ),
        (
            "F",
            "map: follow the car, or the whole map",
            state.map.view.mode.label(),
        ),
        (
            "drag",
            "map: move it (either button); click picks a goal",
            "",
        ),
        ("wheel", "map: zoom at the pointer (or pinch)", ""),
        ("C", "camera", state.camera.label()),
        ("R", "reset the camera", ""),
    ];
    egui::Grid::new("keys")
        .num_columns(3)
        .striped(true)
        .show(ui, |ui| {
            for (key, what, value) in rows {
                ui.label(egui::RichText::new(key).strong());
                ui.label(what);
                ui.label(value);
                ui.end_row();
            }
        });
}

/// The follower row's place in `ALGORITHMS`: the one row that swaps live.
const FOLLOWER_ROW: usize = 1;

/// Whether `pick` is one of aav_track's followers, which swap live (`tracker` parameter).
/// The chunks loaded for the car (`chunks::loaded`): each one's saved map under its
/// outline, bright round the car (0.25 m) and amber along the route (1 m), labelled (i, j).
fn paint_chunks(
    ui: &egui::Ui,
    world: &mut WorldNews,
    grid: &map_chunks::Grid,
    painter: &egui::Painter,
    to: impl Fn(Point) -> egui::Pos2,
) {
    let boxes = chunks::loaded(grid, world.car_map.position, world.chunk_route());
    if let Some(folder) = world.chunk_folder.clone() {
        let maps = world.saved_maps.of(&folder, grid, &boxes);
        for (key, detail, saved) in maps {
            let texture = world
                .saved_pictures
                .entry((key, detail))
                .or_insert_with(|| {
                    let image = egui::ColorImage::from_rgba_unmultiplied(
                        [saved.info.width as usize, saved.info.height as usize],
                        &saved.to_rgba(&MAP_COLOURS),
                    );
                    ui.ctx().load_texture(
                        format!("chunk {key} {}", chunks::detail_word(detail)),
                        image,
                        egui::TextureOptions::NEAREST,
                    )
                });
            let bounds = saved.info.bounds();
            painter.image(
                texture.id(),
                egui::Rect::from_min_max(
                    to(Point::new(bounds.min.x, bounds.max.y)),
                    to(Point::new(bounds.max.x, bounds.min.y)),
                ),
                egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)),
                egui::Color32::WHITE,
            );
        }
        let errors = std::mem::take(&mut world.saved_maps.errors);
        for why in errors {
            world.push_line(Level::Warn, format!("a chunk's saved map: {why}"));
        }
    }
    for b in &boxes {
        let colour = match (b.here, b.detail) {
            (true, _) => egui::Color32::from_rgb(120, 200, 255),
            (false, map_chunks::Detail::Fine) => egui::Color32::from_rgb(70, 120, 220),
            (false, map_chunks::Detail::Coarse) => egui::Color32::from_rgb(220, 150, 60),
        };
        let line: Vec<_> = b.outline.iter().map(|p| to(*p)).collect();
        painter.add(egui::Shape::line(line, egui::Stroke::new(1.5, colour)));
        let top_left = b.outline[3];
        painter.text(
            to(Point::new(top_left.x + 1.0, top_left.y - 1.0)),
            egui::Align2::LEFT_TOP,
            &b.label,
            egui::FontId::proportional(12.0),
            colour,
        );
    }
}

fn live_tracker(pick: &str) -> Option<&'static str> {
    Tracker::ALL.iter().map(|t| t.name()).find(|n| *n == pick)
}

fn algorithms_tab(ui: &mut egui::Ui, state: &mut UiState, feed: &mut dyn feed::Feed) {
    egui::Grid::new("algorithms").num_columns(2).show(ui, |ui| {
        for (row, (name, choices)) in ALGORITHMS.iter().enumerate() {
            ui.label(*name);
            egui::ComboBox::from_id_salt(name).show_index(
                ui,
                &mut state.picks[row],
                choices.len(),
                |i| choices.get(i).copied().unwrap_or(""),
            );
            ui.end_row();
        }
    });
    let pick = ALGORITHMS[FOLLOWER_ROW]
        .1
        .get(state.picks[FOLLOWER_ROW])
        .copied()
        .unwrap_or("");
    match live_tracker(pick) {
        Some(name) => {
            if ui.button(format!("SWAP THE FOLLOWER TO {name}")).clicked() {
                let world = &mut state.world;
                let asked = feed::command_allowed(feed.may_command(), &world.origins)
                    .and_then(|()| feed.swap_tracker(name));
                match asked {
                    Ok(()) => world.note(format!(
                        "swap to {name} asked: the answer comes in the console"
                    )),
                    Err(why) => world.push_line(Level::Error, format!("not swapped: {why}")),
                }
            }
        }
        None => {
            ui.add_enabled(false, egui::Button::new("SWAP"));
        }
    }
    ui.label(
        "Live, in the simulator: aav_track's mpc, when the sim runs aav_track \
         (tracker:=mpc; pure pursuit, Stanley and LQR went on 26 Nov). The rest are chosen at launch: planner:=, \
         planner_search:=, tracker:=, ndt:=, ndt_ekf:=, voxels:=, speed_loop:= (docs/trials.md).",
    );
}

/// The things' names in the 3D scene: each named thing's words over its top, in a dark
/// box, as the camera sees them (`place`: a point in odom to the window, None off screen).
fn thing_names(
    root: &egui::Ui,
    rect: egui::Rect,
    world: &WorldNews,
    place: impl Fn(Vec3) -> Option<Vec2>,
) {
    let painter = root.painter_at(rect);
    // Below the panel's title, NDT line and legend; and never on a name already drawn
    // (seen 15 Nov: three names in a pile on the header). The farthest first, from the
    // top of the picture down, so a pushed name stays in depth order; a name moved off its
    // thing gets a thin line to it.
    let clear_top = rect.top() + NAMES_BELOW;
    let mut labels: Vec<(egui::Pos2, &Thing)> = world
        .things_now(Instant::now())
        .iter()
        .filter(|thing| thing.is_named())
        .filter_map(|thing| {
            let top = Vec3::new(thing.x as f32, thing.y as f32, thing.height as f32 + 0.4);
            let at = place(top).map(|p| egui::pos2(p.x, p.y))?;
            rect.contains(at).then_some((at, thing))
        })
        .collect();
    labels.sort_by(|a, b| a.0.y.total_cmp(&b.0.y));
    let mut placed: Vec<egui::Rect> = Vec::new();
    for (at, thing) in labels {
        let galley = painter.layout_no_wrap(
            thing.label(),
            egui::FontId::proportional(16.0),
            egui::Color32::WHITE,
        );
        let size = galley.size() + egui::vec2(12.0, 6.0);
        let mut back = egui::Rect::from_center_size(at - egui::vec2(0.0, size.y / 2.0), size);
        if back.top() < clear_top {
            back = back.translate(egui::vec2(0.0, clear_top - back.top()));
        }
        while let Some(hit) = placed.iter().find(|r| r.intersects(back)) {
            back = back.translate(egui::vec2(0.0, hit.bottom() + 2.0 - back.top()));
        }
        if !rect.contains_rect(back) {
            continue;
        }
        let colour = rgba_colour(thing.colour());
        if !back.expand(2.0).contains(at) {
            let foot = egui::pos2(back.center().x, back.top());
            painter.line_segment([foot, at], egui::Stroke::new(1.0, colour));
        }
        painter.rect_filled(back, 3.0, egui::Color32::from_black_alpha(190));
        painter.rect_stroke(
            back,
            3.0,
            egui::Stroke::new(2.0, colour),
            egui::StrokeKind::Inside,
        );
        painter.galley(
            back.min + egui::vec2(6.0, 3.0),
            galley,
            egui::Color32::WHITE,
        );
        placed.push(back);
    }
}

/// The 3D view's names start this far below its top: under its title, NDT line and
/// legend (`ndt_line`, `cubes_panel`).
const NAMES_BELOW: f32 = 74.0;

/// A hud_core colour (the things' kinds) for egui.
fn rgba_colour(c: hud_core::theme::Rgba) -> egui::Color32 {
    egui::Color32::from_rgba_unmultiplied(c.r, c.g, c.b, c.a)
}

/// The road ahead's colour for a speed limit: green at the strip's top speed, red at a stop.
fn road_colour(limit: f64, top: f64) -> egui::Color32 {
    let share = feed::speed_share(limit, top);
    egui::Color32::from_rgb(
        (235.0 * (1.0 - share) + 40.0 * share) as u8,
        (40.0 * (1.0 - share) + 210.0 * share) as u8,
        60,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_road_and_the_rings_on_raised_grass_are_ground_the_kerb_stands() {
        use debug_core::cubes::Cube;
        let now = Instant::now();
        let cube = |x: f32, y: f32, z: f32| Cube {
            centre: [x, y, z],
            band: Band::of(Metres(f64::from(z)), Metres(0.0)),
        };
        let scan = |cubes| CubeScan {
            cubes,
            ..CubeScan::default()
        };
        let mut world = WorldNews::default();
        // The voxels node's road, a little above base_link: still ground.
        world.apply(Update::Road(scan(vec![cube(4.8, 1.0, 0.01)])), now);
        assert_eq!(world.road.cubes[0].band, Band::Ground);
        // The kerb beside the road, grass behind it, a wall.
        let cubes = vec![
            cube(5.2, 1.0, 0.31),
            cube(9.0, 1.0, 0.31),
            cube(9.0, 4.0, 1.0),
        ];
        world.apply(Update::Cubes(scan(cubes)), now);
        let bands: Vec<Band> = world.cubes.cubes.iter().map(|c| c.band).collect();
        assert_eq!(bands, [Band::Knee, Band::Ground, Band::Waist]);
        // A newer road away from the kerb: the kerb's cube is flat ground too.
        world.apply(Update::Road(scan(vec![cube(-4.0, 1.0, 0.0)])), now);
        assert_eq!(world.cubes.cubes[0].band, Band::Ground);
        assert!(!Layers::default().ground, "the ground starts hidden");
    }

    #[test]
    fn a_fresh_plan_shows_a_goal_sent_elsewhere() {
        let start = Instant::now();
        let mut world = WorldNews::default();
        assert_eq!(world.goal_elsewhere(start), None);
        world.apply(
            Update::Plan(vec![Point::new(0.0, 0.0), Point::new(14.0, 2.0)]),
            start,
        );
        assert_eq!(world.goal_elsewhere(start), Some(Point::new(14.0, 2.0)));
        let later = start + GOAL_PLAN_FRESH + std::time::Duration::from_millis(1);
        assert_eq!(
            world.goal_elsewhere(later),
            None,
            "a quiet plan: the goal has ended"
        );
        world.apply(Update::Plan(Vec::new()), later);
        assert_eq!(
            world.goal_elsewhere(later),
            None,
            "an empty plan has no end"
        );
    }

    #[test]
    fn every_live_tracker_is_on_the_follower_row_and_only_they_swap() {
        let (name, choices) = ALGORITHMS[FOLLOWER_ROW];
        assert_eq!(name, "Follower");
        for t in Tracker::ALL {
            assert!(choices.contains(&t.name()), "{} missing", t.name());
            assert_eq!(live_tracker(t.name()), Some(t.name()));
        }
        // Chosen at launch, never swapped live.
        for launch_only in ["mppi", "rpp", "mpc_full"] {
            assert_eq!(live_tracker(launch_only), None);
        }
    }
}
