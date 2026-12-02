//! Write the lanes, stops and objects layers into a tiles folder (map-tiles,
//! `docs/map-tiles.md`). `pixi run campus` runs it after `chunk-map` and `ndt-chunks`.
//!
//! ```text
//! tile-layers <tiles> [--osm FILE] [--datum LAT,LON] [--stops LANES_YAML] [--objects OBJECTS_YAML]
//! ```
//!
//! `--osm`: a Lanelet2 map, cut into `lanes/` and named in the manifest as the road graph.
//! `--stops`: a `lanes.yaml` with `stops:`. `--objects`: a world's `objects.yaml`.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Instant;

use lanelet_map::Origin;
use map_tiles::items::{objects_from_world_yaml, stops_from_lanes_yaml};
use map_tiles::write::{relative_road_graph, write_layers, Sources};

const USAGE: &str = "usage: tile-layers <tiles> [--osm FILE] [--datum LAT,LON] \
                     [--stops LANES_YAML] [--objects OBJECTS_YAML]";

#[derive(Debug, Default)]
struct Args {
    tiles: PathBuf,
    osm: Option<PathBuf>,
    datum: Option<[f64; 2]>,
    stops: Option<PathBuf>,
    objects: Option<PathBuf>,
}

fn parse(mut args: impl Iterator<Item = String>) -> Result<Args, String> {
    let mut out = Args::default();
    let mut tiles = None;
    while let Some(arg) = args.next() {
        let mut value = || args.next().ok_or_else(|| format!("{arg} needs a value"));
        match arg.as_str() {
            "--osm" => out.osm = Some(value()?.into()),
            "--stops" => out.stops = Some(value()?.into()),
            "--objects" => out.objects = Some(value()?.into()),
            "--datum" => {
                let text = value()?;
                let v: Vec<f64> = text
                    .split(',')
                    .map(|s| s.trim().parse())
                    .collect::<Result<_, _>>()
                    .map_err(|_| format!("--datum {text}: LAT,LON in degrees"))?;
                let [lat, lon] = v[..] else {
                    return Err(format!("--datum {text}: two numbers"));
                };
                out.datum = Some([lat, lon]);
            }
            other if other.starts_with("--") => return Err(format!("unknown option {other}")),
            other => tiles = Some(PathBuf::from(other)),
        }
    }
    out.tiles = tiles.ok_or("which tiles folder? (one with a chunks.yaml)")?;
    Ok(out)
}

fn read(path: &Path) -> Result<String, String> {
    fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))
}

fn run(args: &Args) -> Result<(), String> {
    let started = Instant::now();
    let osm = args.osm.as_deref().map(read).transpose()?;
    let stops = match &args.stops {
        Some(path) => Some(
            stops_from_lanes_yaml(&read(path)?).map_err(|e| format!("{}: {e}", path.display()))?,
        ),
        None => None,
    };
    let objects = match &args.objects {
        Some(path) => Some(
            objects_from_world_yaml(&read(path)?)
                .map_err(|e| format!("{}: {e}", path.display()))?,
        ),
        None => None,
    };
    let origin = args
        .datum
        .map_or_else(Origin::default, |[lat, lon]| Origin { lat, lon });
    let sources = Sources {
        lanes: osm.as_deref().map(|text| (text, origin)),
        stops: stops.as_deref(),
        objects: objects.as_deref(),
        road_graph: args
            .osm
            .as_deref()
            .map(|graph| relative_road_graph(&args.tiles, graph)),
        datum: args.datum,
    };
    let manifest = write_layers(&args.tiles, &sources).map_err(|e| e.to_string())?;
    let counts: Vec<String> = manifest
        .layers
        .iter()
        .map(|(layer, n)| format!("{layer} {n}"))
        .collect();
    println!(
        "tile-layers: {} (version {}): {} chunk files; {:.1} s",
        args.tiles.display(),
        manifest.version,
        counts.join(", "),
        started.elapsed().as_secs_f64()
    );
    Ok(())
}

fn main() -> ExitCode {
    match parse(std::env::args().skip(1)).and_then(|args| run(&args)) {
        Ok(()) => ExitCode::SUCCESS,
        Err(why) => {
            eprintln!("tile-layers: {why}\n{USAGE}");
            ExitCode::FAILURE
        }
    }
}
