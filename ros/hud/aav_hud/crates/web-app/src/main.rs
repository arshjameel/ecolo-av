//! `aav_web`: the Orin's web page (docs/designs/2026-11-27_web-screens.md): read only, and
//! with `--drive` (D1, Ben 29 Nov) a Drive tab that sends the hardware panel's buttons
//! through ROS's buttons slot, as `hw_panel` does.
//!
//! One page, five tabs, for any browser on the car's network:
//!
//! | Tab | Shows |
//! |---|---|
//! | Car | each sensor and actuator: OK, STALE or NEVER, its rate, its numbers |
//! | Hops | what ROS asked (ego, the mux), what CORTEX wrote, what the ESP32 got: 60 s graphs, each hop's verdict, the counts that prove the wire |
//! | Nodes | every node the profile expects (from `docs/interfaces.yaml`): RUNNING, OTHER NODE or MISSING, its topics, and for trouble a "why" dropdown: the likely cause and the next check ([`nodes`], [`why`]) |
//! | ROS | every topic against `docs/interfaces.yaml` for a profile: LIVE, MISSING, WRONG TYPE, QUIET, NOT IN CONTRACT |
//! | Drive | SPEED + / −, ◀ ▶, CENTRE, STOP, GO held, E-STOP: panel-core's buttons and gate ([`drive`]); only with `--drive`, and speed only on SIM and BENCH |
//!
//! Node `web` (topic names as `hw_panel`'s, from `--config` or its parameters):
//!
//! | Direction | What |
//! |---|---|
//! | sub | `hw_panel`'s subscriptions (aav_hud README): `/vehicle/status`, the actuators, the sensors, `/system/source`, `/safety/estop`, `/control/cmd_vel`, `/ego/actuator_cmd`, `/control/car/actuator_cmd`, `/control/car/link_frame`, `/vehicle/esp32/uplink_health`... |
//! | reads | the graph once a second: topics, types, publishers, nodes |
//! | sub | for the Nodes view, only timed: the profile's needed `nav_msgs/Odometry` topics (the EKFs, navsat_transform's) and `/map` (latched) |
//! | reads | `--esp32 ws://HOST:PORT/ws`: the ESP32's status lines, straight from the board |
//! | pub | without `--drive`: **nothing** (only rclrs's own `/rosout` and `/parameter_events`) |
//! | pub | with `--drive`: `buttons_topic` `/drivers/buttons/cmd_vel` (`TwistStamped`, twist_mux slot 45; only while GO is held, then 0.5 s of zeros, 10 a second) and `estop_topic` `/safety/estop` (only `true`, five times) |
//! | serves | HTTP on `--bind`:`--port` (127.0.0.1:8780): `/` the page, `/api/snapshot` the JSON; with `--drive`, `POST /api/drive?do=<name>` (`speed_up`, `speed_down`, `left`, `right`, `centre`, `stop`, `go`, `up`, `estop`), from this page's own origin only |
//!
//! The logic is in `contract`, `nodes`, `why` and `snapshot` (no ROS); the news is panel-feed's.

// Without ROS only the tests use the snapshot: the program itself needs the node.
#![cfg_attr(not(feature = "ros"), allow(dead_code))]

mod contract;
mod drive;
mod nodes;
mod snapshot;
mod why;

use std::{
    net::SocketAddr,
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc, Arc, Mutex, RwLock,
    },
    time::Instant,
};

use anyhow::{bail, Context as _, Result};

/// The page: plain HTML and JS, no library, nothing from the internet (the car is offline),
/// before [`page`] puts the shared look in.
const PAGE: &str = include_str!("../web/index.html");
/// The AAV pages' one stylesheet, raven and header script, shared with the ESP32's page.
const AAV_CSS: &str =
    include_str!("../../../../../../firmware/spine/boards/esp32-umod/web/aav.css");
const RAVEN: &str =
    include_str!("../../../../../../firmware/spine/boards/esp32-umod/web/raven.svg");
const AAV_JS: &str = include_str!("../../../../../../firmware/spine/boards/esp32-umod/web/aav.js");

/// The page as served: the shared look in its three places.
fn page() -> String {
    PAGE.replacen("/*AAV_CSS*/", AAV_CSS, 1)
        .replacen("<!--AAV_RAVEN-->", RAVEN.trim_end(), 1)
        .replacen("/*AAV_JS*/", AAV_JS, 1)
}
/// The contract built in: `--contract` reads another.
const CONTRACT: &str = include_str!("../../../../../../docs/interfaces.yaml");

/// The command line.
#[derive(Debug, Clone)]
struct Options {
    bind: String,
    port: u16,
    profile: String,
    contract: Option<PathBuf>,
    config: Option<PathBuf>,
    esp32: Option<String>,
    /// `--drive`: the Drive tab sends (off by default; the launch's `drive:=`).
    drive: bool,
    /// `--expected PROFILE`: print the topics the profile needs live, and stop.
    expected: bool,
}

impl Options {
    fn parse(args: &[String]) -> Result<Self> {
        let mut o = Self {
            bind: "127.0.0.1".into(),
            port: 8780,
            profile: "car".into(),
            contract: None,
            config: None,
            esp32: None,
            drive: false,
            expected: false,
        };
        let mut it = args.iter().skip(1);
        while let Some(a) = it.next() {
            if a == "--ros-args" {
                break;
            }
            let mut value = || it.next().with_context(|| format!("{a} needs a value"));
            match a.as_str() {
                "--bind" => o.bind = value()?.clone(),
                "--port" => o.port = value()?.parse().context("--port")?,
                "--profile" => o.profile = value()?.clone(),
                "--contract" => o.contract = Some(value()?.into()),
                "--config" => o.config = Some(value()?.into()),
                "--expected" => {
                    o.profile = value()?.clone();
                    o.expected = true;
                }
                "--esp32" => o.esp32 = Some(value()?.clone()).filter(|u| !u.is_empty()),
                "--drive" => o.drive = true,
                "-h" | "--help" => {
                    println!("{}", HELP);
                    std::process::exit(0);
                }
                other => bail!("unknown option {other}\n{HELP}"),
            }
        }
        if !contract::PROFILES.contains(&o.profile.as_str()) {
            bail!("--profile {}: one of {:?}", o.profile, contract::PROFILES);
        }
        Ok(o)
    }
}

const HELP: &str = "aav_web [--bind 127.0.0.1] [--port 8780] [--profile car|virtual|sim|...] \
[--contract docs/interfaces.yaml] [--config hw_panel.yaml] [--esp32 ws://HOST:PORT/ws] [--drive] [--ros-args ...]
Read only: serves the page and /api/snapshot; publishes nothing.
--drive: the Drive tab sends the hardware panel's buttons (/drivers/buttons/cmd_vel, twist_mux 45)
and its E-STOP; speed only on SIM and BENCH. Off by default: never on the car unless asked.
aav_web --expected PROFILE: the topics the profile needs live, one a line (as check_graph.py).";

/// The latest snapshot, as JSON, for every request.
type Latest = Arc<RwLock<Arc<String>>>;

fn main() -> Result<()> {
    let args: Vec<String> = std::env::args().collect();
    let opts = Options::parse(&args)?;
    let contract = match &opts.contract {
        Some(path) => contract::Contract::from_yaml(
            &std::fs::read_to_string(path).with_context(|| format!("{}", path.display()))?,
        )?,
        None => contract::Contract::from_yaml(CONTRACT)?,
    };
    if opts.expected {
        contract
            .must_be_live(&opts.profile)
            .for_each(|t| println!("{t}"));
        return Ok(());
    }
    let latest: Latest = Arc::new(RwLock::new(Arc::new("{}".to_owned())));
    let stop = Arc::new(AtomicBool::new(false));
    let (inputs_tx, inputs) = mpsc::channel();
    let feed = feed::start(
        args,
        &opts,
        contract,
        Arc::clone(&latest),
        Arc::clone(&stop),
        inputs,
    )?;
    let addr: SocketAddr = format!("{}:{}", opts.bind, opts.port)
        .parse()
        .context("--bind and --port")?;
    let drive = opts.drive.then_some(Mutex::new(inputs_tx));
    let served = serve(addr, latest, Arc::clone(&stop), drive);
    stop.store(true, Ordering::SeqCst);
    let _ = feed.join();
    served
}

/// What the page's Drive tab hands the feed thread: an input and when it came.
type DriveInputs = mpsc::Sender<(drive::Input, Instant)>;

/// Whether a write comes from this page itself: an `Origin`, when sent, must be
/// `http://` and this request's own `Host` (another web site can't drive the car).
fn same_origin(host: Option<&str>, origin: Option<&str>) -> bool {
    match (host, origin) {
        (Some(host), Some(origin)) => origin.strip_prefix("http://") == Some(host),
        (Some(_), None) => true,
        (None, _) => false,
    }
}

/// `POST /api/drive?do=<name>`: one Drive input, or why not.
fn drive_reply(
    drive: Option<&Mutex<DriveInputs>>,
    query: Option<&str>,
    host: Option<&str>,
    origin: Option<&str>,
) -> (u16, &'static str) {
    let Some(tx) = drive else {
        return (
            403,
            "the Drive tab is off: aav_web --drive (drive:=true) turns it on",
        );
    };
    if !same_origin(host, origin) {
        return (403, "the Drive tab works only from its own page");
    }
    let input = query
        .into_iter()
        .flat_map(|q| q.split('&'))
        .find_map(|pair| pair.strip_prefix("do="))
        .and_then(drive::Input::from_name);
    let Some(input) = input else {
        return (
            400,
            "do: speed_up, speed_down, left, right, centre, stop, go, up or estop",
        );
    };
    let sent = tx
        .lock()
        .map(|tx| tx.send((input, Instant::now())).is_ok())
        .unwrap_or(false);
    if sent {
        (200, "{\"ok\":true}")
    } else {
        (503, "the feed has stopped")
    }
}

/// The web server, until `stop`.
fn serve(
    addr: SocketAddr,
    latest: Latest,
    stop: Arc<AtomicBool>,
    drive: Option<Mutex<DriveInputs>>,
) -> Result<()> {
    use axum::{
        http::{header, HeaderMap, StatusCode, Uri},
        response::{Html, IntoResponse},
        routing::{get, post},
        Router,
    };
    let runtime = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()?;
    let drive_on = drive.is_some();
    runtime.block_on(async move {
        let html: Arc<str> = page().into();
        let drive = Arc::new(drive);
        // GET only, but for the Drive tab's one POST (refused without --drive).
        let app = Router::new()
            .route("/", get(move || async move { Html(html.to_string()) }))
            .route(
                "/api/drive",
                post(move |uri: Uri, headers: HeaderMap| {
                    let drive = Arc::clone(&drive);
                    async move {
                        let h = |name| headers.get(name).and_then(|v| v.to_str().ok());
                        let (code, text) = drive_reply(
                            drive.as_ref().as_ref(),
                            uri.query(),
                            h(header::HOST),
                            h(header::ORIGIN),
                        );
                        let code = StatusCode::from_u16(code).unwrap_or(StatusCode::FORBIDDEN);
                        (code, [(header::CACHE_CONTROL, "no-store")], text)
                    }
                }),
            )
            .route(
                "/api/snapshot",
                get(move || {
                    let latest = Arc::clone(&latest);
                    async move {
                        let json = latest
                            .read()
                            .map(|j| Arc::clone(&j))
                            .unwrap_or_else(|p| Arc::clone(&p.into_inner()));
                        (
                            [
                                (header::CONTENT_TYPE, "application/json"),
                                (header::CACHE_CONTROL, "no-store"),
                            ],
                            json.as_str().to_owned(),
                        )
                    }
                }),
            )
            .fallback(|| async { (StatusCode::NOT_FOUND, "not here").into_response() });
        let listener = tokio::net::TcpListener::bind(addr)
            .await
            .with_context(|| format!("listening on {addr}"))?;
        println!(
            "aav_web: http://{addr}/ ({})",
            if drive_on {
                "the Drive tab sends: --drive"
            } else {
                "read only"
            }
        );
        axum::serve(listener, app)
            .with_graceful_shutdown(async move {
                while !stop.load(Ordering::SeqCst) {
                    tokio::time::sleep(std::time::Duration::from_millis(200)).await;
                }
            })
            .await
            .context("serving")
    })
}

#[cfg(feature = "ros")]
mod feed {
    //! The news, on a thread of its own: ROS (listen-only) and the ESP32's lines into the
    //! panel's state every 5 ms, then a snapshot five times a second.

    use std::{
        sync::{
            atomic::{AtomicBool, Ordering},
            Arc,
        },
        thread::{self, JoinHandle},
        time::{Duration, Instant},
    };

    use anyhow::{Context as _, Result};
    use panel_core::{
        config::PanelConfig,
        state::{PanelState, Update},
        vehicle::Vehicle,
    };
    use panel_feed::{
        esp32::Esp32Reader,
        ros::{RosSource, Watch, WatchKind},
        source::DataSource as _,
    };

    use crate::{
        contract::{Contract, Seen},
        drive::{self, WebDrive},
        nodes,
        snapshot::{self, Ros},
        Latest, Options,
    };

    /// How often the news is taken: an update's time is when it was taken, so this is the
    /// delays' resolution.
    const DRAIN: Duration = Duration::from_millis(5);
    /// How often the page's snapshot is made.
    const EVERY: Duration = Duration::from_millis(200);

    pub fn start(
        args: Vec<String>,
        opts: &Options,
        contract: Contract,
        latest: Latest,
        stop: Arc<AtomicBool>,
        inputs: std::sync::mpsc::Receiver<(drive::Input, Instant)>,
    ) -> Result<JoinHandle<()>> {
        let mut config = match &opts.config {
            Some(path) => PanelConfig::from_yaml(
                &std::fs::read_to_string(path).with_context(|| format!("{}", path.display()))?,
            )?,
            None => PanelConfig::default(),
        };
        if let Some(url) = &opts.esp32 {
            config.esp32_url = url.clone();
        }
        // The Nodes view's timed topics: the EKFs, navsat_transform's odometry, the map.
        let watched = nodes::watch_list(&contract, &opts.profile);
        let watch: Vec<Watch> = watched
            .iter()
            .map(|(topic, latched)| Watch {
                topic: topic.clone(),
                kind: if *latched {
                    WatchKind::LatchedGrid
                } else {
                    WatchKind::Odometry
                },
            })
            .collect();
        // Read only, or (--drive) a listener that also sends the buttons and the E-STOP.
        let (mut ros, config) = if opts.drive {
            println!(
                "aav_web: the Drive tab is ON (--drive): /drivers/buttons/cmd_vel, /safety/estop"
            );
            RosSource::listen_and_drive(args, config, "web", watch)?
        } else {
            RosSource::listen(args, config, "web", watch)?
        };
        let mut drive = WebDrive::new(opts.drive, &config, &Vehicle::default());
        let mut esp32 = match config.esp32().context("esp32_url")? {
            Some(url) => {
                println!("aav_web: reading the ESP32's status lines from {url} (read only)");
                Some(Esp32Reader::start(url)?)
            }
            None => None,
        };
        let profile = opts.profile.clone();
        let mut state = PanelState::new(config.stale_after());
        state
            .graphs
            .set_frame_steering_sign(config.frame_steering_sign);
        Ok(thread::Builder::new().name("feed".into()).spawn(move || {
            let mut next_snapshot = Instant::now();
            while !stop.load(Ordering::SeqCst) && !ros.has_stopped() {
                let now = Instant::now();
                for update in ros.drain(now) {
                    if let Update::Mux(c) = &update {
                        drive.observe_mux(*c, now);
                    }
                    state.apply(update, now);
                }
                for (input, at) in inputs.try_iter() {
                    drive.input(input, at);
                }
                if drive.is_enabled() {
                    let seen = drive::Seen {
                        kind: state.kind(),
                        estop: state.estop_on(),
                        steer: state.seen_steer(now),
                        speed: state.seen_speed(now),
                        no_timeout_lock: state.no_timeout_lock,
                    };
                    let command = drive.step(&seen, now);
                    if drive.take_estop() {
                        ros.press_estop();
                    }
                    // Sent only while this loop runs (hud-core's heartbeat, 10 a second).
                    ros.frame_drawn(command, None);
                }
                if let Some(e) = esp32.as_mut() {
                    for update in e.drain() {
                        state.apply(update, now);
                    }
                }
                if now >= next_snapshot {
                    next_snapshot = now + EVERY;
                    let seen: Option<Vec<Seen>> = ros.topics().map(|t| {
                        t.into_iter()
                            .map(|t| Seen {
                                name: t.name,
                                types: t.types,
                                publishers: t.publishers,
                                publisher_nodes: t.publisher_nodes,
                            })
                            .collect()
                    });
                    let ros_tab = Ros::judge(&contract, &profile, seen.as_deref());
                    let on_graph = ros.nodes();
                    let graph = seen
                        .as_deref()
                        .zip(on_graph.as_deref())
                        .map(|(topics, nodes)| nodes::Graph { topics, nodes });
                    let facts = snapshot::facts(&state, &config, &watched, &ros.heard(), now);
                    let nodes_view = nodes::judge(&contract, &profile, graph, &facts);
                    let snap = snapshot::WithDrive {
                        snapshot: snapshot::build(&state, ros_tab, nodes_view, now),
                        drive: drive.view(),
                    };
                    if let Ok(json) = serde_json::to_string(&snap) {
                        if let Ok(mut l) = latest.write() {
                            *l = Arc::new(json);
                        }
                    }
                }
                thread::sleep(DRAIN);
            }
            // Ctrl-C (the node's handler) or the node failed: the server stops too.
            stop.store(true, Ordering::SeqCst);
        })?)
    }
}

#[cfg(not(feature = "ros"))]
mod feed {
    use std::{
        sync::{atomic::AtomicBool, Arc},
        thread::JoinHandle,
    };

    use anyhow::{bail, Result};

    use crate::{contract::Contract, drive::Input, Latest, Options};

    pub fn start(
        _args: Vec<String>,
        _opts: &Options,
        _contract: Contract,
        _latest: Latest,
        _stop: Arc<AtomicBool>,
        _inputs: std::sync::mpsc::Receiver<(Input, std::time::Instant)>,
    ) -> Result<JoinHandle<()>> {
        bail!("aav_web was built without ROS (--no-default-features): only its tests run")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(a: &[&str]) -> Vec<String> {
        std::iter::once("aav_web")
            .chain(a.iter().copied())
            .map(str::to_owned)
            .collect()
    }

    #[test]
    fn the_defaults_listen_on_this_computer_only() {
        let o = Options::parse(&args(&[])).expect("ok");
        assert_eq!(
            (o.bind.as_str(), o.port, o.profile.as_str()),
            ("127.0.0.1", 8780, "car")
        );
        let o = Options::parse(&args(&[
            "--profile",
            "virtual",
            "--esp32",
            "",
            "--ros-args",
            "-r",
            "x",
        ]))
        .expect("ok");
        assert_eq!(o.profile, "virtual");
        assert!(o.esp32.is_none());
        assert!(Options::parse(&args(&["--profile", "moon"])).is_err());
        assert!(Options::parse(&args(&["--port"])).is_err());
    }

    #[test]
    fn the_page_reads_the_snapshot_and_writes_only_the_drive_tab() {
        let page = page();
        assert!(page.contains("/api/snapshot"));
        // Its one write: the Drive tab's POST to /api/drive.
        assert_eq!(page.matches("method: \"POST\"").count(), 1);
        assert!(page.contains("\"/api/drive?do=\""));
        for verb in ["DELETE", "PUT", "WebSocket", "XMLHttpRequest"] {
            assert!(!page.contains(verb), "the page has {verb}");
        }
        assert!(
            !page.contains("http://") && !page.contains("https://"),
            "the page loads from the internet"
        );
        for marker in ["/*AAV_CSS*/", "<!--AAV_RAVEN-->", "/*AAV_JS*/"] {
            assert!(!page.contains(marker), "{marker} left in");
        }
        assert!(page.contains("#E91C24") && page.contains("class=\"raven\""));
        // The Nodes tab: its rows and the "why" dropdown, drawn from the snapshot's nodes.
        assert!(page.contains("data-tab=\"nodes\"") && page.contains("<details class=\"why"));
        assert!(page.contains("s.nodes"));
    }

    #[test]
    fn drive_is_off_by_default_and_from_its_own_page_only() {
        assert!(!Options::parse(&args(&[])).expect("ok").drive);
        assert!(Options::parse(&args(&["--drive"])).expect("ok").drive);
        let host = Some("127.0.0.1:8780");
        let (code, why) = drive_reply(None, Some("do=go"), host, None);
        assert_eq!(code, 403, "{why}");
        let (tx, rx) = mpsc::channel();
        let on = Mutex::new(tx);
        assert_eq!(drive_reply(Some(&on), Some("do=go"), host, None).0, 200);
        assert_eq!(
            drive_reply(
                Some(&on),
                Some("do=speed_up"),
                host,
                Some("http://127.0.0.1:8780")
            )
            .0,
            200
        );
        assert_eq!(
            drive_reply(Some(&on), Some("do=go"), host, Some("http://evil.example")).0,
            403
        );
        assert_eq!(drive_reply(Some(&on), Some("do=fly"), host, None).0, 400);
        assert_eq!(drive_reply(Some(&on), None, None, None).0, 403, "no Host");
        let got: Vec<drive::Input> = rx.try_iter().map(|(i, _)| i).collect();
        assert_eq!(
            got,
            [
                drive::Input::Go,
                drive::Input::Press(panel_core::buttons::Press::SpeedUp)
            ]
        );
    }

    #[test]
    fn the_built_in_contract_reads() {
        assert!(
            contract::Contract::from_yaml(CONTRACT)
                .expect("reads")
                .len()
                > 50
        );
    }
}
