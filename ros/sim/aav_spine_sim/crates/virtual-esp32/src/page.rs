//! The virtual ESP32's page, as plain request in, reply out (no sockets here): the
//! board's own status page and its routes, as `esp32_page.py` serves them, and the
//! bench's Controls, Measure and Tests (`bench.html`).
//!
//! | Path | Gives |
//! |---|---|
//! | `GET /` | the board's page (`boards/esp32-umod/page.html`), with a link to `/bench` |
//! | `GET /status.json`, `/health`, `/config` | the latest `status`, `health`, `config` line |
//! | `GET /scan` | the four devices the stand-in bus has |
//! | `GET /ws` | the status lines, as a WebSocket ([`Reply::Stream`]) |
//! | `GET /bench` | Drive, Calibration, Graphs, Measure, Tests |
//! | `GET /bench.json` | the bench now: asked and measured, GO, the e-stop, the calibration tab, the odometer, the test |
//! | `GET /live.json?since=<ms>` | the graphs' points after `since` (all without it) |
//! | `GET /trace.json` | the latest recording, and its step responses |
//! | `POST /press?button=<name>` | a Drive press (`bench-core`'s names: `speed_up`, `speed_down`, `left`, `right`, `centre`, `stop`, `brake_on`, `brake_off`, `estop`, `release`) |
//! | `GET /drive` | the drive socket ([`Reply::Drive`]): the page's GO and heartbeat as text messages, `go` (every 50 ms while held), `up`, `alive` (every 250 ms); closed, or a second quiet: out of the test mode, the asked speed forgotten (D3) |
//! | `POST /go`, `/go/stop` | GO's heartbeat and GO let go, as the socket's `go` and `up` (for curl and the tests; the page uses the socket) |
//! | `POST /alive` | the page's heartbeat, as the socket's `alive` (none for 1 s: out of the test mode) |
//! | `POST /cal?press=<name>` | a Calibration press (`limp`, `hold`, `step_left`, `step_right`, `mark_left`, `mark_centre`, `mark_right`, `clear_marks`, `check`, `end`) |
//! | `POST /leave` | the page let go: the calibration ends, out of the test mode |
//! | `POST /measure/reset`, `/measure/tape?m=<metres>` | the Measure tab's RESET, and its tape (empty: cleared) |
//! | `POST /test/start?name=<test>`, `/test/heartbeat`, `/test/stop` | a hardware test (`steering_steps`, `brake_travel`, `throttle_spin_up`), held like a button |
//!
//! **The writes** (the posts and the drive socket): only from this computer (the `Host`, and the `Origin` if sent, must be
//! `127.0.0.1` or `localhost` on this port, so another web site can't post here), and
//! only on the simulator's clock ([`Page::writes`]). Otherwise `403`.

use std::fmt::Write as _;

use bench_core::calibration::{
    CalPress, CantCheck, Mark, MeasurementError, Mode as CalMode, NotReady, Note,
    Outcome as CheckOutcome, Stop,
};
use bench_core::controls::{Press, Refused, Zeroed, SPEED_MAX, SPEED_STEP, STEER_STEP};
use bench_core::hardware::{BenchTest, Failure, Progress, Verdict};
use bench_core::measure::{NotYet, WheelCheck};
use bench_core::step::{Response, Why};
use legacy_link::{CalState, Refusal};
use spine_core::TestRequest;

use crate::{Actuator, Phase, TestRefused, VirtualEsp32};

/// The board's own page.
pub const BOARD_PAGE: &str =
    include_str!("../../../../../../firmware/spine/boards/esp32-umod/page.html");
/// The bench's page: Drive, Calibration, Graphs, Measure, Tests, before [`bench_page`]
/// puts the shared look in.
pub const BENCH_PAGE: &str = include_str!("../bench.html");
/// The AAV pages' one stylesheet, the raven and the header's script (the board's
/// `web/`: the ESP32's page and the Orin's share them).
pub const AAV_CSS: &str =
    include_str!("../../../../../../firmware/spine/boards/esp32-umod/web/aav.css");
/// Our own raven, drawn for the AAV pages (not Carleton's or the Ravens' mark).
pub const RAVEN: &str =
    include_str!("../../../../../../firmware/spine/boards/esp32-umod/web/raven.svg");
/// The header's script: the status words and SUN (high contrast).
pub const AAV_JS: &str =
    include_str!("../../../../../../firmware/spine/boards/esp32-umod/web/aav.js");

/// A page with the shared look put in: `/*AAV_CSS*/`, `<!--AAV_RAVEN-->`, `/*AAV_JS*/`.
#[must_use]
pub fn with_look(page: &str) -> String {
    page.replacen("/*AAV_CSS*/", AAV_CSS, 1)
        .replacen("<!--AAV_RAVEN-->", RAVEN.trim_end(), 1)
        .replacen("/*AAV_JS*/", AAV_JS, 1)
}

/// The bench's page as served, made once.
#[must_use]
pub fn bench_page() -> &'static str {
    static PAGE: std::sync::OnceLock<String> = std::sync::OnceLock::new();
    PAGE.get_or_init(|| with_look(BENCH_PAGE))
}
/// The link the board's page gets, to the bench.
const NAV: &str = "<p style=\"margin:0 0 8px;font:14px system-ui,sans-serif\">The virtual \
                   car's ESP32: <a href=\"/bench\">Controls, Measure, Tests</a></p>";

/// The HTTP methods the page uses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Method {
    /// Read.
    Get,
    /// A write.
    Post,
    /// Anything else.
    Other,
}

/// One request's head.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Request {
    /// Its method.
    pub method: Method,
    /// Its path, without the query.
    pub path: String,
    /// The query's pairs, as sent (no percent decoding: the names are plain).
    pub query: Vec<(String, String)>,
    /// The headers, names in lower case.
    pub headers: Vec<(String, String)>,
}

impl Request {
    /// Reads a request's head (up to the blank line). None if it isn't one.
    #[must_use]
    pub fn parse(head: &str) -> Option<Request> {
        let mut lines = head.split("\r\n");
        let mut first = lines.next()?.split(' ');
        let method = match first.next()? {
            "GET" => Method::Get,
            "POST" => Method::Post,
            _ => Method::Other,
        };
        let target = first.next()?;
        let (path, query) = target.split_once('?').unwrap_or((target, ""));
        let query = query
            .split('&')
            .filter(|p| !p.is_empty())
            .map(|p| {
                let (k, v) = p.split_once('=').unwrap_or((p, ""));
                (k.to_string(), v.to_string())
            })
            .collect();
        let headers = lines
            .filter_map(|l| l.split_once(':'))
            .map(|(k, v)| (k.trim().to_ascii_lowercase(), v.trim().to_string()))
            .collect();
        Some(Request {
            method,
            path: path.to_string(),
            query,
            headers,
        })
    }

    /// A header's value.
    #[must_use]
    pub fn header(&self, name: &str) -> Option<&str> {
        self.headers
            .iter()
            .find(|(k, _)| k == name)
            .map(|(_, v)| v.as_str())
    }

    /// A query value.
    #[must_use]
    pub fn arg(&self, name: &str) -> Option<&str> {
        self.query
            .iter()
            .find(|(k, _)| k == name)
            .map(|(_, v)| v.as_str())
    }
}

/// What to answer.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Reply {
    /// A body: the status line's code and words, its content type, the bytes.
    Body {
        /// `200 OK`, `404 Not Found`...
        status: &'static str,
        /// Its `Content-Type`.
        kind: &'static str,
        /// The body.
        body: Vec<u8>,
    },
    /// Upgrade to the status lines' WebSocket, with this accept key.
    Stream(String),
    /// Upgrade to the drive socket (GO and the page's heartbeat, D3), with this accept key.
    Drive(String),
}

impl Reply {
    fn json(body: String) -> Self {
        Reply::Body {
            status: "200 OK",
            kind: "application/json",
            body: body.into_bytes(),
        }
    }

    fn text(status: &'static str, text: &str) -> Self {
        Reply::Body {
            status,
            kind: "text/plain",
            body: format!("{text}\n").into_bytes(),
        }
    }

    /// The whole HTTP reply for a body (`Connection: close`); none for a stream.
    #[must_use]
    pub fn http(&self) -> Option<Vec<u8>> {
        let Reply::Body { status, kind, body } = self else {
            return None;
        };
        let mut out = format!(
            "HTTP/1.1 {status}\r\nContent-Type: {kind}\r\nContent-Length: {}\r\n\
             Cache-Control: no-store\r\nConnection: close\r\n\r\n",
            body.len()
        )
        .into_bytes();
        out.extend_from_slice(body);
        Some(out)
    }
}

/// The latest line of each kind the routes give, kept from the ticks' lines.
#[derive(Debug, Clone, Default)]
pub struct Latest {
    status: Option<String>,
    health: Option<String>,
    config: Option<String>,
}

impl Latest {
    /// Keep what a tick's lines hold.
    pub fn keep(&mut self, lines: &[String]) {
        for line in lines {
            let slot = if line.starts_with("{\"t\":\"status\"") {
                &mut self.status
            } else if line.starts_with("{\"t\":\"health\"") {
                &mut self.health
            } else if line.starts_with("{\"t\":\"config\"") {
                &mut self.config
            } else {
                continue;
            };
            *slot = Some(line.clone());
        }
    }
}

/// The page's settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Page {
    /// The port it serves on (127.0.0.1 only).
    pub port: u16,
    /// Writes allowed: true only on the simulator's clock.
    pub writes: bool,
}

impl Page {
    /// The reply to `req`, at `now_ms` on the board's clock.
    pub fn route(
        &self,
        req: &Request,
        esp: &mut VirtualEsp32,
        latest: &Latest,
        now_ms: u32,
    ) -> Reply {
        match (req.method, req.path.as_str()) {
            (Method::Get, "/ws") => match websocket_key(req) {
                Some(key) => Reply::Stream(crate::ws::accept_key(key)),
                None => Reply::text("400 Bad Request", "a WebSocket only"),
            },
            (Method::Get, "/drive") => match self.refusal(req) {
                Some(no) => no,
                None => match websocket_key(req) {
                    Some(key) => Reply::Drive(crate::ws::accept_key(key)),
                    None => Reply::text("400 Bad Request", "a WebSocket only"),
                },
            },
            (Method::Get, "/") => Reply::Body {
                status: "200 OK",
                kind: "text/html",
                body: BOARD_PAGE
                    .replacen(
                        "<div class=\"viz-root\">",
                        &format!("<div class=\"viz-root\">{NAV}"),
                        1,
                    )
                    .into_bytes(),
            },
            (Method::Get, "/bench") => Reply::Body {
                status: "200 OK",
                kind: "text/html",
                body: bench_page().as_bytes().to_vec(),
            },
            (Method::Get, "/status.json") => {
                Reply::json(latest.status.clone().unwrap_or_else(|| "{}".into()))
            }
            (Method::Get, "/health") => {
                Reply::json(latest.health.clone().unwrap_or_else(|| "{}".into()))
            }
            (Method::Get, "/config") => {
                Reply::json(latest.config.clone().unwrap_or_else(|| "{}".into()))
            }
            (Method::Get, "/scan") => {
                Reply::json("{\"scan\":\"done\",\"found\":[4,5,12,32]}".into())
            }
            (Method::Get, "/bench.json") => Reply::json(bench_json(esp, now_ms, self.writes)),
            (Method::Get, "/trace.json") => Reply::json(trace_json(esp)),
            (Method::Get, "/live.json") => Reply::json(live_json(
                esp,
                req.arg("since").and_then(|v| v.parse().ok()),
            )),
            (Method::Post, path) => self.write(req, path, esp, now_ms),
            (Method::Get, _) => Reply::text("404 Not Found", "not found"),
            (Method::Other, _) => Reply::text("405 Method Not Allowed", "GET or POST"),
        }
    }

    /// Why a write (a post, or the drive socket) is refused here, if it is.
    fn refusal(&self, req: &Request) -> Option<Reply> {
        if !self.writes {
            return Some(Reply::text(
                "403 Forbidden",
                "the controls work only in the simulator",
            ));
        }
        if !self.local(req) {
            return Some(Reply::text(
                "403 Forbidden",
                "the controls work only from this computer",
            ));
        }
        None
    }

    fn write(&self, req: &Request, path: &str, esp: &mut VirtualEsp32, now_ms: u32) -> Reply {
        if let Some(no) = self.refusal(req) {
            return no;
        }
        match path {
            "/press" => match req.arg("button").and_then(Press::from_name) {
                Some(press) => {
                    esp.press(press, now_ms);
                    ok()
                }
                None => Reply::text(
                    "400 Bad Request",
                    "button: speed_up, speed_down, left, right, centre, stop, brake_on, \
                     brake_off, estop or release",
                ),
            },
            "/go" => {
                esp.go(now_ms);
                ok()
            }
            "/go/stop" => {
                esp.let_go(now_ms);
                ok()
            }
            "/alive" => {
                esp.alive(now_ms);
                ok()
            }
            "/cal" => match req.arg("press").and_then(CalPress::from_name) {
                Some(press) => {
                    esp.cal_press(press, now_ms);
                    ok()
                }
                None => Reply::text(
                    "400 Bad Request",
                    "press: limp, hold, step_left, step_right, mark_left, mark_centre, \
                     mark_right, clear_marks, check or end",
                ),
            },
            "/leave" => {
                esp.leave(now_ms);
                ok()
            }
            "/measure/reset" => {
                esp.measure_reset();
                ok()
            }
            "/measure/tape" => {
                esp.set_tape(req.arg("m").and_then(|m| m.parse().ok()));
                ok()
            }
            "/test/start" => {
                let test = req
                    .arg("name")
                    .and_then(|n| BenchTest::ALL.into_iter().find(|t| t.name() == n));
                match test.map(|t| esp.start_test(t, now_ms)) {
                    Some(Ok(())) => Reply::json("{\"ok\":true}".into()),
                    Some(Err(TestRefused::NotOnStands)) => {
                        Reply::json("{\"ok\":false,\"why\":\"not on stands\"}".into())
                    }
                    Some(Err(TestRefused::Busy)) => {
                        Reply::json("{\"ok\":false,\"why\":\"a test is running\"}".into())
                    }
                    None => Reply::text(
                        "400 Bad Request",
                        "name: steering_steps, brake_travel or throttle_spin_up",
                    ),
                }
            }
            "/test/heartbeat" => {
                esp.test_heartbeat(now_ms);
                Reply::json("{\"ok\":true}".into())
            }
            "/test/stop" => {
                esp.stop_test();
                Reply::json("{\"ok\":true}".into())
            }
            _ => Reply::text("404 Not Found", "not found"),
        }
    }

    /// The request comes from a page on this computer, on this port.
    fn local(&self, req: &Request) -> bool {
        let ours = |host: &str| {
            [
                format!("127.0.0.1:{}", self.port),
                format!("localhost:{}", self.port),
            ]
            .iter()
            .any(|h| h == host)
        };
        let host_ok = req.header("host").is_some_and(ours);
        let origin_ok = req
            .header("origin")
            .is_none_or(|o| o.strip_prefix("http://").is_some_and(ours));
        host_ok && origin_ok
    }
}

/// The client's `Sec-WebSocket-Key`, for an upgrade to a WebSocket.
fn websocket_key(req: &Request) -> Option<&str> {
    req.header("upgrade")
        .is_some_and(|u| u.eq_ignore_ascii_case("websocket"))
        .then(|| req.header("sec-websocket-key"))
        .flatten()
}

fn ok() -> Reply {
    Reply::json("{\"ok\":true}".into())
}

/// A number for JSON: `null` if not finite.
fn num(x: f32) -> String {
    if x.is_finite() {
        format!("{x}")
    } else {
        "null".into()
    }
}

fn cal_name(state: CalState) -> String {
    match state {
        CalState::Off => "off".into(),
        CalState::Limp => "limp".into(),
        CalState::Jog => "jog".into(),
        CalState::Hold => "hold".into(),
        CalState::Return => "return".into(),
        CalState::Refused(why) => format!(
            "refused: {}",
            match why {
                Refusal::Moving => "moving",
                Refusal::NotBraked => "not braked",
                Refusal::NoFeedback => "no feedback",
                Refusal::Estop => "e-stop",
                Refusal::OtherDriver => "the RC or a test drives",
            }
        ),
    }
}

fn verdict_json(v: Verdict) -> String {
    let why = |f: Failure| match f {
        Failure::Timing(Why::NeverMoved) => "never moved".to_string(),
        Failure::Timing(Why::NeverArrived) => "never got 90 % of the way".to_string(),
        Failure::Timing(Why::AlreadyThere) => "already there".to_string(),
        Failure::Off(off) => format!("ended {off:.3} off"),
        Failure::NeverTurned(top) => format!("the wheels never turned (top {top:.3} m/s)"),
        Failure::NeverStopped(end) => format!("the wheels never stopped ({end:.3} m/s)"),
    };
    match v {
        Verdict::Pass => "{\"result\":\"pass\"}".into(),
        Verdict::Fail { step, why: w } => {
            format!(
                "{{\"result\":\"fail\",\"step\":{step},\"why\":\"{}\"}}",
                why(w)
            )
        }
        Verdict::NotMeasured(w) => format!("{{\"result\":\"not measured\",\"why\":\"{w}\"}}"),
    }
}

/// The bench now, for the page.
#[must_use]
pub fn bench_json(esp: &VirtualEsp32, now_ms: u32, writes: bool) -> String {
    let mut s = String::from("{");
    let _ = write!(s, "\"now_ms\":{now_ms},\"writes\":{writes},");
    let _ = write!(s, "\"on_stands\":{},", esp.measured.on_stands);
    let _ = write!(s, "\"drive\":{},", drive_json(esp, now_ms));
    let _ = write!(s, "\"cal\":{},", cal_json(esp));
    let _ = write!(s, "\"odometer\":{},", measure_json(esp));
    if let Some((out, drive, cal)) = esp.last() {
        let _ = write!(
            s,
            "\"mode\":\"{}\",\"armed\":{},\"estop\":{},\"stopped\":{},\"faults\":{},\"steering_target\":{},\"throttle\":{},\"brake\":{},\
             \"devices\":{{\"throttle\":{},\"dac\":{},\"brake\":{},\"reverse\":{},\"steering\":{},\"limp\":{}}},\"calibration\":\"{}\",",
            crate::report::mode(out.mode).name(),
            out.armed,
            esp.estop(),
            out.estop_active,
            out.faults,
            num(out.steering_target),
            num(out.throttle.get()),
            num(out.brake),
            num(drive.throttle),
            drive.dac,
            num(drive.brake),
            drive.reverse,
            num(drive.steering),
            drive.limp,
            cal_name(cal)
        );
    }
    let m = esp.measured;
    let _ = write!(
        s,
        "\"measured\":{{\"speed\":{},\"steering\":{},\"brake\":{},\"counts\":{}}},",
        num(m.speed),
        num(m.steering),
        num(m.brake),
        opt(esp.position())
    );
    let running = esp.running().map_or("null".into(), |(t, p)| {
        let phase = match p {
            Phase::Entering | Phase::Starting => "entering",
            Phase::Running => "running",
            Phase::Leaving => "leaving",
        };
        format!("{{\"name\":\"{}\",\"phase\":\"{phase}\"}}", t.name())
    });
    let _ = write!(s, "\"test\":{running},");
    let outcome = esp.outcome().map_or("null".into(), |o| {
        let progress = match o.progress {
            Progress::Running => "running",
            Progress::Finished => "finished",
            Progress::Stopped => "stopped",
        };
        format!(
            "{{\"name\":\"{}\",\"progress\":\"{progress}\",\"verdict\":{}}}",
            o.test.name(),
            verdict_json(o.verdict)
        )
    });
    let _ = write!(s, "\"outcome\":{outcome}}}");
    s
}

fn opt<T: std::fmt::Display>(v: Option<T>) -> String {
    v.map_or("null".into(), |v| v.to_string())
}

fn text_or_null(v: Option<&str>) -> String {
    v.map_or("null".into(), |t| format!("\"{t}\""))
}

fn request_name(r: TestRequest) -> String {
    match r {
        TestRequest::Exit => "exit".into(),
        TestRequest::Enter => "enter".into(),
        TestRequest::Hold => "hold (brake on)".into(),
        TestRequest::Steering(a) => format!("steering {a:.3} rad"),
        TestRequest::Brake(0.0) => "brake off (coast)".into(),
        TestRequest::Brake(b) => format!("brake {b:.2}"),
        TestRequest::Throttle(t) => format!("throttle {t}"),
    }
}

/// The Drive tab: asked, GO, the e-stop, why less was done.
fn drive_json(esp: &VirtualEsp32, now_ms: u32) -> String {
    let c = esp.controls();
    let refused = c.refused().map(|r| match r {
        Refused::NotOnStands => "a speed only on stands",
        Refused::NoSpeed => "no wheel speed: the spine's test mode needs one",
        Refused::SpineRefused => {
            "the spine refused its test mode (the Pi link streams, a stop, or the car moves)"
        }
        Refused::GoHeld => "let go of GO first",
    });
    let zeroed = c.zeroed().map(|z| match z {
        Zeroed::Estop => "an e-stop",
        Zeroed::LeftTestMode => "the spine left its test mode (faster than 0.5 m/s, or a stop)",
    });
    format!(
        "{{\"asked_speed\":{},\"asked_steer\":{},\"asked_brake\":{},\"go\":{},\"driving\":{},\
         \"needs_release\":{},\"estop\":{},\"in_test\":{},\"page_alive\":{},\"sent\":{},\
         \"refused\":{},\"zeroed\":{},\"speed_step\":{},\"speed_max\":{},\"steer_step\":{},\
         \"max_steering\":{}}}",
        num(c.asked_speed()),
        num(c.asked_steer()),
        c.asked_brake().map_or("null".into(), num),
        c.go_held(now_ms),
        c.driving(now_ms),
        c.needs_release(),
        c.estop(),
        c.in_test(),
        c.page_alive(now_ms),
        text_or_null(c.sent().map(request_name).as_deref()),
        text_or_null(refused),
        text_or_null(zeroed),
        num(SPEED_STEP),
        num(SPEED_MAX),
        num(STEER_STEP),
        num(esp.max_steering()),
    )
}

fn mark_name(m: Mark) -> &'static str {
    match m {
        Mark::Left => "left",
        Mark::Centre => "centre",
        Mark::Right => "right",
    }
}

fn not_ready(n: NotReady) -> &'static str {
    match n {
        NotReady::Estop => "the e-stop is on",
        NotReady::Moving => "the car moves",
        NotReady::SpeedUnknown => "the speed isn't known",
        NotReady::NoPosition => "no steering position",
    }
}

fn marks_error(e: MeasurementError) -> String {
    match e {
        MeasurementError::OutOfRange(m, v) => {
            format!("the {} mark ({v}) is outside 0 to 4095", mark_name(m))
        }
        MeasurementError::NoSpan(span) => {
            format!("the ends are {span} counts apart (under 100): the feedback doesn't change")
        }
        MeasurementError::CentreNotBetween => {
            "the centre is not between the ends: mark it again".into()
        }
    }
}

fn check_text(o: CheckOutcome) -> String {
    match o {
        CheckOutcome::Passed(worst) => format!(
            "PASSED: lock to lock and back, the position within {} counts of the target",
            worst.iter().max().copied().unwrap_or(0)
        ),
        CheckOutcome::Stopped {
            leg,
            why,
            position,
            target,
        } => {
            let why = match why {
                Stop::Resistance(e) => {
                    format!("resistance: the position fell {e} counts behind the target")
                }
                Stop::NoMovement(ms) => format!(
                    "resistance: no movement for {:.1} s while the target moved",
                    ms as f32 / 1000.0
                ),
                Stop::NotArrived(e) => format!("didn't reach the leg's end: {e} counts short"),
                Stop::LostPosition => "the position was lost".into(),
                Stop::Firmware(state) => format!("the link isn't jogging: {}", cal_name(state)),
                Stop::Aborted => "stopped by a press, or the page".into(),
            };
            format!(
                "STOPPED ({}): {why}; at {position} counts, target {target}. Holding there",
                leg.name()
            )
        }
    }
}

fn note_text(n: Note) -> String {
    match n {
        Note::NotNow(why) => format!("not now: {}", not_ready(why)),
        Note::Stopped(why) => format!("stopped: {}", not_ready(why)),
        Note::Limp => "limp: turn the wheels by hand, gently".into(),
        Note::Holding(t) => format!("holding at {t} counts"),
        Note::RangeEnd(t) => {
            format!("{t}: the end of the jog range; use LIMP to go further by hand")
        }
        Note::Marked(m, at) => format!("marked {} at {at} counts", mark_name(m)),
        Note::NoPosition => "can't mark: no position".into(),
        Note::Cleared => "marks cleared".into(),
        Note::Checking => "lock-to-lock check running".into(),
        Note::CantCheck(why) => format!(
            "can't check: {}",
            match why {
                CantCheck::NoMarks => "mark left, centre and right".into(),
                CantCheck::Marks(e) => marks_error(e),
                CantCheck::NoPosition => "no position".into(),
                CantCheck::Outside => "the wheels are outside the limits: step them inside".into(),
            }
        ),
        Note::Checked => "the check ended (below)".into(),
        Note::Ended => "ended: the wheels go back slowly".into(),
    }
}

/// The Calibration tab: its mode, the marks, the limits and the lines to copy.
fn cal_json(esp: &VirtualEsp32) -> String {
    let page = esp.controls().cal();
    let (mode, target, leg) = match *page.mode() {
        CalMode::Off => ("off", None, None),
        CalMode::Limp => ("limp", None, None),
        CalMode::Jog(t) => ("jog", Some(t), None),
        CalMode::Sweep(sw) => ("check", Some(sw.target()), Some(sw.leg().name())),
        CalMode::Ending(_) => ("ending", None, None),
    };
    let limits = match page.limits() {
        None => "null".into(),
        Some(Err(e)) => format!("{{\"error\":\"{}\"}}", marks_error(e)),
        Some(Ok(l)) => {
            let mut warnings = Vec::new();
            if let Some(off) = l.warnings.centre_off {
                warnings.push(format!(
                    "the centre is {off} counts from the middle of the travel: check the linkage"
                ));
            }
            if l.warnings.lopsided {
                warnings.push("the travel is lopsided: the limits use the smaller side".into());
            }
            if let Some(m) = l.warnings.clipped {
                warnings.push(format!(
                    "the {} end reads 0 or 4095: the feedback may be clipped",
                    mark_name(m)
                ));
            }
            let lines = format!(
                "# The ESP32 page's steering calibration. A person copies these, in a pull \
                 request, with the hardware lead.\\n# spine-board Calibration::TODAY, steering\\n\
                 centre: {},\\nmin: {},\\nmax: {},\\n# steering left raises the count: {}\\n",
                l.centre,
                l.lo,
                l.hi,
                l.sign > 0
            );
            format!(
                "{{\"centre\":{},\"lo\":{},\"hi\":{},\"half\":{},\"sign\":{},\"warnings\":[{}],\"lines\":\"{}\"}}",
                l.centre,
                l.lo,
                l.hi,
                l.half,
                l.sign,
                warnings
                    .iter()
                    .map(|w| format!("\"{w}\""))
                    .collect::<Vec<_>>()
                    .join(","),
                lines
            )
        }
    };
    let s = page.settings();
    format!(
        "{{\"mode\":\"{mode}\",\"target\":{},\"leg\":{},\"note\":{},\"marks\":{{\"left\":{},\"centre\":{},\"right\":{}}},\
         \"limits\":{limits},\"checked\":{},\"jog_step\":{},\"jog_min\":{},\"jog_max\":{}}}",
        opt(target),
        text_or_null(leg),
        page.note()
            .map_or("null".into(), |n| format!("\"{}\"", note_text(n))),
        opt(page.mark(Mark::Left)),
        opt(page.mark(Mark::Centre)),
        opt(page.mark(Mark::Right)),
        page.checked()
            .map_or("null".into(), |o| format!("\"{}\"", check_text(o))),
        s.jog_step,
        s.jog_min,
        s.jog_max,
    )
}

/// The Measure tab's odometer and the wheel counter's check.
fn measure_json(esp: &VirtualEsp32) -> String {
    let m = esp.measure();
    let o = m.odometer;
    let mpc = esp.metres_per_count();
    let check = match m.check(mpc) {
        WheelCheck::NotYet(why) => format!(
            "{{\"done\":false,\"why\":\"{}\"}}",
            match why {
                NotYet::NoTape => "type the tape's metres",
                NotYet::TooShort => "the tape run is under 2 m: too short to tell 1 %",
                NotYet::Gaps => "the speed had gaps: RESET and run it again",
                NotYet::NotRun => "run it first (the wheels read under half the tape)",
            }
        ),
        WheelCheck::Done {
            error,
            suggested,
            pass,
        } => format!(
            "{{\"done\":true,\"error_percent\":{},\"suggested\":{},\"pass\":{pass}}}",
            num(error * 100.0),
            num(suggested)
        ),
    };
    format!(
        "{{\"distance\":{},\"top\":{},\"mean\":{},\"timed_s\":{},\"gaps\":{},\"tape\":{},\
         \"metres_per_count\":{},\"check\":{check}}}",
        num(o.distance),
        num(o.top),
        o.mean().map_or("null".into(), num),
        num(o.timed_ms as f32 / 1000.0),
        o.gaps,
        m.tape.map_or("null".into(), num),
        num(mpc),
    )
}

/// The graphs' points after `since` (ms on the board's clock), as columns.
#[must_use]
pub fn live_json(esp: &VirtualEsp32, since: Option<u32>) -> String {
    let points: Vec<&bench_core::live::Point> = esp.live().since(since).collect();
    let col = |f: fn(&bench_core::live::Point) -> String| {
        points.iter().map(|p| f(p)).collect::<Vec<_>>().join(",")
    };
    format!(
        "{{\"t_ms\":[{}],\"speed_asked\":[{}],\"speed\":[{}],\"steer_asked\":[{}],\"steer\":[{}],\"throttle\":[{}],\
         \"brake_asked\":[{}],\"brake\":[{}]}}",
        col(|p| p.at_ms.to_string()),
        col(|p| num(p.speed_asked)),
        col(|p| num(p.speed)),
        col(|p| num(p.steer_asked)),
        col(|p| num(p.steer)),
        col(|p| num(p.throttle)),
        col(|p| num(p.brake_asked)),
        col(|p| num(p.brake)),
    )
}

fn responses_json(rs: &[Response]) -> String {
    let ms = |r: Result<u32, Why>| r.map_or("null".into(), |v| v.to_string());
    let items: Vec<String> = rs
        .iter()
        .map(|r| {
            format!(
                "{{\"at_ms\":{},\"from\":{},\"to\":{},\"before\":{},\"delay_ms\":{},\"rise_ms\":{},\"end\":{},\"off\":{}}}",
                r.at_ms,
                num(r.step.asked_from),
                num(r.step.asked_to),
                num(r.before),
                ms(r.delay_ms),
                ms(r.rise_ms),
                num(r.end),
                num(r.off)
            )
        })
        .collect();
    format!("[{}]", items.join(","))
}

/// The latest recording: its samples (columns), and each actuator's step responses.
#[must_use]
pub fn trace_json(esp: &VirtualEsp32) -> String {
    let samples = esp.trace();
    let col = |f: fn(&bench_core::trace::Sample) -> String| {
        samples.iter().map(f).collect::<Vec<_>>().join(",")
    };
    format!(
        "{{\"test\":{},\"t_ms\":[{}],\"steer_asked\":[{}],\"steer\":[{}],\"brake_asked\":[{}],\"brake\":[{}],\
         \"throttle\":[{}],\"speed\":[{}],\"steering_steps\":{},\"brake_steps\":{}}}",
        esp.outcome()
            .map_or("null".into(), |o| format!("\"{}\"", o.test.name())),
        col(|s| s.at_ms.to_string()),
        col(|s| num(s.steer_asked)),
        col(|s| num(s.steer)),
        col(|s| num(s.brake_asked)),
        col(|s| num(s.brake)),
        col(|s| num(s.throttle)),
        col(|s| num(s.speed)),
        responses_json(&esp.step_responses(Actuator::Steering)),
        responses_json(&esp.step_responses(Actuator::Brake)),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Settings;

    fn req(head: &str) -> Request {
        Request::parse(head).expect("a request")
    }

    fn body(r: &Reply) -> String {
        match r {
            Reply::Body { body, .. } => String::from_utf8_lossy(body).into_owned(),
            Reply::Stream(_) | Reply::Drive(_) => String::new(),
        }
    }

    fn status(r: &Reply) -> &'static str {
        match r {
            Reply::Body { status, .. } => status,
            Reply::Stream(_) | Reply::Drive(_) => "101",
        }
    }

    const PAGE: Page = Page {
        port: 8766,
        writes: true,
    };

    #[test]
    fn a_request_head_parses() {
        let r = req("POST /press?button=speed_up HTTP/1.1\r\nHost: 127.0.0.1:8766\r\nOrigin: http://127.0.0.1:8766\r\n");
        assert_eq!(r.method, Method::Post);
        assert_eq!(r.path, "/press");
        assert_eq!(r.arg("button"), Some("speed_up"));
        assert_eq!(r.header("origin"), Some("http://127.0.0.1:8766"));
    }

    #[test]
    fn the_board_page_and_the_stream() {
        let mut esp = VirtualEsp32::new(Settings::default(), 1);
        let latest = Latest::default();
        let page = PAGE.route(&req("GET / HTTP/1.1\r\nHost: x\r\n"), &mut esp, &latest, 0);
        assert!(body(&page).contains("/bench"));
        assert!(body(&page).contains("new WebSocket"));
        let ws = PAGE.route(
            &req("GET /ws HTTP/1.1\r\nUpgrade: websocket\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"),
            &mut esp,
            &latest,
            0,
        );
        assert_eq!(ws, Reply::Stream("s3pPLMBiTxaQ9kYGzzhZRbK+xOo=".into()));
    }

    #[test]
    fn the_drive_socket_opens_only_for_this_computer_in_the_simulator() {
        let mut esp = VirtualEsp32::new(Settings::default(), 1);
        let latest = Latest::default();
        let head =
            "GET /drive HTTP/1.1\r\nHost: 127.0.0.1:8766\r\nOrigin: http://127.0.0.1:8766\r\n\
                    Upgrade: websocket\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n";
        assert_eq!(
            PAGE.route(&req(head), &mut esp, &latest, 0),
            Reply::Drive("s3pPLMBiTxaQ9kYGzzhZRbK+xOo=".into())
        );
        let elsewhere = head.replace(
            "Origin: http://127.0.0.1:8766",
            "Origin: http://evil.example",
        );
        assert_eq!(
            status(&PAGE.route(&req(&elsewhere), &mut esp, &latest, 0)),
            "403 Forbidden"
        );
        let off = Page {
            writes: false,
            ..PAGE
        };
        assert_eq!(
            status(&off.route(&req(head), &mut esp, &latest, 0)),
            "403 Forbidden"
        );
        let plain = "GET /drive HTTP/1.1\r\nHost: 127.0.0.1:8766\r\n";
        assert_eq!(
            status(&PAGE.route(&req(plain), &mut esp, &latest, 0)),
            "400 Bad Request"
        );
    }

    #[test]
    fn the_bench_page_has_the_shared_look_and_drives_by_socket() {
        let page = bench_page();
        for marker in ["/*AAV_CSS*/", "<!--AAV_RAVEN-->", "/*AAV_JS*/"] {
            assert!(!page.contains(marker), "{marker} left in");
        }
        assert!(page.contains("#E91C24") && page.contains("class=\"raven\""));
        assert!(page.contains("new WebSocket") && page.contains("/drive"));
        assert!(
            !page.contains("http://") && !page.contains("https://"),
            "nothing from the internet"
        );
        // The board's flash: the shared look stays small (README: Sizes).
        assert!(AAV_CSS.len() + RAVEN.len() + AAV_JS.len() < 6 * 1024);
    }

    #[test]
    fn the_latest_lines_are_served() {
        let mut esp = VirtualEsp32::new(Settings::default(), 1);
        let mut latest = Latest::default();
        for t in 0..60 {
            let out = esp.tick(t * 10, crate::Measured::default());
            latest.keep(&out.lines);
        }
        let r = PAGE.route(&req("GET /health HTTP/1.1\r\n"), &mut esp, &latest, 600);
        assert!(body(&r).starts_with("{\"t\":\"health\""), "{}", body(&r));
        let r = PAGE.route(
            &req("GET /status.json HTTP/1.1\r\n"),
            &mut esp,
            &latest,
            600,
        );
        assert!(body(&r).starts_with("{\"t\":\"status\""));
    }

    #[test]
    fn a_press_from_this_computer_reaches_the_bench() {
        let mut esp = VirtualEsp32::new(Settings::default(), 1);
        let latest = Latest::default();
        let r = PAGE.route(
            &req("POST /press?button=left HTTP/1.1\r\nHost: localhost:8766\r\n"),
            &mut esp,
            &latest,
            100,
        );
        assert_eq!(status(&r), "200 OK");
        assert!((esp.controls().asked_steer() - STEER_STEP).abs() < 1e-6);
        let go = req("POST /go HTTP/1.1\r\nHost: localhost:8766\r\n");
        assert_eq!(status(&PAGE.route(&go, &mut esp, &latest, 110)), "200 OK");
        let json = bench_json(&esp, 120, true);
        assert!(json.contains("\"go\":true"), "{json}");
        assert!(json.contains("\"asked_steer\":0.05"), "{json}");
        let cal = req("POST /cal?press=mark_left HTTP/1.1\r\nHost: localhost:8766\r\n");
        assert_eq!(status(&PAGE.route(&cal, &mut esp, &latest, 130)), "200 OK");
        let bad = req("POST /cal?press=drive HTTP/1.1\r\nHost: localhost:8766\r\n");
        assert_eq!(
            status(&PAGE.route(&bad, &mut esp, &latest, 130)),
            "400 Bad Request"
        );
    }

    #[test]
    fn writes_from_elsewhere_or_off_the_simulator_are_refused() {
        let mut esp = VirtualEsp32::new(Settings::default(), 1);
        let latest = Latest::default();
        let other_site = req("POST /press?button=speed_up HTTP/1.1\r\nHost: 127.0.0.1:8766\r\nOrigin: http://example.com\r\n");
        assert_eq!(
            status(&PAGE.route(&other_site, &mut esp, &latest, 0)),
            "403 Forbidden"
        );
        let other_host = req("POST /press?button=speed_up HTTP/1.1\r\nHost: 10.0.0.5:8766\r\n");
        assert_eq!(
            status(&PAGE.route(&other_host, &mut esp, &latest, 0)),
            "403 Forbidden"
        );
        let real_clock = Page {
            writes: false,
            ..PAGE
        };
        let ours = req("POST /press?button=speed_up HTTP/1.1\r\nHost: 127.0.0.1:8766\r\n");
        assert_eq!(
            status(&real_clock.route(&ours, &mut esp, &latest, 0)),
            "403 Forbidden"
        );
        assert!(!esp.controls().go_held(0));
        assert_eq!(esp.controls().asked_speed(), 0.0);
    }

    #[test]
    fn the_graphs_and_the_odometer_read_back() {
        let mut esp = VirtualEsp32::new(Settings::default(), 1);
        for t in 0..100 {
            let _ = esp.tick(
                t * 10,
                crate::Measured {
                    speed: 1.0,
                    ..crate::Measured::default()
                },
            );
        }
        let all = live_json(&esp, None);
        assert!(all.starts_with("{\"t_ms\":[0,50,"), "{all}");
        // The brake beside the speed and the steering (29 Nov): asked and measured.
        assert!(
            all.contains("\"brake_asked\":[") && all.contains("\"brake\":["),
            "{all}"
        );
        let newer = live_json(&esp, Some(900));
        assert!(newer.starts_with("{\"t_ms\":[950]"), "{newer}");
        let json = bench_json(&esp, 990, true);
        assert!(json.contains("\"odometer\":{\"distance\":0.9"), "{json}");
    }

    #[test]
    fn a_test_starts_and_its_trace_reads_back() {
        let mut esp = VirtualEsp32::new(Settings::default(), 1);
        let latest = Latest::default();
        let start = req("POST /test/start?name=brake_travel HTTP/1.1\r\nHost: 127.0.0.1:8766\r\n");
        assert!(body(&PAGE.route(&start, &mut esp, &latest, 0)).contains("true"));
        let spin =
            req("POST /test/start?name=throttle_spin_up HTTP/1.1\r\nHost: 127.0.0.1:8766\r\n");
        assert!(body(&PAGE.route(&spin, &mut esp, &latest, 0)).contains("running"));
        for t in 0..30 {
            esp.test_heartbeat(t * 10);
            let _ = esp.tick(t * 10, crate::Measured::default());
        }
        let json = trace_json(&esp);
        assert!(json.starts_with("{\"test\":"), "{json}");
        assert!(json.contains("\"brake_asked\":["));
    }
}
