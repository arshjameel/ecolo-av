//! The text log under the ESP32's real mix of lines (issue #53): 60 s of ticks, the
//! board's schedule (`boards/esp32-umod/src/main.rs`), every number at its widest.

extern crate std;

use super::*;
use crate::Body;
use std::collections::BTreeMap;
use std::format;
use std::string::{String, ToString};
use std::vec::Vec;

/// The board's budget: bytes of text a 10 ms tick (`LOG_BYTES_PER_TICK`).
const BUDGET: usize = 96;
/// What the UART sends in one tick at 115200 baud, 8N1: 10 bits a byte.
const UART_BYTES_PER_TICK: f64 = 115_200.0 / 10.0 / 100.0;
/// The ESP32's UART FIFO.
const FIFO: f64 = 128.0;
/// The board's queue (`TEXT_SHORT_SLOTS`, `TEXT_LONG_SLOTS`).
type Board = TextQueue<16, 1>;

const MAX: u32 = u32::MAX;

/// The config line as the board writes it: the crate's own, about 1 KB.
fn config_line(t: u32) -> String {
    let Body::Config(c) = crate::tests::config().body else {
        unreachable!()
    };
    format!("INFO - {}", c.text(t))
}

/// One kind of line: its name, how to write it at time `t`, and when (ticks).
struct Kind {
    name: &'static str,
    every: u32,
    at: u32,
    line: fn(u32) -> String,
}

/// The board's lines and its schedule, in the order a tick writes them.
const KINDS: [Kind; 9] = [
    Kind {
        name: "STATUS",
        every: 20,
        at: 0,
        line: |t| {
            format!(
                "INFO - STATUS t={t} mode=Computer armed=false estop=false throttle=-1.00 \
                 brake=1.00 reverse=false steer=-0.500 faults=0xffff counter=65535"
            )
        },
    },
    Kind {
        name: "FSM",
        every: 20,
        at: 0,
        line: |t| {
            format!(
                "INFO - FSM t={t} lifecycle=SelfTest safety=Overspeed \
                 authority=Test(SteerSweep) motion=StandstillHold confidence=Degraded"
            )
        },
    },
    Kind {
        name: "LINK",
        every: 20,
        at: 0,
        line: |t| {
            format!(
                "INFO - LINK t={t} frames={MAX} bad={MAX} skipped={MAX} repeats={MAX} \
                 counter=65535 uplinks={MAX} uplink_errors={MAX}"
            )
        },
    },
    Kind {
        name: "STATUS:",
        every: 20,
        at: 10,
        // The C++'s line has no t=: its time rides in the last field, for this test only.
        line: |t| format!("INFO - STATUS:-0.50,-1.00,-9.99 | STR:FAIL BRK:FAIL {t}"),
    },
    Kind {
        name: "TICK",
        every: 100,
        at: 50,
        line: |t| format!("INFO - TICK t={t} worst_gap_us={MAX} overruns={MAX} log_dropped={MAX}"),
    },
    Kind {
        name: "HEALTH",
        every: 100,
        at: 75,
        line: |t| {
            format!(
                "INFO - HEALTH t={t} link=counter_frozen age_ms={MAX} counter_moving=unknown \
                 frames={MAX} bad={MAX} skipped={MAX} repeats={MAX} devices=4/4 \
                 faults=0xffff mode=Computer armed=false"
            )
        },
    },
    Kind {
        name: "CONFIG",
        every: 1000,
        at: 250,
        line: config_line,
    },
    Kind {
        name: "DEVICES",
        every: 1000,
        at: 750,
        line: |t| {
            format!(
                "INFO - DEVICES 4/4 answered t={t} steering=0x05,answered,unknown \
                 brake=0x04,answered,unknown dac=0x0c,answered expander=0x20,answered"
            )
        },
    },
    // A change: an event line, a fault line and both Jrks' error lines in one tick, every
    // 3 s, on the config line's tick each 30 s (the worst case for the queue).
    Kind {
        name: "EVENT",
        every: 300,
        at: 250,
        line: |t| {
            format!(
                "INFO - EVENT t={t} mode=Computer armed=false estop=true throttle=-1.00 \
                 brake=1.00 reverse=false steer=-0.500 faults=0xffff counter=65535"
            )
        },
    },
];

/// The fault and Jrk lines that come with each event.
fn with_event(t: u32) -> [String; 3] {
    [
        format!(
            "INFO - FAULT t={t} set=Estop,RcLost,Steering,Brake,Dac,Expander \
             cleared=none faults=0xffff"
        ),
        format!("INFO - JRK STEER ERR t={t} flags=0xffff"),
        format!("INFO - JRK BRAKE ERR t={t} flags=0xffff"),
    ]
}

struct Run {
    /// Each line out: its text, the tick it was queued, the tick its newline went out.
    out: Vec<(String, u32, u32)>,
    /// The bytes written each tick.
    per_tick: Vec<usize>,
    /// Lines queued, by kind.
    queued: BTreeMap<String, usize>,
    dropped: u32,
}

fn kind_of(line: &str) -> &str {
    let rest = line.strip_prefix("INFO - ").unwrap_or(line);
    if rest.starts_with("STATUS:") {
        "STATUS:"
    } else if rest.starts_with("JRK") {
        "JRK"
    } else {
        rest.split(' ').next().unwrap_or("")
    }
}

/// The board's loop for `seconds`: its lines queued, then one budget drained, each tick.
fn run(seconds: u32) -> Run {
    let mut q = Board::new();
    let mut when: BTreeMap<String, u32> = BTreeMap::new();
    let mut queued: BTreeMap<String, usize> = BTreeMap::new();
    let mut push = |q: &mut Board, line: String, tick: u32| {
        q.push(&line)
            .unwrap_or_else(|_| panic!("dropped at tick {tick}: {line}"));
        *queued.entry(kind_of(&line).to_string()).or_default() += 1;
        when.insert(line, tick);
    };
    // At boot, before the first tick: the config and devices lines (main.rs).
    push(&mut q, config_line(0), 0);
    push(&mut q, (KINDS[7].line)(0), 0);
    let mut stream: Vec<u8> = Vec::new();
    let mut ends: Vec<u32> = Vec::new();
    let mut per_tick = Vec::new();
    // Then a few ticks with nothing new, so the last lines go out too.
    let last = seconds * 100;
    for tick in 0..last + 50 {
        let t = tick * 10;
        for k in &KINDS {
            if tick < last && tick % k.every == k.at {
                push(&mut q, (k.line)(t), tick);
                if k.name == "EVENT" {
                    for line in with_event(t) {
                        push(&mut q, line, tick);
                    }
                }
            }
        }
        let n = q.drain(BUDGET, |c| {
            for &b in c {
                if b == b'\n' {
                    ends.push(tick);
                }
            }
            stream.extend_from_slice(c);
        });
        per_tick.push(n);
    }
    let text = String::from_utf8(stream).unwrap();
    let out = text
        .lines()
        .zip(ends)
        .map(|(line, end)| {
            let start = *when
                .get(line)
                .unwrap_or_else(|| panic!("a line nobody queued (mixed?): {line}"));
            (line.to_string(), start, end)
        })
        .collect();
    Run {
        out,
        per_tick,
        queued,
        dropped: q.dropped(),
    }
}

#[test]
fn a_minute_of_the_real_mix_never_overruns_the_uart() {
    let r = run(60);
    assert!(r.per_tick.iter().all(|&n| n <= BUDGET));
    // The UART's FIFO, tick by tick: it sends 115.2 bytes a tick. The print waits only
    // when a write finds it full; with at most 96 bytes a tick it never does: not with
    // ticks every 10 ms, nor with every tick 4 ms late and the next on time, 6 ms after it
    // (the FIFO empties only 69 bytes in between).
    for gaps in [[1.0, 1.0], [1.4, 0.6]] {
        let mut fifo = 0.0_f64;
        for (tick, &n) in r.per_tick.iter().enumerate() {
            let drained = UART_BYTES_PER_TICK * gaps[tick % 2];
            fifo = (fifo - drained).max(0.0) + n as f64;
            assert!(fifo <= FIFO, "tick {tick}: {fifo} bytes in the FIFO");
        }
    }
    // The load, for docs/firmware.md's budget table.
    let total: usize = r.per_tick.iter().sum();
    let busiest = r.per_tick.iter().max().copied().unwrap_or(0);
    let per_s = total / 60;
    std::println!("text log: {per_s} bytes/s on average, {busiest} in the busiest tick");
    assert!(
        per_s < BUDGET * 100 / 2,
        "{per_s} bytes/s: under half the budget"
    );
}

#[test]
fn every_line_arrives_whole_once_and_at_its_period() {
    let r = run(60);
    assert_eq!(r.dropped, 0);
    // Whole: each line out is exactly a line queued (run() panics on any other), and
    // each comes out once.
    let mut seen: BTreeMap<&str, usize> = BTreeMap::new();
    for (line, _, _) in &r.out {
        *seen.entry(line.as_str()).or_default() += 1;
    }
    assert!(seen.values().all(|&n| n == 1));
    let mut out: BTreeMap<String, usize> = BTreeMap::new();
    for (line, _, _) in &r.out {
        *out.entry(kind_of(line).to_string()).or_default() += 1;
    }
    assert_eq!(out, r.queued);
    // 60 s: the counts the issue's table expects.
    for (kind, n) in [
        ("STATUS", 300),
        ("FSM", 300),
        ("LINK", 300),
        ("STATUS:", 300),
        ("TICK", 60),
        ("HEALTH", 60),
        ("CONFIG", 7),  // boot, then 6
        ("DEVICES", 7), // boot, then 6
        ("EVENT", 20),
        ("FAULT", 20),
        ("JRK", 40),
    ] {
        assert_eq!(out.get(kind), Some(&n), "{kind}");
    }
    // At its period: a short line is out within 150 ms of being queued (the config line
    // ahead of it is 11 ticks of budget), the config line within 300 ms.
    for (line, start, end) in &r.out {
        let wait = end - start;
        let most = if kind_of(line) == "CONFIG" { 30 } else { 15 };
        assert!(wait <= most, "{wait} ticks: {line}");
    }
    // And in order within its kind.
    for k in &KINDS {
        let ends: Vec<u32> = r
            .out
            .iter()
            .filter(|(l, _, _)| kind_of(l) == k.name)
            .map(|(_, start, _)| *start)
            .collect();
        assert!(ends.windows(2).all(|w| w[0] < w[1]), "{}", k.name);
    }
}

#[test]
fn a_burst_behind_a_long_line_waits_whole_and_nothing_mixes() {
    // The issue's case: the config line queued, then the 5-a-second burst before it is
    // out. The old way printed the burst at once (33 ms of the UART, the tick held);
    // here the config line finishes, then the burst, every byte inside the budget.
    let mut q = Board::new();
    let config = config_line(2500);
    q.push(&config).unwrap();
    let mut out = Vec::new();
    q.drain(BUDGET, |c| out.extend_from_slice(c));
    let burst: Vec<String> = KINDS[..3].iter().map(|k| (k.line)(2600)).collect();
    for line in &burst {
        q.push(line).unwrap();
    }
    let mut ticks = 1;
    while !q.is_empty() {
        assert!(q.drain(BUDGET, |c| out.extend_from_slice(c)) <= BUDGET);
        ticks += 1;
    }
    let text = String::from_utf8(out).unwrap();
    let lines: Vec<&str> = text.lines().collect();
    let mut want = std::vec![config.as_str()];
    want.extend(burst.iter().map(String::as_str));
    assert_eq!(lines, want);
    let bytes = text.len();
    assert_eq!(ticks, bytes.div_ceil(BUDGET));
}

#[test]
fn short_lines_go_ahead_of_a_long_line_not_yet_started() {
    let mut q: TextQueue<4, 1, 16, 64> = TextQueue::new();
    q.push(&"a long line, longer than a short slot").unwrap();
    q.push(&"short").unwrap();
    let mut out = Vec::new();
    q.drain(1000, |c| out.extend_from_slice(c));
    assert_eq!(out, b"short\na long line, longer than a short slot\n");
}

#[test]
fn a_long_line_once_started_finishes_before_any_short_one() {
    let mut q: TextQueue<4, 1, 16, 64> = TextQueue::new();
    q.push(&"a long line, longer than a short slot").unwrap();
    let mut out = Vec::new();
    q.drain(10, |c| out.extend_from_slice(c));
    q.push(&"short").unwrap();
    q.drain(1000, |c| out.extend_from_slice(c));
    assert_eq!(out, b"a long line, longer than a short slot\nshort\n");
}

#[test]
fn a_full_lane_drops_the_line_whole_and_counts_it() {
    let mut q: TextQueue<1, 1, 16, 64> = TextQueue::new();
    q.push(&"one").unwrap();
    assert_eq!(q.push(&"two"), Err(Dropped));
    q.push(&"a long line, longer than a short slot").unwrap();
    assert_eq!(
        q.push(&"another long line, past a short slot"),
        Err(Dropped)
    );
    assert_eq!(q.push(&"x".repeat(64)), Err(Dropped));
    assert_eq!((q.dropped(), q.len()), (3, 2));
}
