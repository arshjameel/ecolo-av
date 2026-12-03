//! The NODES view: every node a profile expects, RUNNING or MISSING, with the topics it
//! should publish and their state, and for trouble the "why" ([`crate::why`]). No ROS
//! here: the graph and what the page heard come in as plain values.
//!
//! The expected nodes come from `docs/interfaces.yaml` alone (no second list): the topics
//! the profile needs live (check_graph.py's rule, [`Contract::needed`]) and each one's
//! `pub:`.
//!
//! | A needed topic's `pub:` | Its row |
//! |---|---|
//! | one node | that node's |
//! | several, one of them expected here for another topic | that node's |
//! | several, none expected | a row "one of": drop-ins for each other, any one will do |
//! | none | a row with no name |
//!
//! | Node state | When |
//! |---|---|
//! | RUNNING | its name (or one of the names) is on the graph |
//! | OTHER NODE | not on the graph, but every topic it should publish has a publisher (a drop-in under another name) |
//! | MISSING | neither |
//! | NOT READ | the graph hasn't been read yet |

use std::{
    collections::{BTreeMap, BTreeSet, HashMap},
    time::{Duration, Instant},
};

use serde::Serialize;

use crate::{
    contract::{Contract, Seen, Verdict},
    why::{self, Hint, Trouble},
};

/// A fix whose 1-sigma spread is above this, metres, is a poor one ("huge").
pub const POOR_FIX_SIGMA_M: f64 = 10.0;
/// A rate counts as under the contract's floor only below this share of it: a count over
/// a short window is a message or so off either way.
pub const SLOW_SHARE: f64 = 0.9;
/// The ESP32 uplink's lost and bad frames, as a share of its frames, above which it warns.
pub const LINK_ERROR_SHARE: f64 = 0.01;

/// The navigation map: latched (transient local), so heard once is enough.
pub const MAP_TOPIC: &str = "/map";
/// A watched topic quieter than this is stopped: longer than the panel's limit, as the
/// GPS-fed EKF topics come at the GPS's 1 Hz on the car.
pub const WATCH_STALE_AFTER: Duration = Duration::from_secs(3);
/// The rate is counted over this.
const RATE_OVER: Duration = Duration::from_secs(2);

/// The topics the page times besides the panel's (the EKFs, navsat_transform's, the map),
/// and whether each is latched: the profile's needed odometry, and the map if needed.
#[must_use]
pub fn watch_list(contract: &Contract, profile: &str) -> Vec<(String, bool)> {
    contract
        .needed(profile)
        .filter_map(|r| match r.kind.as_str() {
            "nav_msgs/msg/Odometry" => Some((r.name.clone(), false)),
            "nav_msgs/msg/OccupancyGrid" if r.name == MAP_TOPIC => Some((r.name.clone(), true)),
            _ => None,
        })
        .collect()
}

/// A watched topic's facts from when its messages came: a latched one heard once is OK.
#[must_use]
pub fn timed(arrivals: &[Instant], latched: bool, now: Instant) -> TopicFacts {
    let heard = match arrivals.last() {
        None => Heard::Never,
        Some(_) if latched => Heard::Ok,
        Some(&t) if now.saturating_duration_since(t) <= WATCH_STALE_AFTER => Heard::Ok,
        Some(_) => Heard::Stale,
    };
    let recent = arrivals
        .iter()
        .filter(|&&t| now.saturating_duration_since(t) <= RATE_OVER)
        .count();
    TopicFacts {
        heard: Some(heard),
        // A latched topic has no rate worth showing.
        rate_hz: (!latched && recent > 1).then(|| recent as f64 / RATE_OVER.as_secs_f64()),
        ..TopicFacts::default()
    }
}

/// One row before it is judged: the node (or the drop-ins) and the topics it should publish.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Expected {
    /// The node's name, or the drop-ins' names (any one will do); empty: the contract names none.
    pub names: Vec<String>,
    /// The topics the profile needs live from it.
    pub topics: Vec<String>,
}

/// The nodes `profile` expects, from the contract's needed topics and their `pub:`.
#[must_use]
pub fn expected(contract: &Contract, profile: &str) -> Vec<Expected> {
    let needed: Vec<_> = contract.needed(profile).collect();
    // The nodes that alone publish a needed topic: certainly expected.
    let sure: BTreeSet<&str> = needed
        .iter()
        .filter(|r| r.publishers.len() == 1)
        .map(|r| r.publishers[0].as_str())
        .collect();
    let mut rows: BTreeMap<Vec<String>, Vec<String>> = BTreeMap::new();
    for rule in needed {
        let owner = match rule.publishers.iter().find(|p| sure.contains(p.as_str())) {
            Some(p) => vec![p.clone()],
            None => rule.publishers.clone(),
        };
        rows.entry(owner).or_default().push(rule.name.clone());
    }
    rows.into_iter()
        .map(|(names, topics)| Expected { names, topics })
        .collect()
}

/// Whether the page heard a topic it listens to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum Heard {
    /// Not once since the page started.
    Never,
    /// Within its limit.
    Ok,
    /// Once, then nothing for longer than its limit.
    Stale,
}

/// What the page knows of one topic's messages (only those it listens to).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct TopicFacts {
    /// Heard, and how lately; None: the page doesn't listen to it.
    pub heard: Option<Heard>,
    /// Messages a second, lately.
    pub rate_hz: Option<f64>,
    /// A GPS fix's facts.
    pub fix: Option<FixFacts>,
    /// The ESP32 uplink's counts.
    pub link: Option<LinkFacts>,
}

/// The latest GPS fix.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FixFacts {
    /// A position (status 0 or more).
    pub has_fix: bool,
    /// Its 1-sigma horizontal spread, metres (None: no covariance).
    pub sigma_m: Option<f64>,
}

/// The ESP32 uplink's counts, as the bridge reports them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LinkFacts {
    /// Frames arriving lately.
    pub fresh: bool,
    /// Frames counted.
    pub frames: u32,
    /// Frames lost.
    pub lost: u32,
    /// Frames that failed their check.
    pub bad: u32,
}

/// The facts, by topic name.
pub type Facts = HashMap<String, TopicFacts>;

/// The graph, as last read.
#[derive(Debug, Clone, Copy)]
pub struct Graph<'a> {
    /// Its topics, types and publishers.
    pub topics: &'a [Seen],
    /// The nodes on it, by name (no namespace).
    pub nodes: &'a [String],
}

/// A node's state.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum NodeState {
    /// On the graph.
    Running,
    /// Not on the graph, but its topics all have a publisher: a drop-in under another name.
    OtherNode,
    /// Not on the graph, and a topic it should publish has none.
    Missing,
    /// The graph hasn't been read yet.
    NotRead,
}

/// One topic of a node's row.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct NodeTopic {
    /// Its name.
    pub name: String,
    /// The ROS tab's verdict.
    pub verdict: Verdict,
    /// The nodes that publish it now.
    pub publishers: Vec<String>,
    /// Whether the profile needs it (false: the node publishes it and the page listens).
    pub needed: bool,
    /// Heard by the page (None: it doesn't listen to this one).
    pub heard: Option<Heard>,
    /// Messages a second, lately.
    pub rate_hz: Option<f64>,
    /// Its troubles: what was seen, the likely cause, the next check.
    pub why: Vec<Hint>,
}

/// One row of the NODES view.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct NodeRow {
    /// The node, or the drop-ins (any one will do: `one_of`).
    pub names: Vec<String>,
    /// More than one name: drop-ins for each other.
    pub one_of: bool,
    /// Its state.
    pub state: NodeState,
    /// Who publishes its topics instead, for OTHER NODE.
    pub seen_as: Vec<String>,
    /// Its topics.
    pub topics: Vec<NodeTopic>,
    /// The node's own trouble (MISSING), with the cause and the check.
    pub why: Vec<Hint>,
    /// Whether anything in it is a problem.
    pub problem: bool,
    /// Whether anything in it is a warning (and nothing a problem).
    pub warning: bool,
}

/// The NODES view.
#[derive(Debug, Clone, Default, Serialize)]
pub struct Nodes {
    /// Whether the graph has been read yet.
    pub read: bool,
    /// The rows, problems first.
    pub rows: Vec<NodeRow>,
    /// How many rows, how many running (or a drop-in), how many with a problem, a warning.
    pub expected: usize,
    pub running: usize,
    pub problems: usize,
    pub warnings: usize,
}

/// The NODES view for `profile`; `graph` None: not read yet.
#[must_use]
pub fn judge(contract: &Contract, profile: &str, graph: Option<Graph<'_>>, facts: &Facts) -> Nodes {
    let expected = expected(contract, profile);
    let Some(graph) = graph else {
        let rows: Vec<NodeRow> = expected
            .into_iter()
            .map(|e| NodeRow {
                one_of: e.names.len() > 1,
                names: e.names,
                state: NodeState::NotRead,
                seen_as: Vec::new(),
                topics: Vec::new(),
                why: Vec::new(),
                problem: false,
                warning: false,
            })
            .collect();
        return Nodes {
            read: false,
            expected: rows.len(),
            rows,
            ..Nodes::default()
        };
    };
    let verdicts: HashMap<String, Verdict> = contract
        .judge(profile, graph.topics)
        .into_iter()
        .map(|r| (r.name, r.verdict))
        .collect();
    let seen: HashMap<&str, &Seen> = graph.topics.iter().map(|s| (s.name.as_str(), s)).collect();
    let on_graph: BTreeSet<&str> = graph.nodes.iter().map(String::as_str).collect();
    let topic = |name: &str, needed: bool| {
        let rule = contract.rule(name);
        let s = seen.get(name);
        let verdict = verdicts.get(name).copied().unwrap_or(Verdict::Quiet);
        let f = facts.get(name).copied().unwrap_or_default();
        NodeTopic {
            name: name.to_owned(),
            verdict,
            publishers: s.map(|s| s.publisher_nodes.clone()).unwrap_or_default(),
            needed,
            heard: f.heard,
            rate_hz: f.rate_hz,
            why: troubles(name, verdict, rule.and_then(|r| r.min_hz), s, &f),
        }
    };
    let mut rows: Vec<NodeRow> = expected
        .into_iter()
        .map(|e| {
            let mut topics: Vec<NodeTopic> = e.topics.iter().map(|t| topic(t, true)).collect();
            // What else the node alone publishes and the page listens to (the ESP32 link).
            if let [name] = e.names.as_slice() {
                topics.extend(
                    contract
                        .rules()
                        .filter(|r| {
                            r.publishers == [name.clone()]
                                && !e.topics.contains(&r.name)
                                && facts.get(&r.name).is_some_and(|f| f.heard.is_some())
                        })
                        .map(|r| topic(&r.name, false)),
                );
            }
            let running = e.names.iter().any(|n| on_graph.contains(n.as_str()));
            let all_published = topics
                .iter()
                .filter(|t| t.needed)
                .all(|t| seen.get(t.name.as_str()).is_some_and(|s| s.publishers > 0));
            let state = if running {
                NodeState::Running
            } else if all_published {
                NodeState::OtherNode
            } else {
                NodeState::Missing
            };
            let seen_as: Vec<String> = if state == NodeState::OtherNode {
                topics
                    .iter()
                    .flat_map(|t| t.publishers.iter().cloned())
                    .collect::<BTreeSet<_>>()
                    .into_iter()
                    .collect()
            } else {
                Vec::new()
            };
            let why = if state == NodeState::Missing {
                let about = match e.names.as_slice() {
                    [one] => one.as_str(),
                    _ => "*",
                };
                vec![why::hint(about, Trouble::NodeMissing, String::new())]
            } else {
                Vec::new()
            };
            let hints = || why.iter().chain(topics.iter().flat_map(|t| t.why.iter()));
            let problem = hints().any(|h| !h.warning);
            let warning = !problem && hints().any(|h| h.warning);
            NodeRow {
                one_of: e.names.len() > 1,
                names: e.names,
                state,
                seen_as,
                topics,
                why,
                problem,
                warning,
            }
        })
        .collect();
    rows.sort_by(|a, b| {
        (b.problem, b.warning)
            .cmp(&(a.problem, a.warning))
            .then(a.names.cmp(&b.names))
    });
    Nodes {
        read: true,
        expected: rows.len(),
        running: rows
            .iter()
            .filter(|r| r.state != NodeState::Missing)
            .count(),
        problems: rows.iter().filter(|r| r.problem).count(),
        warnings: rows.iter().filter(|r| r.warning).count(),
        rows,
    }
}

/// A topic's troubles, each with its hint: from the ROS tab's verdict, the contract's
/// floor and what the page heard.
#[must_use]
pub fn troubles(
    name: &str,
    verdict: Verdict,
    min_hz: Option<f64>,
    seen: Option<&&Seen>,
    f: &TopicFacts,
) -> Vec<Hint> {
    let hint = |t: Trouble, said: String| why::hint(name, t, said);
    match verdict {
        Verdict::Missing => return vec![hint(Trouble::NoPublisher, String::new())],
        Verdict::WrongType => {
            let types = seen.map(|s| s.types.join(", ")).unwrap_or_default();
            return vec![hint(Trouble::WrongType, format!("seen as {types}"))];
        }
        Verdict::Live => {}
        // Not published: nothing heard is no news.
        Verdict::Quiet | Verdict::NotInContract => return Vec::new(),
    }
    let mut out = Vec::new();
    match f.heard {
        Some(Heard::Never) => {
            out.push(hint(Trouble::NeverHeard, "a publisher, no message".into()));
            return out;
        }
        Some(Heard::Stale) => out.push(hint(Trouble::Stale, "no message lately".into())),
        Some(Heard::Ok) => {
            if let (Some(hz), Some(floor)) = (f.rate_hz, min_hz) {
                if hz < SLOW_SHARE * floor {
                    out.push(hint(
                        Trouble::Slow,
                        format!("{hz:.1} Hz, the floor is {floor} Hz"),
                    ));
                }
            }
        }
        None => {}
    }
    if let Some(fix) = f.fix {
        if !fix.has_fix {
            out.push(hint(Trouble::NoFix, "status -1, or no position".into()));
        } else if let Some(sigma) = fix.sigma_m.filter(|s| *s > POOR_FIX_SIGMA_M) {
            out.push(hint(
                Trouble::PoorFix,
                format!("spread {sigma:.0} m (1 sigma)"),
            ));
        }
    }
    if let Some(link) = f.link {
        let errors = link.lost.saturating_add(link.bad);
        if !link.fresh && f.heard != Some(Heard::Stale) {
            out.push(hint(Trouble::Stale, "the uplink says not fresh".into()));
        }
        if errors > 0 && f64::from(errors) > LINK_ERROR_SHARE * f64::from(link.frames) {
            out.push(hint(
                Trouble::LinkErrors,
                format!(
                    "{} lost, {} bad of {} frames",
                    link.lost, link.bad, link.frames
                ),
            ));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    const YAML: &str = r"
topics:
  /sensors/gps/fix:
    type: sensor_msgs/msg/NavSatFix
    pub: [ublox_gps, sim_gps]
    drop_in: {min_hz: 4.5}
    live: [sim, car]
  /localization/gps/odom:
    type: nav_msgs/msg/Odometry
    pub: [navsat_transform]
    live: [sim, car]
  /localization/gps/fix:
    type: sensor_msgs/msg/NavSatFix
    pub: [navsat_transform]
    live: [sim, car]
  /vehicle/odom:
    type: nav_msgs/msg/Odometry
    pub: [legacy_uart_bridge, sim_adapter]
    live: [sim, car]
  /safety/legacy_uart_bridge/lock:
    type: std_msgs/msg/Bool
    pub: [legacy_uart_bridge]
    live: [car]
  /vehicle/esp32/uplink_health:
    type: aav_interfaces/msg/UplinkHealth
    pub: [legacy_uart_bridge]
  /hud/heartbeat:
    type: std_msgs/msg/UInt64
    pub: [hud]
";

    fn contract() -> Contract {
        Contract::from_yaml(YAML).expect("reads")
    }

    fn seen(name: &str, kind: &str, by: &[&str]) -> Seen {
        Seen {
            name: name.into(),
            types: vec![kind.into()],
            publishers: by.len(),
            publisher_nodes: by.iter().map(|s| (*s).to_owned()).collect(),
        }
    }

    fn names(v: &[&str]) -> Vec<String> {
        v.iter().map(|s| (*s).to_owned()).collect()
    }

    #[test]
    fn the_expected_nodes_come_from_the_contract() {
        let c = contract();
        let car = expected(&c, "car");
        assert_eq!(
            car,
            [
                Expected {
                    // /vehicle/odom's drop-ins: legacy_uart_bridge is expected here anyway.
                    names: names(&["legacy_uart_bridge"]),
                    topics: names(&["/safety/legacy_uart_bridge/lock", "/vehicle/odom"]),
                },
                Expected {
                    names: names(&["navsat_transform"]),
                    topics: names(&["/localization/gps/fix", "/localization/gps/odom"]),
                },
                Expected {
                    names: names(&["ublox_gps", "sim_gps"]),
                    topics: names(&["/sensors/gps/fix"]),
                },
            ]
        );
        // In the sim the bridge's lock isn't needed: /vehicle/odom is any one of two.
        let sim = expected(&c, "sim");
        assert!(sim
            .iter()
            .any(|e| e.names == names(&["legacy_uart_bridge", "sim_adapter"])));
    }

    #[test]
    fn a_missing_gps_driver_says_why() {
        let c = contract();
        let nodes = names(&["navsat_transform", "legacy_uart_bridge"]);
        let topics = [
            seen(
                "/localization/gps/odom",
                "nav_msgs/msg/Odometry",
                &["navsat_transform"],
            ),
            seen(
                "/localization/gps/fix",
                "sensor_msgs/msg/NavSatFix",
                &["navsat_transform"],
            ),
            seen(
                "/vehicle/odom",
                "nav_msgs/msg/Odometry",
                &["legacy_uart_bridge"],
            ),
            seen(
                "/safety/legacy_uart_bridge/lock",
                "std_msgs/msg/Bool",
                &["legacy_uart_bridge"],
            ),
        ];
        let graph = Graph {
            topics: &topics,
            nodes: &nodes,
        };
        let v = judge(&c, "car", Some(graph), &Facts::new());
        assert_eq!((v.expected, v.running, v.problems), (3, 2, 1));
        let gps = &v.rows[0];
        assert_eq!(gps.names, names(&["ublox_gps", "sim_gps"]));
        assert!(gps.one_of && gps.problem && !gps.warning);
        assert_eq!(gps.state, NodeState::Missing);
        assert_eq!(gps.topics[0].why[0].trouble, Trouble::NoPublisher);
        assert!(gps.topics[0].why[0].cause.contains("Humble"));
        assert_eq!(gps.why[0].trouble, Trouble::NodeMissing);
        assert!(v.rows[1..].iter().all(|r| r.state == NodeState::Running));
    }

    #[test]
    fn a_drop_in_under_another_name_is_other_node() {
        let c = contract();
        let topics = [seen(
            "/sensors/gps/fix",
            "sensor_msgs/msg/NavSatFix",
            &["simulator"],
        )];
        let v = judge(
            &c,
            "sim",
            Some(Graph {
                topics: &topics,
                nodes: &names(&["simulator"]),
            }),
            &Facts::new(),
        );
        let gps = v
            .rows
            .iter()
            .find(|r| r.names.contains(&"sim_gps".to_owned()))
            .expect("the GPS row");
        assert_eq!(gps.state, NodeState::OtherNode);
        assert_eq!(gps.seen_as, names(&["simulator"]));
        assert!(!gps.problem);
    }

    #[test]
    fn what_the_page_heard_becomes_troubles() {
        let gps = seen(
            "/sensors/gps/fix",
            "sensor_msgs/msg/NavSatFix",
            &["ublox_gps"],
        );
        let words = |f: TopicFacts| -> Vec<Trouble> {
            troubles(
                "/sensors/gps/fix",
                Verdict::Live,
                Some(4.5),
                Some(&&gps),
                &f,
            )
            .into_iter()
            .map(|h| h.trouble)
            .collect()
        };
        let ok = TopicFacts {
            heard: Some(Heard::Ok),
            rate_hz: Some(5.0),
            fix: Some(FixFacts {
                has_fix: true,
                sigma_m: Some(2.0),
            }),
            link: None,
        };
        assert!(words(ok).is_empty());
        assert_eq!(
            words(TopicFacts {
                heard: Some(Heard::Never),
                ..ok
            }),
            [Trouble::NeverHeard]
        );
        assert_eq!(
            words(TopicFacts {
                fix: Some(FixFacts {
                    has_fix: false,
                    sigma_m: None
                }),
                ..ok
            }),
            [Trouble::NoFix]
        );
        assert_eq!(
            words(TopicFacts {
                rate_hz: Some(1.0),
                fix: Some(FixFacts {
                    has_fix: true,
                    sigma_m: Some(40.0)
                }),
                ..ok
            }),
            [Trouble::Slow, Trouble::PoorFix]
        );
        // Not published and not needed: no news is no trouble.
        assert!(troubles("/x", Verdict::Quiet, None, None, &ok).is_empty());
        let wrong = troubles("/x", Verdict::WrongType, None, Some(&&gps), &ok);
        assert!(wrong[0].seen.contains("NavSatFix"));
    }

    #[test]
    fn the_esp32_link_shows_on_the_bridge_row() {
        let c = contract();
        let nodes = names(&["legacy_uart_bridge"]);
        let topics = [
            seen(
                "/vehicle/odom",
                "nav_msgs/msg/Odometry",
                &["legacy_uart_bridge"],
            ),
            seen(
                "/safety/legacy_uart_bridge/lock",
                "std_msgs/msg/Bool",
                &["legacy_uart_bridge"],
            ),
            seen(
                "/vehicle/esp32/uplink_health",
                "aav_interfaces/msg/UplinkHealth",
                &["legacy_uart_bridge"],
            ),
        ];
        let mut facts = Facts::new();
        facts.insert(
            "/vehicle/esp32/uplink_health".into(),
            TopicFacts {
                heard: Some(Heard::Ok),
                link: Some(LinkFacts {
                    fresh: true,
                    frames: 1000,
                    lost: 30,
                    bad: 5,
                }),
                ..TopicFacts::default()
            },
        );
        let v = judge(
            &c,
            "car",
            Some(Graph {
                topics: &topics,
                nodes: &nodes,
            }),
            &facts,
        );
        let bridge = v
            .rows
            .iter()
            .find(|r| r.names == names(&["legacy_uart_bridge"]))
            .expect("the bridge");
        let link = bridge
            .topics
            .iter()
            .find(|t| t.name == "/vehicle/esp32/uplink_health")
            .expect("the uplink, beside the needed topics");
        assert!(!link.needed);
        assert_eq!(link.why[0].trouble, Trouble::LinkErrors);
        assert_eq!(link.why[0].seen, "30 lost, 5 bad of 1000 frames");
        assert!(bridge.problem);
        // A few errors in many frames: no warning.
        let few = troubles(
            "/vehicle/esp32/uplink_health",
            Verdict::Live,
            None,
            None,
            &TopicFacts {
                heard: Some(Heard::Ok),
                link: Some(LinkFacts {
                    fresh: true,
                    frames: 100_000,
                    lost: 3,
                    bad: 0,
                }),
                ..TopicFacts::default()
            },
        );
        assert!(few.is_empty());
    }

    #[test]
    fn a_slow_topic_is_a_warning_not_a_problem() {
        let c = contract();
        let topics = [
            seen(
                "/localization/gps/odom",
                "nav_msgs/msg/Odometry",
                &["navsat_transform"],
            ),
            seen(
                "/localization/gps/fix",
                "sensor_msgs/msg/NavSatFix",
                &["navsat_transform"],
            ),
            seen(
                "/sensors/gps/fix",
                "sensor_msgs/msg/NavSatFix",
                &["sim_gps"],
            ),
            seen("/vehicle/odom", "nav_msgs/msg/Odometry", &["sim_adapter"]),
        ];
        let mut facts = Facts::new();
        facts.insert(
            "/sensors/gps/fix".into(),
            TopicFacts {
                heard: Some(Heard::Ok),
                rate_hz: Some(2.9),
                ..TopicFacts::default()
            },
        );
        let v = judge(
            &c,
            "sim",
            Some(Graph {
                topics: &topics,
                nodes: &names(&["navsat_transform", "sim_gps", "sim_adapter"]),
            }),
            &facts,
        );
        let gps = &v.rows[0];
        assert_eq!(gps.names, names(&["ublox_gps", "sim_gps"]));
        assert!(gps.warning && !gps.problem);
        assert!(gps.topics[0].why[0].warning);
        assert_eq!((v.problems, v.warnings), (0, 1));
    }

    #[test]
    fn watched_topics_are_timed() {
        let now = Instant::now();
        let ms = |m: u64| now - Duration::from_millis(m);
        let odom: Vec<Instant> = (0..40).rev().map(|i| ms(i * 50)).collect();
        let f = timed(&odom, false, now);
        assert_eq!(f.heard, Some(Heard::Ok));
        assert!((f.rate_hz.expect("a rate") - 20.0).abs() < 1.0);
        assert_eq!(timed(&[], false, now).heard, Some(Heard::Never));
        assert_eq!(timed(&[ms(5000)], false, now).heard, Some(Heard::Stale));
        // The map came once, a minute ago: latched, still fine.
        let map = timed(&[ms(60_000)], true, now);
        assert_eq!((map.heard, map.rate_hz), (Some(Heard::Ok), None));
    }

    #[test]
    fn the_watch_list_is_the_needed_odometry_and_the_map() {
        let text = include_str!("../../../../../../docs/interfaces.yaml");
        let c = Contract::from_yaml(text).expect("reads");
        let w = watch_list(&c, "virtual");
        for t in [
            "/localization/odom/local",
            "/localization/odom/global",
            "/localization/gps/odom",
        ] {
            assert!(w.contains(&(t.to_owned(), false)), "{t}");
        }
        assert!(w.contains(&("/map".to_owned(), true)));
        assert!(w.iter().filter(|(_, latched)| *latched).count() == 1);
    }

    #[test]
    fn before_the_graph_is_read_every_row_waits() {
        let v = judge(&contract(), "car", None, &Facts::new());
        assert!(!v.read);
        assert_eq!(v.expected, 3);
        assert!(v
            .rows
            .iter()
            .all(|r| r.state == NodeState::NotRead && !r.problem));
    }

    /// The real contract: every profile but the bag's expects nodes, each row has a topic,
    /// and the virtual car expects the GPS, the EKFs and the map server.
    #[test]
    fn the_real_contract_expects_the_cars_nodes() {
        let text = include_str!("../../../../../../docs/interfaces.yaml");
        let c = Contract::from_yaml(text).expect("reads");
        for p in crate::contract::PROFILES.iter().filter(|p| **p != "replay") {
            let e = expected(&c, p);
            assert!(!e.is_empty(), "{p}: no nodes");
            assert!(e.iter().all(|r| !r.topics.is_empty()));
        }
        let virtual_car = expected(&c, "virtual");
        let has = |n: &str| virtual_car.iter().any(|e| e.names.iter().any(|x| x == n));
        for n in [
            "ekf_local",
            "ekf_global",
            "navsat_transform",
            "map_server",
            "sim_gps",
        ] {
            assert!(has(n), "virtual: {n} not expected");
        }
        let car = expected(&c, "car");
        assert!(car
            .iter()
            .any(|e| e.names.contains(&"ublox_gps".to_owned())));
    }
}
