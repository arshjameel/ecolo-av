//! The lanes layer: a Lanelet2 map cut into chunks, and joined back.
//!
//! ```text
//!  campus.osm ─▶ cut ─▶ lanes/0_0.osm   every lanelet whose left or right line touches
//!                       lanes/1_0.osm   the chunk, whole, with its lines, points and rules
//!                       ...
//!  the files wanted ─▶ join ─▶ one .osm ─▶ LaneletMap::from_osm (lanelet-map)
//! ```
//!
//! A lanelet that crosses a chunk's edge is written whole into every chunk it touches,
//! with the same ids. Joining keeps each id once, so neighbours stitch back into whole
//! lanelets, and the routing graph links them again (B follows A where A's lines end on
//! B's). Each chunk's file is a Lanelet2 map in its own right: `lanelet-map`, JOSM or
//! Lanelet2 itself opens it.
//!
//! The text of each element is copied as written, so a joined map holds exactly what the
//! whole map held for those lanelets: tags, lat/lon and `local_x`/`local_y` alike.

use std::collections::{BTreeMap, BTreeSet};

use lanelet_map::{Id, LaneletMap, Origin};
use map_chunks::{ChunkKey, Grid, Point};

use crate::geom::line_chunks;
use crate::TileError;

/// An `.osm` element's kind: the order they are written in.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Kind {
    /// A point.
    Node,
    /// A line of points.
    Way,
    /// A lanelet, a rule, or anything else made of members.
    Relation,
}

impl Kind {
    fn of(tag: &str) -> Option<Self> {
        match tag {
            "node" => Some(Self::Node),
            "way" => Some(Self::Way),
            "relation" => Some(Self::Relation),
            _ => None,
        }
    }

    /// Its tag in the file.
    #[must_use]
    pub fn tag(self) -> &'static str {
        match self {
            Self::Node => "node",
            Self::Way => "way",
            Self::Relation => "relation",
        }
    }
}

/// One element: what it refers to, and its text as written.
#[derive(Debug, Clone)]
struct Element<'a> {
    text: &'a str,
    /// Members (a way's points; a relation's members); true for a lanelet's rule.
    refs: Vec<(Kind, Id, bool)>,
}

/// Every element of a document, by kind and id.
fn index<'a>(doc: &roxmltree::Document<'a>, text: &'a str) -> BTreeMap<(Kind, Id), Element<'a>> {
    doc.root_element()
        .children()
        .filter_map(|n| {
            let kind = Kind::of(n.tag_name().name())?;
            let id: Id = n.attribute("id")?.parse().ok()?;
            let refs = n
                .children()
                .filter_map(|c| match c.tag_name().name() {
                    "nd" => Some((Kind::Node, c.attribute("ref")?.parse().ok()?, false)),
                    "member" => Some((
                        Kind::of(c.attribute("type")?)?,
                        c.attribute("ref")?.parse().ok()?,
                        c.attribute("role") == Some("regulatory_element"),
                    )),
                    _ => None,
                })
                .collect();
            Some((
                (kind, id),
                Element {
                    text: &text[n.range()],
                    refs,
                },
            ))
        })
        .collect()
}

/// A lanelet and everything it needs to be read alone: its lines and their points, and
/// its rules with their lines (not the other lanelets a rule names: those are ids only).
fn closure(elements: &BTreeMap<(Kind, Id), Element<'_>>, lanelet: Id) -> BTreeSet<(Kind, Id)> {
    let mut out = BTreeSet::new();
    let add_way = |out: &mut BTreeSet<(Kind, Id)>, way: Id| {
        if let Some(e) = elements.get(&(Kind::Way, way)) {
            out.insert((Kind::Way, way));
            out.extend(e.refs.iter().map(|&(_, n, _)| (Kind::Node, n)));
        }
    };
    let Some(relation) = elements.get(&(Kind::Relation, lanelet)) else {
        return out;
    };
    out.insert((Kind::Relation, lanelet));
    for &(kind, id, is_rule) in &relation.refs {
        match kind {
            Kind::Way => add_way(&mut out, id),
            Kind::Node => {
                out.insert((Kind::Node, id));
            }
            Kind::Relation if is_rule => {
                if let Some(rule) = elements.get(&(Kind::Relation, id)) {
                    out.insert((Kind::Relation, id));
                    for &(k, member, _) in &rule.refs {
                        match k {
                            Kind::Way => add_way(&mut out, member),
                            Kind::Node => {
                                out.insert((Kind::Node, member));
                            }
                            Kind::Relation => {} // a lanelet the rule names: an id only
                        }
                    }
                }
            }
            Kind::Relation => {}
        }
    }
    out
}

/// Write elements' texts as one `.osm` document, nodes then ways then relations.
fn document<'a>(texts: impl IntoIterator<Item = &'a str>) -> String {
    let mut out = String::from(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<osm version=\"0.6\" generator=\"map-tiles\">\n",
    );
    for text in texts {
        out.push_str("  ");
        out.push_str(text);
        out.push('\n');
    }
    out.push_str("</osm>\n");
    out
}

/// Cut a Lanelet2 map: for each chunk a lanelet touches, an `.osm` of every lanelet
/// touching it, whole.
///
/// # Errors
///
/// [`TileError::Lanes`] if the map can't be read.
pub fn cut(
    osm: &str,
    origin: Origin,
    grid: &Grid,
) -> Result<BTreeMap<ChunkKey, String>, TileError> {
    let map = LaneletMap::from_osm(osm, origin).map_err(|e| TileError::Lanes(e.to_string()))?;
    let doc = roxmltree::Document::parse(osm).map_err(|e| TileError::Lanes(e.to_string()))?;
    let elements = index(&doc, osm);
    let mut by_chunk: BTreeMap<ChunkKey, BTreeSet<(Kind, Id)>> = BTreeMap::new();
    for lanelet in map.lanelets() {
        let points = |line: Id| -> Vec<Point> {
            map.line(line).map_or_else(Vec::new, |l| {
                l.points.iter().map(|p| Point::new(p.x, p.y)).collect()
            })
        };
        let mut keys = line_chunks(grid, &points(lanelet.left));
        keys.extend(line_chunks(grid, &points(lanelet.right)));
        let needs = closure(&elements, lanelet.id);
        for key in keys {
            by_chunk
                .entry(key)
                .or_default()
                .extend(needs.iter().copied());
        }
    }
    Ok(by_chunk
        .into_iter()
        .map(|(key, ids)| {
            let texts = ids.iter().filter_map(|k| elements.get(k)).map(|e| e.text);
            (key, document(texts))
        })
        .collect())
}

/// Join chunks' `.osm` texts into one: each element once, by kind and id.
///
/// # Errors
///
/// [`TileError::Lanes`] if a text isn't an `.osm`, or two chunks give one id different
/// texts (two maps mixed in one folder).
pub fn join<'a>(texts: impl IntoIterator<Item = &'a str>) -> Result<String, TileError> {
    let mut all: BTreeMap<(Kind, Id), String> = BTreeMap::new();
    for text in texts {
        let doc = roxmltree::Document::parse(text).map_err(|e| TileError::Lanes(e.to_string()))?;
        for (key, element) in index(&doc, text) {
            match all.get(&key) {
                Some(seen) if seen != element.text => {
                    return Err(TileError::Lanes(format!(
                        "{} {} differs between two chunks: two maps in one folder?",
                        key.0.tag(),
                        key.1
                    )));
                }
                Some(_) => {}
                None => {
                    all.insert(key, element.text.to_string());
                }
            }
        }
    }
    Ok(document(all.values().map(String::as_str)))
}

/// Join chunks' `.osm` texts and read them as one Lanelet2 map.
///
/// # Errors
///
/// [`TileError::Lanes`]: as [`join`], or the joined map can't be read.
pub fn read<'a>(
    texts: impl IntoIterator<Item = &'a str>,
    origin: Origin,
) -> Result<LaneletMap, TileError> {
    LaneletMap::from_osm(&join(texts)?, origin).map_err(|e| TileError::Lanes(e.to_string()))
}
