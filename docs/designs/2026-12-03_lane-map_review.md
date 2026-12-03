# The lane map: its EGM review

* **Design:** [our own lane map](2026-12-03_lane-map.md)
* **Date:** 2026-12-03
* **Stages:** zoom-out (5), comprehension (6), critic (7), zoom-out again (8),
  implementation readiness (9). 103 findings, merged into 27 items.
* **Result:** 25 fixed in the design, 2 contested.

## The big changes

| Before | After |
|---|---|
| Lanes loaded tile by tile, a ring round them, `graph.yaml`, lanes cut at 64 m | the whole layer loaded once at start-up (the campus is ~3 MB); still one file per tile on disk |
| A missing tile could hide a stop line | a bad or missing file: the node refuses to start |
| A new crate, `map-lanes` | `lanelet-map` extended; renamed when its XML reader goes |
| A Python reader beside the Rust one | Python asks the crate's `lanemap-json` |
| One league gate, no numbers | gate 1 (format) before the XML goes; gate 2 (quality, 3 runs, sway at most 10 % worse) before `lanes.yaml` goes |
| The paint picture and fixing by driving in the plan | a later design (section 12) |

## The 27 items

| # | Item | Priority | Resolution |
|---|---|---|---|
| C1 | Tile-by-tile loading unjustified; stop lines could load late | 🔴 | Fixed: whole load; failure table |
| C2 | New crate rebuilds `lanelet-map` | 🔴 | Fixed: extend it |
| C3 | Two readers (Rust and Python) | 🔴 | Fixed: `lanemap-json` |
| C4 | v3 would wipe the v2 `lanes/` folder | 🔴 | Fixed: new `lanemap/` folder |
| C5 | Generator output undefined | 🔴 | Fixed: `lanemap.yaml`, `--lanemap`, field sources |
| C6 | Planner switch clashes with `lanes_from:=tiles` | 🔴 | Fixed: `lane_graph:=lanemap` |
| C7 | Readers left out (corridor, lane pose, road world) | 🔴 | Fixed: rows and steps 5, 6 |
| C8 | No centre algorithm | 🔴 | Fixed: today's `Lanelet::centre` |
| C9 | Paint view is a separate project | 🟡 | Fixed: section 12, a later design |
| C10 | League gate has no numbers | 🟡 | Fixed: two gates |
| C11 | `both_ways` repeats `reversed` + `opposite` | 🟡 | Fixed: dropped |
| C12 | `gives_way_to` pulled into behaviour | 🟡 | Fixed: stored, not used |
| C13 | Defaults, `dead_end`, ids | 🟡 | Fixed |
| C14 | Validator levels and numbers | 🟡 | Fixed |
| C15 | Removal table gaps (`lane_route:=`) | 🟡 | Fixed: two removal steps |
| C16 | No Risks; sections out of order | 🟡 | Fixed |
| C17 | Cheaper alternatives missing | 🟡 | Fixed |
| C18 | "Edge" means three things | 🟡 | Fixed: "lane bounds", soft and hard |
| C19 | "YAML is fast enough" unmeasured | 🟡 | Fixed: L3 mark |
| C20 | Manifest keys | 🟡 | Fixed |
| C21 | Plan has no tests or exit criteria | 🟡 | Fixed: step table |
| C22 | Style | 🟢 | Fixed |
| C23 | Terms and numbers | 🟢 | Fixed |
| C24 | Repeated generator constants | 🟢 | Fixed |
| C25 | Objects and lanes use different tile rules | 🟢 | Fixed: moot with the whole load |
| C26 | Random or per-author ids | 🟡 | **Contested:** merges are by hand; the Ids rule runs over `maps/` in `tools/test.sh` |
| C27 | Full API, writer rules, diagnostics topic in the design | 🟡 | **Contested:** they go in the crate's README and tests (step 1); nothing loads at run time |

## Left for Ben

| # | Question |
|---|---|
| L2 | The folder name `lanemap/` |
| L3 | The load-time mark: the campus under 1 s |
| Gate 2 | Sway at most 10 % above `lanes.yaml`'s, 3 runs a leg |
