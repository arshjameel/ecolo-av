# The one MPC: its EGM review

* **Design:** [one MPC](2026-12-03_one-mpc.md)
* **Date:** 2026-12-03
* **Stages:** zoom-out (5), comprehension (6), critic (7), zoom-out again (8). No implementation
  plan (the MPC is built), so no stage 9. 79 findings, merged into 23 items.
* **Result:** 20 fixed in the design (5 with code follow-ups in TODO 3.3a-3.3e), 3 contested.

## The big changes

| Before | After |
|---|---|
| "Switches: none" | four tuning switches named; two to fold into the yaml (F1) |
| No alternatives, no risks | sections 8 and 9; barriers "not a safety lock" |
| Deadband "always", "near" undefined | on unless a barrier is within the plan's reach; unproven at 0.005 rad |
| Defaults all "in the yaml" | a "Set by" column: yaml, launch or node |
| "about 1 %" before | 6 % (0.242 against 0.258), as the README says |
| No rule for the league | O5: the default if every leg and no more sway than `mppi_lag` |
| Corridor open | O3: rebuilt on the lane map, default only if every leg, else stripped |

## The 23 items

| # | Item | Priority | Resolution |
|---|---|---|---|
| R1 | No alternatives | 🔴 | Fixed: section 8 |
| R2 | No risks; barriers not a safety lock | 🔴 | Fixed: section 9, section 5 |
| R3 | Switches still left | 🟡 | Fixed: named; F1 (code) |
| R4 | Corridor reads `lanes.yaml` | 🟡 | Fixed: O3's rule |
| R5 | Deadband unproven; "near" undefined | 🟡 | Fixed: section 4; F4 (code) |
| R6 | Dead controls, stale docs | 🟡 | Fixed: 3 docs; F2 (code) |
| R7 | Frozen vectors | 🟡 | Fixed: "the model only"; F3 (code) |
| R8 | Never scored as a whole | 🟡 | Fixed: status, O5 |
| R9 | Defaults' sources wrong | 🟡 | Fixed: "Set by" |
| R10 | `latency` in the wrong file | 🟡 | Fixed (page and README) |
| R11 | Test evidence wrong, untraceable | 🟡 | Fixed: 6 %, links |
| R12 | Page job, goals, non-goals | 🟡 | Fixed: section 1 |
| R13 | No data flow; order | 🟡 | Fixed |
| R14 | Barrier and speed contracts | 🟡 | Contested: in the README, linked |
| R15 | Terms, links | 🟡 | Fixed |
| R16 | Rename now | 🟢 | Contested: after the league (O1) |
| R17 | Ghost topic on the car | 🟢 | Fixed: F5 (code) |
| R18 | Steering detail too low | 🟢 | Fixed |
| R19 | Quote | 🟢 | Fixed |
| R20 | Open questions mixed | 🟢 | Fixed: split into questions and follow-ups |
| R21 | Wording | 🟢 | Fixed |
| R22 | Numbers' source | 🟢 | Fixed |
| R23 | "Ben" vs "the team lead" | 🟢 | Contested: the repo cites "(Ben, date)" |
