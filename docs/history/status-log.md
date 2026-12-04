# Status: the old "Next" lists

Moved from [Status](../status.md) on 18 Nov, word for word, when its "Next" was brought
up to date. Newest first.

## Next, as of 15 Nov

From the top of `TODO.md` (15 Nov). The night of 14-15 Nov fixed two stalls in the
simulator (TODO 193: the car stood still after an obstacle was taken away; 194: the
behaviour missed a walker 1 time in 3) and built the trials above.

| # | Next | TODO |
|---|---|---|
| 1 | Look at the screens' new layers (HUD `--demo`, `pixi run dev-window`); a sim with the detector and `things_names:=true` | 192 |
| 2 | Ravensim's software cameras on Linux (oirp-spss, CI's nightly job) | 183 |
| 3 | The slow map correction against the default in the league | 186 |
| 4 | The planner's sideways swing on a replan, near things it can't see | 177, 193 |
| 5 | The car's blockers, with the hardware lead | 157, 158, 173 |
| 6 | Measure the car: the "Know the car" tests replace the guesses in `vehicle.yaml` | 60, 61 |

## Next, as it was on 18 Nov (moved 2 Dec)

From the top of `TODO.md` (18 Nov) and [the testing plan](../testing-plan.md).

| # | Next | TODO |
|---|---|---|
| 1 | ~~`nav2_amcl` out of `pixi.toml`~~ done 20 Nov (TODO 232); the one-option switches kept as hooks | 231, 232 |
| 2 | The sim car's 14 % overshoot: which speed loop is the default | 163 |
| 3 | Count CI's nightly `sim` job after the navigator's fix; then drop `continue-on-error` | 240, 23 |
| 4 | Ours against stock, 3 runs each, the lot and the campus | 167 |
| 5 | Our planner faster; reverse in a narrow street | 152, 174 |
| 6 | The testing plan's phase A: `pixi run car-test --stands`; the debug screen | 246, 247 |
| waits | The car (the hardware lead; being upgraded 18 Nov): the seven blockers, one drive recorded and scored | 157, 158, 173 |
