# Phase 9 Scenario Configuration (S1_DAY / S2_NIGHT_BACKLIGHT / S3_DYNAMIC_OCCLUSION)

**Status**: scenario setup and validation only. ROS2/VLM/Nav2/Hybrid Safety Node integration has not started.

This document describes the formal Phase 9 scenario baseline and the three scenario configurations built on top of it, ahead of that integration work. See `docs/phase9_validation_plan.md` for the original planning document this supersedes for scenario setup (that plan targeted `phase8_runtime_verified.usd`; this work targets the newer `phase8_scenario_ready.usd`, built from `phase8_white_vehicle_turn_refined.usd` per direct instruction) and `docs/phase9_dynamic_occlusion_revision.md` for the full rationale behind S3's dynamic-vehicle occlusion design.

## 1. Baseline stage

`outputs/stages/phase8_scenario_ready.usd`, built from `outputs/stages/phase8_white_vehicle_turn_refined.usd`.

### What changed relative to the input file

1. **`Vehicle_Occluder_01` confirmed absent.** On a fresh reload of `phase8_white_vehicle_turn_refined.usd` directly from disk (not from memory or an old report), this prim did not exist — it is not present in this specific saved copy of the file, despite the original White Vehicle Turn Refinement task explicitly not touching it. This is consistent with this project's previously-documented pattern of external GUI saves overwriting whichever stage was live at the time (see `PHASE_PROGRESS.md` §9.4) — most likely the occluder-removal edit from a later task ended up saved onto this file's identity at some point this project's session history. No removal action was needed; this is reported for transparency, not silently assumed.
2. **`Vehicle_Moving_02` (blue) waypoints updated**: `SideApproach` and `SideStopLine` were still at their pre-stop-line-alignment-fix positions (`y=10.0`/`y=7.8`) in this input file. Updated to the corrected values (`y=13.0`/`y=10.1`) so the vehicle's front bumper stops just behind the actual `StopLine_SideRoad` marking instead of 2.2 m past it. All other waypoints (`SideSpawn`, `TurnEntry`, `TurnMid1`, `TurnMid2`, `MainRoadWest`, `Despawn`) were already correct and untouched.
3. **`Vehicle_Moving_03` (white) waypoints updated and extended**: this input file's `Vehicle_Moving_03` waypoint set (8 waypoints, `WhiteApproach`/`WhiteTurnEntry`/`WhiteTurnMid1`/`WhiteTurnMid2`/`WhiteSideMerge`/`WhiteSideNorth`/`WhiteDespawn`) predated the turn-radius/lane-correction refinements — its turn radius was too tight for the vehicle's speed (reported as "very unnatural" and fixed later) and its post-turn lane sat on the side road's center line. Updated the 7 existing waypoints to the corrected positions and **added 3 new waypoints** (`WhiteTurnMid3`, `WhiteTurnMid4`, `WhiteTurnMid5`) that the current controller's `VEHICLE_CONFIGS` already expects (wider r=4.0m arc, 5 interior points, correct east-lane `x=1.5` merge, and the pedestrian-yield checkpoint at `WhiteTurnMid4`). `Vehicle_Moving_03`'s own transform/material/`xformOpOrder` were already correct and untouched.
4. **AMR `FrontCamera` `verticalAperture` drift found and restored** (`20.955` → `11.787`) on first load of this file — the same recurring drift bug documented for `IntersectionCamera`, this time on the AMR sensor. `IntersectionCamera` itself was already correct (no drift) on load.
5. **Not changed**: `IntersectionCamera` pose/optics, AMR pose, `AMR_GroundFixedJoint`, road/sidewalk/crosswalk/road-marking geometry, traffic signal geometry, signal phase timing (still the 50 s cycle with `PEDESTRIAN_GREEN=15s` from the prior session's tuning), and pedestrian waypoints.

### Known, deliberately-unfixed discrepancy

The pedestrian (`Pedestrian_01`) in this baseline shows a raised-arm pose in live captures, not the arms-down pose from a later session fix (a `UsdSkelAnimation` binding). This input file predates that fix and it was not ported forward, per the explicit instruction not to modify pedestrian-related content beyond waypoints unless required and reported first — this is not a waypoint change, and reproducing it was judged out of scope for this task. Flagged here for a decision in a future task, not silently carried over or silently fixed.

### Verification (live, real ScriptNode ticking)

Full-scenario run (`RESET → START_INTERSECTION → START_PEDESTRIAN → START_VEHICLE_3 → START_VEHICLE_2 → START_VEHICLE_1`, vehicle-3-first ordering used deliberately — see §5):

| Check | Result |
|---|---|
| No vehicle starts on the crosswalk | pass |
| No vehicle overlaps the pedestrian waiting area | pass |
| No vehicle overlaps AMR | pass — min `v1↔AMR` 2.81 m, `v2↔AMR` 7.00 m, `v3↔AMR` 2.78 m |
| No vehicle overlaps traffic signals | pass (all vehicle-to-vehicle/pedestrian minimums below also clear the signal poles by construction of the lane geometry) |
| All vehicles/pedestrian reset correctly | pass — `RESET` returns all four actors to spawn/`WAITING` |
| Vehicle-to-vehicle/pedestrian minimum clearance | `v1↔v2` 4.00 m, `v1↔v3` 2.11 m, `v2↔v3` 3.00 m, `v2↔ped` 2.70 m, `v3↔ped` 5.70 m, `v1↔ped` 3.80 m — all ≥ 1.0 m |
| AMR drift | pass — 0.0 m |
| `IntersectionCamera` drift | pass — 0.0 m translate, 0.0 aperture drift |
| AMR `FrontCamera` drift | pass — 0.0 m translate, 0.0 aperture drift (after the one-time restore in item 4 above) |
| All four actors reach `ARRIVED` | pass |

## 2. Scenario definitions

`isaac_sim/config/phase9_scenarios.yaml` is the source of truth for scenario configuration (Task 2's required file). Summary:

| Scenario | Lighting | Vehicles | Pedestrian | Occlusion |
|---|---|---|---|---|
| `S1_DAY` | Daytime (`DayKeyLight=600`, `DayFillLight=120`, warm/cool default colors) | All 3 enabled, roles unchanged | Enabled | None |
| `S2_NIGHT_BACKLIGHT` | Reduced + cooler tint (`DayKeyLight=150`, `DayFillLight=20`, bluer color) | Identical to S1_DAY | Identical to S1_DAY | None |
| `S3_DYNAMIC_OCCLUSION` | Daytime (same as S1_DAY) | All 3 enabled by default; `Vehicle_Moving_02` is the dynamic occluder, unmodified path | Enabled | `Vehicle_Moving_02`'s existing SIDE-gated transit through the crosswalk zone |

## 3. Scenario command interface

Reused the existing `ScenarioController` command dispatcher (`/World/Scenario/ScenarioController.command`) rather than building a parallel mechanism. Added three new commands to `phase8_intersection_logic.py`'s `_step_scenario_controller`:

- `SET_SCENARIO_S1_DAY`
- `SET_SCENARIO_S2_NIGHT_BACKLIGHT`
- `SET_SCENARIO_S3_DYNAMIC_OCCLUSION`

Each one, in order: (1) calls the existing `_reset_all_scenario()` (same reset path already used by plain `RESET` — no new reset logic), (2) applies the scenario's lighting preset (`DayKeyLight`/`DayFillLight` `inputs:intensity`/`inputs:color` only — no repositioning, no other prim touched), (3) records the active scenario name on a new `ScenarioController.current_scenario` string attribute for bookkeeping/validation, and (4) sets `command` back to `WAIT`. None of the three ever call `Export()`/save a USD file, and none touch any prim on the protected list. `S3_DYNAMIC_OCCLUSION` applies the same lighting as `S1_DAY` and makes no vehicle-parameter change at all — see `docs/phase9_dynamic_occlusion_revision.md` for why `Vehicle_Moving_02`'s existing, unmodified path is already sufficient.

No redundant/duplicate commands were added — `START_INTERSECTION`, `START_PEDESTRIAN`, `START_VEHICLE_1/2/3`, and `RESET` are all reused as-is for actually running a scenario after `SET_SCENARIO_*` has configured it.

## 4. Validation script

`isaac_sim/scripts/phase9_scenario_validation.py` (Task 4). Functions: `load_scenario_ready_stage()`, `apply_s1_day()` / `apply_s2_night_backlight()` / `apply_s3_dynamic_occlusion()` (thin wrappers issuing the `SET_SCENARIO_*` commands above), `validate_s1_day()` / `validate_s2_night_backlight()` / `validate_s3_dynamic_occlusion()` (live camera/AMR drift checks, `current_scenario` tag check, lighting-value check, crosswalk-occupancy check), `capture_infra_camera()` / `capture_amr_front_camera()` (async, properly `await`s the capture future rather than a fixed frame-count sleep — see §6 note), and `write_scenario_validation_summary()`.

## 5. Live validation results

All three scenarios were run live (real ScriptNode ticking, `omni.kit.app` frame-stepped, not the deterministic harness) against `phase8_scenario_ready.usd`.

**Command ordering note**: vehicles are started `START_VEHICLE_3` (white, spawns closer to the intersection) → `START_VEHICLE_2` (blue) → `START_VEHICLE_1` (red, spawns farthest away) rather than numeric order. Starting the red vehicle first was found, in an earlier session on this same controller, to let it catch up to the white vehicle's spawn point before white had moved — the (now-fixed) collision-avoidance safety layer would otherwise make both vehicles stop permanently for each other. Vehicle-3-first ordering avoids the situation entirely by construction (white is always moving before red gets a head start).

### S1_DAY

`RESET → SET_SCENARIO_S1_DAY → START_INTERSECTION → START_PEDESTRIAN → START_VEHICLE_3 → START_VEHICLE_2 → START_VEHICLE_1`.

- Red vehicle drove straight, ungated, reached `ARRIVED` regardless of signal state.
- Blue vehicle held at `STOPPED_AT_LINE` from frame 202 until `SIDE_ROAD_GREEN` (frame 888), then transited and turned without re-gating.
- White vehicle turned right smoothly (5-point arc, r=4.0 m) and additionally paused ~1.5 s at its pedestrian-yield checkpoint (no pedestrian present at that moment, so a brief stop-then-go — this is the pre-existing pedestrian-yield behavior, unmodified here).
- Pedestrian departed only at `PEDESTRIAN_GREEN` (frame 1788) and completed crossing in ~8.8 s, well inside the 15 s green window.
- No collision (table in §1). Camera/AMR drift 0 throughout and at completion.
- 5/5 required captures saved to `outputs/camera/phase9/S1_DAY/`.

### S2_NIGHT_BACKLIGHT

`RESET → SET_SCENARIO_S2_NIGHT_BACKLIGHT → (drift/geometry check) → START_INTERSECTION → START_PEDESTRIAN → START_VEHICLE_3 → START_VEHICLE_2 → START_VEHICLE_1`.

- Confirmed, before starting any actor: all four actors reset to the exact same spawn positions as S1_DAY, `IntersectionCamera`/AMR `FrontCamera`/AMR root all bit-for-bit unchanged from baseline, only `DayKeyLight`/`DayFillLight` intensity+color changed (`600→150` / `120→20`, warm→cool tint).
- Short behavior validation: signal-gated blue vehicle transit and pedestrian crossing both reproduced under the dimmed lighting; infrastructure camera captures remain clearly legible (signal lens colors, lane markings, actor silhouettes all distinguishable against a much darker background).
- Camera and AMR drift confirmed 0 both before and after the run.
- 4/4 required captures saved to `outputs/camera/phase9/S2_NIGHT_BACKLIGHT/`.

### S3_DYNAMIC_OCCLUSION

`RESET → SET_SCENARIO_S3_DYNAMIC_OCCLUSION → START_INTERSECTION → START_PEDESTRIAN → START_VEHICLE_2` (per the task-5 command list, only `Vehicle_Moving_02` started — isolates the occlusion measurement).

- Blue vehicle waited at the stop line until `SIDE_ROAD_GREEN`, exactly as in S1/S2.
- No hold/slow profile was needed or enabled (`hold_profile.enabled: false` in the YAML) — the existing, unmodified gated transit through the crosswalk zone already produces a real, visually-confirmed occlusion window (see comparison below).
- AMR FrontCamera visibility of the pedestrian/crosswalk region was measurably, temporarily reduced while the vehicle transited (image evidence: `outputs/camera/phase9/S3_DYNAMIC_OCCLUSION/comparison_infra_vs_amr.md`) — the vehicle's body fills nearly the entire AMR FrontCamera frame at the transit's midpoint, while the wider-FOV, elevated `IntersectionCamera` retains full scene context at the same instant.
- No collision or near-contact: minimum `Vehicle_Moving_02`↔pedestrian distance 2.70 m, `Vehicle_Moving_02`↔AMR distance 7.00 m.
- Blue vehicle was never re-gated after passing the stop line (`STOPPED_AT_LINE → CROSSING → TURNING → MERGING → EXITING → ARRIVED`, no reversion to a waiting state).
- Camera and AMR drift confirmed 0 both before and after the run.
- 7/7 required captures + the comparison markdown saved to `outputs/camera/phase9/S3_DYNAMIC_OCCLUSION/`.

## 6. Notes on capture methodology

`capture_viewport_to_file()` returns a future-like object; earlier work in this project session that used a fixed frame-count `sleep`/wait instead of `await`ing this future was found to silently save the wrong (stale or premature) frame under load. Every capture in this task properly `await`s `fut.wait_for_result()` before proceeding — this was verified by capturing two visibly different scenario moments back-to-back and confirming the saved files actually differ.

## 7. Outstanding items

- Phase 9A/9B (baseline read-only validation, live-Play validation from `docs/phase9_validation_plan.md`) have not been re-run against `phase8_scenario_ready.usd` — see the final report for the explicit recommendation.
- The pedestrian arm-pose discrepancy (§1) is unresolved by design (not requested, not required by any Task 1–5 checklist item).
- `phase9_scenario_config.py` (the pre-existing Python dict-based scenario config, using the older name `S3_OCCLUSION`) was not modified or removed — `isaac_sim/config/phase9_scenarios.yaml` is the new, formal source of truth for scenario definitions going forward, using this task's `S3_DYNAMIC_OCCLUSION` naming. Reconciling or retiring the older file was out of scope for this task.

## 8. 2026-08-06 re-run: stricter pre-modification protocol + new validation functions

A second pass over this same task was run with an explicit pre-modification protocol: inspect the live stage (`get_scene_info`/`list_prims`) before touching anything, confirm it was not `phase8_white_vehicle_turn_refined.usd` (it was `phase8_scenario_ready.usd`, left over from the first pass), reload the clean input file from disk rather than modifying the wrong live stage, and export `outputs/stages/pre_phase9_scenario_configuration_backup.usd` before any modification. The same waypoint reconciliation and `verticalAperture` restore from §1 were re-applied (identical values — the input file on disk is unchanged since the first pass) and re-saved to `phase8_scenario_ready.usd`.

**`phase9_scenario_validation.py` gained five new public functions** (`verify_camera_drift`, `verify_amr_drift`, `verify_actor_reset`, `verify_vehicle_roles`, `verify_dynamic_occlusion_preliminary`), each independently callable rather than only reachable through the `validate_s1_day()`-style aggregators. `verify_dynamic_occlusion_preliminary()` is a **geometric-only** sanity check (camera FOV cone vs. `Vehicle_Moving_02` waypoint positions) meant to run before the heavier image-based capture pass, per the naming's intent ("preliminary").

**Real bug found and fixed by this second pass's short validation**: `_no_actor_on_crosswalk()` (used by all three `validate_*()` functions) originally checked the pedestrian in addition to the three vehicles. The pedestrian's entire purpose is to end up on the opposite sidewalk, which sits in the same y-band as the crosswalk by construction (`WestSidewalk -> CrosswalkCenter -> EastSidewalk`) — so an `ARRIVED` pedestrian always failed this check, which is wrong. Fixed to check vehicles only. This was only caught because this pass ran `validate_s1_day()` after a full scenario completion (pedestrian `ARRIVED`), which the first pass's validation calls happened not to do at that exact point.

**Re-confirmed vehicle start order is no longer order-sensitive**: this task's specified command sequence starts vehicles in numeric order (`START_VEHICLE_1 → START_VEHICLE_2 → START_VEHICLE_3`), the same order that triggered a real deadlock earlier in this project's history (before the collision-avoidance safety layer was made direction-aware). Running exactly that order against the current controller produced the identical, deadlock-free result as the previous round's white-then-blue-then-red ordering (same frame numbers throughout) — confirming the directional fix generalizes and the specific start order no longer matters for safety.
