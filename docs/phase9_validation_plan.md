# Phase 9 Validation Plan

**Status of this document**: planning only. No USD stage modification, no ROS2/VLM/Nav2/Hybrid Safety Node implementation has started. This document defines what Phase 9 will validate and how, before any of that work begins.

---

## 1. Selected Baseline USD File

**`outputs/stages/phase8_runtime_verified.usd`**

This was determined by directly inspecting the authored content of all three candidate files (`Sdf.Layer.FindOrOpen` + `Reload(force=True)`, not by trusting filenames), checking the seven criteria from the Phase 9 kickoff request:

| Check | `phase8_integrated_signal_control.usd` | `phase8_runtime_repair.usd` | `phase8_runtime_verified.usd` |
|---|---|---|---|
| 1. Stable AMR fixed joint (`/World/AMR_GroundFixedJoint`) | present | present | present |
| 2. Cleaned physical velocities (AMR articulation root) | **NOT clean** — `velocity=(0.097,-0.085,-0.384)`, `angularVelocity=(22.46,20.02,-0.29) rad/s` (large residual, pre-repair) | clean (~1e-7, float noise) | clean (~1e-7, float noise) |
| 3. Corrected pedestrian `FLASHING_GREEN` signal | not yet implemented (predates this fix) | not yet implemented (predates this fix) | implemented |
| 4. Corrected 8 signal phase names (`MAIN_ROAD_PRIORITY` etc.) | **old names** (`MAIN_ROAD_GREEN`/`MAIN_ROAD_YELLOW`/`ALL_RED_AFTER_MAIN`) | **old names** (predates the rename) | **new names**, confirmed `master_phase` default = `MAIN_ROAD_PRIORITY` |
| 5. ScriptNode `usePath=True` + valid `scriptPath` (Fabric-level, authored to USD) | **missing** (`None`/`None` — the original create_action_graph bug, never fixed in this file) | present, correct path | present, correct path |
| 6. Live Play validation, `spat_sequence_number` increasing | not validated in this file's session | validated after the ScriptNode root-cause fix | validated again after the exec-based wrapper rewrite; live run exceeded 3823 ticks over 60+s |
| 7. No unintended camera pose drift | camera values match baseline | camera values match baseline | camera values match baseline |

`phase8_runtime_verified.usd` is the only one of the three that satisfies all seven criteria. It also contains the direct fix for the repeating `xformOp:scale already exists in xformOpOrder` console error (`/OmniverseKit_Persp` now has an authored `xformOp:scale=(1,1,1)`), which neither of the other two files has.

**Important discrepancy found and flagged, not silently corrected**: at the time this document was written, the Isaac Sim session actually had `phase8_integrated_signal_control.usd` open live (confirmed via `stage.GetRootLayer().identifier`, not just the `get_scene_info` tool) — the file with the *worst* score on the table above (uncleaned residual velocities, missing ScriptNode config, missing camera-manipulator fix, old phase names). Before any Phase 9 execution work begins, the live session must be switched to `phase8_runtime_verified.usd`. This document does not perform that switch itself (out of scope for this planning-only task).

---

## 2. Protected Prims (Must Not Change During Phase 9)

Phase 9 is validation-only. None of the following may be repositioned, reparented, deleted, or have their controller-relevant attributes changed by any Phase 9 script or manual action:

- `/World/Infrastructure/Cameras/IntersectionCamera` — translation, orientation, `focalLength`, `horizontalAperture`, `verticalAperture`, `clippingRange`. This is the single most safety-critical protected prim in the whole project (user-adjusted manually, drift has recurred multiple times across past phases — see §3).
- `/World/Robots/AMR_Mobile_Test` — root translate/rotate, and the entire articulation (no wheel joint commands, no velocity/position drive changes).
- `/World/AMR_GroundFixedJoint` — must remain present and correctly configured; this is what keeps the AMR static.
- `/World/Robots/AMR_Mobile_Test/.../Sensors/FrontCamera` — pose and optical parameters.
- `/World/Infrastructure/Road/*`, `/World/Infrastructure/Sidewalk/*`, `/World/Infrastructure/Crosswalk/*`, `/World/Infrastructure/RoadMarkings/*` — all static geometry.
- `/World/Infrastructure/TrafficSignals/{South,North,NorthApproach}` — position and orientation (South/North currently sit at the user's manually-adjusted Y coordinates from the "Pedestrian Signal Placement and Orientation Correction" phase; do not silently "re-correct" this back to the geometrically-perfect alignment — the manual value is authoritative).
- `/World/Scenario/Waypoints/*` — all pedestrian/vehicle waypoint prims.
- `/World/ActionGraphs/Phase8IntegratedIntersectionGraph` and its `ScriptNode.inputs:usePath`/`inputs:scriptPath` — the controller wiring itself.
- `isaac_sim/scripts/phase8_intersection_logic.py` and `phase8_integrated_intersection_controller.py` — controller logic files (Phase 9 reads/validates their behavior; it does not modify them).

---

## 3. Camera Drift Validation Procedure

Camera drift has recurred at least twice in past phases (both times `verticalAperture` silently reset to equal `horizontalAperture`), so this check runs before and after every Phase 9 validation step, not just once.

1. Load the recorded baseline (`translate`, `orient` quaternion, `focalLength`, `horizontalAperture`, `verticalAperture`, `clippingRange`) from the scratchpad JSON established in earlier phases.
2. Read the live `IntersectionCamera` prim's world transform via `UsdGeom.Xformable.ComputeLocalToWorldTransform` and each optical attribute directly.
3. Compute translation drift as Euclidean distance; rotation drift as the quaternion angle difference.
4. **Pass criteria**: translation drift = 0 m, rotation drift = 0°, all four optical parameters bit-for-bit unchanged.
5. If any drift is detected, restore from the recorded baseline immediately and log the incident — do not silently proceed.
6. Repeat this exact check after every one of §4–§9's procedures below, and once more at the very end of the Phase 9 session.

---

## 4. AMR Fixed-Platform Validation Procedure

1. Confirm `/World/AMR_GroundFixedJoint` exists, `body1` targets the AMR articulation root, `body0` is empty (world anchor).
2. Read the AMR articulation root's `physics:velocity` and `physics:angularVelocity` — must be ~0 (float-noise level, < 1e-4 m/s and rad/s).
3. Record the AMR root `translate`/`rotateXYZ` before Play.
4. Enter Play, step at least 300 frames (~5s), re-read position/rotation/velocity/angularVelocity.
5. **Pass criteria**: position and rotation unchanged (drift < 1e-4 m), velocity and angular velocity remain ~0 throughout — no sinking, tilting, or tumbling.
6. Confirm no wheel joint drive commands are issued anywhere during the run (grep the controller logic files for `AMR` — expect zero functional references, only the standing comment noting it's excluded).
7. Confirm `FrontCamera` pose is unchanged before/after.

---

## 5. ScriptNode `usePath`/`scriptPath` Validation Procedure

This directly targets the two compounding bugs discovered and fixed in the prior session (Python import caching staleness, and Kit's ScriptNode temp-file top-level-scope bug) — Phase 9 must confirm the fix actually holds under a fresh load, not just in the already-running session.

1. Read `ScriptNode.inputs:usePath` and `inputs:scriptPath` via **plain USD** (`prim.GetAttribute(name).Get()`) — must be `True` and the correct absolute path. (Do not rely on `og.Controller.get()` alone for this check — the goal here is specifically to confirm the value is *authored to USD*, which is what persists across a save/reload; `og.Controller` reads the Fabric-level runtime value, which can appear correct even when the authored USD value is missing.)
3. Force a fresh reload from disk (`Sdf.Layer.FindOrOpen(path).Reload(force=True)`) and re-check the same two attributes — this is the check that would have caught the original bug, since the live in-memory session can look fine while the saved file is broken.
4. Confirm the exec wiring is intact: `OnPlaybackTick.outputs:tick` → `ScriptNode.inputs:execIn`, checked via `attribute.get_upstream_connections()` / `get_downstream_connections()`.
5. **Pass criteria**: both attributes correct in a freshly-reloaded copy of the file, and the exec connection present in both directions.

---

## 6. Signal Cycle Validation Procedure

1. Issue `RESET` on `/World/Scenario/ScenarioController`, confirm `master_phase` resets to `MAIN_ROAD_PRIORITY` and `running=False`.
2. Issue `START_INTERSECTION`.
3. Step through at least two full 45s cycles live (Play, not the deterministic harness — Phase 9's whole point is confirming live behavior).
4. Confirm the phase sequence and durations match exactly: `MAIN_ROAD_PRIORITY(10s) → TRANSITION_TO_SIDE_ROAD(5s) → SIDE_ROAD_GREEN(10s) → SIDE_ROAD_YELLOW(3s) → ALL_RED_AFTER_SIDE(2s) → PEDESTRIAN_GREEN(10s) → PEDESTRIAN_FLASHING(3s) → ALL_RED_AFTER_PEDESTRIAN(2s)`, repeating at 45s.
5. Confirm `spat_sequence_number` on `/World/Scenario/SignalController` is monotonically increasing throughout (the direct signal that the live ScriptNode is actually ticking).
6. Confirm the pedestrian signal's `FLASHING_GREEN` state actually blinks the `GreenLens` material at the `FLASH_INTERVAL=0.5s` cadence (sample the shader `diffuseColor` over time), and that `RedLens` stays off throughout the flashing state.
7. **Pass criteria**: exact phase sequence/timing match, `spat_sequence_number` never stalls, flashing cadence within ±1 frame of 0.5s.

---

## 7. Pedestrian Behavior Validation Procedure

1. Confirm `Pedestrian_01` starts at `WestSidewalk`, `state=WAITING`.
2. Issue `START_PEDESTRIAN` during a non-`PEDESTRIAN_GREEN` phase — confirm the pedestrian does **not** depart (`state` stays `WAITING`), and the command is not discarded (it must still be honored once a valid green window arrives).
3. Confirm departure happens only once `master_phase == PEDESTRIAN_GREEN` **and** `remaining_time_in_phase + PEDESTRIAN_FLASHING duration >= crossing_time` (computed from waypoint geometry, not hardcoded).
4. Confirm that once `state == CROSSING`, the pedestrian is never interrupted by a later phase change (finishes the crossing even if `PEDESTRIAN_FLASHING` or `ALL_RED_AFTER_PEDESTRIAN` begins mid-crossing).
5. Confirm no new pedestrian entry is possible during `PEDESTRIAN_FLASHING` (only `PEDESTRIAN_GREEN` gates `WAITING → CROSSING`).
6. Confirm `RESET` at any point during a crossing returns the pedestrian exactly to `WestSidewalk`/`WAITING`, with the correct resting yaw (matching the first waypoint segment's direction, per the established `_initial_yaw` convention).
7. **Pass criteria**: all of the above hold across at least 2 live cycles, with zero premature departures and zero interrupted crossings.

---

## 8. Vehicle Behavior Validation Procedure

1. `Vehicle_Moving_01` (main road, ungated): confirm it reaches `ARRIVED` regardless of `master_phase` — issue `START_VEHICLE_1` at multiple different phases across repeated runs and confirm it never stops.
2. `Vehicle_Moving_02` (side road, signal-gated): confirm it holds at `STOPPED_AT_LINE` whenever the side signal is not `GREEN`, and resumes immediately (within one tick) once it turns `GREEN`.
3. Confirm that once `Vehicle_Moving_02` has passed its stop line, it is never re-gated by a later signal change (matches real-world "once committed, don't freeze mid-junction" behavior).
4. Confirm `RESET` returns both vehicles exactly to their spawn waypoints with the correct resting yaw, regardless of what state they were in.
5. **Pass criteria**: main road never stops; side road only crosses on green; both reset deterministically.

---

## 9. Occlusion Scenario Validation Procedure

1. Confirm `Vehicle_Occluder_01`'s position relative to the AMR `FrontCamera`'s view frustum and to the crosswalk/pedestrian region — this must be re-measured against the *current* baseline stage (its position has changed at least once across past phases due to model rescaling), not assumed from an old report.
2. Toggle `SET_OCCLUDER_ACTIVE` / `SET_OCCLUDER_INACTIVE` on `/World/Scenario/ScenarioController` and confirm the occluder's `active`/`state` attributes change accordingly, with no effect on any other actor.
3. Confirm the occluder does not intersect/collide with the AMR, `Vehicle_Moving_02`, or `Pedestrian_01` at any point (bounding-box separation check).
4. Confirm the occluder blocks part of the AMR `FrontCamera`'s view of the pedestrian/crosswalk region while the `IntersectionCamera` (elevated, different vantage point) still observes enough of the scene to remain useful — this is the core research premise from `SCENE_SPEC.md` and must be re-confirmed with the current geometry, not assumed.
5. Confirm the signal/pedestrian/vehicle controllers all continue to function normally with the occluder active (no interference).
6. **Pass criteria**: no collisions, controllers unaffected, and a measurable visual occlusion difference between the two camera viewpoints is captured (see §10).

---

## 10. Required Camera Captures

All captures go to `outputs/camera/phase9/<scenario>/`. Given `capture_image` has a documented history of failing in this project (`Annotator 'rgb' not attached to None`), each capture attempt must be immediately verified (non-empty file, reasonable resolution) — a failed capture must be retried once and then explicitly logged as a known limitation, not silently skipped.

**S1_DAY**: infra-camera pedestrian-waiting, infra-camera pedestrian-crossing, infra-camera side-road-vehicle-stopped, infra-camera vehicle-passing, AMR-front-camera baseline view.

**S2_NIGHT_BACKLIGHT**: infra-camera nighttime-waiting, infra-camera nighttime-pedestrian-crossing, infra-camera signal-visibility-low-light, AMR-front-camera low-visibility comparison.

**S3_OCCLUSION**: infra-camera occlusion-scene, AMR-front-camera occluded-view, infra-camera pedestrian-partially-visible, plus a side-by-side capture list explicitly pairing each infra-view capture with its corresponding AMR-view capture for direct comparison.

---

## 11. Required Logs and Reports

- `outputs/logs/phase9_baseline_verification.csv` / `.json` — the Task-1-style table from §1, generated freshly at Phase 9 execution time (not copy-pasted from this planning document).
- `outputs/logs/phase9_s1_day_validation.csv`, `phase9_s2_night_backlight_validation.csv`, `phase9_s3_occlusion_validation.csv` — one row per checklist item in §4–§9, per scenario.
- `outputs/logs/phase9_summary.json` — aggregated pass/fail counts, camera drift results, known limitations.
- `outputs/reports/phase9_validation_report.md` — human-readable narrative report, same structure as prior phase reports (findings → fixes if any → validation results → known limitations → recommended next step).
- `PHASE_PROGRESS.md` — new `## Phase 9: ...` section appended on completion, following the established format.

---

## 12. Pass/Fail Criteria

Phase 9 as a whole is **PASS** only if all of the following hold:

1. Baseline verified live (not assumed) at the start of the session — §1's table reproduced against whatever is actually open.
2. Camera drift = 0 at every checkpoint (§3) — any single nonzero reading is an immediate fail for that checkpoint, requiring restoration and re-verification before continuing.
3. AMR remains fully static through every scenario (§4) — any nonzero settled velocity or position/rotation drift beyond float noise is a fail.
4. ScriptNode `usePath`/`scriptPath` correct in a freshly-reloaded copy of the file, not just the live session (§5).
5. Signal cycle timing exact, `spat_sequence_number` never stalls, across at least 2 full cycles per scenario (§6).
6. Pedestrian and vehicle gating rules hold with zero violations across at least 2 live cycles each (§7, §8).
7. Occlusion scenario shows no collisions and a measurable infra-vs-AMR visibility difference (§9).
8. All required captures exist and are non-trivially sized, or their absence is explicitly logged as a known limitation with root cause (§10).
9. Zero repeated/uncaught Python exceptions traceable to the Phase 9 scripts or the Phase 8 controller logic (GUI-layer async warnings unrelated to controller logic, as characterized in the prior session, do not count against this).

Any single failed item blocks Phase 9 from being marked complete; partial results are reported honestly rather than the phase being marked PASS with caveats buried in prose.

---

## 13. Rollback and Backup Procedure

1. Before any Phase 9 execution work begins: export the current live stage to `outputs/stages/pre_phase9_validation_backup.usd`, regardless of which file is currently open (this captures whatever state Phase 9 actually started from, including the discrepancy noted in §1).
2. If Phase 9 scripts need to modify anything transient for testing (e.g., forcing a specific signal phase to test gating), always do so through the `ScenarioController`/`IntersectionController` command interface (`SET_SIDE_GREEN`, `SET_PED_GREEN`, etc.) — never by directly editing protected prim attributes.
3. If a validation step reveals unexpected drift or damage to a protected prim (§2), stop immediately, restore from `pre_phase9_validation_backup.usd` (or the appropriate baseline recorded value, e.g. the camera JSON), and log the incident before continuing.
4. At the end of a successful Phase 9 session, save the final validated stage as `outputs/stages/phase9_validated.usd` — do not overwrite `phase8_runtime_verified.usd` in place, so the Phase 8 baseline remains independently recoverable.
5. Never delete any `pre_*_backup.usd` file as part of Phase 9 work.

---

## 14. Explicit Scope Boundary

**ROS2, VLM, Nav2, and Hybrid Safety Node integration must NOT begin until Phase 9 is fully complete and reported as PASS.** Phase 9 exists specifically to establish a verified-correct, drift-free, live-validated baseline before any of that work starts — starting it early would mean building on an unverified foundation. This restriction applies regardless of how tempting it may be to "just wire up one topic while we're in here" during Phase 9 execution.

---

## Appendix: Phase 9 Scenario Targets (from kickoff request)

### S1_DAY — Normal Daytime Crossing

**Purpose**: validate the normal daytime crossing scene.

**Requirements**: normal daytime lighting; clear infrastructure camera visibility; pedestrian movement works; vehicle movement works; no significant occlusion; signal cycle works; AMR remains fixed and stable.

**Required captures**: infra-camera pedestrian-waiting; infra-camera pedestrian-crossing; infra-camera side-road-vehicle-stopped; infra-camera vehicle-passing; AMR-front-camera baseline view.

### S2_NIGHT_BACKLIGHT — Low-Visibility / Backlight

**Purpose**: validate low-visibility or backlight conditions without changing scene geometry.

**Requirements**: identical geometry to S1; reduced illumination or strong backlight; reduced pedestrian/signal visibility; infrastructure camera still produces a usable image; no camera pose drift; no actor pose drift.

**Required captures**: infra-camera nighttime-waiting; infra-camera nighttime-pedestrian-crossing; infra-camera signal-visibility-under-low-light; AMR-front-camera low-visibility comparison.

### S3_OCCLUSION — Occlusion Case

**Purpose**: validate that the scene supports occlusion cases where AMR onboard perception is limited but the infrastructure view can still provide context.

**Requirements**: occlusion vehicle blocks part of the AMR front-camera view; pedestrian or crosswalk region partially hidden from the AMR front camera; infrastructure camera still observes enough context; occlusion object does not collide with the AMR, pedestrian, or vehicles; signal and actor controllers still work.

**Required captures**: infra-camera occlusion-scene; AMR-front-camera occluded-view; infra-camera pedestrian-partially-visible; side-by-side capture list for infra-view vs. AMR-view comparison.
