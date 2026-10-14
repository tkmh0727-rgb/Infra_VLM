# Phase 9 Baseline Update: Motion-Refined Stage

**Date**: 2026-08-04
**Status**: `phase9_scenario_config.BASELINE_STAGE_PATH` now points at `outputs/stages/phase8_motion_refined.usd`. Phase 9A (disk-only) re-verified against it — see `outputs/logs/phase9a_motion_refined_baseline_verification.{json,csv}`. Phase 9C is **not yet cleared to start** — see `outputs/reports/phase9_motion_refined_baseline_precheck.md`.

## a. `phase8_runtime_verified.usd` remains the original stable baseline

It was not modified, overwritten, or deleted by the Motion Realism Refinement task (confirmed by file mtime: unchanged since Jul 24, vs. the new file's Aug 3 timestamp). It remains on disk as the independently-recoverable Phase 8 baseline described in `docs/phase9_validation_plan.md` §1 and §13.

## b. `phase8_motion_refined.usd` is the new Phase 9C baseline

It was produced by exporting the live stage (`stage.GetRootLayer().Export(...)`, never `save_as_stage`) after a clean scenario RESET, immediately after the Motion Realism Refinement validation passed. `phase9_scenario_config.BASELINE_STAGE_PATH` has been updated to point at it — all subsequent Phase 9 work (9A/9B/9C) targets this file unless explicitly reverted.

## c. What changed: controller motion profiles only

Only `isaac_sim/scripts/phase8_intersection_logic.py` (speed ramping + yaw smoothing wired into `_step_pedestrian`/`_step_vehicle`) and the new `isaac_sim/scripts/motion_profiles.py` helper module differ from `phase8_runtime_verified.usd`'s controller code. No gating, state-machine, waypoint, or signal-timing logic changed. `phase8_integrated_intersection_controller.py` (the ScriptNode entry point) was not modified. Full detail: `outputs/reports/motion_realism_refinement_report.md`.

## d. Protected prims unchanged

Per `docs/phase9_validation_plan.md` §2, none of the following were touched: `IntersectionCamera`, AMR pose/fixed joint, AMR `FrontCamera`, road/sidewalk/crosswalk/road-marking geometry, traffic signal geometry, waypoint prims, or the `ScenarioController` command interface. Confirmed during Motion Realism Refinement validation: `camera_drift_m = 0.0`, `amr_drift_m = 0.0`, all camera optical parameters bit-for-bit unchanged (`outputs/logs/motion_realism_refinement_summary.json`).

`CAMERA_BASELINE` in `phase9_scenario_config.py` has also now been locked (previously empty/`observed_not_locked`) using the values recorded in `outputs/logs/phase9_camera_baseline_observed.json` during Phase 9B — those values remain valid here since the camera itself was never touched.

## e. Fresh Kit restart + live tick validation required before Phase 9C

During the Motion Realism Refinement session, the live ScriptNode on `/World/ActionGraphs/Phase8IntegratedIntersectionGraph` stopped ticking after repeated Stop/Play cycles, and the documented graph-recreation recovery procedure did not restore it — all validation that session ran through the deterministic harness (`exec()`-calling the logic module's own `setup()`/`compute()` directly) as a workaround, not live ScriptNode ticks. That workaround is valid for functional/logic validation but is **not a substitute for Phase 9C**, which specifically needs to confirm sustained *live* ticking across ≥2 full 45s cycles.

Before Phase 9C starts: restart the Isaac Sim/Kit process fresh (not just Stop/Play within the same session), open `phase8_motion_refined.usd`, and re-run `phase9_validate_baseline.verify_live_scriptnode_tick()` (or the full `run_phase9b_live_baseline_checks()`) to confirm clean live ticking before relying on Play-driven validation again. See `outputs/reports/phase9_motion_refined_baseline_precheck.md` for the exact next-step checklist.
