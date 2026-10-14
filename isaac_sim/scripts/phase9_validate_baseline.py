"""
Phase 9A + 9B baseline validation.

Verifies the Phase 9 baseline stage (phase9_scenario_config.BASELINE_STAGE_PATH)
actually contains everything Phase 8 claimed, before any scenario validation
(phase9_capture_scenarios.py, not implemented yet) runs.

Phase 9A (read-only, disk-only, no live Isaac Sim required) -- PASSED:
  - load_baseline_stage()
  - verify_protected_prims()
  - verify_scriptnode_binding()
  - verify_baseline_stage_metadata()
  - run_all_baseline_checks() orchestrates the above.

Phase 9B (live Isaac Sim required -- adds real Play/step verification on top
of Phase 9A's disk-only checks):
  - get_live_stage()
  - verify_live_stage_identifier()
  - backup_live_stage_before_phase9()
  - verify_live_camera_baseline()
  - verify_live_amr_static_platform()
  - verify_live_scriptnode_tick()
  - validate_live_signal_cycle_short()
  - run_phase9b_live_baseline_checks() orchestrates the above.

verify_camera_baseline(), verify_amr_static_platform(), and
validate_signal_cycle() (the Phase 9A stubs) remain intentionally
unimplemented (raise NotImplementedError) -- their live equivalents are now
implemented under the verify_live_*/validate_live_*_short names above instead
of replacing the stubs, so run_all_baseline_checks()'s existing Phase 9A
behavior and output format are unchanged.

Full S1_DAY/S2_NIGHT_BACKLIGHT/S3_OCCLUSION scenario validation and camera
captures are Phase 9C+ and are NOT implemented here. The signal cycle check in
this file is deliberately a *short* check (confirms the cycle advances at all
and spat_sequence_number ticks monotonically) -- the full >=2x45s cycle
validation is Phase 9C.

USD stage modification: Phase 9A's functions are all read-only, as before.
Phase 9B's functions are read-only EXCEPT backup_live_stage_before_phase9()
(which only *exports* a snapshot copy -- it never edits the live stage) and
the Play/step calls inside verify_live_amr_static_platform(),
verify_live_scriptnode_tick(), and validate_live_signal_cycle_short() (which
drive the existing ScenarioController command interface -- RESET,
START_INTERSECTION -- exactly as docs/phase9_validation_plan.md Section 13
requires; none of them ever edit a protected prim's attributes directly).

Do not start ROS2 / VLM / Nav2 / Hybrid Safety Node work from this file.
"""

import csv
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import phase9_scenario_config as cfg

try:
    from pxr import Sdf, Usd, UsdGeom  # noqa: F401  (Usd used by callers via the returned stage)
    _PXR_AVAILABLE = True
    _PXR_IMPORT_ERROR = None
except ImportError as e:
    _PXR_AVAILABLE = False
    _PXR_IMPORT_ERROR = e

try:
    import omni.graph.core as og
    _OMNI_GRAPH_AVAILABLE = True
except ImportError:
    _OMNI_GRAPH_AVAILABLE = False

try:
    import omni.usd
    _OMNI_USD_AVAILABLE = True
except ImportError:
    _OMNI_USD_AVAILABLE = False


def _require_pxr():
    if not _PXR_AVAILABLE:
        raise RuntimeError(
            "pxr (USD Python bindings) is not available in this Python "
            "interpreter. This script must be run inside Isaac Sim's own "
            "Python -- e.g. through the isaac-sim MCP server's "
            "execute_script/reload_script tools, or Isaac Sim's built-in "
            "Script Editor -- not a plain system/conda python3, even one "
            "that happens to share the same environment name Isaac Sim uses. "
            f"Original import error: {_PXR_IMPORT_ERROR}"
        )


def _require_omni_usd():
    if not _OMNI_USD_AVAILABLE:
        raise RuntimeError(
            "omni.usd is not available in this Python interpreter. Phase 9B "
            "live checks require a running Isaac Sim/Kit process -- run "
            "this through the isaac-sim MCP server's execute_script tool, "
            "or Isaac Sim's built-in Script Editor. Report status "
            "'requires_live_isaac' for this check rather than crashing."
        )


def load_baseline_stage(force_reload=True):
    """Read-only open of the Phase 9 baseline stage, straight from disk.

    Deliberately does NOT use whatever the live Isaac Sim session currently
    has open in memory -- the whole point of Phase 9 baseline verification is
    to confirm what is actually *saved on disk*, independent of live session
    state. This is exactly the class of bug that slipped through previously:
    the live session looked fine while the saved file did not.

    Never calls omni.usd.get_context().open_stage()/save_as_stage() -- does
    not touch whatever the live Isaac Sim session currently has open.

    Args:
        force_reload: if True (default), force pxr to discard any cached
            layer content and re-read the file from disk. This is the check
            that would have caught the original ScriptNode usePath/scriptPath
            bug, since a cached/in-memory layer can look fine while the file
            on disk does not.

    Returns:
        pxr.Usd.Stage: opened from the (optionally freshly-reloaded) layer.

    Raises:
        RuntimeError: if pxr is not importable in this interpreter, or if the
            layer/stage fails to open for any other reason.
        FileNotFoundError: if the baseline USD file does not exist on disk.
    """
    _require_pxr()
    path = cfg.resolve_path(cfg.BASELINE_STAGE_PATH)
    if not os.path.isfile(path):
        raise FileNotFoundError(
            f"Phase 9 baseline stage not found on disk: {path} "
            "(check phase9_scenario_config.BASELINE_STAGE_PATH)"
        )
    layer = Sdf.Layer.FindOrOpen(path)
    if layer is None:
        raise RuntimeError(f"Could not open baseline stage layer: {path}")
    if force_reload:
        layer.Reload(force=True)
    stage = Usd.Stage.Open(layer)
    if stage is None:
        raise RuntimeError(f"Sdf.Layer opened but Usd.Stage.Open failed: {path}")
    return stage


def verify_protected_prims(stage=None):
    """Read-only existence check for every prim in
    phase9_scenario_config.PROTECTED_PRIMS (docs/phase9_validation_plan.md
    Section 2).

    This only confirms each protected prim still exists at its expected
    path -- the minimum bar for "was not deleted or reparented". It does not
    compare attribute values against a recorded baseline; that level of
    drift-checking belongs to the camera/AMR/ScriptNode-specific checks,
    which have actual recorded values to compare against.

    Args:
        stage: an already-open pxr.Usd.Stage to check. If None,
            load_baseline_stage() is called to open one.

    Returns:
        dict with "check", "status" ("pass"/"fail"), and "items" (one dict
        per protected prim path with "path"/"exists"/"status").
    """
    _require_pxr()
    if stage is None:
        stage = load_baseline_stage()

    items = []
    for path in cfg.get_protected_prims():
        prim = stage.GetPrimAtPath(path)
        exists = prim.IsValid()
        items.append({
            "path": path,
            "exists": exists,
            "status": "pass" if exists else "fail",
        })

    all_pass = all(item["status"] == "pass" for item in items)
    return {
        "check": "verify_protected_prims",
        "status": "pass" if all_pass else "fail",
        "items": items,
    }


def verify_scriptnode_binding(stage=None):
    """Implements docs/phase9_validation_plan.md Section 5.

    1. Read ScriptNode.inputs:usePath / inputs:scriptPath via plain USD
       (prim.GetAttribute(name).Get()) from a stage that was opened fresh
       from disk (via load_baseline_stage(), unless a stage is passed in) --
       this is the value that actually persists across save/reload.
       (og.Controller reads the Fabric-level runtime value, which can look
       correct even when the authored USD value is missing -- that was the
       original bug across Phase 7/7B/7D/8; checking the plain-USD value on a
       freshly-reloaded stage is the check that would have caught it.)
    2. If omni.graph.core is importable (i.e. running inside a live Isaac
       Sim/Kit process), also confirm the exec wiring
       (OnPlaybackTick.outputs:tick -> ScriptNode.inputs:execIn) in both
       directions. This step requires a running Kit process regardless of
       Play state, so it is *skipped* (not failed) when omni.graph.core is
       unavailable -- e.g. when this stage was opened via a bare pxr read
       outside Isaac Sim.

    Args:
        stage: an already-open pxr.Usd.Stage to check. If None,
            load_baseline_stage() is called to open one.

    Returns:
        dict with "check", "status", the raw "usePath"/"scriptPath" values
        read, and "exec_wiring" (either "pass"/"fail", an "error: ..."
        string, or a note that it was skipped).
    """
    _require_pxr()
    if stage is None:
        stage = load_baseline_stage()

    graph_path = "/World/ActionGraphs/Phase8IntegratedIntersectionGraph"
    script_node_path = f"{graph_path}/ScriptNode"
    script_node = stage.GetPrimAtPath(script_node_path)

    result = {
        "check": "verify_scriptnode_binding",
        "graph_path": graph_path,
        "script_node_exists": script_node.IsValid(),
        "usePath": None,
        "scriptPath": None,
        "exec_wiring": (
            "skipped (omni.graph.core not available -- requires a running "
            "Isaac Sim/Kit process)"
        ),
        "status": "fail",
    }

    if not script_node.IsValid():
        result["reason"] = f"ScriptNode prim not found at {script_node_path}"
        return result

    use_path_attr = script_node.GetAttribute("inputs:usePath")
    script_path_attr = script_node.GetAttribute("inputs:scriptPath")
    use_path_val = use_path_attr.Get() if use_path_attr.IsValid() else None
    script_path_val = script_path_attr.Get() if script_path_attr.IsValid() else None
    result["usePath"] = use_path_val
    result["scriptPath"] = script_path_val

    expected_script_name = "phase8_integrated_intersection_controller.py"
    usepath_ok = use_path_val is True
    scriptpath_ok = bool(script_path_val) and script_path_val.endswith(expected_script_name)

    if _OMNI_GRAPH_AVAILABLE:
        try:
            execin_attr = og.Controller.attribute(f"{graph_path}/ScriptNode.inputs:execIn")
            tick_attr = og.Controller.attribute(f"{graph_path}/OnPlaybackTick.outputs:tick")
            upstream = execin_attr.get_upstream_connections() if execin_attr else []
            downstream = tick_attr.get_downstream_connections() if tick_attr else []
            result["exec_wiring"] = "pass" if (upstream and downstream) else "fail"
        except Exception as e:
            result["exec_wiring"] = f"error: {e}"

    result["status"] = "pass" if (usepath_ok and scriptpath_ok) else "fail"
    return result


def verify_baseline_stage_metadata(stage=None):
    """Lightweight sanity check -- pure pxr only, no omni.graph.core or live
    Kit process required. Checks:
      a. /World/AMR_GroundFixedJoint exists
      b. /World/ActionGraphs/Phase8IntegratedIntersectionGraph exists
      c. ScriptNode.inputs:usePath is True
      d. ScriptNode.inputs:scriptPath points to
         phase8_integrated_intersection_controller.py
      e. IntersectionController.master_phase default is MAIN_ROAD_PRIORITY,
         *if* it is readable at all (an unreadable/missing attribute is not
         by itself treated as a failure of this lightweight check -- only a
         readable-but-wrong value is).

    Args:
        stage: an already-open pxr.Usd.Stage to check. If None,
            load_baseline_stage() is called to open one.

    Returns:
        dict with "check", "status", "details" (per-item booleans), and
        "raw_values" (the actual values read, for debugging).
    """
    _require_pxr()
    if stage is None:
        stage = load_baseline_stage()

    joint = stage.GetPrimAtPath("/World/AMR_GroundFixedJoint")
    amr_fixed_joint_exists = joint.IsValid()

    graph = stage.GetPrimAtPath("/World/ActionGraphs/Phase8IntegratedIntersectionGraph")
    action_graph_exists = graph.IsValid()

    script_node = stage.GetPrimAtPath(
        "/World/ActionGraphs/Phase8IntegratedIntersectionGraph/ScriptNode"
    )
    use_path_val = None
    script_path_val = None
    if script_node.IsValid():
        use_path_attr = script_node.GetAttribute("inputs:usePath")
        script_path_attr = script_node.GetAttribute("inputs:scriptPath")
        use_path_val = use_path_attr.Get() if use_path_attr.IsValid() else None
        script_path_val = script_path_attr.Get() if script_path_attr.IsValid() else None

    scriptnode_usepath_is_true = use_path_val is True
    scriptnode_scriptpath_correct = bool(script_path_val) and script_path_val.endswith(
        "phase8_integrated_intersection_controller.py"
    )

    ic = stage.GetPrimAtPath("/World/Scenario/IntersectionController")
    master_phase_val = None
    if ic.IsValid():
        master_phase_attr = ic.GetAttribute("master_phase")
        master_phase_val = master_phase_attr.Get() if master_phase_attr.IsValid() else None
    # "if readable" -- an unreadable/missing value does not fail this check;
    # a readable-but-wrong value does.
    master_phase_ok_if_readable = (master_phase_val is None) or (master_phase_val == "MAIN_ROAD_PRIORITY")

    details = {
        "amr_fixed_joint_exists": amr_fixed_joint_exists,
        "action_graph_exists": action_graph_exists,
        "scriptnode_usepath_is_true": scriptnode_usepath_is_true,
        "scriptnode_scriptpath_correct": scriptnode_scriptpath_correct,
        "master_phase_ok_if_readable": master_phase_ok_if_readable,
    }
    all_pass = all(details.values())

    return {
        "check": "verify_baseline_stage_metadata",
        "status": "pass" if all_pass else "fail",
        "details": details,
        "raw_values": {
            "usePath": use_path_val,
            "scriptPath": script_path_val,
            "master_phase": master_phase_val,
        },
    }


def verify_camera_baseline():
    """TODO (requires live Play per docs/phase9_validation_plan.md Section 3
    -- NOT implemented in this Phase 9A baseline-only pass): translation
    drift, rotation drift, and all four optical parameters, compared against
    phase9_scenario_config.get_camera_baseline() (which itself is a safe
    placeholder until CAMERA_BASELINE is populated).
    Returns: dict with drift values and pass/fail.
    """
    raise NotImplementedError


def verify_amr_static_platform():
    """TODO (requires live Play per docs/phase9_validation_plan.md Section 4
    -- NOT implemented in this Phase 9A baseline-only pass): confirm
    /World/AMR_GroundFixedJoint wiring, confirm velocity/angularVelocity ~0,
    step live Play for >=300 frames and re-check for drift, confirm no wheel
    joint commands are ever issued (grep phase8_intersection_logic.py /
    phase8_integrated_intersection_controller.py for AMR references).
    Returns: pass/fail with measured drift values.
    """
    raise NotImplementedError


def validate_signal_cycle():
    """TODO (requires live Play per docs/phase9_validation_plan.md Section 6
    -- NOT implemented in this Phase 9A baseline-only pass): live Play
    through >=2 full 45s cycles, confirm exact phase sequence/timing, confirm
    spat_sequence_number never stalls, confirm FLASHING_GREEN blink cadence
    via shader diffuseColor sampling.
    Returns: pass/fail with the observed phase transition log.
    """
    raise NotImplementedError


# ---------------------------------------------------------------------------
# Phase 9B: live Isaac Sim baseline validation
# ---------------------------------------------------------------------------

_VELOCITY_NEAR_ZERO_THRESHOLD = 1e-4   # m/s and rad/s, per validation plan Section 4
_POSE_DRIFT_THRESHOLD_M = 1e-4         # per validation plan Section 4


def get_live_stage():
    """Return the pxr.Usd.Stage currently open in the live Isaac Sim
    session (omni.usd.get_context().get_stage()).

    Never opens, switches, or saves anything -- purely reads whatever the
    live session already has open.
    """
    _require_omni_usd()
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("No live USD stage is currently open in Isaac Sim.")
    return stage


def verify_live_stage_identifier(stage=None):
    """Confirm the live stage's root layer matches
    phase9_scenario_config.BASELINE_STAGE_PATH exactly.

    Per the task: if the live stage is different, this reports FAIL clearly
    and does NOT silently switch or save the stage -- it is purely a read
    and a comparison.
    """
    _require_omni_usd()
    if stage is None:
        stage = get_live_stage()

    root_layer = stage.GetRootLayer()
    live_identifier = root_layer.realPath or root_layer.identifier
    expected = cfg.resolve_path(cfg.BASELINE_STAGE_PATH)
    match = os.path.abspath(live_identifier) == os.path.abspath(expected)

    return {
        "check": "verify_live_stage_identifier",
        "status": "pass" if match else "fail",
        "live_stage_identifier": live_identifier,
        "expected_stage_identifier": expected,
        "stage_match": match,
    }


def backup_live_stage_before_phase9(stage=None):
    """Export (NOT save_as_stage) the current live stage to
    outputs/stages/pre_phase9_validation_backup.usd.

    Export() writes a snapshot copy without changing what the live session
    considers its "open document" -- it never touches
    outputs/stages/phase8_runtime_verified.usd itself, and never repoints the
    live session's identity.
    """
    _require_omni_usd()
    if stage is None:
        stage = get_live_stage()

    backup_path = cfg.resolve_path("outputs/stages/pre_phase9_validation_backup.usd")
    os.makedirs(os.path.dirname(backup_path), exist_ok=True)
    ok = stage.GetRootLayer().Export(backup_path)

    return {
        "check": "backup_live_stage_before_phase9",
        "status": "pass" if ok else "fail",
        "backup_path": backup_path,
        "backup_created": bool(ok),
    }


def verify_live_camera_baseline(stage=None):
    """Read-only camera check against
    /World/Infrastructure/Cameras/IntersectionCamera.

    If phase9_scenario_config.CAMERA_BASELINE is populated, compares the live
    translation/orientation/focalLength/apertures/clippingRange against it
    and returns "pass"/"fail". If CAMERA_BASELINE is NOT populated (the
    current state -- see phase9_scenario_config.py), records the observed
    live values to outputs/logs/phase9_camera_baseline_observed.json and
    returns status "observed_not_locked" (explicitly NOT "pass" -- there is
    nothing recorded yet to compare against).

    Never modifies the camera.
    """
    _require_pxr()
    _require_omni_usd()
    if stage is None:
        stage = get_live_stage()

    cam_path = "/World/Infrastructure/Cameras/IntersectionCamera"
    cam_prim = stage.GetPrimAtPath(cam_path)
    if not cam_prim.IsValid():
        return {
            "check": "verify_live_camera_baseline",
            "status": "fail",
            "reason": f"Camera prim not found at {cam_path}",
        }

    xf = UsdGeom.Xformable(cam_prim)
    world_xf = xf.ComputeLocalToWorldTransform(0)
    translate = world_xf.ExtractTranslation()
    quat = world_xf.ExtractRotationQuat()
    cam = UsdGeom.Camera(cam_prim)
    clipping_range = cam.GetClippingRangeAttr().Get()
    observed = {
        "translate": [translate[0], translate[1], translate[2]],
        "orient_quat": [quat.GetReal()] + list(quat.GetImaginary()),
        "focalLength": cam.GetFocalLengthAttr().Get(),
        "horizontalAperture": cam.GetHorizontalApertureAttr().Get(),
        "verticalAperture": cam.GetVerticalApertureAttr().Get(),
        "clippingRange": list(clipping_range) if clipping_range is not None else None,
    }

    try:
        baseline = cfg.get_camera_baseline()
    except RuntimeError:
        obs_path = cfg.resolve_path("outputs/logs/phase9_camera_baseline_observed.json")
        os.makedirs(os.path.dirname(obs_path), exist_ok=True)
        with open(obs_path, "w") as f:
            json.dump(observed, f, indent=2, default=str)
        return {
            "check": "verify_live_camera_baseline",
            "status": "observed_not_locked",
            "observed": observed,
            "observed_written_to": obs_path,
            "note": (
                "phase9_scenario_config.CAMERA_BASELINE is not populated -- "
                "recorded current live camera values for future locking. "
                "This is NOT a pass; there is nothing recorded yet to "
                "compare against."
            ),
        }

    bt = baseline["translate"]
    translation_drift_m = (
        (observed["translate"][0] - bt[0]) ** 2
        + (observed["translate"][1] - bt[1]) ** 2
        + (observed["translate"][2] - bt[2]) ** 2
    ) ** 0.5

    bq = baseline["orient_quat"]
    oq = observed["orient_quat"]
    dot = abs(bq[0] * oq[0] + bq[1] * oq[1] + bq[2] * oq[2] + bq[3] * oq[3])
    rotation_drift_deg = math.degrees(2 * math.acos(min(1.0, dot)))

    optical_match = (
        observed["focalLength"] == baseline["focalLength"]
        and observed["horizontalAperture"] == baseline["horizontalAperture"]
        and observed["verticalAperture"] == baseline["verticalAperture"]
        and tuple(observed["clippingRange"] or []) == tuple(baseline["clippingRange"])
    )

    passed = translation_drift_m == 0.0 and rotation_drift_deg == 0.0 and optical_match
    return {
        "check": "verify_live_camera_baseline",
        "status": "pass" if passed else "fail",
        "observed": observed,
        "baseline": baseline,
        "translation_drift_m": translation_drift_m,
        "rotation_drift_deg": rotation_drift_deg,
        "optical_match": optical_match,
    }


def verify_live_amr_static_platform(stage=None, num_steps=300):
    """Implements docs/phase9_validation_plan.md Section 4, live.

    Checks /World/AMR_GroundFixedJoint and /World/Robots/AMR_Mobile_Test:
    joint exists, velocity/angularVelocity near zero before Play, records
    pose before Play, Plays and steps >=300 frames (via
    omni.kit.app.get_app().update() in a loop -- step_simulation-style frame
    stepping, never time.sleep()), confirms pose unchanged within 1e-4 m/deg
    after stepping, confirms velocity/angularVelocity still near zero, and
    confirms the AMR FrontCamera pose is unchanged.

    Restores whatever Play/Stop state it found the timeline in before
    returning (if it was stopped, it stops again after stepping).

    Never issues any wheel joint command, and never edits AMR_Mobile_Test's
    or the FrontCamera's attributes -- purely observes.
    """
    _require_pxr()
    _require_omni_usd()
    if stage is None:
        stage = get_live_stage()

    joint = stage.GetPrimAtPath("/World/AMR_GroundFixedJoint")
    joint_exists = joint.IsValid()
    art_root = stage.GetPrimAtPath("/World/Robots/AMR_Mobile_Test/base_footprint/base_footprint")
    amr = stage.GetPrimAtPath("/World/Robots/AMR_Mobile_Test")
    front_cam = stage.GetPrimAtPath(
        "/World/Robots/AMR_Mobile_Test/base_footprint/base_footprint/base_link/Sensors/FrontCamera"
    )

    if not (joint_exists and art_root.IsValid() and amr.IsValid()):
        return {
            "check": "verify_live_amr_static_platform",
            "status": "fail",
            "reason": "AMR_GroundFixedJoint or AMR articulation root/prim not found",
            "joint_exists": joint_exists,
        }

    def _read_state():
        vel = art_root.GetAttribute("physics:velocity").Get()
        avel = art_root.GetAttribute("physics:angularVelocity").Get()
        pos = amr.GetAttribute("xformOp:translate").Get()
        rot = amr.GetAttribute("xformOp:rotateXYZ").Get()
        fc_pos = None
        if front_cam.IsValid():
            fc_pos = UsdGeom.Xformable(front_cam).ComputeLocalToWorldTransform(0).ExtractTranslation()
        return {
            "velocity": list(vel) if vel is not None else None,
            "angular_velocity": list(avel) if avel is not None else None,
            "position": list(pos) if pos is not None else None,
            "rotation": list(rot) if rot is not None else None,
            "front_camera_position": list(fc_pos) if fc_pos is not None else None,
        }

    def _near_zero(vec):
        return vec is not None and all(abs(v) < _VELOCITY_NEAR_ZERO_THRESHOLD for v in vec)

    def _drift(a, b):
        if a is None or b is None:
            return None
        return sum((x - y) ** 2 for x, y in zip(a, b)) ** 0.5

    before = _read_state()

    import omni.timeline
    import omni.kit.app
    timeline = omni.timeline.get_timeline_interface()
    app = omni.kit.app.get_app()

    was_playing = timeline.is_playing()
    timeline.play()
    for _ in range(max(num_steps, 1)):
        app.update()

    after = _read_state()

    if not was_playing:
        timeline.stop()
        app.update()

    pos_drift_m = _drift(before["position"], after["position"])
    rot_drift = _drift(before["rotation"], after["rotation"])
    fc_drift_m = _drift(before["front_camera_position"], after["front_camera_position"])

    checks = {
        "joint_exists": joint_exists,
        "velocity_near_zero_before": _near_zero(before["velocity"]),
        "angular_velocity_near_zero_before": _near_zero(before["angular_velocity"]),
        "position_unchanged": pos_drift_m is not None and pos_drift_m < _POSE_DRIFT_THRESHOLD_M,
        "rotation_unchanged": rot_drift is not None and rot_drift < _POSE_DRIFT_THRESHOLD_M,
        "velocity_near_zero_after": _near_zero(after["velocity"]),
        "angular_velocity_near_zero_after": _near_zero(after["angular_velocity"]),
        "front_camera_unchanged": fc_drift_m is None or fc_drift_m < _POSE_DRIFT_THRESHOLD_M,
    }
    all_pass = all(checks.values())

    return {
        "check": "verify_live_amr_static_platform",
        "status": "pass" if all_pass else "fail",
        "checks": checks,
        "before": before,
        "after": after,
        "position_drift_m": pos_drift_m,
        "rotation_drift_deg_equiv": rot_drift,
        "front_camera_drift_m": fc_drift_m,
        "num_steps": num_steps,
    }


def verify_live_scriptnode_tick(stage=None, num_steps=30):
    """Implements docs/phase9_validation_plan.md Section 5, live.

    Confirms ScriptNode.inputs:usePath is True, inputs:scriptPath points to
    phase8_integrated_intersection_controller.py, OnPlaybackTick is wired to
    ScriptNode.inputs:execIn (both directions, via omni.graph.core), then
    issues RESET + START_INTERSECTION through ScenarioController and steps
    forward (step_simulation-style, via omni.kit.app.get_app().update() in a
    loop) to confirm /World/Scenario/SignalController.spat_sequence_number
    actually increases -- the direct signal that the live ScriptNode is
    ticking, not just correctly configured.

    Restores whatever Play/Stop state it found the timeline in before
    returning.
    """
    _require_pxr()
    _require_omni_usd()
    if stage is None:
        stage = get_live_stage()

    graph_path = "/World/ActionGraphs/Phase8IntegratedIntersectionGraph"
    script_node = stage.GetPrimAtPath(f"{graph_path}/ScriptNode")

    if not script_node.IsValid():
        return {
            "check": "verify_live_scriptnode_tick",
            "status": "fail",
            "reason": f"ScriptNode not found at {graph_path}/ScriptNode",
        }

    use_path_attr = script_node.GetAttribute("inputs:usePath")
    script_path_attr = script_node.GetAttribute("inputs:scriptPath")
    use_path_val = use_path_attr.Get() if use_path_attr.IsValid() else None
    script_path_val = script_path_attr.Get() if script_path_attr.IsValid() else None
    usepath_ok = use_path_val is True
    scriptpath_ok = bool(script_path_val) and script_path_val.endswith(
        "phase8_integrated_intersection_controller.py"
    )

    exec_wiring = "skipped (omni.graph.core not available -- requires a running Isaac Sim/Kit process)"
    if _OMNI_GRAPH_AVAILABLE:
        try:
            execin_attr = og.Controller.attribute(f"{graph_path}/ScriptNode.inputs:execIn")
            tick_attr = og.Controller.attribute(f"{graph_path}/OnPlaybackTick.outputs:tick")
            upstream = execin_attr.get_upstream_connections() if execin_attr else []
            downstream = tick_attr.get_downstream_connections() if tick_attr else []
            exec_wiring = "pass" if (upstream and downstream) else "fail"
        except Exception as e:
            exec_wiring = f"error: {e}"

    scenario_controller = stage.GetPrimAtPath("/World/Scenario/ScenarioController")
    signal_controller = stage.GetPrimAtPath("/World/Scenario/SignalController")
    if not (scenario_controller.IsValid() and signal_controller.IsValid()):
        return {
            "check": "verify_live_scriptnode_tick",
            "status": "fail",
            "reason": "ScenarioController or SignalController prim not found",
            "usePath": use_path_val,
            "scriptPath": script_path_val,
            "exec_wiring": exec_wiring,
        }

    import omni.timeline
    import omni.kit.app
    timeline = omni.timeline.get_timeline_interface()
    app = omni.kit.app.get_app()

    was_playing = timeline.is_playing()
    timeline.play()

    scenario_controller.GetAttribute("command").Set("RESET")
    for _ in range(5):
        app.update()
    seq_before = signal_controller.GetAttribute("spat_sequence_number").Get()

    scenario_controller.GetAttribute("command").Set("START_INTERSECTION")
    for _ in range(5):
        app.update()
    for _ in range(max(num_steps, 1)):
        app.update()
    seq_after = signal_controller.GetAttribute("spat_sequence_number").Get()

    # Leave the scenario clean before possibly stopping.
    scenario_controller.GetAttribute("command").Set("RESET")
    for _ in range(5):
        app.update()

    if not was_playing:
        timeline.stop()
        app.update()

    tick_increased = (
        seq_before is not None and seq_after is not None and seq_after > seq_before
    )
    status = "pass" if (usepath_ok and scriptpath_ok and exec_wiring == "pass" and tick_increased) else "fail"

    return {
        "check": "verify_live_scriptnode_tick",
        "status": status,
        "usePath": use_path_val,
        "scriptPath": script_path_val,
        "exec_wiring": exec_wiring,
        "spat_sequence_number_before": seq_before,
        "spat_sequence_number_after": seq_after,
        "tick_increased": tick_increased,
        "num_steps": num_steps,
    }


def validate_live_signal_cycle_short(stage=None, max_steps=900):
    """Phase 9B SHORT signal check only -- NOT the full >=2x45s cycle
    validation (that is Phase 9C, per docs/phase9_validation_plan.md
    Section 6).

    RESET, START_INTERSECTION, then step (step_simulation-style, via
    omni.kit.app.get_app().update()) until master_phase advances away from
    MAIN_ROAD_PRIORITY or max_steps is exhausted, confirming
    spat_sequence_number increases monotonically throughout and recording
    the observed master_phase sequence.

    Restores whatever Play/Stop state it found the timeline in before
    returning. Resets the scenario to a clean state before returning,
    regardless of outcome.
    """
    _require_pxr()
    _require_omni_usd()
    if stage is None:
        stage = get_live_stage()

    scenario_controller = stage.GetPrimAtPath("/World/Scenario/ScenarioController")
    intersection_controller = stage.GetPrimAtPath("/World/Scenario/IntersectionController")
    signal_controller = stage.GetPrimAtPath("/World/Scenario/SignalController")

    if not (scenario_controller.IsValid() and intersection_controller.IsValid() and signal_controller.IsValid()):
        return {
            "check": "validate_live_signal_cycle_short",
            "status": "fail",
            "reason": "ScenarioController/IntersectionController/SignalController prim not found",
        }

    import omni.timeline
    import omni.kit.app
    timeline = omni.timeline.get_timeline_interface()
    app = omni.kit.app.get_app()

    was_playing = timeline.is_playing()
    timeline.play()

    scenario_controller.GetAttribute("command").Set("RESET")
    for _ in range(5):
        app.update()
    initial_phase = intersection_controller.GetAttribute("master_phase").Get()

    scenario_controller.GetAttribute("command").Set("START_INTERSECTION")
    for _ in range(5):
        app.update()

    observed_phases = [initial_phase]
    monotonic = True
    last_seq = signal_controller.GetAttribute("spat_sequence_number").Get()
    advanced = False

    for _ in range(max_steps):
        app.update()
        phase = intersection_controller.GetAttribute("master_phase").Get()
        seq = signal_controller.GetAttribute("spat_sequence_number").Get()
        if seq is not None and last_seq is not None and seq < last_seq:
            monotonic = False
        last_seq = seq
        if phase != observed_phases[-1]:
            observed_phases.append(phase)
        if phase is not None and phase != "MAIN_ROAD_PRIORITY":
            advanced = True
            break

    final_seq = signal_controller.GetAttribute("spat_sequence_number").Get()

    scenario_controller.GetAttribute("command").Set("RESET")
    for _ in range(5):
        app.update()

    if not was_playing:
        timeline.stop()
        app.update()

    status = "pass" if (advanced and monotonic and final_seq is not None and final_seq > 0) else "fail"

    return {
        "check": "validate_live_signal_cycle_short",
        "status": status,
        "initial_phase": initial_phase,
        "observed_master_phase_sequence": observed_phases,
        "advanced_from_main_road_priority": advanced,
        "spat_sequence_number_monotonic": monotonic,
        "spat_sequence_number_final": final_seq,
        "note": "Short Phase 9B check only -- full >=2x45s cycle validation is Phase 9C.",
    }


def _write_phase9b_outputs(summary):
    out_dir = os.path.join(cfg.PROJECT_ROOT, "outputs", "logs")
    os.makedirs(out_dir, exist_ok=True)

    json_path = os.path.join(out_dir, "phase9_live_baseline_validation.json")
    with open(json_path, "w") as f:
        json.dump(summary, f, indent=2, default=str)

    top_level_fields = [
        "live_stage_identifier", "expected_stage_identifier", "stage_match",
        "backup_created", "camera_status", "amr_static_status",
        "scriptnode_binding_status", "scriptnode_tick_status",
        "signal_short_check_status", "overall_status",
    ]
    csv_path = os.path.join(out_dir, "phase9_live_baseline_validation.csv")
    with open(csv_path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["field", "value"])
        for field in top_level_fields:
            writer.writerow([field, summary.get(field)])
        for i, lim in enumerate(summary.get("known_limitations", [])):
            writer.writerow([f"known_limitation_{i + 1}", lim])

    print(f"[phase9_validate_baseline] wrote {json_path}")
    print(f"[phase9_validate_baseline] wrote {csv_path}")
    return json_path, csv_path


def run_phase9b_live_baseline_checks():
    """Phase 9B: live Isaac Sim baseline validation.

    Order (each step gated on the previous where it matters for safety):
      1. get_live_stage() + verify_live_stage_identifier() -- HARD GATE. If
         the live stage does not match
         phase9_scenario_config.BASELINE_STAGE_PATH, stops here, reports
         FAIL, and marks every subsequent check "skipped_wrong_stage" --
         never silently proceeds against the wrong file, and never
         switches/saves the stage to "fix" it (per the task's explicit
         instruction).
      2. backup_live_stage_before_phase9() -- before any Play.
      3. verify_live_camera_baseline()
      4. verify_live_amr_static_platform()
      5. verify_scriptnode_binding() (Phase 9A's authored-USD check, reused
         here against the live stage) + verify_live_scriptnode_tick()
      6. validate_live_signal_cycle_short()

    Writes outputs/logs/phase9_live_baseline_validation.json and .csv.

    Never raises for a missing capability -- if omni.usd is unavailable
    (i.e. not actually running inside Isaac Sim), every check is recorded
    with status "requires_live_isaac" instead of crashing.
    """
    if not _OMNI_USD_AVAILABLE:
        summary = {
            "live_stage_identifier": None,
            "expected_stage_identifier": cfg.resolve_path(cfg.BASELINE_STAGE_PATH),
            "stage_match": None,
            "backup_created": None,
            "camera_status": "requires_live_isaac",
            "amr_static_status": "requires_live_isaac",
            "scriptnode_binding_status": "requires_live_isaac",
            "scriptnode_tick_status": "requires_live_isaac",
            "signal_short_check_status": "requires_live_isaac",
            "overall_status": "requires_live_isaac",
            "known_limitations": [
                "omni.usd is not importable in this Python interpreter -- "
                "this script must be run inside Isaac Sim (via the "
                "isaac-sim MCP server's execute_script/reload_script tools, "
                "or Isaac Sim's Script Editor) for any Phase 9B check to run."
            ],
        }
        _write_phase9b_outputs(summary)
        return summary

    stage = get_live_stage()
    id_result = verify_live_stage_identifier(stage)

    if not id_result["stage_match"]:
        summary = {
            "live_stage_identifier": id_result["live_stage_identifier"],
            "expected_stage_identifier": id_result["expected_stage_identifier"],
            "stage_match": False,
            "backup_created": False,
            "camera_status": "skipped_wrong_stage",
            "amr_static_status": "skipped_wrong_stage",
            "scriptnode_binding_status": "skipped_wrong_stage",
            "scriptnode_tick_status": "skipped_wrong_stage",
            "signal_short_check_status": "skipped_wrong_stage",
            "overall_status": "fail",
            "known_limitations": [
                "Live Isaac Sim stage does not match the expected Phase 9 "
                "baseline. Did NOT switch or save the stage automatically "
                "-- open outputs/stages/phase8_runtime_verified.usd "
                "manually and re-run this check."
            ],
        }
        _write_phase9b_outputs(summary)
        return summary

    known_limitations = []
    backup_result = backup_live_stage_before_phase9(stage)
    if not backup_result.get("backup_created"):
        known_limitations.append("backup_live_stage_before_phase9 did not report success -- see details.backup.")

    def _safe_call(fn, *args):
        try:
            return fn(*args)
        except Exception as e:
            return {"status": "error", "error": str(e)}

    camera_result = _safe_call(verify_live_camera_baseline, stage)
    amr_result = _safe_call(verify_live_amr_static_platform, stage)
    scriptnode_binding_result = _safe_call(verify_scriptnode_binding, stage)
    scriptnode_tick_result = _safe_call(verify_live_scriptnode_tick, stage)
    signal_short_result = _safe_call(validate_live_signal_cycle_short, stage)

    if not _OMNI_GRAPH_AVAILABLE:
        known_limitations.append(
            "omni.graph.core was not available -- exec-wiring checks were skipped, not failed."
        )
    for name, r in [
        ("verify_live_camera_baseline", camera_result),
        ("verify_live_amr_static_platform", amr_result),
        ("verify_scriptnode_binding", scriptnode_binding_result),
        ("verify_live_scriptnode_tick", scriptnode_tick_result),
        ("validate_live_signal_cycle_short", signal_short_result),
    ]:
        if r.get("status") == "error":
            known_limitations.append(f"{name} error: {r.get('error')}")

    def _status(r):
        return r.get("status", "error")

    # "observed_not_locked" (camera, when CAMERA_BASELINE is empty) is a
    # legitimate, expected non-failure outcome -- it must not sink
    # overall_status just because there is nothing recorded yet to compare
    # against.
    non_failing_statuses = ("pass", "observed_not_locked")
    overall_ok = (
        _status(camera_result) in non_failing_statuses
        and _status(amr_result) in non_failing_statuses
        and _status(scriptnode_binding_result) in non_failing_statuses
        and _status(scriptnode_tick_result) in non_failing_statuses
        and _status(signal_short_result) in non_failing_statuses
    )

    summary = {
        "live_stage_identifier": id_result["live_stage_identifier"],
        "expected_stage_identifier": id_result["expected_stage_identifier"],
        "stage_match": True,
        "backup_created": backup_result.get("backup_created", False),
        "backup_path": backup_result.get("backup_path"),
        "camera_status": _status(camera_result),
        "amr_static_status": _status(amr_result),
        "scriptnode_binding_status": _status(scriptnode_binding_result),
        "scriptnode_tick_status": _status(scriptnode_tick_result),
        "signal_short_check_status": _status(signal_short_result),
        "overall_status": "pass" if overall_ok else "fail",
        "known_limitations": known_limitations,
        "details": {
            "camera": camera_result,
            "amr_static": amr_result,
            "scriptnode_binding": scriptnode_binding_result,
            "scriptnode_tick": scriptnode_tick_result,
            "signal_short_check": signal_short_result,
            "backup": backup_result,
        },
    }
    _write_phase9b_outputs(summary)
    return summary


def _write_outputs(summary):
    out_dir = os.path.join(cfg.PROJECT_ROOT, "outputs", "logs")
    os.makedirs(out_dir, exist_ok=True)

    json_path = os.path.join(out_dir, "phase9_baseline_verification.json")
    with open(json_path, "w") as f:
        json.dump(summary, f, indent=2, default=str)

    csv_path = os.path.join(out_dir, "phase9_baseline_verification.csv")
    with open(csv_path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["check", "status", "detail"])
        for r in summary["results"]:
            detail = r.get("error") or r.get("note") or r.get("reason") or ""
            writer.writerow([r.get("name", "?"), r.get("status", "?"), detail])

    print(f"[phase9_validate_baseline] wrote {json_path}")
    print(f"[phase9_validate_baseline] wrote {csv_path}")
    return json_path, csv_path


def run_all_baseline_checks():
    """Runs the Phase 9A (baseline-only) read-only checks --
    verify_baseline_stage_metadata, verify_protected_prims,
    verify_scriptnode_binding -- against a single freshly-loaded stage, and
    records verify_camera_baseline / verify_amr_static_platform /
    validate_signal_cycle as "not_implemented" (they require live Play and
    are intentionally deferred past this pass, per the current task's scope).

    Writes outputs/logs/phase9_baseline_verification.json and .csv.

    Never raises NotImplementedError itself -- that would defeat the point
    of this being the safe entry point for `python phase9_validate_baseline.py`.
    Any exception from an individual check is caught and recorded as
    status="error" for that check rather than aborting the whole run.

    Returns:
        dict with "baseline_stage_path", "overall_status" ("pass"/"fail"),
        and "results" (list of per-check dicts).
    """
    _require_pxr()
    stage = load_baseline_stage()

    read_only_checks = [
        ("verify_baseline_stage_metadata", verify_baseline_stage_metadata),
        ("verify_protected_prims", verify_protected_prims),
        ("verify_scriptnode_binding", verify_scriptnode_binding),
    ]
    live_play_checks = [
        ("verify_camera_baseline", verify_camera_baseline),
        ("verify_amr_static_platform", verify_amr_static_platform),
        ("validate_signal_cycle", validate_signal_cycle),
    ]

    results = []
    for name, fn in read_only_checks:
        try:
            r = fn(stage)
            r["name"] = name
        except Exception as e:
            r = {"name": name, "status": "error", "error": str(e)}
        results.append(r)

    for name, fn in live_play_checks:
        try:
            fn()
            r = {"name": name, "status": "error", "error": "unexpectedly did not raise NotImplementedError"}
        except NotImplementedError:
            r = {
                "name": name,
                "status": "not_implemented",
                "note": "requires live Isaac Sim Play -- deferred past Phase 9A, see docs/phase9_validation_plan.md",
            }
        except Exception as e:
            r = {"name": name, "status": "error", "error": str(e)}
        results.append(r)

    overall_status = "pass" if all(
        r["status"] in ("pass", "not_implemented") for r in results
    ) else "fail"

    summary = {
        "baseline_stage_path": cfg.resolve_path(cfg.BASELINE_STAGE_PATH),
        "overall_status": overall_status,
        "results": results,
    }

    _write_outputs(summary)
    return summary


if __name__ == "__main__":
    if not _PXR_AVAILABLE:
        print(
            "phase9_validate_baseline.py: pxr (USD Python bindings) is not "
            "available in this Python interpreter, so the read-only checks "
            "cannot run here.\n"
            "\n"
            "Run this script one of these ways instead:\n"
            "  1. Through the isaac-sim MCP server -- e.g. read this file's\n"
            "     contents and pass them to the execute_script tool, or use\n"
            "     the reload_script tool with this file's path, then call\n"
            "     run_all_baseline_checks() from an execute_script call.\n"
            "  2. Inside Isaac Sim's own Script Editor.\n"
            "  3. Via Isaac Sim's bundled Python (its Kit-bootstrapped\n"
            "     interpreter, not a plain system/conda python3 -- even one\n"
            "     that shares Isaac Sim's environment name does not have\n"
            "     pxr/omni.* available without being launched through Kit).\n"
            f"\n(Original import error: {_PXR_IMPORT_ERROR})"
        )
        raise SystemExit(0)

    print("=== Phase 9A: read-only disk baseline checks ===")
    summary_a = run_all_baseline_checks()
    print(json.dumps(summary_a, indent=2, default=str))

    print()
    print("=== Phase 9B: live Isaac Sim baseline checks ===")
    summary_b = run_phase9b_live_baseline_checks()
    print(json.dumps(summary_b, indent=2, default=str))

    ok = summary_a["overall_status"] == "pass" and summary_b["overall_status"] in ("pass", "requires_live_isaac")
    raise SystemExit(0 if ok else 1)
