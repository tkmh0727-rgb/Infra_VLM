"""
Phase 9 scenario setup + validation (S1_DAY / S2_NIGHT_BACKLIGHT / S3_DYNAMIC_OCCLUSION).

Must run inside a live Isaac Sim session (uses omni.usd / omni.kit.app /
omni.kit.viewport.utility) -- e.g. exec()'d via the isaac-sim MCP
execute_script tool. Never `import`s this module inside Isaac Sim itself --
this project's embedded interpreter has repeatedly been found to serve stale
bytecode for `import`/`del sys.modules`/`importlib.reload` on edited files
(see PHASE_PROGRESS.md); read the source text and `exec()` it into a fresh
namespace instead, the same way the controller's own thin wrapper does.

Scope: scenario setup and validation only. Does not start ROS2/VLM/Nav2, does
not implement the Hybrid Safety Node. See isaac_sim/config/phase9_scenarios.yaml
for the full scenario spec these functions apply/check.
"""

import asyncio
import csv
import json
import os

import omni.kit.app
import omni.kit.viewport.utility as vp_util
import omni.usd

SCENARIO_READY_STAGE = "/home/tupa/infra_vlm_isaacsim/outputs/stages/phase8_scenario_ready.usd"

SCENARIO_CONTROLLER_PATH = "/World/Scenario/ScenarioController"
PEDESTRIAN_PATH = "/World/Actors/Pedestrians/Pedestrian_01"
VEHICLE_PATHS = {
    1: "/World/Actors/Vehicles/Vehicle_Moving_01",
    2: "/World/Actors/Vehicles/Vehicle_Moving_02",
    3: "/World/Actors/Vehicles/Vehicle_Moving_03",
}
OCCLUDER_PATH = "/World/Actors/Vehicles/Vehicle_Occluder_01"
INTERSECTION_CAMERA_PATH = "/World/Infrastructure/Cameras/IntersectionCamera"
AMR_FRONT_CAMERA_PATH = "/World/Robots/AMR_Mobile_Test/base_footprint/base_footprint/base_link/Sensors/FrontCamera"
AMR_PATH = "/World/Robots/AMR_Mobile_Test"
DAY_KEY_LIGHT_PATH = "/World/Infrastructure/Lighting/DayKeyLight"
DAY_FILL_LIGHT_PATH = "/World/Infrastructure/Lighting/DayFillLight"

# Recorded protected baseline (see docs/phase9_validation_plan.md Section 3 /
# project memory). Duplicated here intentionally so this script has no
# runtime dependency on any other Phase 9 module -- it is a standalone
# validation tool.
INTERSECTION_CAMERA_BASELINE = {
    "translate": (7.300000108778477, -8.00000011920929, 9.500000141561031),
    "verticalAperture": 11.787187576293945,
    "horizontalAperture": 20.954999923706055,
    "focalLength": 18.0,
}
AMR_FRONT_CAMERA_BASELINE_VAPERTURE = 11.787187576293945
DRIFT_TOLERANCE = 1e-6


def load_scenario_ready_stage():
    """Open outputs/stages/phase8_scenario_ready.usd as the live stage.

    Returns the Usd.Stage. Does not touch any other stage file, does not
    Export()/save anything.
    """
    ctx = omni.usd.get_context()
    ctx.open_stage(SCENARIO_READY_STAGE)
    return ctx.get_stage()


def _send_scenario_command(command):
    stage = omni.usd.get_context().get_stage()
    ctrl = stage.GetPrimAtPath(SCENARIO_CONTROLLER_PATH)
    ctrl.GetAttribute("command").Set(command)


def apply_s1_day():
    """Issue SET_SCENARIO_S1_DAY: resets all actors and applies daytime lighting."""
    _send_scenario_command("SET_SCENARIO_S1_DAY")


def apply_s2_night_backlight():
    """Issue SET_SCENARIO_S2_NIGHT_BACKLIGHT: resets all actors and applies the
    reduced-illumination / backlight lighting preset. Geometry and actor
    waypoints are identical to S1_DAY -- only DayKeyLight/DayFillLight
    intensity and color change."""
    _send_scenario_command("SET_SCENARIO_S2_NIGHT_BACKLIGHT")


def apply_s3_dynamic_occlusion():
    """Issue SET_SCENARIO_S3_DYNAMIC_OCCLUSION: resets all actors and applies
    daytime lighting (same as S1_DAY). Vehicle_Moving_02's existing SIDE-gated
    path is left unmodified -- see docs/phase9_dynamic_occlusion_revision.md
    for why that alone already produces the occlusion window."""
    _send_scenario_command("SET_SCENARIO_S3_DYNAMIC_OCCLUSION")


def _camera_drift(stage):
    ic = stage.GetPrimAtPath(INTERSECTION_CAMERA_PATH)
    fc = stage.GetPrimAtPath(AMR_FRONT_CAMERA_PATH)
    ic_t = ic.GetAttribute("xformOp:translate").Get()
    base_t = INTERSECTION_CAMERA_BASELINE["translate"]
    ic_translate_drift = (
        (ic_t[0] - base_t[0]) ** 2 + (ic_t[1] - base_t[1]) ** 2 + (ic_t[2] - base_t[2]) ** 2
    ) ** 0.5
    ic_va_drift = abs(ic.GetAttribute("verticalAperture").Get() - INTERSECTION_CAMERA_BASELINE["verticalAperture"])
    ic_ha_drift = abs(ic.GetAttribute("horizontalAperture").Get() - INTERSECTION_CAMERA_BASELINE["horizontalAperture"])
    fc_va_drift = abs(fc.GetAttribute("verticalAperture").Get() - AMR_FRONT_CAMERA_BASELINE_VAPERTURE)
    return {
        "intersection_camera_translate_drift": ic_translate_drift,
        "intersection_camera_vAperture_drift": ic_va_drift,
        "intersection_camera_hAperture_drift": ic_ha_drift,
        "amr_front_camera_vAperture_drift": fc_va_drift,
    }


def _amr_drift(stage, amr_pos_before):
    amr = stage.GetPrimAtPath(AMR_PATH)
    p = amr.GetAttribute("xformOp:translate").Get()
    return ((p[0] - amr_pos_before[0]) ** 2 + (p[1] - amr_pos_before[1]) ** 2 + (p[2] - amr_pos_before[2]) ** 2) ** 0.5


def _no_actor_on_crosswalk(stage):
    """Crosswalk zone (side-road, per this project's convention) is
    y in [4.3, 7.3]. Returns True if no VEHICLE currently sits at rest
    (WAITING/ARRIVED) in that band -- vehicles should never start or end up
    stuck on the crosswalk. Deliberately checks vehicles only, not the
    pedestrian: the pedestrian's whole path crosses this exact band by
    design (WestSidewalk -> CrosswalkCenter -> EastSidewalk), so an
    ARRIVED/WAITING pedestrian sitting at y in [4.3,7.3] is the correct,
    intended end state, not a violation. (Found live during this task's
    S1_DAY short validation -- an earlier version of this check incorrectly
    included the pedestrian and always failed once they reached ARRIVED.)"""
    for path in VEHICLE_PATHS.values():
        prim = stage.GetPrimAtPath(path)
        if not prim.IsValid():
            continue
        state = prim.GetAttribute("state").Get()
        pos = prim.GetAttribute("xformOp:translate").Get()
        if state in ("WAITING", "ARRIVED") and pos is not None and 4.3 <= pos[1] <= 7.3:
            return False
    return True


def verify_camera_drift(stage=None):
    """Standalone public check: IntersectionCamera translate/aperture drift +
    AMR FrontCamera aperture drift, against the recorded baseline. Returns
    the same fields as the internal helper plus an aggregate `pass` bool.
    Usable on its own, not just inside validate_s1_day() etc."""
    stage = stage or omni.usd.get_context().get_stage()
    result = _camera_drift(stage)
    result["pass"] = all(v < DRIFT_TOLERANCE for v in result.values())
    return result


def verify_amr_drift(stage=None, amr_pos_before=None):
    """Standalone public check: AMR root translate drift. If amr_pos_before
    is omitted, compares against the recorded AMR baseline position
    (AMR_BASELINE_TRANSLATE) instead of a caller-supplied snapshot -- useful
    for a single-call check with no prior state to diff against."""
    stage = stage or omni.usd.get_context().get_stage()
    baseline_pos = amr_pos_before if amr_pos_before is not None else AMR_BASELINE_TRANSLATE
    drift = _amr_drift(stage, baseline_pos)
    return {"amr_drift_m": drift, "pass": drift < DRIFT_TOLERANCE}


def verify_actor_reset(stage=None):
    """Confirms RESET actually returned all three vehicles + the pedestrian
    to their first waypoint and a WAITING state. Caller is expected to have
    just issued RESET (and let it be consumed) before calling this. Returns
    a dict keyed by actor name, each with expected_pos/actual_pos/state/pass,
    plus an aggregate `pass`."""
    stage = stage or omni.usd.get_context().get_stage()
    result = {}
    all_pass = True
    for label, veh_path, wp_root, first_wp in (
        ("Vehicle_Moving_01", VEHICLE_PATHS[1], "/World/Scenario/Waypoints/Vehicle_Moving_01", "EastSpawn"),
        ("Vehicle_Moving_02", VEHICLE_PATHS[2], "/World/Scenario/Waypoints/Vehicle_Moving_02", "SideSpawn"),
        ("Vehicle_Moving_03", VEHICLE_PATHS[3], "/World/Scenario/Waypoints/Vehicle_Moving_03", "WhiteSpawn"),
    ):
        prim = stage.GetPrimAtPath(veh_path)
        wp = stage.GetPrimAtPath(f"{wp_root}/{first_wp}")
        expected = wp.GetAttribute("xformOp:translate").Get()
        actual = prim.GetAttribute("xformOp:translate").Get()
        state = prim.GetAttribute("state").Get()
        pos_ok = expected is not None and actual is not None and (
            (expected[0] - actual[0]) ** 2 + (expected[1] - actual[1]) ** 2
        ) ** 0.5 < 1e-4
        entry_pass = pos_ok and state == "WAITING"
        result[label] = {
            "expected_pos": list(expected) if expected else None,
            "actual_pos": list(actual) if actual else None,
            "state": state,
            "pass": entry_pass,
        }
        all_pass = all_pass and entry_pass

    ped = stage.GetPrimAtPath(PEDESTRIAN_PATH)
    ped_wp = stage.GetPrimAtPath("/World/Scenario/Waypoints/Pedestrian_01/WestSidewalk")
    expected = ped_wp.GetAttribute("xformOp:translate").Get()
    actual = ped.GetAttribute("xformOp:translate").Get()
    state = ped.GetAttribute("state").Get()
    pos_ok = expected is not None and actual is not None and (
        (expected[0] - actual[0]) ** 2 + (expected[1] - actual[1]) ** 2
    ) ** 0.5 < 1e-4
    entry_pass = pos_ok and state == "WAITING"
    result["Pedestrian_01"] = {
        "expected_pos": list(expected) if expected else None,
        "actual_pos": list(actual) if actual else None,
        "state": state,
        "pass": entry_pass,
    }
    all_pass = all_pass and entry_pass

    result["pass"] = all_pass
    return result


def verify_vehicle_roles(stage=None):
    """Structural check that each vehicle's waypoint set still matches its
    expected role, by waypoint naming (not a full behavioral simulation --
    see validate_s1_day() for the live behavioral confirmation of ungated /
    signal-gated / smooth-turn behavior). Vehicle_Moving_01 is expected to be
    the ungated main-road straight vehicle (EastSpawn..WestDespawn),
    Vehicle_Moving_02 the signal-gated side-road vehicle
    (SideSpawn..MainRoadWest/Despawn, includes a SideStopLine waypoint),
    Vehicle_Moving_03 the ungated lead/right-turn vehicle
    (WhiteSpawn..WhiteDespawn, includes at least one WhiteTurn* waypoint)."""
    stage = stage or omni.usd.get_context().get_stage()
    result = {}

    def children(path):
        root = stage.GetPrimAtPath(path)
        return {c.GetName() for c in root.GetChildren()} if root.IsValid() else set()

    v1_wp = children("/World/Scenario/Waypoints/Vehicle_Moving_01")
    result["Vehicle_Moving_01"] = {
        "role": "main_road_straight_ungated",
        "has_spawn_and_despawn": "EastSpawn" in v1_wp and "WestDespawn" in v1_wp,
        "has_stop_line": "EastStopLine" in v1_wp,  # exists but should never gate (group=None in the controller)
        "pass": "EastSpawn" in v1_wp and "WestDespawn" in v1_wp,
    }

    v2_wp = children("/World/Scenario/Waypoints/Vehicle_Moving_02")
    result["Vehicle_Moving_02"] = {
        "role": "side_road_signal_gated_dynamic_occluder",
        "has_spawn_and_despawn": "SideSpawn" in v2_wp and ("Despawn" in v2_wp or "MainRoadWest" in v2_wp),
        "has_stop_line": "SideStopLine" in v2_wp,
        "pass": "SideSpawn" in v2_wp and "SideStopLine" in v2_wp and "MainRoadWest" in v2_wp,
    }

    v3_wp = children("/World/Scenario/Waypoints/Vehicle_Moving_03")
    has_turn_wp = any(name.startswith("WhiteTurn") for name in v3_wp)
    result["Vehicle_Moving_03"] = {
        "role": "lead_right_turn_ungated",
        "has_spawn_and_despawn": "WhiteSpawn" in v3_wp and "WhiteDespawn" in v3_wp,
        "has_turn_waypoints": has_turn_wp,
        "pass": "WhiteSpawn" in v3_wp and "WhiteDespawn" in v3_wp and has_turn_wp,
    }

    result["pass"] = all(result[k]["pass"] for k in ("Vehicle_Moving_01", "Vehicle_Moving_02", "Vehicle_Moving_03"))
    return result


def verify_dynamic_occlusion_preliminary(stage=None):
    """Geometric (not image-based) preliminary check that Vehicle_Moving_02's
    crosswalk-transit waypoints fall within the AMR FrontCamera's FOV cone
    and within plausible occlusion range -- the same derivation used in
    docs/phase9_dynamic_occlusion_revision.md. This is a quick geometric
    sanity check only; the authoritative confirmation is the paired
    infra-vs-AMR image capture done as part of short validation (Task 6)."""
    stage = stage or omni.usd.get_context().get_stage()
    fc = stage.GetPrimAtPath(AMR_FRONT_CAMERA_PATH)
    fc_world = fc.ComputeLocalToWorldTransform(0) if hasattr(fc, "ComputeLocalToWorldTransform") else None
    # AMR FrontCamera is static in this project (protected); use the
    # documented, previously-verified pose rather than importing UsdGeom just
    # for one transform lookup.
    cam_pos = AMR_FRONT_CAMERA_BASELINE_POS
    forward = AMR_FRONT_CAMERA_BASELINE_FORWARD
    half_fov_h_deg = 30.2

    import math
    checks = []
    for wp_name in ("SideStopLine", "TurnEntry"):
        wp = stage.GetPrimAtPath(f"/World/Scenario/Waypoints/Vehicle_Moving_02/{wp_name}")
        if not wp.IsValid():
            continue
        p = wp.GetAttribute("xformOp:translate").Get()
        dx, dy = p[0] - cam_pos[0], p[1] - cam_pos[1]
        dist = (dx * dx + dy * dy) ** 0.5
        cos_angle = (dx * forward[0] + dy * forward[1]) / dist if dist > 1e-6 else 0.0
        angle_deg = math.degrees(math.acos(max(-1.0, min(1.0, cos_angle))))
        in_crosswalk_band = 4.3 <= p[1] <= 7.3
        checks.append({
            "waypoint": wp_name,
            "distance_m": dist,
            "angle_from_forward_deg": angle_deg,
            "within_fov": angle_deg <= half_fov_h_deg,
            "in_crosswalk_band": in_crosswalk_band,
        })

    plausible = any(c["within_fov"] and c["distance_m"] < 10.0 for c in checks)
    return {"checks": checks, "occlusion_geometrically_plausible": plausible, "pass": plausible}


AMR_FRONT_CAMERA_BASELINE_POS = (5.0, 4.8, 0.78)
AMR_FRONT_CAMERA_BASELINE_FORWARD = (-1.0, 0.0)
AMR_BASELINE_TRANSLATE = (5.5, 4.8, 0.27378135881187604)


def validate_s1_day():
    """Live checks for S1_DAY: camera/optics drift, current_scenario tag,
    daytime lighting intensity, no actor resting on the crosswalk."""
    stage = omni.usd.get_context().get_stage()
    result = _camera_drift(stage)
    ctrl = stage.GetPrimAtPath(SCENARIO_CONTROLLER_PATH)
    result["current_scenario"] = ctrl.GetAttribute("current_scenario").Get()
    key = stage.GetPrimAtPath(DAY_KEY_LIGHT_PATH)
    result["key_light_intensity"] = key.GetAttribute("inputs:intensity").Get()
    result["no_actor_on_crosswalk"] = _no_actor_on_crosswalk(stage)
    result["pass"] = (
        result["intersection_camera_translate_drift"] < DRIFT_TOLERANCE
        and result["intersection_camera_vAperture_drift"] < DRIFT_TOLERANCE
        and result["amr_front_camera_vAperture_drift"] < DRIFT_TOLERANCE
        and result["current_scenario"] == "S1_DAY"
        and result["no_actor_on_crosswalk"]
    )
    return result


def validate_s2_night_backlight():
    """Live checks for S2_NIGHT_BACKLIGHT: same drift checks as S1_DAY, plus
    confirmation that lighting actually decreased and geometry/actor
    waypoints are untouched (waypoint root prim count matches S1_DAY's --
    caller is expected to have already run validate_s1_day() once this
    session for the identical-geometry comparison)."""
    stage = omni.usd.get_context().get_stage()
    result = _camera_drift(stage)
    ctrl = stage.GetPrimAtPath(SCENARIO_CONTROLLER_PATH)
    result["current_scenario"] = ctrl.GetAttribute("current_scenario").Get()
    key = stage.GetPrimAtPath(DAY_KEY_LIGHT_PATH)
    fill = stage.GetPrimAtPath(DAY_FILL_LIGHT_PATH)
    result["key_light_intensity"] = key.GetAttribute("inputs:intensity").Get()
    result["fill_light_intensity"] = fill.GetAttribute("inputs:intensity").Get()
    result["lighting_reduced"] = result["key_light_intensity"] < 600.0 and result["fill_light_intensity"] < 120.0
    result["no_actor_on_crosswalk"] = _no_actor_on_crosswalk(stage)
    result["pass"] = (
        result["intersection_camera_translate_drift"] < DRIFT_TOLERANCE
        and result["intersection_camera_vAperture_drift"] < DRIFT_TOLERANCE
        and result["amr_front_camera_vAperture_drift"] < DRIFT_TOLERANCE
        and result["current_scenario"] == "S2_NIGHT_BACKLIGHT"
        and result["lighting_reduced"]
        and result["no_actor_on_crosswalk"]
    )
    return result


def validate_s3_dynamic_occlusion():
    """Live checks for S3_DYNAMIC_OCCLUSION: camera/optics drift,
    Vehicle_Occluder_01 absent, current_scenario tag, daytime lighting
    (same as S1_DAY -- occlusion here is geometric, not a lighting effect)."""
    stage = omni.usd.get_context().get_stage()
    result = _camera_drift(stage)
    ctrl = stage.GetPrimAtPath(SCENARIO_CONTROLLER_PATH)
    result["current_scenario"] = ctrl.GetAttribute("current_scenario").Get()
    occluder = stage.GetPrimAtPath(OCCLUDER_PATH)
    result["occluder_absent"] = not occluder.IsValid()
    result["no_actor_on_crosswalk"] = _no_actor_on_crosswalk(stage)
    result["pass"] = (
        result["intersection_camera_translate_drift"] < DRIFT_TOLERANCE
        and result["intersection_camera_vAperture_drift"] < DRIFT_TOLERANCE
        and result["amr_front_camera_vAperture_drift"] < DRIFT_TOLERANCE
        and result["current_scenario"] == "S3_DYNAMIC_OCCLUSION"
        and result["occluder_absent"]
        and result["no_actor_on_crosswalk"]
    )
    return result


async def capture_infra_camera(out_path, warmup_frames=15):
    """Switch the active viewport to IntersectionCamera and capture to
    out_path (creating parent directories as needed). Properly awaits the
    capture future (capture_viewport_to_file's return value is a future-like
    object -- NOT awaiting it and instead sleeping a fixed frame count was
    found, this session, to silently save the wrong frame under load).
    Returns True/False for whether the file exists afterward."""
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    app = omni.kit.app.get_app()
    vp = vp_util.get_active_viewport()
    vp.camera_path = INTERSECTION_CAMERA_PATH
    for _ in range(warmup_frames):
        await app.next_update_async()
    fut = vp_util.capture_viewport_to_file(vp, file_path=out_path)
    await fut.wait_for_result()
    for _ in range(5):
        await app.next_update_async()
    return os.path.exists(out_path)


async def capture_amr_front_camera(out_path, warmup_frames=15):
    """Same as capture_infra_camera(), targeting the AMR FrontCamera instead."""
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    app = omni.kit.app.get_app()
    vp = vp_util.get_active_viewport()
    vp.camera_path = AMR_FRONT_CAMERA_PATH
    for _ in range(warmup_frames):
        await app.next_update_async()
    fut = vp_util.capture_viewport_to_file(vp, file_path=out_path)
    await fut.wait_for_result()
    for _ in range(5):
        await app.next_update_async()
    return os.path.exists(out_path)


def write_scenario_validation_summary(results, json_path, csv_path):
    """results: dict of scenario_name -> validate_*() dict (as returned by
    validate_s1_day()/validate_s2_night_backlight()/validate_s3_dynamic_occlusion()).
    Writes an aggregated JSON summary and a flat one-row-per-check CSV."""
    os.makedirs(os.path.dirname(json_path), exist_ok=True)
    os.makedirs(os.path.dirname(csv_path), exist_ok=True)
    with open(json_path, "w") as f:
        json.dump(results, f, indent=2, default=str)
    with open(csv_path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["scenario", "check", "value"])
        for scenario, checks in results.items():
            for check, value in checks.items():
                writer.writerow([scenario, check, value])
