"""
Phase 9 scenario configuration.

Central configuration dictionary for S1_DAY / S2_NIGHT_BACKLIGHT /
S3_DYNAMIC_OCCLUSION, so scenario selection does not require editing multiple
scripts.

Importing this module never touches any USD stage -- it is pure Python data
plus small accessor functions. See docs/phase9_validation_plan.md for the
original spec, and isaac_sim/config/phase9_scenarios.yaml (SCENARIO_YAML_PATH
below) for the current, formally-authored scenario definitions this module's
SCENARIO_CONFIG dict summarizes in Python form.

Full S1_DAY/S2_NIGHT_BACKLIGHT/S3_DYNAMIC_OCCLUSION capture validation
(phase9_capture_scenarios.py's validate_s1_day() etc.) is Phase 9C+ and still
raises NotImplementedError -- SCENARIO_CONFIG here only needs to describe each
scenario, not run it.

Do not start ROS2 / VLM / Nav2 / Hybrid Safety Node work from this file.
"""

import os

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
# isaac_sim/scripts/ -> isaac_sim/ -> project root
PROJECT_ROOT = os.path.abspath(os.path.join(_THIS_DIR, "..", ".."))


def resolve_path(path):
    """Resolve `path` relative to the project root, regardless of the
    caller's current working directory. Absolute paths pass through
    unchanged."""
    if os.path.isabs(path):
        return path
    return os.path.join(PROJECT_ROOT, path)


# Phase 9 baseline stage. Originally selected in docs/phase9_validation_plan.md
# Section 1 after directly inspecting (not assuming from filename) the three
# Phase 8 candidate stages: outputs/stages/phase8_runtime_verified.usd.
# Updated (Motion Realism Refinement, see
# docs/phase9_motion_refined_baseline_note.md) to phase8_motion_refined.usd,
# then promoted (Phase 9 Baseline Promotion, 2026-08-07, see
# docs/phase9_scenario_configuration.md and
# outputs/reports/phase9_scenario_setup_report.md) to
# phase8_scenario_ready.usd -- the first baseline with the reconciled
# white/blue/red vehicle role set, the pedestrian-yield feature, and the
# dynamic-occlusion redesign all mutually consistent in one saved stage, plus
# the SET_SCENARIO_S1_DAY/S2_NIGHT_BACKLIGHT/S3_DYNAMIC_OCCLUSION controller
# commands. None of the earlier candidate stages
# (phase8_runtime_verified.usd, phase8_motion_refined.usd,
# phase8_vehicle_role_refined.usd, phase8_vehicle_role_clearance_refined.usd,
# phase8_vehicle_lead_turn_refined.usd, phase8_white_vehicle_turn_refined.usd)
# are deleted or overwritten by this promotion -- all remain on disk,
# independently recoverable. Resolve with resolve_path() before opening.
BASELINE_STAGE_PATH = "outputs/stages/phase8_scenario_ready.usd"

# The current, formally-authored scenario spec (Task 2 of the Phase 9
# Scenario Configuration work) -- SCENARIO_CONFIG below is a Python-side
# summary of the same three scenarios defined there, not a replacement for
# it. Resolve with resolve_path() before opening.
SCENARIO_YAML_PATH = "isaac_sim/config/phase9_scenarios.yaml"

# From docs/phase9_validation_plan.md Section 2. Every prim path here must
# never be moved/reparented/deleted/attribute-changed by any Phase 9 script.
# Existence (and, where a recorded baseline value exists -- camera, AMR,
# ScriptNode -- attribute correctness) is checked by
# phase9_validate_baseline.verify_protected_prims().
PROTECTED_PRIMS = [
    "/World/Infrastructure/Cameras/IntersectionCamera",
    "/World/Robots/AMR_Mobile_Test",
    "/World/AMR_GroundFixedJoint",
    "/World/Robots/AMR_Mobile_Test/base_footprint/base_footprint/base_link/Sensors/FrontCamera",
    "/World/Infrastructure/Road",
    "/World/Infrastructure/Sidewalk",
    "/World/Infrastructure/Crosswalk",
    "/World/Infrastructure/RoadMarkings",
    "/World/Infrastructure/TrafficSignals/South",
    "/World/Infrastructure/TrafficSignals/North",
    "/World/Infrastructure/TrafficSignals/NorthApproach",
    "/World/Scenario/Waypoints",
    "/World/ActionGraphs/Phase8IntegratedIntersectionGraph",
]

# Locked from outputs/logs/phase9_camera_baseline_observed.json (recorded by
# phase9_validate_baseline.verify_live_camera_baseline() during Phase 9B,
# against phase8_runtime_verified.usd -- the IntersectionCamera prim itself
# has not been touched by any task since, so these values remain authoritative
# for phase8_motion_refined.usd and the promoted phase8_scenario_ready.usd
# alike (re-confirmed with 0 drift during the 2026-08-07 baseline promotion).
# verify_live_camera_baseline() compares against this instead of just
# recording observed values.
CAMERA_BASELINE = {
    "translate": [7.300000108778477, -8.00000011920929, 9.500000141561031],
    "orient_quat": [0.823353670792875, 0.48364065644346316, 0.15477107424875283, 0.2534292066884184],
    "focalLength": 18.0,
    "horizontalAperture": 20.954999923706055,
    "verticalAperture": 11.787187576293945,
    "clippingRange": [1.0, 1000000.0],
}

_REQUIRED_CAMERA_BASELINE_KEYS = (
    "translate",
    "orient_quat",
    "focalLength",
    "horizontalAperture",
    "verticalAperture",
    "clippingRange",
)

# TODO: expand each scenario dict per docs/phase9_validation_plan.md Appendix.
SCENARIO_CONFIG = {
    "S1_DAY": {
        "description": "Normal daytime crossing scene.",
        "lighting": None,        # TODO: normal daytime lighting parameters
        "requires": [
            "pedestrian_movement",
            "vehicle_movement",
            "no_significant_occlusion",
            "signal_cycle",
            "amr_static",
        ],
        "required_captures": [
            "infra_pedestrian_waiting",
            "infra_pedestrian_crossing",
            "infra_side_road_vehicle_stopped",
            "infra_vehicle_passing",
            "amr_front_baseline",
        ],
    },
    "S2_NIGHT_BACKLIGHT": {
        "description": "Low-visibility or backlight condition, same geometry as S1.",
        "lighting": None,        # TODO: reduced illumination / strong backlight parameters
        "requires": [
            "same_geometry_as_s1",
            "reduced_pedestrian_signal_visibility",
            "infra_camera_still_usable",
            "no_camera_pose_drift",
            "no_actor_pose_drift",
        ],
        "required_captures": [
            "infra_nighttime_waiting",
            "infra_nighttime_pedestrian_crossing",
            "infra_signal_visibility_low_light",
            "amr_front_low_visibility_comparison",
        ],
    },
    "S3_DYNAMIC_OCCLUSION": {
        # Dynamic Occlusion Refinement (2026-08-04): Vehicle_Occluder_01 (a
        # separate static prop) has been removed. This scenario (originally
        # named S3_OCCLUSION; renamed 2026-08-07 to match
        # isaac_sim/config/phase9_scenarios.yaml and
        # docs/phase9_scenario_configuration.md -- content unchanged) is a
        # DYNAMIC vehicle occlusion scenario -- see
        # docs/phase9_dynamic_occlusion_revision.md for the full rationale
        # and geometric derivation.
        "description": (
            "Vehicle_Moving_02 (blue, side-road, SIDE-gated) dynamically "
            "occludes the AMR FrontCamera's view of the crosswalk region "
            "while waiting at the stop line and while transiting south "
            "through the crosswalk zone en route to its turn. No separate "
            "static occluder prop exists any more."
        ),
        "dynamic_occluder": {
            "vehicle": "/World/Actors/Vehicles/Vehicle_Moving_02",
            "occlusion_mechanism": (
                "Geometric: while transiting x=-1.5 southbound through "
                "y in [4.3,7.3] (the crosswalk zone) en route from "
                "SideStopLine to TurnEntry, Vehicle_Moving_02 sits at "
                "roughly 6.5-7m / 8-25deg from the AMR FrontCamera "
                "(~(5.0,4.8,0.78), forward -X, half-FOV ~30.2deg "
                "horizontal / ~18.1deg vertical) -- closer than the west "
                "portion of the crosswalk region, reducing FrontCamera "
                "visibility of that area. See "
                "docs/phase9_dynamic_occlusion_revision.md for the "
                "derivation and outputs/logs/dynamic_occlusion_refinement_"
                "validation.csv for the measured occlusion window."
            ),
            "gating_preserved": (
                "group=SIDE is unchanged -- Vehicle_Moving_02 still waits "
                "for SIDE_ROAD_GREEN and is never re-gated after the stop "
                "line. The occlusion is a side effect of its existing, "
                "unmodified path, not a special case added to its behavior."
            ),
        },
        # Optional, OFF by default. Only for a future scenario run that needs
        # a longer/more precisely-timed occlusion window than the existing
        # transit naturally provides -- NOT needed for the baseline
        # geometric check (see dynamic_occlusion_refinement_report.md).
        # Deliberately not implemented in the controller yet; kept here,
        # disabled, so a future S1/S2/S3 capture script can opt in per-run
        # without hardcoding a hold into Vehicle_Moving_02's default path.
        "occlusion_hold_segment": {
            "enabled": False,
            "hold_seconds": 0.0,
            "note": (
                "If enabled, would add a timed pause for Vehicle_Moving_02 "
                "while transiting the crosswalk zone (y in [4.3,7.3]). Not "
                "implemented in the controller -- placeholder only."
            ),
        },
        "requires": [
            "amr_front_view_reduced_by_dynamic_vehicle",
            "infra_camera_still_observes_enough_context",
            "no_collision_with_amr_pedestrian_vehicle",
            "signal_and_actor_controllers_still_work",
            "vehicle_moving_02_gating_unchanged",
        ],
        "required_captures": [
            "infra_occlusion_scene",
            "amr_front_occluded_view",
            "infra_pedestrian_partially_visible",
            "side_by_side_infra_vs_amr",
        ],
    },
}


def get_scenario_config(name):
    """Return SCENARIO_CONFIG[name]. Raises ValueError with the list of valid
    scenario names if `name` is not one of the three defined scenarios."""
    if name not in SCENARIO_CONFIG:
        valid = ", ".join(sorted(SCENARIO_CONFIG.keys()))
        raise ValueError(f"Unknown Phase 9 scenario {name!r}. Valid scenarios: {valid}")
    return SCENARIO_CONFIG[name]


def get_protected_prims():
    """Return a copy of PROTECTED_PRIMS (a plain list of prim path strings).

    This intentionally returns the static list as-is, not a live-stage
    existence check -- that check belongs in
    phase9_validate_baseline.verify_protected_prims(), which needs an open
    stage. Returning a copy (not the module-level list itself) so callers
    can't accidentally mutate PROTECTED_PRIMS by editing the returned list.
    """
    return list(PROTECTED_PRIMS)


def get_camera_baseline():
    """Return a copy of CAMERA_BASELINE.

    Safe placeholder: raises RuntimeError with a clear, actionable message if
    any required key (_REQUIRED_CAMERA_BASELINE_KEYS) is missing or empty,
    rather than silently returning incomplete baseline data that a caller
    might otherwise compare against and get a false pass/fail. CAMERA_BASELINE
    is intentionally left unpopulated in this Phase 9A pass -- see the comment
    above the CAMERA_BASELINE definition.
    """
    missing = [k for k in _REQUIRED_CAMERA_BASELINE_KEYS if not CAMERA_BASELINE.get(k)]
    if missing:
        raise RuntimeError(
            "phase9_scenario_config.CAMERA_BASELINE is not fully populated "
            f"(missing/empty keys: {missing}). Populate it with the recorded "
            "IntersectionCamera baseline values (see "
            "docs/phase9_validation_plan.md Section 3) before calling "
            "get_camera_baseline() or verify_camera_baseline() -- this is "
            "intentionally deferred in the Phase 9A baseline-only pass."
        )
    return dict(CAMERA_BASELINE)
