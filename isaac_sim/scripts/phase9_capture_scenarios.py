"""
Phase 9 scenario validation and capture -- SKELETON ONLY.

Runs S1_DAY / S2_NIGHT_BACKLIGHT / S3_OCCLUSION per
docs/phase9_validation_plan.md Sections 7-10, after phase9_validate_baseline.py
has confirmed the baseline stage is correct. Captures go under
outputs/camera/phase9/<scenario>/ and logs/reports under outputs/logs/ and
outputs/reports/ per docs/phase9_validation_plan.md Section 11.

No logic is implemented yet. This file must not modify the USD stage except
through the existing ScenarioController/IntersectionController command
interface (per docs/phase9_validation_plan.md Section 13) -- never by directly
editing protected prim attributes.

Do not start ROS2 / VLM / Nav2 / Hybrid Safety Node work from this file.
"""

# TODO: import phase9_scenario_config.SCENARIO_CONFIG and
# phase9_validate_baseline's verify_*/validate_* functions once implemented.


def validate_s1_day():
    """TODO: implement docs/phase9_validation_plan.md Appendix S1_DAY --
    confirm normal daytime lighting, run the full pedestrian/vehicle/signal
    validation procedures (Sections 6-8) under S1 conditions, confirm no
    significant occlusion, confirm AMR remains fixed/stable throughout.
    Calls capture_infra_camera() / capture_amr_front_camera() for the 5
    required S1 captures.
    Returns: pass/fail with per-checklist-item detail.
    """
    raise NotImplementedError


def validate_s2_night_backlight():
    """TODO: implement docs/phase9_validation_plan.md Appendix
    S2_NIGHT_BACKLIGHT -- same geometry as S1, adjust lighting only (reduced
    illumination / strong backlight), re-run camera drift and actor pose
    drift checks (Sections 3-4) to confirm the lighting change alone caused
    no unintended geometry/pose changes, confirm the infra camera still
    produces a usable image.
    Calls capture_infra_camera() / capture_amr_front_camera() for the 4
    required S2 captures.
    Returns: pass/fail with per-checklist-item detail.
    """
    raise NotImplementedError


def validate_s3_occlusion():
    """TODO: implement S3_OCCLUSION per docs/phase9_dynamic_occlusion_revision.md
    (supersedes the static-occluder version of this scenario in
    docs/phase9_validation_plan.md Section 9 -- Vehicle_Occluder_01 no longer
    exists). Drive Vehicle_Moving_02 through its normal SIDE-gated path via
    ScenarioController (RESET/START_INTERSECTION/START_VEHICLE_2 -- no
    occluder-specific commands exist any more), confirm no collisions,
    confirm signal/actor controllers keep working, confirm a measurable
    infra-vs-AMR visibility difference while Vehicle_Moving_02 transits the
    crosswalk zone (see phase9_scenario_config.SCENARIO_CONFIG["S3_OCCLUSION"]
    for the geometric occlusion window).
    Calls capture_infra_camera() / capture_amr_front_camera() for the 3
    required S3 captures plus the side-by-side comparison list.
    Returns: pass/fail with per-checklist-item detail.
    """
    raise NotImplementedError


def capture_infra_camera(output_path, label=None):
    """TODO: capture from /World/Infrastructure/Cameras/IntersectionCamera to
    output_path. Given this project's documented history of capture_image
    failures ('Annotator rgb not attached to None'), verify the resulting
    file is non-empty/reasonably sized immediately after capture, retry once
    on failure, and log (not silently skip) a persistent failure per
    docs/phase9_validation_plan.md Section 10.
    """
    raise NotImplementedError


def capture_amr_front_camera(output_path, label=None):
    """TODO: capture from
    /World/Robots/AMR_Mobile_Test/.../Sensors/FrontCamera to output_path.
    Same verify/retry/log behavior as capture_infra_camera().
    """
    raise NotImplementedError


def write_phase9_summary(baseline_results, scenario_results, output_dir="outputs"):
    """TODO: aggregate baseline_results (from phase9_validate_baseline) and
    scenario_results (from validate_s1_day/s2/s3) into:
      - outputs/logs/phase9_summary.json
      - outputs/logs/phase9_s1_day_validation.csv / s2 / s3 (one row per
        checklist item)
      - outputs/reports/phase9_validation_report.md
    and return the overall pass/fail per docs/phase9_validation_plan.md
    Section 12. Must report partial results honestly rather than marking
    PASS with caveats buried in prose.
    """
    raise NotImplementedError


if __name__ == "__main__":
    # TODO: wire this up once the functions above are implemented, and only
    # after phase9_validate_baseline.run_all_baseline_checks() has passed.
    raise NotImplementedError("phase9_capture_scenarios.py is a skeleton -- no logic implemented yet")
