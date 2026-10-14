import argparse
import os
import sys

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from camera_setup import create_infra_camera
from scenario_loader import apply_scenario, load_scenario_yaml
from traffic_light_setup import create_signal_pole


def create_materialless_box(stage, path, translation, scale, color):
    from pxr import Gf, UsdGeom

    prim = UsdGeom.Cube.Define(stage, path)
    xform = UsdGeom.Xformable(prim)
    xform.AddTranslateOp().Set(Gf.Vec3d(*translation))
    xform.AddScaleOp().Set(Gf.Vec3f(*scale))
    prim.GetDisplayColorAttr().Set([color])
    return prim


def create_base_intersection(stage):
    """Create the minimal AMR crosswalk environment for MVP camera experiments."""
    from pxr import Gf, UsdGeom, UsdLux

    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)

    create_materialless_box(stage, "/World/Ground", (3.0, 0.0, -0.03), (12.0, 8.0, 0.03), (0.22, 0.22, 0.22))
    create_materialless_box(stage, "/World/Road", (3.0, 0.0, 0.0), (12.0, 2.2, 0.02), (0.05, 0.05, 0.05))
    create_materialless_box(stage, "/World/SidewalkLeft", (3.0, 2.4, 0.02), (12.0, 1.4, 0.04), (0.45, 0.45, 0.45))
    create_materialless_box(stage, "/World/SidewalkRight", (3.0, -2.4, 0.02), (12.0, 1.4, 0.04), (0.45, 0.45, 0.45))

    create_materialless_box(stage, "/World/Crosswalk/EntryLine", (0.0, 0.0, 0.04), (0.04, 2.1, 0.01), (0.0, 0.8, 1.0))
    create_materialless_box(stage, "/World/Crosswalk/ExitLine", (6.5, 0.0, 0.04), (0.04, 2.1, 0.01), (0.0, 0.8, 1.0))
    create_materialless_box(stage, "/World/Crosswalk/Region", (3.25, 0.0, 0.035), (3.25, 2.0, 0.005), (0.12, 0.12, 0.12))

    for index in range(8):
        x = 0.45 + index * 0.8
        create_materialless_box(stage, f"/World/Crosswalk/Stripe_{index:02d}", (x, 0.0, 0.06), (0.18, 1.8, 0.01), (0.95, 0.95, 0.90))

    create_materialless_box(stage, "/World/RobotGoalMarker", (8.0, 0.0, 0.08), (0.2, 0.2, 0.02), (0.0, 0.8, 0.2))

    sun = UsdLux.DistantLight.Define(stage, "/World/Sun")
    sun.CreateIntensityAttr(450.0)
    sun_xform = UsdGeom.Xformable(sun)
    sun_xform.AddRotateXYZOp().Set(Gf.Vec3f(-45.0, 0.0, 35.0))


def default_camera_config():
    return {
        "infra_camera": {
            "focal_length_mm": 24.0,
            "clipping_range_m": {"near": 0.1, "far": 100.0},
            "mounting": {
                "position_xyz_m": [-1.5, -4.0, 5.0],
                "target_xyz_m": [3.0, 0.0, 0.0],
            },
        }
    }


def load_camera_config(path):
    if not path or not os.path.exists(path):
        return default_camera_config()
    try:
        import yaml
    except ImportError as exc:
        raise RuntimeError("PyYAML is required to load camera_config.yaml in Isaac Sim.") from exc
    with open(path, "r", encoding="utf-8") as stream:
        return yaml.safe_load(stream)


def build_scene(scenario_path=None, camera_config_path=None):
    import omni.usd

    context = omni.usd.get_context()
    context.new_stage()
    stage = context.get_stage()

    create_base_intersection(stage)

    scenario = load_scenario_yaml(scenario_path) if scenario_path else {
        "robot": {"start_pose_xyz_yaw": [-2.0, 0.0, 0.0, 0.0]},
        "spat": {"current_signal_phase": "GREEN"},
        "objects": {"pedestrians": [], "vehicles": [], "occlusions": []},
    }
    apply_scenario(stage, scenario)
    create_signal_pole(stage, phase=scenario.get("spat", {}).get("current_signal_phase", "GREEN"))

    camera_config = load_camera_config(camera_config_path)
    create_infra_camera(stage, "/World/InfraCamera", camera_config)

    return stage


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--scenario", default=None, help="Path to an experiments/scenario_*.yaml file.")
    parser.add_argument("--camera-config", default="configs/camera_config.yaml")
    args = parser.parse_args()

    build_scene(args.scenario, args.camera_config)


if __name__ == "__main__":
    main()
