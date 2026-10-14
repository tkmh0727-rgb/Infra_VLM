from mathutils import direction_to_quat


def create_infra_camera(stage, path, config):
    """Create a single infrastructure camera aimed at the crosswalk."""
    from pxr import Gf, UsdGeom

    camera_cfg = config["infra_camera"]
    position = camera_cfg["mounting"]["position_xyz_m"]
    target = camera_cfg["mounting"]["target_xyz_m"]

    camera = UsdGeom.Camera.Define(stage, path)
    xform = UsdGeom.Xformable(camera)
    xform.AddTranslateOp().Set(Gf.Vec3d(*position))
    xform.AddOrientOp().Set(direction_to_quat(position, target))

    camera.GetFocalLengthAttr().Set(camera_cfg.get("focal_length_mm", 24.0))
    clipping = camera_cfg.get("clipping_range_m", {"near": 0.1, "far": 100.0})
    camera.GetClippingRangeAttr().Set(Gf.Vec2f(clipping["near"], clipping["far"]))

    return camera

