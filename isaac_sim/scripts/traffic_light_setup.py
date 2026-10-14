from mathutils import yaw_to_quat


def create_signal_pole(stage, path="/World/TrafficSignal", phase="GREEN"):
    """Create a simple visual pedestrian signal for scenario inspection."""
    from pxr import Gf, UsdGeom

    root = UsdGeom.Xform.Define(stage, path)
    root_xform = UsdGeom.Xformable(root)
    root_xform.AddTranslateOp().Set(Gf.Vec3d(0.0, -3.6, 0.0))
    root_xform.AddOrientOp().Set(yaw_to_quat(0.0))

    pole = UsdGeom.Cube.Define(stage, f"{path}/Pole")
    pole_xform = UsdGeom.Xformable(pole)
    pole_xform.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 2.0))
    pole_xform.AddScaleOp().Set(Gf.Vec3f(0.08, 0.08, 2.0))
    pole.GetDisplayColorAttr().Set([(0.15, 0.15, 0.15)])

    box = UsdGeom.Cube.Define(stage, f"{path}/SignalBox")
    box_xform = UsdGeom.Xformable(box)
    box_xform.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 4.0))
    box_xform.AddScaleOp().Set(Gf.Vec3f(0.35, 0.12, 0.55))
    box.GetDisplayColorAttr().Set([(0.05, 0.05, 0.05)])

    colors = {
        "GREEN": (0.0, 0.9, 0.1),
        "YELLOW": (1.0, 0.8, 0.0),
        "RED": (1.0, 0.0, 0.0),
        "UNKNOWN": (0.25, 0.25, 0.25),
    }
    light = UsdGeom.Sphere.Define(stage, f"{path}/ActiveLamp")
    light_xform = UsdGeom.Xformable(light)
    light_xform.AddTranslateOp().Set(Gf.Vec3d(0.0, -0.08, 4.0))
    light_xform.AddScaleOp().Set(Gf.Vec3f(0.16, 0.16, 0.16))
    light.GetDisplayColorAttr().Set([colors.get(phase, colors["UNKNOWN"])])

    return root

