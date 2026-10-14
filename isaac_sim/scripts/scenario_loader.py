from mathutils import yaw_to_quat


def load_scenario_yaml(path):
    try:
        import yaml
    except ImportError as exc:
        raise RuntimeError("PyYAML is required to load experiment scenario YAML files in Isaac Sim.") from exc

    with open(path, "r", encoding="utf-8") as stream:
        return yaml.safe_load(stream)


def apply_scenario(stage, scenario):
    """Spawn simple visual objects for a scenario YAML dictionary."""
    robot_pose = scenario.get("robot", {}).get("start_pose_xyz_yaw", [-2.0, 0.0, 0.0, 0.0])
    create_robot(stage, "/World/AMR", robot_pose)

    objects = scenario.get("objects", {})
    for index, pedestrian in enumerate(objects.get("pedestrians", []), start=1):
        create_pedestrian(stage, f"/World/Pedestrians/{pedestrian.get('id', f'pedestrian_{index:02d}')}", pedestrian)

    for index, vehicle in enumerate(objects.get("vehicles", []), start=1):
        create_vehicle(stage, f"/World/Vehicles/{vehicle.get('id', f'vehicle_{index:02d}')}", vehicle)

    for index, occlusion in enumerate(objects.get("occlusions", []), start=1):
        create_occlusion(stage, f"/World/Occlusions/{occlusion.get('id', f'occlusion_{index:02d}')}", occlusion)


def create_robot(stage, path, pose_xyz_yaw):
    from pxr import Gf, UsdGeom

    x, y, z, yaw = pose_xyz_yaw
    body = UsdGeom.Cube.Define(stage, path)
    xform = UsdGeom.Xformable(body)
    xform.AddTranslateOp().Set(Gf.Vec3d(x, y, z + 0.25))
    xform.AddOrientOp().Set(yaw_to_quat(yaw))
    xform.AddScaleOp().Set(Gf.Vec3f(0.45, 0.35, 0.25))
    body.GetDisplayColorAttr().Set([(0.05, 0.35, 1.0)])
    return body


def create_pedestrian(stage, path, spec):
    from pxr import Gf, UsdGeom

    x, y, z, yaw = spec.get("pose_xyz_yaw", [3.0, 0.0, 0.0, 0.0])
    person = UsdGeom.Capsule.Define(stage, path)
    xform = UsdGeom.Xformable(person)
    xform.AddTranslateOp().Set(Gf.Vec3d(x, y, z + 0.85))
    xform.AddOrientOp().Set(yaw_to_quat(yaw))
    xform.AddScaleOp().Set(Gf.Vec3f(0.18, 0.18, 0.85))
    person.GetDisplayColorAttr().Set([(1.0, 0.55, 0.1)])
    return person


def create_vehicle(stage, path, spec):
    from pxr import Gf, UsdGeom

    x, y, z, yaw = spec.get("pose_xyz_yaw", [4.5, -3.2, 0.0, 1.5708])
    vehicle = UsdGeom.Cube.Define(stage, path)
    xform = UsdGeom.Xformable(vehicle)
    xform.AddTranslateOp().Set(Gf.Vec3d(x, y, z + 0.45))
    xform.AddOrientOp().Set(yaw_to_quat(yaw))
    xform.AddScaleOp().Set(Gf.Vec3f(1.0, 0.45, 0.45))
    vehicle.GetDisplayColorAttr().Set([(0.8, 0.1, 0.1)])
    return vehicle


def create_occlusion(stage, path, spec):
    from pxr import Gf, UsdGeom

    x, y, z, yaw = spec.get("pose_xyz_yaw", [1.5, -2.0, 0.0, 0.0])
    obstacle = UsdGeom.Cube.Define(stage, path)
    xform = UsdGeom.Xformable(obstacle)
    xform.AddTranslateOp().Set(Gf.Vec3d(x, y, z + 0.55))
    xform.AddOrientOp().Set(yaw_to_quat(yaw))
    xform.AddScaleOp().Set(Gf.Vec3f(1.1, 0.45, 0.55))
    obstacle.GetDisplayColorAttr().Set([(0.35, 0.35, 0.35)])
    return obstacle

