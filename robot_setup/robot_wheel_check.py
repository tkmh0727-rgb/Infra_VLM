import omni.usd
from pxr import UsdGeom
import isaacsim.core.utils.bounds as bounds_utils
import numpy as np

# ==========================================
# Delivery Robot wheel geometry measurement
# ==========================================

ROBOT_PATH = "/World/Delivery_Robot"

WHEEL_PATHS = {
    "FL": f"{ROBOT_PATH}/front_left_wheel",
    "FR": f"{ROBOT_PATH}/front_right_wheel",
    "RL": f"{ROBOT_PATH}/rear_left_wheel",
    "RR": f"{ROBOT_PATH}/rear_right_wheel",
}

stage = omni.usd.get_context().get_stage()

xform_cache = UsdGeom.XformCache()
bbox_cache = bounds_utils.create_bbox_cache()

robot_prim = stage.GetPrimAtPath(ROBOT_PATH)

if not robot_prim.IsValid():
    raise RuntimeError(f"Robot prim not found: {ROBOT_PATH}")

robot_tf = xform_cache.GetLocalToWorldTransform(robot_prim)
world_to_robot = robot_tf.GetInverse()

wheel_info = {}

print("==============================================")
print("Delivery Robot Wheel Geometry")
print("==============================================")

for name, path in WHEEL_PATHS.items():

    prim = stage.GetPrimAtPath(path)

    if not prim.IsValid():
        print(f"[ERROR] {name}: Prim not found")
        print(f"        {path}")
        continue

    # Wheel prim origin in world coordinates
    wheel_tf = xform_cache.GetLocalToWorldTransform(prim)
    world_pos = wheel_tf.ExtractTranslation()

    # Convert to Delivery_Robot local frame
    local_pos = world_to_robot.Transform(world_pos)

    # Wheel bounding box including children
    aabb = bounds_utils.compute_aabb(
        bbox_cache,
        prim_path=path,
        include_children=True
    )

    xmin, ymin, zmin, xmax, ymax, zmax = aabb

    size_x = xmax - xmin
    size_y = ymax - ymin
    size_z = zmax - zmin

    # For a normal vertical wheel, Z extent = wheel diameter
    radius = size_z / 2.0

    wheel_info[name] = {
        "pos": np.array([
            float(local_pos[0]),
            float(local_pos[1]),
            float(local_pos[2])
        ]),
        "radius": float(radius),
        "size": np.array([size_x, size_y, size_z])
    }

    print(f"\n{name} : {path}")
    print(
        "  Robot-local center : "
        f"X={local_pos[0]:.6f}, "
        f"Y={local_pos[1]:.6f}, "
        f"Z={local_pos[2]:.6f} m"
    )
    print(
        "  Bounding size      : "
        f"X={size_x:.6f}, "
        f"Y={size_y:.6f}, "
        f"Z={size_z:.6f} m"
    )
    print(f"  Estimated radius   : {radius:.6f} m")


# ==========================================
# Calculate wheel distance
# ==========================================

required = ["FL", "FR", "RL", "RR"]

if all(k in wheel_info for k in required):

    fl = wheel_info["FL"]["pos"]
    fr = wheel_info["FR"]["pos"]
    rl = wheel_info["RL"]["pos"]
    rr = wheel_info["RR"]["pos"]

    front_track = abs(fl[1] - fr[1])
    rear_track  = abs(rl[1] - rr[1])

    wheel_distance = (front_track + rear_track) / 2.0

    radii = [
        wheel_info["FL"]["radius"],
        wheel_info["FR"]["radius"],
        wheel_info["RL"]["radius"],
        wheel_info["RR"]["radius"]
    ]

    wheel_radius = np.mean(radii)

    print("\n==============================================")
    print("Differential Controller Parameters")
    print("==============================================")
    print(f"Front wheel distance : {front_track:.6f} m")
    print(f"Rear wheel distance  : {rear_track:.6f} m")
    print("----------------------------------------------")
    print(f"wheelDistance        : {wheel_distance:.6f} m")
    print(f"wheelRadius          : {wheel_radius:.6f} m")
    print("==============================================")
