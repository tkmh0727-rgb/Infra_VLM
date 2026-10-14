import omni.usd
from pxr import UsdGeom
import isaacsim.core.utils.bounds as bounds_utils

# =========================
# 측정할 Prim 경로
# =========================
prim_path = "/World/Delivery_Robot/base_footprint/visuals"

# 기준 좌표계
base_path = "/World/Delivery_Robot/base_footprint"

stage = omni.usd.get_context().get_stage()

# Bounding Box 계산
bbox_cache = bounds_utils.create_bbox_cache()

aabb = bounds_utils.compute_aabb(
    bbox_cache,
    prim_path=prim_path,
    include_children=True
)

xmin, ymin, zmin, xmax, ymax, zmax = aabb

# 전체 크기
size_x = xmax - xmin
size_y = ymax - ymin
size_z = zmax - zmin

# base_footprint의 World 위치
xform_cache = UsdGeom.XformCache()
base_prim = stage.GetPrimAtPath(base_path)
base_tf = xform_cache.GetLocalToWorldTransform(base_prim)
base_pos = base_tf.ExtractTranslation()

# base_footprint 기준 높이
bottom_z = zmin - base_pos[2]
roof_z = zmax - base_pos[2]

print("======================================")
print("Delivery Robot Bounding Box")
print("======================================")

print(f"X min : {xmin:.6f} m")
print(f"X max : {xmax:.6f} m")
print(f"Y min : {ymin:.6f} m")
print(f"Y max : {ymax:.6f} m")
print(f"Z min : {zmin:.6f} m")
print(f"Z max : {zmax:.6f} m")

print("--------------------------------------")

print(f"Length X : {size_x:.6f} m")
print(f"Width  Y : {size_y:.6f} m")
print(f"Height Z : {size_z:.6f} m")

print("--------------------------------------")

print(f"Base 기준 Bottom Z : {bottom_z:.6f} m")
print(f"Base 기준 Roof Z   : {roof_z:.6f} m")

print("======================================")
