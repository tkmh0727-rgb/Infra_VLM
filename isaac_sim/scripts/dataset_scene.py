"""
데이터셋 장면 설정 (Isaac 안에서 실행, scenarios/build_dataset.py가 MCP로 호출). Play 중에 Stop 없이
신호 시점과 차량 위치만 바꿔 장면을 만들고, 그 순간의 정답(GT)을 돌려준다.

  ns = {"__name__": "lib"}; exec(compile(open(p, encoding="utf-8").read(), p, "exec"), ns)
  ns["set_signal"](t)            # 신호 컨트롤러 누적 시간을 t로 (signal:freeze 상태에서 고정)
  ns["place_vehicle"](d)         # V01을 S2 우회전 경로 위, 횡단보도 진입점 기준 경로 거리 d(m)에 둠. None이면 숨김
  ns["gt_snapshot"]()            # 신호 시간, 모든 차량·보행자 위치(world), 로봇 위치(world)

신호 시간: scenarios/common.yaml signal (2026-10-29~ 주기 120 s, 보행자 녹색 t ∈ [90, 115), 남은 시간 = 115 - t).
"""

import math

import omni.timeline
import omni.usd
from pxr import Gf, Usd, UsdGeom

SCRIPTS = "/home/tupa/infra_vlm_isaacsim/isaac_sim/scripts"
SIGNALS = "/World/Infrastructure/TrafficSignals"
VEHICLES = "/World/Actors/Vehicles"
PEDESTRIANS = "/World/Actors/Pedestrians"
ROBOT_BASE = "/World/Delivery_Robot/base_footprint"
V01 = "/World/Actors/Vehicles/Vehicle_Moving_01"


def _load(name):
    path = f"{SCRIPTS}/{name}"
    ns = {"__name__": "lib"}
    exec(compile(open(path, encoding="utf-8").read(), path, "exec"), ns)
    return ns


def set_signal(t):
    stage = omni.usd.get_context().get_stage()
    attr = stage.GetPrimAtPath(SIGNALS).GetAttribute("signal:freeze")
    if attr and attr.IsValid():
        attr.Set(True)
    _load("signal_time_jump.py")["jump_signal_time"](float(t))
    return {"t": float(t)}


def _path():
    s2 = _load("scenario_s2_vehicle.py")
    pts, s = s2["build_path"]((16.0, 3.0))
    return s2, pts, s


def crosswalk_entry_s(margin=1.0):
    """S2 경로가 횡단보도(+margin) 사각형에 처음 들어가는 경로 거리."""
    s2, pts, s = _path()
    x0, x1, y0, y1 = s2["CROSSWALK_WORLD"]
    k = 0.0
    while k < s[-1]:
        x, y, _ = s2["_at"](pts, s, k)
        if x0 - margin <= x <= x1 + margin and y0 - margin <= y <= y1 + margin:
            return k
        k += 0.05
    raise RuntimeError("경로가 횡단보도를 지나지 않음")


def place_vehicle(d, margin=1.0):
    """d: 횡단보도(+margin) 진입점 기준 경로 거리 (음수 = 진입 전). None이면 V01을 숨김."""
    stage = omni.usd.get_context().get_stage()
    img = UsdGeom.Imageable(stage.GetPrimAtPath(V01))
    if d is None:
        img.MakeInvisible()
        return {"visible": False}
    img.MakeVisible()
    s2, pts, s = _path()
    s_in = crosswalk_entry_s(margin)
    x, y, yaw = s2["_at"](pts, s, s_in + float(d))
    s2["_set_vehicle"](x, y, yaw)
    return {"visible": True, "x": round(x, 3), "y": round(y, 3), "yaw_deg": round(yaw, 1),
            "path_s": round(s_in + float(d), 2), "entry_s": round(s_in, 2)}


def _world_pose(prim):
    m = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(prim)
    t, fwd = m.ExtractTranslation(), m.TransformDir(Gf.Vec3d(1, 0, 0))
    return [round(t[0], 3), round(t[1], 3), round(math.degrees(math.atan2(fwd[1], fwd[0])), 1)]


CAMERA = "/World/Infrastructure/Cameras/IntersectionCamera"


def camera_info():
    stage = omni.usd.get_context().get_stage()
    prim = stage.GetPrimAtPath(CAMERA)
    cam = UsdGeom.Camera(prim)
    get = lambda n: prim.GetAttribute(n).Get()
    return {"path": CAMERA, "focal_length": get("focalLength"), "horizontal_aperture": get("horizontalAperture"),
            "vertical_aperture": get("verticalAperture"), "translate": list(get("xformOp:translate")),
            "orient_wxyz": [get("xformOp:orient").GetReal(), *get("xformOp:orient").GetImaginary()]}, cam, prim


def in_view(prim, image_wh=(640, 360)):
    """prim 경계상자(8 꼭짓점)를 교차로 카메라에 투영. 화면 안 비율(꼭짓점 기준 bbox 면적) 등. 가림(occlusion)은 고려 안 함."""
    info, cam, cprim = camera_info()
    w2c = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(cprim).GetInverse()
    box = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render]) \
        .ComputeWorldBound(prim).ComputeAlignedRange()
    if box.IsEmpty():
        return {"in_view": False, "visible_fraction": 0.0, "bbox_px": None}
    W, H = image_wh
    # 렌더 해상도 비율에 맞춘 실효 세로 aperture (가로 기준 fit)
    ha = info["horizontal_aperture"]
    va = ha * H / W
    pts = []
    for i in range(8):
        c = box.GetCorner(i)
        p = w2c.Transform(Gf.Vec3d(c))
        if p[2] >= -0.05:      # 카메라 뒤 (USD 카메라는 -Z를 봄)
            continue
        u = (info["focal_length"] * p[0] / -p[2]) / (ha / 2)
        v = (info["focal_length"] * p[1] / -p[2]) / (va / 2)
        pts.append(((u + 1) / 2 * W, (1 - v) / 2 * H))
    if not pts:
        return {"in_view": False, "visible_fraction": 0.0, "bbox_px": None}
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    full = (max(xs) - min(xs)) * (max(ys) - min(ys))
    cx0, cx1, cy0, cy1 = max(0, min(xs)), min(W, max(xs)), max(0, min(ys)), min(H, max(ys))
    vis = max(0.0, cx1 - cx0) * max(0.0, cy1 - cy0)
    frac = vis / full if full > 0 and len(pts) == 8 else (1.0 if vis > 0 else 0.0)
    return {"in_view": vis > 0, "visible_fraction": round(min(1.0, frac), 3),
            "bbox_px": [round(cx0), round(cy0), round(cx1), round(cy1)] if vis > 0 else None}


def gt_snapshot():
    stage = omni.usd.get_context().get_stage()
    out = {"timeline_t": round(omni.timeline.get_timeline_interface().get_current_time(), 3),
           "camera": camera_info()[0]}
    sig = stage.GetPrimAtPath(SIGNALS)
    out["signal_elapsed"] = sig.GetAttribute("debug:elapsed").Get() if sig.GetAttribute("debug:elapsed") else None
    out["vehicles"] = []
    for root, kind in ((VEHICLES, "vehicle"), (PEDESTRIANS, "pedestrian")):
        parent = stage.GetPrimAtPath(root)
        if not parent.IsValid():
            continue
        for c in parent.GetChildren():
            if not c.IsA(UsdGeom.Xformable):
                continue
            vis = UsdGeom.Imageable(c).ComputeVisibility(Usd.TimeCode.Default()) != UsdGeom.Tokens.invisible
            item = {"id": c.GetName(), "kind": kind, "world": _world_pose(c), "visible": vis}
            if vis:
                item["camera"] = in_view(c)
            out.setdefault("vehicles" if kind == "vehicle" else "pedestrians", []).append(item)
    out["robot_world"] = _world_pose(stage.GetPrimAtPath(ROBOT_BASE))
    return out


# ---------------------------------------------------------------- 데이터셋 v2 에피소드 (scenarios/build_dataset_v2.py)
# Play 중에 Stop 없이 에피소드를 바꾼다: 이전 차량 구동기 해제 -> 안 쓰는 시나리오 차량 숨김 -> 신호를 "보행자 녹색
# green_left_s 남음"에 고정 -> 차량을 시작 위치에 두고 구동기 준비. trigger()가 "로봇 출발"을 흉내 내 차량 시계와
# 신호를 동시에 시작한다. 로봇은 움직이지 않는다 (출발 위치에서의 진입 판단 데이터).

def setup_episode(cfg):
    import sys
    for mod in ("_scenario_s2_vehicle", "_scenario_vehicles"):
        if sys.modules.get(mod) is not None:
            sys.modules[mod].sub = None
    sv = _load("scenario_vehicles.py")
    used = {v["prim"] for v in (cfg.get("actors") or {}).get("vehicles", []) if v.get("enabled", True) is not False}
    for path in ("/World/Actors/Vehicles/Occluder_Ambulance", V01):
        if path not in used:
            sv["hide"](path)
    trig = _load("scenario_signal_trigger.py")
    _, _, ped_end = trig["signal_plan"]()
    set_signal(ped_end - float(cfg["green_left_s"]))
    armed = None
    if cfg.get("actors"):
        armed = sv["arm"](dict(cfg["actors"], world_to_map=cfg["world_to_map"]))
    return {"armed": armed, "signal_t": ped_end - float(cfg["green_left_s"])}


def trigger():
    import sys
    t = omni.timeline.get_timeline_interface().get_current_time()
    c = sys.modules.get("_scenario_vehicles")
    if c is not None and c.state:
        c.state["trigger_t"], c.state["fired"] = t, True
    attr = omni.usd.get_context().get_stage().GetPrimAtPath(SIGNALS).GetAttribute("signal:freeze")
    if attr and attr.IsValid():
        attr.Set(False)
    return {"trigger_t": t}
