"""
S2 우회전 차량 충돌: 보행자 녹색에 로봇이 건너려는 순간, 우회전 차량(Vehicle_Moving_01)이 북쪽 도로의
횡단보도(world x = 1.5)를 지나가게 한다. 배경 교통 컨트롤러(vehicle_traffic_controller)는 끄고
이 파일이 V01 하나만 정해진 경로·속도·시점으로 움직인다 (scenario_apply.prepare/arm이 호출).

  경로 (world): start -> (6, 3) -> 우회전 곡선 (1.5, 3) 꼭짓점 -> (1.5, 6) -> 북쪽 (1.5, 30)
  출발 시점: 로봇이 출발 위치에서 trigger_move_m 이상 움직인 뒤 delay_s 후 (sim 시간)

정답(평가용) 위험 정보도 같이 발행한다: /infra/gt/hazard (std_msgs/String, JSON, 10 Hz)
  {"t":..., "vehicles":[{"id","x","y","yaw_deg","speed","in_crosswalk","eta_crosswalk_s"}],   # map 좌표
   "crosswalk_conflict": bool,   # 차량이 횡단보도(+margin) 안이거나 eta_horizon_s 안에 들어옴
   "robot_clearance_m": float}   # 로봇 몸체(원)와 차량 사각형 사이 최소 거리 (음수면 겹침 = 충돌)
로봇 판단 노드는 hazard_source:=gt일 때만 이 정보를 쓴다 (정답 정보를 쓰는 상한선 비교용).
"""

import json
import math
import sys
import types

import omni.kit.app
import omni.timeline
import omni.usd
from pxr import Gf, Usd, UsdGeom

V01 = "/World/Actors/Vehicles/Vehicle_Moving_01"
ROBOT_BASE = "/World/Delivery_Robot/base_footprint"
HALF_LEN, HALF_WID = 2.237, 0.95        # sedan03
ROBOT_RADIUS = 0.7                      # 로봇 몸체를 원으로 근사 (길이 1.32, 폭 약 1.0)
CROSSWALK_WORLD = (-3.1, 3.1, 4.9, 7.9)  # x0, x1, y0, y1


def _cache():
    c = sys.modules.get("_scenario_s2_vehicle")
    if c is None:
        c = types.ModuleType("_scenario_s2_vehicle")
        c.sub, c.pub, c.msg_type, c.state = None, None, None, {}
        sys.modules["_scenario_s2_vehicle"] = c
    return c


def _bezier(p0, p1, p2, n):
    return [((1 - t) ** 2 * p0[0] + 2 * (1 - t) * t * p1[0] + t * t * p2[0],
             (1 - t) ** 2 * p0[1] + 2 * (1 - t) * t * p1[1] + t * t * p2[1]) for t in [i / n for i in range(1, n + 1)]]


def build_path(start=(16.0, 3.0)):
    pts = [start, (6.0, 3.0)] + _bezier((6.0, 3.0), (1.5, 3.0), (1.5, 6.0), 24) + [(1.5, 30.0)]
    s = [0.0]
    for a, b in zip(pts, pts[1:]):
        s.append(s[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    return pts, s


def _at(pts, s, d):
    """경로 길이 d 지점의 (x, y, yaw_deg)."""
    d = max(0.0, min(d, s[-1]))
    for i in range(len(s) - 1):
        if d <= s[i + 1]:
            a, b = pts[i], pts[i + 1]
            f = (d - s[i]) / max(1e-9, s[i + 1] - s[i])
            return a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
    a, b = pts[-2], pts[-1]
    return b[0], b[1], math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))


def _set_vehicle(x, y, yaw_deg):
    prim = omni.usd.get_context().get_stage().GetPrimAtPath(V01)
    for op in UsdGeom.Xformable(prim).GetOrderedXformOps():
        if op.GetOpName() == "xformOp:translate":
            z = op.Get()[2]
            op.Set(Gf.Vec3d(x, y, z))
        elif op.GetOpName() == "xformOp:rotateXYZ":
            r = op.Get()
            op.Set(Gf.Vec3f(r[0], r[1], yaw_deg))


def place_at_start(start=(16.0, 3.0)):
    pts, s = build_path(tuple(start))
    _set_vehicle(*_at(pts, s, 0.0))


def _robot_xy():
    stage = omni.usd.get_context().get_stage()
    t = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(
        stage.GetPrimAtPath(ROBOT_BASE)).ExtractTranslation()
    return t[0], t[1]


def _rect_clearance(px, py, vx, vy, yaw_deg):
    """점(로봇 중심)과 차량 사각형 사이 거리 - 로봇 반경."""
    a = math.radians(yaw_deg)
    dx, dy = px - vx, py - vy
    lx = dx * math.cos(a) + dy * math.sin(a)
    ly = -dx * math.sin(a) + dy * math.cos(a)
    ox, oy = max(abs(lx) - HALF_LEN, 0.0), max(abs(ly) - HALF_WID, 0.0)
    return math.hypot(ox, oy) - ROBOT_RADIUS


def _in_crosswalk(vx, vy, yaw_deg, margin):
    x0, x1, y0, y1 = CROSSWALK_WORLD
    a = math.radians(yaw_deg)
    corners = [(vx + sx * HALF_LEN * math.cos(a) - sy * HALF_WID * math.sin(a),
                vy + sx * HALF_LEN * math.sin(a) + sy * HALF_WID * math.cos(a)) for sx in (-1, 1) for sy in (-1, 1)]
    return any(x0 - margin <= cx <= x1 + margin and y0 - margin <= cy <= y1 + margin for cx, cy in corners)


def _publisher():
    c = _cache()
    if c.pub is None:
        import rclpy
        from std_msgs.msg import String
        if not rclpy.ok():
            rclpy.init()
        node = rclpy.create_node("infra_gt_hazard")
        c.node, c.pub, c.msg_type = node, node.create_publisher(String, "/infra/gt/hazard", 10), String
    return c.pub, c.msg_type


def arm(cfg):
    """cfg: start [x,y], speed_mps, delay_s, trigger_move_m, crosswalk_margin_m, eta_horizon_s,
    world_to_map {world_ref, map_ref, yaw_deg}"""
    c = _cache()
    pts, s = build_path(tuple(cfg.get("start", (16.0, 3.0))))
    speed, delay = float(cfg["speed_mps"]), float(cfg["delay_s"])
    trig_m = float(cfg.get("trigger_move_m", 0.05))
    margin, horizon = float(cfg.get("crosswalk_margin_m", 1.0)), float(cfg.get("eta_horizon_s", 3.0))
    w2m = cfg["world_to_map"]
    ang = math.radians(w2m["yaw_deg"])

    def to_map(x, y, yaw):
        dx, dy = x - w2m["world_ref"][0], y - w2m["world_ref"][1]
        return (w2m["map_ref"][0] + dx * math.cos(ang) - dy * math.sin(ang),
                w2m["map_ref"][1] + dx * math.sin(ang) + dy * math.cos(ang), yaw - w2m["yaw_deg"])

    # 횡단보도(+margin)에 처음 닿는 경로 길이 (ETA 계산용)
    d_enter = next((d for d in [i * 0.1 for i in range(int(s[-1] * 10))]
                    if _in_crosswalk(*_at(pts, s, d), margin)), None)
    tl = omni.timeline.get_timeline_interface()
    rx0, ry0 = _robot_xy()
    st = {"trigger_t": None, "start_t": None, "last_pub": None, "min_clearance": 1e9, "conflict_seen": False,
          "robot_start": [round(rx0, 3), round(ry0, 3)], "fired": False}
    c.state = st
    place_at_start(cfg.get("start", (16.0, 3.0)))

    def on_update(_e):
        try:
            if not tl.is_playing():
                return
            now = tl.get_current_time()
            rx, ry = _robot_xy()
            if st["trigger_t"] is None and math.hypot(rx - rx0, ry - ry0) >= trig_m:
                st["trigger_t"] = now
                st["fired"] = True
            d = 0.0
            if st["trigger_t"] is not None and now >= st["trigger_t"] + delay:
                if st["start_t"] is None:
                    st["start_t"] = now
                d = (now - st["start_t"]) * speed
            vx, vy, vyaw = _at(pts, s, d)
            _set_vehicle(vx, vy, vyaw)
            moving = st["start_t"] is not None and d < s[-1]
            inside = _in_crosswalk(vx, vy, vyaw, margin)
            eta = None
            if d_enter is not None and d < d_enter and st["trigger_t"] is not None:
                eta = (d_enter - d) / speed + (max(0.0, st["trigger_t"] + delay - now) if st["start_t"] is None else 0.0)
            conflict = inside or (eta is not None and eta <= horizon)
            clearance = _rect_clearance(rx, ry, vx, vy, vyaw)
            st["min_clearance"] = min(st["min_clearance"], clearance)
            st["conflict_seen"] = st["conflict_seen"] or conflict
            if st["last_pub"] is None or not 0.0 <= now - st["last_pub"] < 0.1:
                st["last_pub"] = now
                mx, my, myaw = to_map(vx, vy, vyaw)
                pub, msg_type = _publisher()
                pub.publish(msg_type(data=json.dumps({
                    "t": round(now, 3),
                    "vehicles": [{"id": "V01", "x": round(mx, 3), "y": round(my, 3), "yaw_deg": round(myaw, 1),
                                  "speed": speed if moving else 0.0, "in_crosswalk": inside,
                                  "eta_crosswalk_s": None if eta is None else round(eta, 2)}],
                    "crosswalk_conflict": conflict,
                    "robot_clearance_m": round(clearance, 3)})))
        except Exception as e:
            st["error"] = repr(e)
            print(f"[scenario_s2_vehicle] 오류로 해제: {e!r}")
            c.sub = None

    c.sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
        on_update, name="scenario_s2_vehicle")
    return {"path_len_m": round(s[-1], 2), "crosswalk_enter_at_m": d_enter, "robot_start": st["robot_start"]}


def disarm():
    _cache().sub = None


def status():
    st = dict(_cache().state)
    if st.get("min_clearance", 1e9) > 1e8:
        st["min_clearance"] = None
    return st
