#!/usr/bin/env python3
"""
인프라 카메라 인식 결과를 판단 노드(crossing_manager)의 위험 정보 형식으로 바꾸는 공통 부분 (ROS 의존 없음).
M2+(검출기, infra_detector_node.py)가 쓴다. 정답 위험 정보(scenario_vehicles.py, /infra/gt/hazard)와 같은
메시지 형식을 내므로 판단 노드는 hazard_source/hazard_topic만 바꿔 같은 규칙으로 판단한다.

- pixel_to_ground: 영상 픽셀 -> 지면(z=0) world 점 (configs/infra_camera_*.yaml 보정값, vlm_overlay와 같은 모델)
- Tracker: world 위 물체 추적 (가까운 순 연결, 속도는 위치 차분의 지수평균)
- assess: 차량 위험(횡단보도 위 / 등속 직진 예측 / 접근 중 도달 가능 시간)과 콘·차단물의 로봇 통로 막힘 판정

위험 판정 규칙 (정답 정의 docs/experiment_design.md 4절과 같은 틀, 단 미래 궤적 대신 관측으로 예측):
  차량이 횡단보도 위(여유 0)이거나, 다음 중 하나가 horizon 안이면 위험.
    1) 등속 직진으로 횡단보도에 들어가는 시각
    2) 횡단보도로 다가오는 중일 때(거리가 줄어듦) 지금 속도로 가장 가까운 경계까지 가는 시각 (회전 진입 대비, 보수적)
  horizon = max(eta_horizon_s, 로봇이 횡단을 마칠 때까지 시간 + 1 s)
  멈춘 차량(속도 < stopped_mps)은 횡단보도 위가 아니면 위험이 아님.
  콘·차단물: 횡단보도 안 물체들이 로봇 진행 방향(map x)의 같은 줄에서 남긴 틈이 모두 로봇 폭 + 여유보다 좁으면 통로 막힘.
"""

import math

import numpy as np


# ---------- 좌표 ----------

def world_to_map(cal, wx, wy):
    e = cal["world_to_map"]
    a = math.radians(e["yaw_deg"])
    dx, dy = wx - e["world_ref"][0], wy - e["world_ref"][1]
    return (e["map_ref"][0] + dx * math.cos(a) - dy * math.sin(a),
            e["map_ref"][1] + dx * math.sin(a) + dy * math.cos(a))


def pixel_to_ground(cal, u, v, z=0.0):
    """영상 픽셀 (u, v) -> world (x, y), 지면 높이 z. 시선이 지면과 만나지 않으면 None."""
    W, H = cal["image_size"]
    f, ha = cal["focal_length_mm"], cal["horizontal_aperture_mm"]
    va = ha * H / W
    # vlm_overlay.project의 역: 카메라 좌표 (USD: -Z가 앞, +Y가 위)
    cx = (2 * u / W - 1) * (ha / 2) / f
    cy = (1 - 2 * v / H) * (va / 2) / f
    d = cal["R"] @ np.array([cx, cy, -1.0])
    if d[2] >= -1e-6:
        return None
    s = (z - cal["t"][2]) / d[2]
    p = cal["t"] + s * d
    return float(p[0]), float(p[1])


def detection_to_ground(cal, box, depth_m=0.0):
    """검출 상자(x0, y0, x1, y1) -> 물체 중심의 world (x, y). 상자 아래 가운데는 물체의 카메라 쪽 아래 모서리가
    지면에 닿는 점이므로, 카메라에서 멀어지는 수평 방향으로 depth_m만큼 옮긴다 (차량 약 2.2 m, 콘 0.15 m).
    2026-11-04 v1 데이터셋 차량 6대: 옮기지 않으면 카메라 쪽으로 평균 2.25 m 치우침."""
    g = pixel_to_ground(cal, (box[0] + box[2]) / 2, box[3])
    if g is None:
        return None
    dx, dy = g[0] - cal["t"][0], g[1] - cal["t"][1]
    n = math.hypot(dx, dy) or 1.0
    return g[0] + dx / n * depth_m, g[1] + dy / n * depth_m


# ---------- 추적 ----------

class Tracker:
    def __init__(self, gate_m=2.5, max_age_s=1.0, min_hits=2, vel_alpha=0.4, v_max_mps=16.7):
        """v_max_mps (2026-11-29, v6): 속도를 아직 모르는 트랙(검출 1회)의 연관 문턱을 gate_m + v_max_mps × Δt로 넓힌다.
        v4/v5까지는 새 트랙을 속도 0으로 예측해 문턱이 gate_m 고정이었고, 차량 속도 × 검출 주기 > gate_m(예: 6 m/s × 0.5 s)이면
        트랙이 확정(min_hits)되지 않아 상충 보고가 나오지 않았다 (results/v5/tracker_gate_v4v5.md). 0이면 예전 동작.
        첫 연관에서는 속도를 차분값으로 바로 초기화(지수평균 없이)해 두 번째 예측부터 gate_m 안에 들도록 한다."""
        self.gate, self.max_age, self.min_hits, self.alpha = gate_m, max_age_s, min_hits, vel_alpha
        self.v_max = v_max_mps
        self.tracks = []
        self.next_id = 1

    def gate_for(self, tr, dt):
        """트랙의 연관 문턱: 속도 추정이 없는 트랙(검출 1회)은 gate + v_max × Δt, 그 뒤는 gate."""
        return self.gate + (self.v_max * dt if tr["hits"] < 2 else 0.0)

    def update(self, t, dets):
        """dets: [(cls, x, y, score)] (map 좌표). 반환: 확인된 트랙 목록."""
        for tr in self.tracks:  # 예측 위치
            dt = t - tr["t"]
            tr["px"], tr["py"] = tr["x"] + tr["vx"] * dt, tr["y"] + tr["vy"] * dt
            tr["gate"] = self.gate_for(tr, dt)
        pairs = sorted(((math.hypot(tr["px"] - x, tr["py"] - y), i, j)
                        for i, tr in enumerate(self.tracks) for j, (c, x, y, _) in enumerate(dets)
                        if tr["cls"] == c), key=lambda p: p[0])
        used_t, used_d = set(), set()
        for d, i, j in pairs:
            if d > self.tracks[i]["gate"] or i in used_t or j in used_d:
                continue
            used_t.add(i)
            used_d.add(j)
            tr, (_, x, y, s) = self.tracks[i], dets[j]
            dt = t - tr["t"]
            if dt > 1e-3:
                a = 1.0 if tr["hits"] < 2 else self.alpha   # 첫 연관: 속도 초기화
                tr["vx"] = (1 - a) * tr["vx"] + a * (x - tr["x"]) / dt
                tr["vy"] = (1 - a) * tr["vy"] + a * (y - tr["y"]) / dt
            tr.update(x=x, y=y, t=t, hits=tr["hits"] + 1, score=s)
        for j, (c, x, y, s) in enumerate(dets):
            if j not in used_d:
                self.tracks.append({"id": f"{c}{self.next_id}", "cls": c, "x": x, "y": y, "vx": 0.0, "vy": 0.0,
                                    "t": t, "hits": 1, "score": s})
                self.next_id += 1
        self.tracks = [tr for tr in self.tracks if t - tr["t"] <= self.max_age]
        return [tr for tr in self.tracks if tr["hits"] >= self.min_hits]


# ---------- 위험 판정 ----------

def _rect_dist(x, y, rect):
    """점에서 사각형(x0, x1, y0, y1)까지 거리 (안이면 0)."""
    x0, x1, y0, y1 = rect
    dx = max(x0 - x, 0.0, x - x1)
    dy = max(y0 - y, 0.0, y - y1)
    return math.hypot(dx, dy)


def assess(tracks, *, crosswalk, robot_x, robot_clear_x, robot_speed=0.70, eta_horizon_s=5.0,
           vehicle_radius_m=1.2, stopped_mps=0.5, robot_width_m=0.7, pass_margin_m=0.2, cone_radius_m=0.2,
           static_classes=("cone", "barrier", "debris")):
    """tracks: Tracker 출력 (map 좌표). crosswalk: map (x0, x1, y0, y1). 반환: 위험 메시지 dict (GT 형식 + obstacles)."""
    hz = max(eta_horizon_s, (robot_clear_x - robot_x) / robot_speed + 1.0) if robot_x < robot_clear_x \
        else eta_horizon_s
    vehicles, statics = [], []
    for tr in tracks:
        if tr["cls"] in static_classes:
            statics.append(tr)
            continue
        x, y, vx, vy = tr["x"], tr["y"], tr["vx"], tr["vy"]
        sp = math.hypot(vx, vy)
        dist = _rect_dist(x, y, crosswalk)
        on_cw = dist <= vehicle_radius_m
        eta = None
        if not on_cw and sp >= stopped_mps:
            # 1) 등속 직진
            for k in range(1, int(hz / 0.1) + 1):
                tk = k * 0.1
                if _rect_dist(x + vx * tk, y + vy * tk, crosswalk) <= vehicle_radius_m:
                    eta = tk
                    break
            # 2) 다가오는 중이면 가장 가까운 경계까지 지금 속도로 (회전 진입 대비)
            dist_next = _rect_dist(x + vx * 0.1, y + vy * 0.1, crosswalk)
            if dist_next < dist:
                reach = max(0.0, dist - vehicle_radius_m) / sp
                eta = reach if eta is None else min(eta, reach)
        conflict = on_cw or (eta is not None and eta <= hz)
        # 로봇 진행선(횡단보도 가운데 y)을 가로지르는 x (crossing_manager 횡단 중 양보용, 정답 정보의 conflict_x와 같은
        # 뜻). 진행선 쪽으로 움직이면 등속 직선 연장, 아니면 지금 x
        line_y = (crosswalk[2] + crosswalk[3]) / 2
        cx = None
        if conflict:
            cx = x + vx * (line_y - y) / vy if abs(vy) > 0.3 and (line_y - y) * vy > 0 else x
            cx = min(max(cx, crosswalk[0]), crosswalk[1])
        vehicles.append({"id": tr["id"], "x": round(x, 3), "y": round(y, 3),
                         "yaw_deg": round(math.degrees(math.atan2(vy, vx)), 1) if sp >= stopped_mps else None,
                         "speed": round(sp, 2), "in_crosswalk": on_cw,
                         "eta_crosswalk_s": None if eta is None else round(eta, 2), "conflict": conflict,
                         "conflict_x": None if cx is None else round(cx, 3), "half_wid": vehicle_radius_m, "score": round(tr["score"], 2)})
    blocked, gap = path_blocked([(s["x"], s["y"]) for s in statics], crosswalk, cone_radius_m,
                                robot_width_m + pass_margin_m)
    any_vehicle = any(v["conflict"] for v in vehicles)
    reason = None
    if any_vehicle:
        v = next(v for v in vehicles if v["conflict"])
        reason = f"차량 {v['id']} " + ("횡단보도 안" if v["in_crosswalk"] else f"{v['eta_crosswalk_s']}s 후 진입")
    elif blocked:
        reason = f"통로 막힘 (최대 틈 {gap:.2f} m)"
    return {"vehicles": vehicles,
            "obstacles": [{"id": s["id"], "cls": s["cls"], "x": round(s["x"], 3), "y": round(s["y"], 3)}
                          for s in statics],
            "path_blocked": blocked, "max_gap_m": None if gap is None else round(gap, 2),
            "crosswalk_conflict": any_vehicle or blocked, "reason": reason, "horizon_s": round(hz, 2)}


def path_blocked(points, crosswalk, radius, need_gap, row_m=0.8):
    """횡단보도 안 정지 물체가 로봇 진행 방향(map x)의 한 줄에서 남긴 틈이 모두 need_gap보다 좁으면 막힘.
    반환 (막힘 여부, 가장 막힌 줄의 최대 틈 또는 None)."""
    x0, x1, y0, y1 = crosswalk
    inside = sorted((x, y) for x, y in points if x0 - radius <= x <= x1 + radius and y0 - radius <= y <= y1 + radius)
    rows, worst = [], None
    for x, y in inside:  # x가 가까운 것끼리 한 줄
        if rows and x - rows[-1][-1][0] <= row_m:
            rows[-1].append((x, y))
        else:
            rows.append([(x, y)])
    for row in rows:
        ys = sorted(y for _, y in row)
        edges = [y0] + [v for y in ys for v in (y - radius, y + radius)] + [y1]
        gaps = [edges[i + 1] - edges[i] for i in range(0, len(edges), 2)]
        g = max(gaps)
        worst = g if worst is None else min(worst, g)
    # 좌표가 numpy 실수면 비교 결과가 numpy.bool_이라 json.dumps가 실패함 (2026-11-08): 기본 형으로 돌려줌
    return bool(worst is not None and worst < need_gap), (None if worst is None else float(worst))
