#!/usr/bin/env python3
"""
VLM 입력 영상 위의 시각 표시 (visual prompt): 로봇이 건널 횡단보도, 로봇 위치(상자 + "ROBOT"), 진행 경로.
카메라 보정값(configs/infra_camera_*.yaml)으로 world 점을 영상에 투영한다. ROS 의존 없음 (Isaac·실제 교차로 공통).

배경: 오프라인 평가(2026-10-29)에서 VLM이 화면 오른쪽 아래의 배송 로봇을 "횡단보도 위 차량"으로 오인해 WAIT를 내고,
근거로 없는 차량을 지어냈다. 로봇과 횡단보도를 영상에 직접 표시해 이를 줄이려는 것 (효과는 E1에서 있음/없음 비교).

    import vlm_overlay as vo
    cal = vo.load_calibration("configs/infra_camera_dero.yaml")
    img2 = vo.draw(img_bgr, cal, robot_map=(0.9, 0.0), robot_yaw_map=0.0)
"""

import math

import cv2
import numpy as np
import yaml


def load_calibration(path):
    cal = yaml.safe_load(open(path, encoding="utf-8"))
    w, x, y, z = cal["orient_wxyz"]
    # 쿼터니언 -> 회전행렬 (카메라 -> world)
    cal["R"] = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    cal["t"] = np.array(cal["translate"], float)
    return cal


def map_to_world(cal, mx, my):
    e = cal["world_to_map"]
    a = math.radians(e["yaw_deg"])
    dx, dy = mx - e["map_ref"][0], my - e["map_ref"][1]
    # map = Rz(a)(world - world_ref) + map_ref  ->  world = Rz(-a)(map - map_ref) + world_ref
    return (e["world_ref"][0] + dx * math.cos(a) + dy * math.sin(a),
            e["world_ref"][1] - dx * math.sin(a) + dy * math.cos(a))


def project(cal, pts_world):
    """world 점들 -> 영상 픽셀 (u, v). 카메라 뒤 점은 None."""
    W, H = cal["image_size"]
    f, ha = cal["focal_length_mm"], cal["horizontal_aperture_mm"]
    va = ha * H / W
    out = []
    for p in pts_world:
        c = cal["R"].T @ (np.asarray(p, float) - cal["t"])  # 카메라 좌표 (USD: -Z가 앞)
        if c[2] >= -0.05:
            out.append(None)
            continue
        u = ((f * c[0] / -c[2]) / (ha / 2) + 1) / 2 * W
        v = (1 - (f * c[1] / -c[2]) / (va / 2)) / 2 * H
        out.append((u, v))
    return out


def _poly(img, pts, color, thickness=2, fill_alpha=0.0):
    if any(p is None for p in pts):
        return
    arr = np.array([[int(round(u)), int(round(v))] for u, v in pts], np.int32)
    if fill_alpha > 0:
        over = img.copy()
        cv2.fillPoly(over, [arr], color)
        cv2.addWeighted(over, fill_alpha, img, 1 - fill_alpha, 0, img)
    cv2.polylines(img, [arr], True, color, thickness, cv2.LINE_AA)


def draw(img_bgr, cal, robot_map, robot_yaw_map=0.0, path=True, label=True, robot_fill=0.0):
    """횡단보도(노란 테두리), 로봇 상자(청록, "ROBOT"), 로봇 진행 경로(청록 화살표)를 그린 사본.
    robot_fill > 0이면 로봇 상자 옆면·윗면을 그 불투명도로 칠함 (움직이는 로봇을 차량으로 오인하지 않게)."""
    img = img_bgr.copy()
    x0, x1, y0, y1 = cal["crosswalk_world"]
    _poly(img, project(cal, [(x0, y0, 0), (x1, y0, 0), (x1, y1, 0), (x0, y1, 0)]), (0, 220, 255), 2, 0.12)

    rx, ry = map_to_world(cal, *robot_map)
    yaw_w = math.pi - robot_yaw_map  # map yaw 180도 회전 (world_to_map yaw_deg 180)
    b = cal["robot_box"]
    mg = cal.get("robot_box_margin_m", 0.0)  # 보정 오차·위치 지연만큼 상자를 키움
    lf, lr, hw = b["length_front"] + mg, b["length_rear"] + mg, b["half_width"] + mg
    c, s = math.cos(yaw_w), math.sin(yaw_w)
    corners = [(rx + lx * c - ly * s, ry + lx * s + ly * c)
               for lx, ly in ((lf, hw), (lf, -hw), (-lr, -hw), (-lr, hw))]
    base = project(cal, [(x, y, 0) for x, y in corners])
    top = project(cal, [(x, y, b["height"] + mg) for x, y in corners])
    color = (255, 200, 0)
    if robot_fill > 0 and all(p is not None for p in base + top):
        hull = cv2.convexHull(np.array([[int(round(u)), int(round(v))] for u, v in base + top], np.int32))
        over = img.copy()
        cv2.fillPoly(over, [hull], color)
        cv2.addWeighted(over, robot_fill, img, 1 - robot_fill, 0, img)
    _poly(img, base, color, 2)
    _poly(img, top, color, 2)
    for p, q in zip(base, top):
        if p is not None and q is not None:
            cv2.line(img, (int(p[0]), int(p[1])), (int(q[0]), int(q[1])), color, 2, cv2.LINE_AA)
    if label and all(p is not None for p in top):
        u = int(min(p[0] for p in top))
        v = int(min(p[1] for p in top)) - 6
        u = max(2, min(u, cal["image_size"][0] - 70))
        v = max(14, v)
        cv2.putText(img, "ROBOT", (u, v), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(img, "ROBOT", (u, v), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)

    if path:
        gx, gy = map_to_world(cal, *cal["robot_goal_map"])
        a, g = project(cal, [(rx, ry, 0.05), (gx, gy, 0.05)])
        if a is not None and g is not None:
            cv2.arrowedLine(img, (int(a[0]), int(a[1])), (int(g[0]), int(g[1])), color, 2, cv2.LINE_AA, tipLength=0.04)
    return img


def grid(images, labels=None):
    """여러 프레임을 2x2(또는 n칸) 격자 한 장으로. labels는 칸 왼쪽 위에 쓸 글자 (예: "t-1.5s")."""
    n = len(images)
    cols = 2 if n > 1 else 1
    rows = math.ceil(n / cols)
    h, w = images[0].shape[:2]
    canvas = np.zeros((rows * h, cols * w, 3), np.uint8)
    for i, im in enumerate(images):
        r, c = divmod(i, cols)
        tile = im.copy()
        if labels:
            cv2.putText(tile, labels[i], (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(tile, labels[i], (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)
        canvas[r * h:(r + 1) * h, c * w:(c + 1) * w] = tile
    return canvas


def draw_tracks(img, vehicles, labels, color=(255, 0, 255)):
    """검출기 트랙 상자(MAGENTA)와 라벨(V1…)을 그린다 (M4 기하 보조 VLM 입력). vehicles: infra_detector_node 위험 메시지의
    vehicles 항목(box 있는 것만), labels: {트랙 id: 라벨}. 제자리에서 그리고 같은 영상을 돌려준다."""
    for v in vehicles:
        box, lab = v.get("box"), labels.get(v.get("id"))
        if box is None or lab is None:
            continue
        x0, y0, x1, y1 = [int(round(c)) for c in box]
        cv2.rectangle(img, (x0, y0), (x1, y1), color, 2)
        u, w = max(2, x0), max(14, y0 - 6)
        cv2.putText(img, lab, (u, w), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(img, lab, (u, w), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 1, cv2.LINE_AA)
    return img
