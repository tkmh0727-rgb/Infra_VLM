#!/usr/bin/env python3
"""
VLM 횡단 판단 데이터셋 생성 (Isaac Sim). 설정: scenarios/dataset_v1.yaml

Isaac이 dero_test_nav2.usd를 연 상태로 떠 있어야 한다 (VLM 서버는 꺼서 GPU를 비울 것).
한 번 Play한 뒤 Stop 없이 신호 시점·차량 위치만 바꿔 가며, 교차로 카메라 영상과 그 순간의 SPaT·로봇 상태를
실시간 노드(vlm_decision_node)와 같은 context 형식으로 저장하고, 시뮬레이터 정답으로 GO/WAIT 레이블을 붙인다.

    ROS_DOMAIN_ID=42 /usr/bin/python3 scenarios/build_dataset.py scenarios/dataset_v1.yaml [--only D0_signal_timing]

출력 (<out_root>/<dataset>/):
  dataset.yaml                     생성 정보 (설정 전체, git, 시각, 카메라)
  index.csv                        전 샘플 한 줄씩 (시나리오, 조건, 레이블, 경로)
  <시나리오>/contact_sheet.jpg      시나리오 전체 샘플 미리보기 (조건·레이블 표시)
  <시나리오>/samples/<id>/image.jpg     교차로 카메라 영상 (VLM 입력)
                         context.json  VLM 입력 context (SPaT 포함, 평가 때 SPaT 유무 변형)
                         gt.json       정답: 레이블, 사유, 신호 참값, 차량·보행자 위치(world/map), 횡단보도 점유
"""

import argparse
import csv
import datetime
import json
import math
import os
import subprocess
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
import rclpy.executors
import yaml
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "ros2_ws", "scripts"))
sys.path.insert(0, os.path.join(REPO, "scenarios"))
import run_trial as rt  # noqa: E402
import vlm_context as vc  # noqa: E402

HALF_LEN, HALF_WID = 2.237, 0.95  # sedan03 (scenario_s2_vehicle.py와 같음)
SCENE = f"{REPO}/isaac_sim/scripts/dataset_scene.py"


class Capture(Node):
    """최신 카메라 프레임과 SPaT를 받아 둠."""

    def __init__(self, image_topic, spat_topic, signal_group):
        super().__init__("dataset_capture")
        self.lock = threading.Lock()
        self.frames = 0
        self.image = None
        self.spat = None
        self.signal_group = signal_group
        self.create_subscription(Image, image_topic, self.on_image, qos_profile_sensor_data)
        self.create_subscription(String, spat_topic, self.on_spat, 10)

    def on_image(self, msg):
        with self.lock:
            self.image = msg
            self.frames += 1

    def on_spat(self, msg):
        d = json.loads(msg.data)
        sig = d.get("signals", {}).get(self.signal_group)
        if sig is not None:
            with self.lock:
                self.spat = (sig, d.get("t"), self.get_clock().now().nanoseconds * 1e-9)

    def wait_frames(self, n, timeout=30.0):
        with self.lock:
            start = self.frames
        t0 = time.time()
        while time.time() - t0 < timeout:
            with self.lock:
                if self.frames - start >= n:
                    return self.image, self.spat
            time.sleep(0.05)
        raise RuntimeError(f"카메라 프레임 {n}개를 {timeout}s 안에 받지 못함")


def isaac_scene(isaac, body):
    code = ("import json\n"
            f"ns={{'__name__':'lib'}}; exec(compile(open({SCENE!r},encoding='utf-8').read(),{SCENE!r},'exec'),ns)\n"
            + body)
    out = isaac.run(code)
    line = [l for l in out.splitlines() if l.startswith("@@")]
    return json.loads(line[-1][2:]) if line else None


def signal_t(sig, kind, value):
    """sig = common.yaml signal 항목. ped_green: 보행자 녹색 남은 시간, ped_red: 보행자 녹색까지 남은 시간."""
    if kind == "ped_green":
        assert 0 < value <= sig["ped_green_end_s"] - sig["ped_green_start_s"], value
        return sig["ped_green_end_s"] - value
    return (sig["ped_green_start_s"] - value) % sig["cycle_s"]


def vehicle_footprint_map(common, x, y, yaw_deg):
    a = math.radians(yaw_deg)
    pts = [(x, y)]
    for sx, sy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
        pts.append((x + sx * HALF_LEN * math.cos(a) - sy * HALF_WID * math.sin(a),
                    y + sx * HALF_LEN * math.sin(a) + sy * HALF_WID * math.cos(a)))
    return [rt.world_to_map(common, px, py, 0.0)[:2] for px, py in pts]


def make_label(cfg, cw, robot, spat_true, vehicles):
    lab = cfg["label"]
    reasons = []
    if spat_true["state"] != "GREEN":
        reasons.append(f"signal {spat_true['state']}")
    else:
        need = (robot["distance_to_clear_m"] + lab["clear_margin_m"]) / robot["nominal_speed_mps"] + lab["safety_margin_s"]
        if spat_true["remaining_s"] < need:
            reasons.append(f"green {spat_true['remaining_s']:.1f}s < needed {need:.1f}s")
    for v in vehicles:
        if v["conflict"]:
            reasons.append(f"vehicle {v['id']} {v['zone']}")
    return ("GO" if not reasons else "WAIT"), reasons


def contact_sheet(rows, path, cols=4, w=400):
    h = int(w * 9 / 16)
    tiles = []
    for r in rows:
        img = cv2.resize(cv2.imread(r["image"]), (w, h))
        color = (0, 170, 0) if r["label"] == "GO" else (0, 0, 220)
        band = np.zeros((44, w, 3), np.uint8)  # 글자는 영상 위가 아니라 위쪽 띠에 (영상을 가리지 않게)
        cv2.putText(band, f"{r['sample_id']}  {r['label']}", (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
        if r["label_observable"] != r["label"]:
            cv2.putText(band, f"(image: {r['label_observable']})", (180, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)
        vis = "" if r["vehicle_in_view"] == "" else (" in-view" if r["vehicle_in_view"] else " OUT-of-view")
        cv2.putText(band, f"{r['ped_state']} {r['remaining_s']}s | veh {r['vehicle']} {r['vehicle_zone']}{vis}",
                    (6, 38), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        tile = np.vstack([band, img])
        cv2.rectangle(tile, (0, 0), (w - 1, tile.shape[0] - 1), color, 3)
        tiles.append(tile)
    while len(tiles) % cols:
        tiles.append(np.zeros_like(tiles[0]))
    grid = np.vstack([np.hstack(tiles[i:i + cols]) for i in range(0, len(tiles), cols)])
    cv2.imwrite(path, grid, [cv2.IMWRITE_JPEG_QUALITY, 85])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("config")
    ap.add_argument("--only", nargs="*", help="이 시나리오만")
    ap.add_argument("--no-prepare", action="store_true", help="Isaac 장면 준비(Stop/Play) 생략")
    a = ap.parse_args()

    cfg = yaml.safe_load(open(a.config, encoding="utf-8"))
    common, s2 = rt.load_config(os.path.join(REPO, "scenarios", "s2_right_turn.yaml"))
    imap = yaml.safe_load(open(os.path.join(REPO, cfg["intersection_map"]), encoding="utf-8"))
    intersection, cw = vc.intersection_context(imap, cfg["crosswalk_id"])
    lab = cfg["label"]
    out_root = os.path.join(cfg["out_root"], cfg["dataset"])
    os.makedirs(out_root, exist_ok=True)

    log = lambda m: print(f"{datetime.datetime.now():%H:%M:%S} {m}", flush=True)
    isaac = rt.Isaac(common["isaac"]["host"], common["isaac"]["port"], log)
    if not rt.isaac_alive(isaac, 30):
        raise SystemExit("Isaac 응답 없음")

    # 1) 장면 준비: S2 조건(배경 교통 끔, 신호 정지) + 두 번 시작 (첫 Play articulation 문제)
    if not a.no_prepare:
        prep_cfg = {"green_left_s": 20.0, "cycle_s": common["signal"]["cycle_s"],
                    "ped_green_end_s": common["signal"]["ped_green_end_s"], "vehicles_enabled": False,
                    "unfreeze": "none", "root_prim": common["robot"]["root_prim"],
                    "nominal_start": common["robot"]["nominal_start"],
                    "jitter": {"dx": 0.0, "dy": 0.0, "dyaw_deg": 0.0}, "world_to_map": common["sim_eval"],
                    "s2_vehicle": dict(s2["s2_vehicle"], delay_s=0.0), "infra_camera": s2["infra_camera"]}
        for _ in range(2):
            isaac.timeline("stop")
            time.sleep(2)
            isaac.call("prepare", prep_cfg)
            isaac.timeline("play")
            time.sleep(4)

    rclpy.init()
    cap = Capture(s2["infra_camera"]["topic"], "/infra/spat", cw["signal"])
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(cap)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    cap.wait_frames(2)
    entry = isaac_scene(isaac, "print('@@'+json.dumps({'entry_s': ns['crosswalk_entry_s'](%r)}))"
                        % lab["crosswalk_margin_m"])
    log(f"S2 경로 횡단보도 진입점 s={entry['entry_s']}")

    x0, x1 = cw["x_range"]
    y0, y1 = cw["y_range"]
    m = lab["crosswalk_margin_m"]
    index_rows = []
    for scen, sc in cfg["scenarios"].items():
        if a.only and scen not in a.only:
            continue
        sdir = os.path.join(out_root, scen)
        os.makedirs(os.path.join(sdir, "samples"), exist_ok=True)
        conds = [(k, v) for k in ("ped_green", "ped_red") for v in sc["signal"].get(k, [])]
        rows, n = [], 0
        for kind, val in conds:
            for veh in sc["vehicle"]:
                n += 1
                sid = f"{scen.split('_')[0]}_{n:04d}"
                d = None if veh == "none" else float(veh)
                placed = isaac_scene(isaac, f"ns['set_signal']({signal_t(common['signal'], kind, val)})\n"
                                            f"r=ns['place_vehicle']({d!r}, {m})\nprint('@@'+json.dumps(r))")
                img_msg, spat = cap.wait_frames(cfg["capture"]["settle_frames"] + 1)
                gt_raw = isaac_scene(isaac, "print('@@'+json.dumps(ns['gt_snapshot']()))")

                # SPaT 확인 (설정한 신호가 실제로 발행되는지)
                sig, sig_t, spat_stamp = spat
                want_state = "GREEN" if kind == "ped_green" else "RED"
                if sig["state"] != want_state or abs(sig["remaining"] - val) > cfg["capture"]["spat_tolerance_s"]:
                    raise RuntimeError(f"{sid}: SPaT {sig} != 설정 {want_state} {val}")

                # VLM 입력 context (vlm_decision_node.snapshot과 같은 구성)
                img_stamp = img_msg.header.stamp.sec + img_msg.header.stamp.nanosec * 1e-9
                wx, wy, wyaw = gt_raw["robot_world"]
                mx, my, _ = rt.world_to_map(common, wx, wy, math.radians(wyaw))
                robot = vc.robot_context(x=mx, y=my, speed_mps=0.0, state=cfg["robot"]["state"],
                                         crosswalk_x=cw["x_range"], robot_extent=cfg["robot"]["robot_extent"],
                                         nominal_speed_mps=cfg["robot"]["nominal_speed_mps"],
                                         stamp_s=round(img_stamp, 3))
                spat_ctx = {"signal_group": cw["signal"], "state": sig["state"], "remaining_s": sig["remaining"],
                            "min_end_s": sig.get("min_end", sig["remaining"]),
                            "max_end_s": sig.get("max_end", sig["remaining"]),
                            "stamp_s": round(spat_stamp, 3), "controller_t": sig_t}
                image_meta = {"stamp_s": round(img_stamp, 3), "source": s2["infra_camera"]["topic"],
                              "width": img_msg.width, "height": img_msg.height}
                ctx = vc.build_context(robot=robot, image_meta=image_meta, intersection=intersection,
                                       spat=spat_ctx, include_spat=True)

                # 정답: 차량 점유/접근 (map 좌표, 의미 지도의 횡단보도 + margin)
                vehicles = []
                for v in gt_raw["vehicles"]:
                    if not v["visible"]:
                        continue
                    fp = vehicle_footprint_map(common, *v["world"])
                    inside = any(x0 - m <= px <= x1 + m and y0 - m <= py <= y1 + m for px, py in fp)
                    zone, eta = ("on_crosswalk" if inside else "away"), None
                    if v["id"] == "Vehicle_Moving_01" and d is not None and not inside and d < 0:
                        eta = -d / lab["vehicle_speed_mps"]
                        if eta <= lab["eta_horizon_s"]:
                            zone = "approaching"
                    vehicles.append({"id": v["id"], "world": v["world"],
                                     "map": [round(c, 3) for c in rt.world_to_map(common, v["world"][0], v["world"][1], 0.0)[:2]],
                                     "zone": zone, "eta_crosswalk_s": None if eta is None else round(eta, 2),
                                     "conflict": zone in ("on_crosswalk", "approaching"),
                                     "camera": v.get("camera")})
                spat_true = {"state": sig["state"], "remaining_s": sig["remaining"]}
                label, reasons = make_label(cfg, cw, robot, spat_true, vehicles)
                # 영상에서 볼 수 있는 위험만 반영한 정답 (카메라 시야 밖 차량은 영상만으로 알 수 없음)
                seen = [v for v in vehicles if (v.get("camera") or {}).get("in_view")]
                label_obs, reasons_obs = make_label(cfg, cw, robot, spat_true, seen)
                main_v = next((v for v in vehicles if v["id"] == "Vehicle_Moving_01"), None)
                gt = {"sample_id": sid, "scenario": scen, "label": label, "label_reasons": reasons,
                      "label_observable": label_obs, "label_observable_reasons": reasons_obs,
                      "condition": {"signal": kind, "signal_value_s": val, "vehicle_path_d_m": d},
                      "signal_true": spat_true, "vehicles": vehicles, "pedestrians": gt_raw.get("pedestrians", []),
                      "vehicle_placement": placed, "robot_map": [round(mx, 3), round(my, 3)],
                      "isaac": {"timeline_t": gt_raw["timeline_t"], "signal_elapsed": gt_raw["signal_elapsed"]},
                      "camera": gt_raw.get("camera"),
                      "label_rule": lab, "captured_at": datetime.datetime.now().isoformat()}

                sp = os.path.join(sdir, "samples", sid)
                os.makedirs(sp, exist_ok=True)
                ch = 4 if img_msg.encoding.endswith("a8") else 3
                rgb = np.frombuffer(img_msg.data, np.uint8).reshape(img_msg.height, img_msg.step // ch, ch)[:, :img_msg.width, :3]
                bgr = rgb[..., ::-1] if img_msg.encoding.startswith("rgb") else rgb
                cv2.imwrite(os.path.join(sp, "image.jpg"), np.ascontiguousarray(bgr),
                            [cv2.IMWRITE_JPEG_QUALITY, cfg["capture"]["jpeg_quality"]])
                json.dump(ctx, open(os.path.join(sp, "context.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
                json.dump(gt, open(os.path.join(sp, "gt.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)

                mv_cam = (main_v or {}).get("camera") or {}
                row = {"sample_id": sid, "scenario": scen, "label": label, "label_observable": label_obs,
                       "vehicle_in_view": mv_cam.get("in_view", False) if main_v else "",
                       "vehicle_visible_fraction": mv_cam.get("visible_fraction", "") if main_v else "",
                       "ped_state": sig["state"],
                       "remaining_s": sig["remaining"], "vehicle": veh,
                       "vehicle_zone": main_v["zone"] if main_v else "none",
                       "expected_crossing_time_s": robot["expected_crossing_time_s"],
                       "label_reasons": "; ".join(reasons), "image": os.path.join(sp, "image.jpg"),
                       "dir": os.path.relpath(sp, out_root)}
                rows.append(row)
                log(f"{sid} {sig['state']} {sig['remaining']}s veh={veh} ({row['vehicle_zone']}) -> {label} (observable {label_obs}) {reasons} view={mv_cam.get('visible_fraction')}")
        yaml.safe_dump({"scenario": scen, **sc, "n_samples": len(rows)},
                       open(os.path.join(sdir, "scenario.yaml"), "w", encoding="utf-8"), allow_unicode=True, sort_keys=False)
        contact_sheet(rows, os.path.join(sdir, "contact_sheet.jpg"))
        index_rows += rows

    # 인덱스: 이번에 만든 시나리오 줄만 갈아 끼움 (다른 시나리오 줄은 유지)
    idx_path = os.path.join(out_root, "index.csv")
    done = {r["scenario"] for r in index_rows}
    old = [r for r in csv.DictReader(open(idx_path, encoding="utf-8"))] if os.path.exists(idx_path) else []
    allrows = [r for r in old if r["scenario"] not in done] + [{k: v for k, v in r.items() if k != "image"} for r in index_rows]
    with open(idx_path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=[k for k in index_rows[0] if k != "image"])
        w.writeheader()
        w.writerows(allrows)
    git = subprocess.run(["git", "-C", REPO, "rev-parse", "--short", "HEAD"], capture_output=True, text=True).stdout.strip()
    yaml.safe_dump({"dataset": cfg["dataset"], "built_at": datetime.datetime.now().isoformat(), "git": git,
                    "config": cfg, "camera": s2["infra_camera"], "context_schema_version": vc.SCHEMA_VERSION,
                    "n_samples": len(allrows)},
                   open(os.path.join(out_root, "dataset.yaml"), "w", encoding="utf-8"), allow_unicode=True, sort_keys=False)
    log(f"완료: {len(index_rows)} 샘플 -> {out_root}")
    executor.shutdown()
    spin.join(timeout=5)
    cap.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
