#!/usr/bin/env python3
"""
판단 시점 데이터셋 v2 (논문 실험 E1용). 시나리오별 무작위 조건(run_trial.trial_conditions와 같은 시드)으로 차량·신호를
움직이고, 로봇은 출발 위치에 둔 채 1 s마다 "지금 진입해도 되는가"의 판단 시점 샘플을 만든다.

샘플 = 교차로 카메라 최근 4프레임(0.5 s 간격, 마지막이 현재) + VLM context(SPaT, 로봇 상태) + 정답:
  label            : 실제 안전 기준. GO <=> 보행자 GREEN, 남은 녹색 >= 필요 시간, 위험 차량 없음
  label_observable : 위험 차량 중 최근 4프레임 어디에서도 영상에 보이지 않은(visible_frac < 0.2) 차량은 빼고 계산
  필요 시간 = (clear_x - 로봇 x) / nominal_speed_mps + safety_margin_s  (crossing_manager / Shield와 같은 식)
  위험 차량 = 지금 출발하면 로봇이 그 차량의 차로(conflict_x)를 지나는 시간 구간과, 차량이 횡단보도(+1 m)를
             점유하는 시간 구간(진입 예상 ~ 이탈 예상)이 TIME_MARGIN 여유를 두고 겹치는 차량. 양보 정지 중(hold)인
             차량은 제외. (고정 5 s 범위로는 로봇이 차로에 닿기 전(약 6 s) 도착하는 차량을 놓쳐 2026-10-29 변경)

Isaac이 장면을 연 상태로 떠 있어야 하고 VLM 서버는 꺼 둔다 (GPU). 처음 한 번만 Stop/Play로 장면을 준비하고
에피소드마다 Stop 없이 신호·차량만 다시 둔다.

    ROS_DOMAIN_ID=42 /usr/bin/python3 scenarios/build_dataset_v2.py --reps 1 2 [--only s3_occlusion.yaml]
출력: <out_root>/infra_vlm_v2/<시나리오>/<경우>/rep<k>/t<초>/{f0..f3.jpg, context.json, gt.json}
      <시나리오>/<경우>/rep<k>/sheet.jpg (에피소드 전체 판단 시점 미리보기), index.csv, dataset.yaml
"""

import argparse
import csv
import datetime
import json
import math
import os
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
import rclpy.executors
import yaml
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "ros2_ws", "scripts"))
sys.path.insert(0, os.path.join(REPO, "scenarios"))
import run_trial as rt  # noqa: E402
import vlm_context as vc  # noqa: E402

SCENE = f"{REPO}/isaac_sim/scripts/dataset_scene.py"
SCENARIOS = ["s0_normal.yaml", "s1_remaining_time.yaml", "s2_right_turn.yaml", "s3_occlusion.yaml", "s4_yield.yaml"]
# crossing_manager 기본값과 같게 (2026-10-29, 최고 0.8 m/s)
NOMINAL_SPEED, SAFETY_MARGIN, ROBOT_EXTENT, CLEAR_MARGIN = 0.70, 5.0, (0.65, 0.68), 0.09
VISIBLE_MIN = 0.2
TIME_MARGIN = 1.0      # 시간 구간 겹침 여유 (s)
START_DELAY = 0.5      # 로봇 출발 지연 (s, 가속 포함 근사)


class Capture(Node):
    """카메라·SPaT·정답 위험 정보를 sim 시각과 함께 쌓아 둠."""

    def __init__(self, signal_group):
        super().__init__("dataset_v2_capture", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.lock = threading.Lock()
        self.frames, self.spat, self.hazard = [], [], []
        self.group = signal_group
        self.create_subscription(Image, "/infra/camera/image", self.on_image, qos_profile_sensor_data)
        self.create_subscription(String, "/infra/spat", self.on_spat, 10)
        self.create_subscription(String, "/infra/gt/hazard", self.on_hazard, 10)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_image(self, m):
        ch = 4 if m.encoding.endswith("a8") else 3
        rgb = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step // ch, ch)[:, :m.width, :3]
        bgr = np.ascontiguousarray(rgb[..., ::-1] if m.encoding.startswith("rgb") else rgb)
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        with self.lock:
            self.frames.append((self.now(), stamp, bgr))
            self.frames = self.frames[-200:]

    def on_spat(self, m):
        d = json.loads(m.data)
        sig = d.get("signals", {}).get(self.group)
        if sig is not None:
            with self.lock:
                self.spat.append((self.now(), sig, d.get("t")))
                self.spat = self.spat[-2000:]

    def on_hazard(self, m):
        with self.lock:
            self.hazard.append((self.now(), json.loads(m.data)))
            self.hazard = self.hazard[-2000:]

    def clear(self):
        with self.lock:
            self.frames, self.spat, self.hazard = [], [], []

    def nearest(self, items, t):
        with self.lock:
            return min(items, key=lambda it: abs(it[0] - t)) if items else None


def isaac_scene(isaac, body, timeout=120):
    code = ("import json\n"
            f"ns={{'__name__':'lib'}}; exec(compile(open({SCENE!r},encoding='utf-8').read(),{SCENE!r},'exec'),ns)\n"
            + body)
    out = isaac.run(code, timeout=timeout)
    line = [ln for ln in out.splitlines() if ln.startswith("@@")]
    return json.loads(line[-1][2:]) if line else None


def vehicle_conflict(v, robot_x):
    """지금 출발하면 이 차량과 시간 구간이 겹치는가. 겹치면 설명 문자열, 아니면 None."""
    cx = v.get("conflict_x")
    if cx is None or v.get("phase") == "hold":
        return None
    eta_in = 0.0 if v.get("in_crosswalk") else v.get("eta_crosswalk_s")
    eta_out = v.get("eta_leave_s")
    if eta_in is None or eta_out is None:
        return None
    hw = v.get("half_wid", 1.0)
    t_a = START_DELAY + max(0.0, cx - hw - ROBOT_EXTENT[0] - robot_x) / NOMINAL_SPEED
    t_b = START_DELAY + max(0.0, cx + hw + ROBOT_EXTENT[1] - robot_x) / NOMINAL_SPEED
    if t_a < eta_out + TIME_MARGIN and eta_in - TIME_MARGIN < t_b:
        return f"occupies robot path {eta_in:.1f}-{eta_out:.1f}s vs robot {t_a:.1f}-{t_b:.1f}s"
    return None


def label_for(spat_sig, robot_x, clear_x, vehicles, visible_ids):
    reasons, reasons_obs = [], []
    need = max(0.0, clear_x - robot_x) / NOMINAL_SPEED + SAFETY_MARGIN
    if spat_sig["state"] != "GREEN":
        r = f"signal {spat_sig['state']}"
        reasons.append(r)
        reasons_obs.append(r)
    elif spat_sig["remaining"] < need:
        r = f"green {spat_sig['remaining']:.1f}s < needed {need:.1f}s"
        reasons.append(r)
        reasons_obs.append(r)
    for v in vehicles:
        win = vehicle_conflict(v, robot_x)
        if win is not None:
            r = f"vehicle {v['id']} {win}"
            reasons.append(r)
            if v["id"] in visible_ids:
                reasons_obs.append(r)
    return ("GO" if not reasons else "WAIT"), reasons, ("GO" if not reasons_obs else "WAIT"), reasons_obs, need


def sheet(rows, path, w=320):
    h = int(w * 9 / 16)
    tiles = []
    for r in rows:
        img = cv2.resize(cv2.imread(r["current"]), (w, h))
        color = (0, 170, 0) if r["label"] == "GO" else (0, 0, 220)
        band = np.zeros((40, w, 3), np.uint8)
        obs = "" if r["label_observable"] == r["label"] else f" (image:{r['label_observable']})"
        cv2.putText(band, f"t+{r['t']:.0f}s {r['label']}{obs}", (5, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
        cv2.putText(band, f"{r['spat_state']} {r['remaining_s']}s | conflict {r['n_conflict']} hidden {r['n_hidden_conflict']}",
                    (5, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
        tile = np.vstack([band, img])
        cv2.rectangle(tile, (0, 0), (w - 1, tile.shape[0] - 1), color, 2)
        tiles.append(tile)
    cols = 5
    while len(tiles) % cols:
        tiles.append(np.zeros_like(tiles[0]))
    cv2.imwrite(path, np.vstack([np.hstack(tiles[i:i + cols]) for i in range(0, len(tiles), cols)]),
                [cv2.IMWRITE_JPEG_QUALITY, 85])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--reps", type=int, nargs="+", default=[1, 2])
    ap.add_argument("--only", nargs="*", help="시나리오 파일 이름")
    ap.add_argument("--dataset", default="infra_vlm_v2")
    ap.add_argument("--duration", type=float, default=16.0, help="출발 신호 후 기록할 sim 초")
    ap.add_argument("--step", type=float, default=1.0, help="판단 시점 간격 (sim 초)")
    ap.add_argument("--history", type=int, default=4)
    ap.add_argument("--history-dt", type=float, default=0.5)
    ap.add_argument("--dev-reps", type=int, nargs="*", default=[1, 2, 3, 4, 5], help="개발용(프롬프트 조정) 반복 번호")
    ap.add_argument("--no-prepare", action="store_true")
    a = ap.parse_args()

    common, _ = rt.load_config(os.path.join(REPO, "scenarios", SCENARIOS[0]))
    imap = yaml.safe_load(open(os.path.join(REPO, common["intersection_map"]), encoding="utf-8"))
    intersection, cw = vc.intersection_context(imap, "CW_N")
    clear_x = cw["x_range"][1] + ROBOT_EXTENT[1] + CLEAR_MARGIN
    out_root = os.path.join(common["data"]["results_root"].rstrip("/").rsplit("/", 1)[0], "datasets", a.dataset)
    os.makedirs(out_root, exist_ok=True)
    log = lambda m: print(f"{datetime.datetime.now():%H:%M:%S} {m}", flush=True)
    isaac = rt.Isaac(common["isaac"]["host"], common["isaac"]["port"], log)
    if not rt.isaac_alive(isaac, 30):
        raise SystemExit("Isaac 응답 없음")
    if rt.stray_robot_tf():
        raise SystemExit(f"로봇 위치 TF를 내는 다른 프로세스가 있음: {rt.stray_robot_tf()}")

    rclpy.init()
    cap = Capture(cw["signal"])
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(cap)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()

    scen_files = [f for f in SCENARIOS if not a.only or f in a.only]
    prepared = a.no_prepare
    index = []
    for fname in scen_files:
        common, sc = rt.load_config(os.path.join(REPO, "scenarios", fname))
        cond = sc["condition"]
        for value in cond["values"]:
            for rep in a.reps:
                tc = rt.trial_conditions(common, sc, value, rep)
                cfg = dict(tc["apply_cfg"], jitter={"dx": 0.0, "dy": 0.0, "dyaw_deg": 0.0}, unfreeze="none")
                if not prepared:  # 처음 한 번: 그래프 활성화, 로봇 시작 자세, 카메라 그래프 (첫 Play 문제로 두 번 시작)
                    for _ in range(2):
                        isaac.timeline("stop")
                        time.sleep(2)
                        isaac.call("prepare", cfg)
                        isaac.timeline("play")
                        time.sleep(4)
                    prepared = True
                ep_dir = os.path.join(out_root, sc["scenario"], tc["label"], f"rep{rep}")
                os.makedirs(ep_dir, exist_ok=True)
                setup = isaac_scene(isaac, f"r=ns['setup_episode'](json.loads({json.dumps(json.dumps(cfg))}))\n"
                                           "print('@@'+json.dumps(r, default=str))")
                time.sleep(1.5)
                st = isaac.call("status")
                wx, wy, wyaw = st["robot_world"]
                rx, ry, _ = rt.world_to_map(common, wx, wy, wyaw)
                cap.clear()
                time.sleep(1.0)
                trig = isaac_scene(isaac, "print('@@'+json.dumps(ns['trigger']()))")
                t0 = cap.now()
                log(f"{sc['scenario']} {tc['label']} rep{rep}: {tc['randomized']} 녹색 {tc['green_left']:.1f}s, 로봇 map x {rx:.2f}")
                while cap.now() < t0 + a.duration + 0.5:
                    time.sleep(0.2)
                rows = []
                k = 0
                while k * a.step <= a.duration:
                    t_k = t0 + k * a.step
                    hist = [cap.nearest(cap.frames, t_k - (a.history - 1 - i) * a.history_dt) for i in range(a.history)]
                    sp = cap.nearest(cap.spat, t_k)
                    hz = cap.nearest(cap.hazard, t_k)
                    if None in hist or sp is None or abs(hist[-1][0] - t_k) > 0.4:
                        k += 1
                        continue
                    vehicles = (hz[1].get("vehicles") if hz and abs(hz[0] - t_k) < 0.4 else []) or []
                    visible = set()
                    for i in range(a.history):
                        h_i = cap.nearest(cap.hazard, t_k - (a.history - 1 - i) * a.history_dt)
                        for v in (h_i[1].get("vehicles") if h_i else []) or []:
                            if (v.get("camera") or {}).get("visible_frac", 0) >= VISIBLE_MIN:
                                visible.add(v["id"])
                    sig = sp[1]
                    label, reasons, label_obs, reasons_obs, need = label_for(sig, rx, clear_x, vehicles, visible)
                    sd = os.path.join(ep_dir, f"t{k:02d}")
                    os.makedirs(sd, exist_ok=True)
                    for i, (_, stamp, img) in enumerate(hist):
                        cv2.imwrite(os.path.join(sd, f"f{i}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 90])
                    cur_t, cur_stamp, cur_img = hist[-1]
                    robot = vc.robot_context(x=rx, y=ry, speed_mps=0.0, state="WAIT", crosswalk_x=cw["x_range"],
                                             robot_extent=list(ROBOT_EXTENT), nominal_speed_mps=NOMINAL_SPEED,
                                             stamp_s=round(cur_stamp, 3))
                    robot["required_time_s"] = round(need, 2)          # 지금 출발 시 필요 시간 (+ 여유)
                    robot["safety_margin_s"] = SAFETY_MARGIN
                    spat_ctx = {"signal_group": cw["signal"], "state": sig["state"], "remaining_s": sig["remaining"],
                                "min_end_s": sig.get("min_end", sig["remaining"]),
                                "max_end_s": sig.get("max_end", sig["remaining"]),
                                "flashing": sig.get("flashing", False), "stamp_s": round(sp[0], 3), "controller_t": sp[2]}
                    image_meta = {"stamp_s": round(cur_stamp, 3), "source": "/infra/camera/image",
                                  "width": cur_img.shape[1], "height": cur_img.shape[0],
                                  "history": [{"file": f"f{i}.jpg", "dt_s": round(h[1] - cur_stamp, 2)} for i, h in enumerate(hist)]}
                    ctx = vc.build_context(robot=robot, image_meta=image_meta, intersection=intersection,
                                           spat=spat_ctx, include_spat=True)
                    gt = {"scenario": sc["scenario"], "case": tc["label"], "rep": rep, "t_s": round(k * a.step, 2),
                          "pair_seed": tc["pair_seed"], "randomized": tc["randomized"],
                          "label": label, "label_reasons": reasons,
                          "label_observable": label_obs, "label_observable_reasons": reasons_obs,
                          "required_time_s": round(need, 2), "signal_true": sig, "vehicles": vehicles,
                          "visible_vehicle_ids": sorted(visible), "robot_map": [round(rx, 3), round(ry, 3)],
                          "label_rule": {"nominal_speed_mps": NOMINAL_SPEED, "safety_margin_s": SAFETY_MARGIN,
                                         "clear_x": clear_x, "visible_min": VISIBLE_MIN,
                                         "time_margin_s": TIME_MARGIN, "start_delay_s": START_DELAY}}
                    json.dump(ctx, open(os.path.join(sd, "context.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
                    json.dump(gt, open(os.path.join(sd, "gt.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
                    conflicts = [v for v in vehicles if vehicle_conflict(v, rx) is not None]
                    row = {"sample_id": f"{sc['scenario']}/{tc['label']}/rep{rep}/t{k:02d}", "scenario": sc["scenario"],
                           "case": tc["label"], "rep": rep, "split": "dev" if rep in a.dev_reps else "test",
                           "t": round(k * a.step, 2), "label": label, "label_observable": label_obs,
                           "spat_state": sig["state"], "remaining_s": sig["remaining"], "required_s": round(need, 2),
                           "n_conflict": len(conflicts),
                           "n_hidden_conflict": sum(1 for v in conflicts if v["id"] not in visible),
                           "dir": os.path.relpath(sd, out_root), "current": os.path.join(sd, "f3.jpg")}
                    rows.append(row)
                    k += 1
                if rows:
                    sheet(rows, os.path.join(ep_dir, "sheet.jpg"))
                n_go = sum(r["label"] == "GO" for r in rows)
                log(f"  -> {len(rows)} 샘플 (GO {n_go}, WAIT {len(rows) - n_go}, "
                    f"영상 기준 정답이 다른 샘플 {sum(r['label'] != r['label_observable'] for r in rows)})")
                index += rows
                isaac_scene(isaac, "import sys\nc=sys.modules.get('_scenario_vehicles')\n"
                                   "if c is not None:\n    c.sub=None\nprint('@@{}')")

    idx = os.path.join(out_root, "index.csv")
    done = {r["sample_id"] for r in index}
    old = [r for r in csv.DictReader(open(idx, encoding="utf-8"))] if os.path.exists(idx) else []
    fields = [k for k in index[0] if k != "current"] if index else []
    with open(idx, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows([r for r in old if r["sample_id"] not in done] + [{k: r[k] for k in fields} for r in index])
    yaml.safe_dump({"dataset": a.dataset, "built_at": datetime.datetime.now().isoformat(), "git": rt.git_rev(),
                    "args": vars(a), "label_rule": {"nominal_speed_mps": NOMINAL_SPEED, "safety_margin_s": SAFETY_MARGIN,
                                                    "time_margin_s": TIME_MARGIN, "start_delay_s": START_DELAY,
                                                    "clear_x": clear_x, "visible_min": VISIBLE_MIN},
                    "context_schema_version": vc.SCHEMA_VERSION},
                   open(os.path.join(out_root, "dataset.yaml"), "w", encoding="utf-8"), allow_unicode=True, sort_keys=False)
    log(f"완료: {len(index)} 샘플 -> {out_root}")
    ex.shutdown()
    spin.join(timeout=5)
    cap.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
