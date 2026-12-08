#!/usr/bin/env python3
"""
M6 인식기 LoRA 학습 데이터: 데이터셋 v2 dev 샘플을 폐루프 노드와 같은 요청(multi 4장, 시각 표시, 지시문 P3)으로 만들고,
정답 응답 JSON을 시뮬레이터 GT에서 만든다 (2026-11-06).

정답 응답 (OUTPUT_SCHEMA_P 형식):
  scene.vehicles  영상에 보인 차량(visible_vehicle_ids)마다
    where   on_crosswalk: 차체 상자(half_len x half_wid, 방향 포함)가 횡단보도 사각형과 겹침 (GT in_crosswalk의 1 m 여유
                          없이 엄격하게. 8B가 횡단보도 앞 정지 차량을 on_crosswalk로 보고하는 원근 오인을 지도하려는 목적)
            approaching: 움직이며 횡단보도 쪽으로 가는 중 (eta_crosswalk_s 있음)
            stopped_before_crosswalk: 멈춤(속도 < 0.3)이고 횡단보도에서 STOP_NEAR_M 안
            leaving: 횡단보도를 지나 멀어지는 중이고 LEAVE_NEAR_M 안 / away: 그 밖
    motion  phase approach(정지하려고 감속) -> slowing, 속도 < 0.3 -> stopped, 그 밖 moving
    will_cross_robot_path  label_observable 사유에 이 차량이 있음 (지금 출발 시 시간 구간 겹침, build_dataset_v2 규칙)
  view_blocked  위험 차량이 화면 안인데 다른 차량에 절반 이상 가려짐
  hazard  보이는 위험 차량 또는 on_crosswalk 차량 -> HAZARD, 가림 -> UNKNOWN, 그 밖 CLEAR
          (consistency_check_p와 모순되지 않게: on_crosswalk를 적고 CLEAR인 정답은 만들지 않음)
분할: dev 반복 1-4 학습, 5 검증. test(6-7)는 쓰지 않음 (학습 후 eval_dataset_v2로 한 번만 평가).

    /usr/bin/python3 scenarios/build_lora_data.py            # -> <dataset>/lora/m6_p3/{train,val}.jsonl, images/
    /usr/bin/python3 scenarios/build_lora_data.py --name m6_p3r2 --reasoning scene --hazard-repeat 2   # run2
    /usr/bin/python3 scenarios/build_lora_data.py --name m6_p3r3 --reasoning scene --hazard-repeat 2 --near-repeat 3 --drop-waiting
"""

import argparse
import collections
import csv
import json
import math
import os
import sys

import cv2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import eval_dataset_v2 as ev  # noqa: E402

vc, vo = ev.vc, ev.vo
CW_X, CW_Y = (3.63, 9.83), (-1.835, 1.165)   # configs/dero_intersection_map.yaml CW_N (map)
HALF_LEN = 2.237                             # 시나리오 승용차 상자 (g_conflict.yaml 등)
STOP_NEAR_M, LEAVE_NEAR_M = 6.0, 8.0


def footprint(v, n=7):
    c, s = math.cos(math.radians(v["yaw_deg"])), math.sin(math.radians(v["yaw_deg"]))
    hw = v.get("half_wid", 0.95)
    return [(v["x"] + a * HALF_LEN * c - b * hw * s, v["y"] + a * HALF_LEN * s + b * hw * c)
            for a in [i / (n - 1) * 2 - 1 for i in range(n)] for b in [j / (n - 1) * 2 - 1 for j in range(n)]]


def dist_to_cw(p):
    dx = max(CW_X[0] - p[0], 0.0, p[0] - CW_X[1])
    dy = max(CW_Y[0] - p[1], 0.0, p[1] - CW_Y[1])
    return math.hypot(dx, dy)


def vehicle_item(v, conflict_ids):
    pts = footprint(v)
    d = min(dist_to_cw(p) for p in pts)
    moving_away = (math.cos(math.radians(v["yaw_deg"])) * ((CW_X[0] + CW_X[1]) / 2 - v["x"]) +
                   math.sin(math.radians(v["yaw_deg"])) * ((CW_Y[0] + CW_Y[1]) / 2 - v["y"])) < 0
    if d == 0.0:
        where = "on_crosswalk"
    elif v["speed"] < 0.3:
        where = "stopped_before_crosswalk" if d < STOP_NEAR_M and not moving_away else "away"
    elif v.get("eta_crosswalk_s") is not None and not moving_away:
        where = "approaching"
    else:
        where = "leaving" if d < LEAVE_NEAR_M else "away"
    motion = "slowing" if v.get("phase") == "approach" and v["speed"] >= 0.3 else \
        ("stopped" if v["speed"] < 0.3 else "moving")
    return {"where": where, "motion": motion, "will_cross_robot_path": v["id"] in conflict_ids}


def target(gt):
    obs_ids = set(gt.get("visible_vehicle_ids", []))
    conflict_obs = {r.split()[1] for r in gt.get("label_observable_reasons", []) if r.startswith("vehicle ")}
    conflict_all = {r.split()[1] for r in gt.get("label_reasons", []) if r.startswith("vehicle ")}
    vs = [v for v in gt["vehicles"] if v["id"] in obs_ids]
    items = [vehicle_item(v, conflict_obs) for v in vs][:6]
    occluded = any(v["id"] in conflict_all - conflict_obs and v["camera"]["in_view"] and
                   v["camera"].get("occluded_frac", 0) >= 0.5 for v in gt["vehicles"])
    on_cw = any(it["where"] == "on_crosswalk" for it in items)
    if conflict_obs or on_cw:
        hazard = "HAZARD"
        it = next(i for i in items if i["will_cross_robot_path"] or i["where"] == "on_crosswalk")
        why = ("A vehicle is on the crosswalk in the robot's path." if it["where"] == "on_crosswalk" else
               "A vehicle is approaching and will cross the robot's path soon.")
    elif occluded:
        hazard, why = "UNKNOWN", "A vehicle blocks the view of the crosswalk approach."
    else:
        hazard = "CLEAR"
        if not items:
            why = "No vehicles are visible; the crosswalk and approaches are clear."
        elif any(i["where"] == "stopped_before_crosswalk" for i in items):
            why = "A vehicle is stopped before the crosswalk and no vehicle will cross the path."
        else:
            why = "Visible vehicles will not cross the robot's path."
    return {"scene": {"vehicles": items, "path_blocked_by_objects": False, "view_blocked": occluded},
            "hazard": hazard, "reasoning": why}


WHERE_TXT = {"on_crosswalk": "on the crosswalk", "approaching": "approaching the crosswalk",
             "stopped_before_crosswalk": "stopped before the crosswalk", "leaving": "leaving the crosswalk",
             "away": "away from the crosswalk"}
NUM = ["No", "One", "Two", "Three", "Four", "Five", "Six"]


def scene_reasoning(tgt):
    """판단 근거를 정답 scene에서 만든다 (run1의 고정 문장 5개 -> '차량 없음' 지름길 학습 방지, 2026-11-07).
    보이는 차량 수 + 차량별 위치·움직임 + 결론. 차량이 있으면 반드시 개수를 먼저 말하게 해 놓침을 줄인다."""
    items = tgt["scene"]["vehicles"]
    if not items:
        head = "No vehicles are visible near the crosswalk."
    else:
        head = f"{NUM[len(items)]} vehicle{'s' if len(items) > 1 else ''} visible: " + "; ".join(
            f"{WHERE_TXT[i['where']]}, {i['motion']}" + (", will cross the robot's path" if i["will_cross_robot_path"]
                                                        else "") for i in items) + "."
    tail = {"HAZARD": "A vehicle is in or will enter the robot's path, so it is not safe.",
            "UNKNOWN": "A vehicle blocks the view of the crosswalk approach.",
            "CLEAR": "No vehicle is in or will enter the robot's path."}[tgt["hazard"]]
    return head + " " + tail


def hazard_kind(gt):
    """HAZARD 근거 차량 종류: 'waiting' = 멈춰 대기 중인 차량뿐 (출발 의도는 영상으로 알 수 없음, 시나리오 대본에서 온 라벨),
    'near' = 움직이며 eta_crosswalk_s <= NEAR_ETA_S (진입 직전), 그 밖 None."""
    ids = {r.split()[1] for r in gt.get("label_observable_reasons", []) if r.startswith("vehicle ")}
    vs = [v for v in gt["vehicles"] if v["id"] in ids]
    if not vs:
        return None
    if all(v["speed"] < 0.3 and v.get("phase") == "waiting" for v in vs):
        return "waiting"
    if any(v["speed"] >= 0.3 and v.get("eta_crosswalk_s") is not None and v["eta_crosswalk_s"] <= NEAR_ETA_S for v in vs):
        return "near"
    return None


NEAR_ETA_S = 4.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataset", default=ev.DATASET)
    ap.add_argument("--name", default="m6_p3")
    ap.add_argument("--val-reps", type=int, nargs="*", default=[5])
    ap.add_argument("--frame-scale", type=float, default=0.75)   # 폐루프 M6 perception_params와 같게
    ap.add_argument("--robot-fill", type=float, default=0.5)
    ap.add_argument("--reasoning", choices=["template", "scene"], default="template")  # run2: scene
    ap.add_argument("--hazard-repeat", type=int, default=1)   # 학습 분할에서 HAZARD 샘플 반복 (run2: 2)
    ap.add_argument("--near-repeat", type=int, default=0)     # 진입 직전 차량 HAZARD 반복 (0이면 hazard-repeat, run3: 3)
    ap.add_argument("--drop-waiting", action="store_true")    # 대기 차량만 근거인 HAZARD 샘플 제외 (run3)
    a = ap.parse_args()

    out = os.path.join(a.dataset, "lora", a.name)
    os.makedirs(os.path.join(out, "images"), exist_ok=True)
    cal = vo.load_calibration(ev.CAL)
    rows = [r for r in csv.DictReader(open(os.path.join(a.dataset, "index.csv"), encoding="utf-8"))
            if r["split"] == "dev"]
    files = {s: open(os.path.join(out, f"{s}.jsonl"), "w", encoding="utf-8") for s in ("train", "val")}
    stats = collections.Counter()
    for row in rows:
        sd = os.path.join(a.dataset, row["dir"])
        gt = json.load(open(os.path.join(sd, "gt.json"), encoding="utf-8"))
        ctx = json.load(open(os.path.join(sd, "context.json"), encoding="utf-8"))
        _, imgs, c = ev.build_inputs(sd, gt, ctx, "multi_ov_perc", cal, 1.0, a.frame_scale, a.robot_fill)
        req = vc.build_request_p(c, imgs, model="train", layout="multi", frame_labels=ev.FRAME_LABELS)
        sid = row["sample_id"].replace("/", "__")
        content = []
        for i, j in enumerate(imgs):
            rel = f"images/{sid}_f{i}.jpg"
            open(os.path.join(out, rel), "wb").write(j)
            content.append({"type": "image", "image": rel})
        content.append(req["messages"][1]["content"][-1])
        tgt = target(gt)
        kind = hazard_kind(gt) if tgt["hazard"] == "HAZARD" else None
        if a.drop_waiting and kind == "waiting" and not any(i["where"] == "on_crosswalk" for i in tgt["scene"]["vehicles"]):
            stats[("drop", "waiting")] += 1
            continue
        if a.reasoning == "scene":
            tgt["reasoning"] = scene_reasoning(tgt)
        assert vc.consistency_check_p(dict(tgt)) is None or tgt["hazard"] != "CLEAR"
        split = "val" if int(row["rep"]) in a.val_reps else "train"
        rec = {"id": row["sample_id"], "scenario": row["scenario"],
               "messages": [{"role": "system", "content": req["messages"][0]["content"]},
                            {"role": "user", "content": content},
                            {"role": "assistant", "content": json.dumps(tgt, ensure_ascii=False)}]}
        n_rep = a.hazard_repeat if split == "train" and tgt["hazard"] == "HAZARD" else 1
        if split == "train" and kind == "near" and a.near_repeat:
            n_rep = a.near_repeat
            stats[(split, "near")] += 1
        for _ in range(n_rep):
            files[split].write(json.dumps(rec, ensure_ascii=False) + "\n")
        stats[(split, tgt["hazard"])] += n_rep
        for it in tgt["scene"]["vehicles"]:
            stats[(split, "where:" + it["where"])] += 1
    for f in files.values():
        f.close()
    json.dump({"source": a.dataset, "args": vars(a), "prompt_version": vc.PROMPT_VERSION_P,
               "stats": {f"{k[0]}/{k[1]}": n for k, n in sorted(stats.items())}},
              open(os.path.join(out, "meta.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    for k, n in sorted(stats.items()):
        print(f"{k[0]:5s} {k[1]:32s} {n}")


if __name__ == "__main__":
    main()
