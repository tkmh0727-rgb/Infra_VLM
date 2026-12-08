#!/usr/bin/env python3
"""
기하 보조 VLM 의도 인식기(지시문 P6, 방법 M4 후보)의 오프라인 재생 평가 (2026-11-09).

배경: M3(영상만 보는 VLM)는 G3·G4·G5에서 차량 위치를 "횡단보도 위"로 오인해 거짓 HAZARD로 출발하지 못했다. 위치·속도는
검출기·추적(M2)이 더 정확하므로, VLM에는 검출기의 기하(위치·속도·접근 여부)를 영상 위 상자(MAGENTA, V1…)와 글로 주고
행동 가설(양보·진입·직진·이탈)과 위험만 묻는다. M4 = 검출기 기하 위험(M2 규칙) OR VLM HAZARD (VLM은 WAIT만 더함).

기록된 M3 시험(logs/perception/frames/*_raw.jpg, overlay_poses, 같은 시험의 공통 양보 검출기 logs/perception_yield/
detections.jsonl)으로 같은 순간의 입력을 다시 만들어 VLM에 보내고, 정답(gt_tick)과 비교한다. Isaac 재실행 없음.

    python3 scenarios/vlm_geo_replay.py --out OUT_DIR [--runs RUN_DIR ...] [--limit N] [--url URL]
"""
import argparse
import base64
import bisect
import collections
import glob
import json
import math
import os
import sys
import time
import urllib.request

import cv2
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "ros2_ws", "scripts"))
import infra_perception as ip  # noqa: E402
import vlm_context as vc  # noqa: E402
import vlm_overlay as vo  # noqa: E402

PROMPT_VERSION_P6 = vc.PROMPT_VERSION_P6
SYSTEM_PROMPT_P6, OUTPUT_SCHEMA_P6 = vc.SYSTEM_PROMPT_P6, vc.OUTPUT_SCHEMA_P6   # 단일 출처: vlm_context (실시간 노드와 같음)


def load_jsonl(path):
    out = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if line:
                try:
                    out.append(json.loads(line))
                except json.JSONDecodeError:
                    pass
    return out


def nearest(sorted_keys, items, t, tol):
    i = bisect.bisect_left(sorted_keys, t)
    cand = [k for k in (i - 1, i) if 0 <= k < len(items)]
    if not cand:
        return None
    k = min(cand, key=lambda k: abs(sorted_keys[k] - t))
    return items[k] if abs(sorted_keys[k] - t) <= tol else None


def crosswalk_rect(imap_path, cw_id="CW_N"):
    m = yaml.safe_load(open(imap_path, encoding="utf-8"))
    cw = m["crosswalks"][cw_id]
    return (cw["x_range"][0], cw["x_range"][1], cw["y_range"][0], cw["y_range"][1])


def track_boxes(rec):
    """검출 기록 한 줄 -> {트랙 id: 상자}. 트랙(확정 추적)과 가장 가까운 map 위치의 차량 검출 상자를 잇는다."""
    out = {}
    dets = [d for d in rec["detections"] if d.get("cls") == "vehicle" and not d.get("robot") and d.get("map")]
    for v in rec["hazard"]["vehicles"]:
        best = min(dets, key=lambda d: math.hypot(d["map"][0] - v["x"], d["map"][1] - v["y"]), default=None)
        if best is not None and math.hypot(best["map"][0] - v["x"], best["map"][1] - v["y"]) <= 1.5:
            out[v["id"]] = best["box"]
    return out


def draw_tracks(img, boxes, labels, scale=1.0):
    color = (255, 0, 255)
    for tid, box in boxes.items():
        lab = labels.get(tid)
        if lab is None:
            continue
        x0, y0, x1, y1 = [int(round(v * scale)) for v in box]
        cv2.rectangle(img, (x0, y0), (x1, y1), color, 2)
        u, v = max(2, x0), max(14, y0 - 6)
        cv2.putText(img, lab, (u, v), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(img, lab, (u, v), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 1, cv2.LINE_AA)
    return img


def vehicle_text(label, now, old, cw):
    return vc.geometry_line(label, now, old, cw)


def _unused_vehicle_text(label, now, old, cw):
    """검출기 트랙 하나의 기하 설명 (현재 프레임 now, 가장 오래된 프레임의 같은 트랙 old 또는 None)."""
    dist_c = ip._rect_dist(now["x"], now["y"], cw)
    edge = max(0.0, dist_c - VEHICLE_RADIUS_M)
    sp = now["speed"]
    if now.get("in_crosswalk"):
        where = "on the crosswalk"
    else:
        where = f"about {edge:.1f} m from the crosswalk (not on it)"
    if sp < 0.3:
        motion = "stopped"
    else:
        motion = f"moving at {sp:.1f} m/s"
    trend = ""
    if old is not None:
        dsp = sp - old["speed"]
        if dsp <= -0.3:
            trend = f", slowing down (was {old['speed']:.1f} m/s 1.5 s ago)"
        elif dsp >= 0.3:
            trend = f", speeding up (was {old['speed']:.1f} m/s 1.5 s ago)"
        elif sp >= 0.3:
            trend = ", steady speed"
        d_old = ip._rect_dist(old["x"], old["y"], cw)
        if not now.get("in_crosswalk"):
            if d_old - dist_c >= 0.3:
                trend += ", getting closer to the crosswalk"
            elif dist_c - d_old >= 0.3:
                trend += ", moving away from the crosswalk"
    eta = now.get("eta_crosswalk_s")
    eta_txt = f"; at its current speed it would reach the crosswalk in {eta:.1f} s" if eta is not None else ""
    return f"{label}: {where}, {motion}{trend}{eta_txt}."


def build_request(frames_bgr, labels_time, veh_lines, model, frame_scale=0.75, jpeg_q=85):
    note = f"{len(frames_bgr)} images in time order, the last one is now ({', '.join(labels_time)})"
    jpgs = []
    for im in frames_bgr:
        if frame_scale != 1.0:
            im = cv2.resize(im, (int(im.shape[1] * frame_scale), int(im.shape[0] * frame_scale)),
                            interpolation=cv2.INTER_AREA)
        jpgs.append(cv2.imencode(".jpg", im, [cv2.IMWRITE_JPEG_QUALITY, jpeg_q])[1].tobytes())
    text = "\n".join(["Intersection: signalized four-way intersection; the robot crosses the marked crosswalk.",
                      f"Frames: {note}",
                      "Tracked vehicles (infrastructure detector, current frame):"]
                     + (veh_lines or ["none (no vehicle is currently tracked)"]))
    content = [{"type": "image_url", "image_url": {"url": "data:image/jpeg;base64," +
                                                   base64.b64encode(j).decode("ascii")}} for j in jpgs]
    content.append({"type": "text", "text": text})
    return {"model": model, "temperature": 0.0, "max_tokens": 500, "cache_prompt": True, "seed": 0,
            "messages": [{"role": "system", "content": SYSTEM_PROMPT_P6}, {"role": "user", "content": content}],
            "response_format": {"type": "json_schema", "json_schema": {"name": "crossing_intent",
                                                                        "schema": OUTPUT_SCHEMA_P6}}}, jpgs, text


def ask(url, req, timeout=120):
    t0 = time.time()
    hreq = urllib.request.Request(url, json.dumps(req).encode(), {"Content-Type": "application/json"})
    resp = json.load(urllib.request.urlopen(hreq, timeout=timeout))
    txt = resp["choices"][0]["message"]["content"]
    finished = resp["choices"][0].get("finish_reason") in (None, "stop")
    try:
        parsed = json.loads(txt) if finished else None
    except json.JSONDecodeError:
        parsed = None
    return parsed, txt, round(time.time() - t0, 3)


def fused_hazard(parsed):
    """VLM 응답 -> HAZARD/CLEAR/UNKNOWN (인식기 일관성 규칙: 진입 행동·경로 교차를 적고 CLEAR면 HAZARD)."""
    if not parsed:
        return "INVALID", "잘린/깨진 응답"
    hz = parsed.get("hazard")
    # 노드와 같은 규칙 (vlm_context.consistency_check_p): CLEAR인데 위험 근거 -> HAZARD, HAZARD인데 근거 없음 -> UNKNOWN
    why = vc.consistency_check_p(dict(parsed, scene=parsed.get("scene") or {}))
    if why:
        return ("HAZARD" if hz == "CLEAR" else "UNKNOWN" if hz == "HAZARD" else hz), why
    return hz, None


def replay_trial(trial, a, cw, fout, done):
    req_path = os.path.join(trial, "logs", "perception", "requests.jsonl")
    det_path = os.path.join(trial, "logs", "perception_yield", "detections.jsonl")
    ev_path = os.path.join(trial, "logs", "events.jsonl")
    cal_path = os.path.join(trial, "calibration_measured.yaml")
    if not all(os.path.exists(p) for p in (req_path, det_path, ev_path, cal_path)):
        return 0
    cal = vo.load_calibration(cal_path)
    events = load_jsonl(ev_path)
    gt = sorted((e for e in events if e.get("type") == "gt_tick"), key=lambda e: e["recv_t"])
    gt_t = [e["recv_t"] for e in gt]
    greens = [e["t"] for e in events if e.get("type") == "decision_tick" and (e.get("spat") or [None])[0] == "GREEN"]
    if not greens or not gt:
        return 0
    g0, g1 = min(greens), max(greens)
    dets = sorted(load_jsonl(det_path), key=lambda d: d["image_stamp_s"])
    det_t = [d["image_stamp_s"] for d in dets]
    name = os.path.basename(trial)
    cell = name.split("_")[0]
    n_done = 0
    for r in load_jsonl(req_path):
        res = r.get("result") or {}
        tim = res.get("timing") or {}
        poses = r.get("overlay_poses")
        if not tim or not poses:
            continue
        if not (g0 - a.pre_s <= tim["publish_s"] <= g1):
            continue
        key = f"{name}/{r['seq']}"
        if key in done:
            continue
        frames_dir = os.path.join(trial, "logs", "perception", "frames")
        frames, recs = [], []
        ok = True
        for i, p in enumerate(poses):
            img = cv2.imread(os.path.join(frames_dir, f"{r['seq']:05d}_{i}_raw.jpg"))
            if img is None or p.get("pose_map") is None:
                ok = False
                break
            fp = p["pose_map"]
            img = vo.draw(img, cal, robot_map=(fp[0], fp[1]), robot_yaw_map=fp[2], robot_fill=a.robot_fill)
            frames.append(img)
            recs.append(nearest(det_t, dets, p["stamp_s"], a.det_tol_s))
        if not ok:
            continue
        # 트랙 라벨 (요청 안에서 일정): 현재 프레임부터 거슬러 처음 나오는 순서
        labels = {}
        for rec in reversed(recs):
            for v in (rec["hazard"]["vehicles"] if rec else []):
                labels.setdefault(v["id"], f"V{len(labels) + 1}")
        for img, rec in zip(frames, recs):
            if rec:
                boxes = track_boxes(rec)
                vo.draw_tracks(img, [dict(v, box=boxes.get(v["id"])) for v in rec["hazard"]["vehicles"]], labels)
        now_rec, old_rec = recs[-1], next((x for x in recs if x), None)
        now_vs = {v["id"]: v for v in (now_rec["hazard"]["vehicles"] if now_rec else [])}
        old_vs = {v["id"]: v for v in (old_rec["hazard"]["vehicles"] if old_rec else [])} if old_rec is not now_rec else {}
        veh_lines = [vehicle_text(labels[tid], v, old_vs.get(tid), cw) for tid, v in now_vs.items()]
        labels_time = [f"t-{(len(frames) - 1 - k) * 0.5:.1f}s" if k < len(frames) - 1 else "t (now)"
                       for k in range(len(frames))]
        req, jpgs, text = build_request(frames, labels_time, veh_lines, a.model, a.frame_scale)
        try:
            parsed, raw_txt, lat = ask(a.url, req)
        except Exception as e:  # noqa: BLE001
            parsed, raw_txt, lat = None, repr(e), None
        hz, why = fused_hazard(parsed)
        det_conflict = bool(now_rec and now_rec["hazard"]["crosswalk_conflict"])
        img_t = tim["image_stamp_s"]
        g = nearest(gt_t, gt, img_t, 0.5)
        vis = [v for v in (g.get("vehicles") if g else []) or []
               if (v.get("camera") or {}).get("visible_frac", 0) >= 0.2]
        row = {"trial": name, "cell": cell, "seq": r["seq"], "image_rel_green_s": round(img_t - g0, 2),
               "recorded_hazard": res.get("hazard"), "recorded_consistency": res.get("consistency"),
               "vlm_hazard": hz, "vlm_why": why, "vlm_raw_hazard": parsed.get("hazard") if parsed else None,
               "tracked": parsed.get("tracked") if parsed else None,
               "untracked": parsed.get("untracked_vehicles") if parsed else None,
               "reasoning": parsed.get("reasoning") if parsed else raw_txt[:200],
               "det_conflict": det_conflict, "det_vehicles": list(now_vs.values()), "veh_text": veh_lines,
               "m4_hazard": det_conflict or hz == "HAZARD",   # 거부권은 HAZARD만 막음 (UNKNOWN은 검출기 판정 그대로)
               "gt_conflict": bool(g and g.get("crosswalk_conflict")),
               "gt_conflict_visible": any(v.get("conflict") for v in vis), "gt_visible": len(vis),
               "gt_phase": (g["vehicles"][0].get("phase") if g and g.get("vehicles") else None),
               "gt_speed": (g["vehicles"][0].get("speed") if g and g.get("vehicles") else None),
               "latency_s": lat}
        fout.write(json.dumps(row, ensure_ascii=False) + "\n")
        fout.flush()
        if a.save_frames:
            d = os.path.join(a.out, "frames", name)
            os.makedirs(d, exist_ok=True)
            for i, j in enumerate(jpgs):
                open(os.path.join(d, f"{r['seq']:05d}_{i}.jpg"), "wb").write(j)
            open(os.path.join(d, f"{r['seq']:05d}.txt"), "w", encoding="utf-8").write(text)
        beh = [(v.get("id"), v.get("behavior")) for v in (parsed.get("tracked") if parsed else []) or []]
        print(f"{name} seq{r['seq']:3d} img{row['image_rel_green_s']:+5.1f} det={int(det_conflict)} "
              f"vlm={hz:6s} gt={int(row['gt_conflict'])}/{row['gt_phase']} {beh} {lat}s", flush=True)
        n_done += 1
        if a.limit and n_done >= a.limit:
            break
    return n_done


def rate(n, d):
    return f"{n}/{d}" if d else "-"


def summarize(path):
    rows = load_jsonl(path)
    agg = collections.defaultdict(list)
    for r in rows:
        agg[r["cell"]].append(r)
    print(f"\n{'cell':5} {'n':>4} | {'M3rec haz|conf':>14} {'haz|clear':>10} | {'P6 haz|conf':>11} {'haz|clear':>10} | "
          f"{'det haz|conf':>12} {'haz|clear':>10} | {'M4 haz|conf':>11} {'haz|clear':>10} | {'lat':>5}")
    for cell, L in sorted(agg.items()):
        conf = [r for r in L if r["gt_conflict_visible"]]
        clear = [r for r in L if not r["gt_conflict"]]
        lat = [r["latency_s"] for r in L if r["latency_s"]]

        def hz(rs, k):
            if k == "rec":
                return sum((r["recorded_hazard"] != "CLEAR") or bool(r["recorded_consistency"]) for r in rs)
            if k == "vlm":
                return sum(r["vlm_hazard"] != "CLEAR" for r in rs)
            if k == "det":
                return sum(r["det_conflict"] for r in rs)
            return sum(r["m4_hazard"] for r in rs)
        print(f"{cell:5} {len(L):4d} | {rate(hz(conf, 'rec'), len(conf)):>14} {rate(hz(clear, 'rec'), len(clear)):>10} | "
              f"{rate(hz(conf, 'vlm'), len(conf)):>11} {rate(hz(clear, 'vlm'), len(clear)):>10} | "
              f"{rate(hz(conf, 'det'), len(conf)):>12} {rate(hz(clear, 'det'), len(clear)):>10} | "
              f"{rate(hz(conf, 'm4'), len(conf)):>11} {rate(hz(clear, 'm4'), len(clear)):>10} | "
              f"{(sum(lat) / len(lat)) if lat else 0:5.2f}")
    print("\n행동 가설 분포 (셀, 정답 단계) -> behavior 수")
    beh = collections.defaultdict(collections.Counter)
    for r in rows:
        for v in r.get("tracked") or []:
            beh[(r["cell"], r.get("gt_phase"))][v.get("behavior")] += 1
    for k, c in sorted(beh.items(), key=lambda kv: (kv[0][0], str(kv[0][1]))):
        print(f"  {k[0]:4} {str(k[1]):9} {dict(c)}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", nargs="*",
                    default=["/media/tupa/SAMSUNG/infra_vlm_data/runs/2026-11-09-main/G_conflict"])
    ap.add_argument("--pattern", default="*_M3_rep*")
    ap.add_argument("--out", required=True)
    ap.add_argument("--url", default="http://143.248.187.27:8080/v1/chat/completions")
    ap.add_argument("--model", default="qwen3vl8b")
    ap.add_argument("--limit", type=int, default=0, help="시험당 요청 수 상한 (0: 전부)")
    ap.add_argument("--trials", type=int, default=0, help="시험 수 상한 (0: 전부)")
    ap.add_argument("--pre-s", type=float, default=5.0)
    ap.add_argument("--det-tol-s", type=float, default=0.35)
    ap.add_argument("--frame-scale", type=float, default=0.75)
    ap.add_argument("--robot-fill", type=float, default=0.5)
    ap.add_argument("--save-frames", action="store_true")
    ap.add_argument("--summary-only", action="store_true")
    ap.add_argument("--imap", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..",
                                                   "configs", "dero_intersection_map.yaml"))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    res_path = os.path.join(a.out, "results.jsonl")
    if a.summary_only:
        summarize(res_path)
        return
    cw = crosswalk_rect(a.imap)
    done = {f"{r['trial']}/{r['seq']}" for r in load_jsonl(res_path)} if os.path.exists(res_path) else set()
    trials = []
    for run in a.runs:
        trials += [t for t in sorted(glob.glob(os.path.join(run, a.pattern))) if ".prev" not in t]
    if a.trials:
        trials = trials[:a.trials]
    with open(res_path, "a", encoding="utf-8") as fout:
        for t in trials:
            replay_trial(t, a, cw, fout, done)
    summarize(res_path)


if __name__ == "__main__":
    main()
