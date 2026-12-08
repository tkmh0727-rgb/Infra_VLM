#!/usr/bin/env python3
"""
M3(VLM 인식기) 응답별 인식 채점 (2026-11-09, 오프라인, 재실행 없음).

시험 폴더의 logs/perception/requests.jsonl(응답, 영상 시각)과 logs/events.jsonl의 gt_tick(정답 위험 정보, ROS 수신 시각)을
영상 시각으로 맞춰, 응답 하나하나를 정답과 비교한다. 정답은 채점에만 쓴다.

응답 단위 지표 (셀·방법별 집계):
  n            채점한 응답 수 (보행자 녹색 전후 구간만: 녹색 시작 -5 s ~ 녹색 끝)
  haz|conf     정답 충돌 차량이 카메라에 보일 때(visible_frac >= 0.2) HAZARD 비율 (재현율)
  haz|clear    정답 비충돌일 때 HAZARD 비율 (헛경보)
  veh_miss     정답상 카메라에 보이는 차량(visible_frac >= 0.2)이 있는데 차량을 하나도 보고하지 않은 비율
  veh_halluc   정답상 보이는 차량이 없는데 차량을 보고한 비율
  where_acc    차량 1대가 보일 때 where(on_crosswalk / 그 외)가 정답 횡단보도 위(여유 0)와 맞는 비율
  lat_veh/lat_empty  차량이 보일 때 / 안 보일 때 실제 응답 시간 중앙값

    python3 scenarios/vlm_perception_eval.py RUN_DIR [RUN_DIR ...] [--csv out.csv]
"""
import argparse
import bisect
import collections
import csv
import glob
import json
import os
import statistics as st

PRE_S, VIS_MIN = 5.0, 0.2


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


def green_window(events):
    """(녹색 시작, 녹색 끝) ROS 시각: 판단 틱의 SPaT 상태가 GREEN인 구간."""
    ts = [e["t"] for e in events if e.get("type") == "decision_tick" and (e.get("spat") or [None])[0] == "GREEN"]
    return (min(ts), max(ts)) if ts else (None, None)


def score_trial(trial, sub="perception"):
    """sub: "perception"(M3 인식기) 또는 "perception_veto"(M4 거부권 VLM, P6 응답은 scene 대신 tracked/untracked_vehicles)."""
    req_path = os.path.join(trial, "logs", sub, "requests.jsonl")
    ev_path = os.path.join(trial, "logs", "events.jsonl")
    if not (os.path.exists(req_path) and os.path.exists(ev_path)):
        return None
    events = load_jsonl(ev_path)
    gt = sorted((e for e in events if e.get("type") == "gt_tick"), key=lambda e: e["recv_t"])
    if not gt:
        return None
    gt_t = [e["recv_t"] for e in gt]
    g0, g1 = green_window(events)
    if g0 is None:
        return None
    rows = []
    for r in load_jsonl(req_path):
        res = r.get("result") or {}
        tim = res.get("timing") or {}
        if not tim or res.get("hazard") not in ("HAZARD", "CLEAR", "UNKNOWN"):
            continue
        img_t = tim["image_stamp_s"]
        if not (g0 - PRE_S <= tim["publish_s"] <= g1):
            continue
        i = bisect.bisect_left(gt_t, img_t)
        cand = [k for k in (i - 1, i) if 0 <= k < len(gt)]
        k = min(cand, key=lambda k: abs(gt_t[k] - img_t))
        if abs(gt_t[k] - img_t) > 0.5:
            continue
        g = gt[k]
        vis = [v for v in g.get("vehicles") or [] if (v.get("camera") or {}).get("visible_frac", 0) >= VIS_MIN]
        rep = (res.get("scene") or {}).get("vehicles") or []
        if not rep and "tracked" in res:  # P6: 추적 차량 + 미추적 차량 수
            rep = list(res.get("tracked") or []) + [{}] * int(res.get("untracked_vehicles") or 0)
        # 충돌 재현율은 충돌 차량이 카메라에 보일 때만 묻는다 (화면 밖 차량의 진입 예정은 영상으로 알 수 없음)
        row = {"seq": r.get("seq"), "hazard": res["hazard"], "gt_conflict": bool(g.get("crosswalk_conflict")),
               "gt_conflict_visible": any(v.get("conflict") for v in vis),
               "gt_visible": len(vis), "reported": len(rep), "lat": tim.get("latency_wall_s"),
               "where_ok": None}
        # where 채점은 정지 차량 1대일 때만: 정답 conflict = 횡단보도 위(여유 0) OR 진입 예정인데, 정지 차량은 진입 예정이
        # 없어 conflict가 곧 '횡단보도 위'다 (gt_tick에 여유 0 플래그가 따로 없음)
        if len(vis) == 1 and rep and abs(vis[0].get("speed") or 0.0) < 0.3:
            on_cw = bool(vis[0].get("conflict"))
            said_on = any(x.get("where") == "on_crosswalk" for x in rep)
            row["where_ok"] = (said_on == on_cw)
        rows.append(row)
    return rows


def rate(num, den):
    return f"{num}/{den}" if den else "-"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--csv")
    a = ap.parse_args()
    agg = collections.defaultdict(list)
    for run in a.runs:
        for trial in sorted(glob.glob(os.path.join(run, "*", "*_rep*"))):
            if ".prev-" in trial or ".err" in trial:  # 재실행 전 백업은 제외
                continue
            for sub, suffix in (("perception", ""), ("perception_veto", "v")):
                rows = score_trial(trial, sub)
                if not rows:
                    continue
                name = os.path.basename(trial)
                parts = name.split("_")
                method, cell = parts[-2] + suffix, parts[0]  # M4v = M4의 거부권 VLM 응답
                for row in rows:
                    row.update(trial=name, cell=cell, method=method)
                agg[(cell, method)].extend(rows)
    print(f"{'cell':6s} {'method':6s} {'n':>4s} {'haz|conf':>9s} {'haz|clear':>10s} {'veh_miss':>9s} {'veh_halluc':>11s} "
          f"{'where_acc':>10s} {'lat_veh':>8s} {'lat_empty':>10s}")
    for (cell, method), rows in sorted(agg.items()):
        conf = [r for r in rows if r["gt_conflict_visible"]]
        clear = [r for r in rows if not r["gt_conflict"]]
        vis = [r for r in rows if r["gt_visible"]]
        novis = [r for r in rows if not r["gt_visible"]]
        wh = [r for r in rows if r["where_ok"] is not None]
        lv = [r["lat"] for r in vis if r["lat"]]
        le = [r["lat"] for r in novis if r["lat"]]
        print(f"{cell:6s} {method:6s} {len(rows):4d} "
              f"{rate(sum(r['hazard'] == 'HAZARD' for r in conf), len(conf)):>9s} "
              f"{rate(sum(r['hazard'] == 'HAZARD' for r in clear), len(clear)):>10s} "
              f"{rate(sum(r['reported'] == 0 for r in vis), len(vis)):>9s} "
              f"{rate(sum(r['reported'] > 0 for r in novis), len(novis)):>11s} "
              f"{rate(sum(r['where_ok'] for r in wh), len(wh)):>10s} "
              f"{(f'{st.median(lv):.2f}' if lv else '-'):>8s} {(f'{st.median(le):.2f}' if le else '-'):>10s}")
    if a.csv:
        rows = [r for v in agg.values() for r in v]
        with open(a.csv, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        print("CSV:", a.csv)


if __name__ == "__main__":
    main()
