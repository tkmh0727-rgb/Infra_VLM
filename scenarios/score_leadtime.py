#!/usr/bin/env python3
"""
인식 선행 시간 채점 (2026-11-11): 방법의 인식이 정답 차량을 '언제' 처음 잡았는지를 정답 차량의 횡단보도 진입 시각과 비교한다.
결과(안전 횡단·대기)가 같아도 로봇 카메라와 교차로 카메라의 관측 시점 차이를 드러내기 위한 지표.

시험 폴더마다:
  t_gt_edge      정답 차량 상자가 횡단보도(여유 1 m)에 처음 닿는 시각 (events.jsonl gt_tick in_crosswalk)
  t_gt_conflict  정답 위험(conflict, ETA <= 지평)이 처음 켜진 시각
  t_track        인식이 정답 차량을 처음 추적한 시각 (검출기: hazard.vehicles 중 정답 위치 4 m 이내; VLM: scene.vehicles 비어 있지 않음)
  t_hazard       인식이 처음 '위험'을 낸 시각 (검출기: crosswalk_conflict; VLM: hazard HAZARD), 영상 시각 기준
  lead_track_s   = t_gt_edge - t_track   (양수 = 진입 전에 봤음)
  lead_hazard_s  = t_gt_edge - t_hazard
  t_go           첫 출발 허가(GO) 시각, track_at_go = 허가 시점에 이미 추적 중이었는지
M4의 진입 판단 검출기는 M2와 같은 노드라 같은 값이 나온다 (거부권 VLM은 따로 세지 않음). 차량이 여러 대면 처음 위험이 된 차량 기준.

    python3 scenarios/score_leadtime.py <run 폴더...> [--csv out.csv]
"""
import argparse
import csv
import glob
import json
import os
import statistics

MATCH_M = 4.0


def load_jsonl(path):
    out = []
    if not os.path.exists(path):
        return out
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if line:
                try:
                    out.append(json.loads(line))
                except json.JSONDecodeError:
                    pass
    return out


def gt_timeline(events):
    """정답 차량 궤적: id -> [(t, x, y, in_cw, conflict)]."""
    tl = {}
    for e in events:
        if e.get("type") != "gt_tick":
            continue
        t = e.get("recv_t")
        for v in e.get("vehicles", []):
            tl.setdefault(v["id"], []).append((t, v["x"], v["y"], bool(v.get("in_crosswalk")), bool(v.get("conflict"))))
    return tl


def first_time(seq, idx):
    return next((s[0] for s in seq if s[idx]), None)


def gt_pos_at(seq, t):
    best = min(seq, key=lambda s: abs(s[0] - t))
    return best[1], best[2], abs(best[0] - t)


def score_trial(trial):
    events = load_jsonl(os.path.join(trial, "logs", "events.jsonl"))
    res_path = os.path.join(trial, "result.json")
    res = json.load(open(res_path, encoding="utf-8")) if os.path.exists(res_path) else {}
    tl = gt_timeline(events)
    row = {"trial": os.path.basename(trial), "cell": os.path.basename(trial).split("_")[0],
           "method": res.get("method") or os.path.basename(trial).split("_")[-2], "outcome": res.get("outcome")}
    # 처음 위험이 된 정답 차량
    cand = [(first_time(seq, 4), vid) for vid, seq in tl.items() if first_time(seq, 4) is not None]
    if not cand:
        return row
    t_conf, vid = min(cand)
    seq = tl[vid]
    t_edge = first_time(seq, 3)
    row.update(vehicle=vid, t_gt_conflict=t_conf, t_gt_edge=t_edge)
    # 출발 허가
    gos = [e for e in events if e.get("type") == "event" and str(e.get("why", "")).startswith("GO")]
    t_go = gos[0]["t"] if gos else None
    row["t_go"] = t_go
    t_track = t_hazard = None
    det = load_jsonl(os.path.join(trial, "logs", "perception", "detections.jsonl"))
    if det:  # M1 / M2 / M4 검출기
        for d in det:
            ts = d.get("image_stamp_s")
            h = d.get("hazard") or {}
            if ts is None or ts < seq[0][0]:
                continue
            gx, gy, dt = gt_pos_at(seq, ts)
            if dt > 0.5:
                continue
            near = [v for v in h.get("vehicles", []) if ((v["x"] - gx) ** 2 + (v["y"] - gy) ** 2) ** 0.5 <= MATCH_M]
            if near and t_track is None:
                t_track = ts
            if h.get("crosswalk_conflict") and t_hazard is None and (any(v.get("conflict") for v in near) or not h.get("vehicles")):
                t_hazard = ts
        row["perception"] = "det"
    else:  # M3 VLM 인식기
        reqs = load_jsonl(os.path.join(trial, "logs", "perception", "requests.jsonl"))
        for r in reqs:
            rs = r.get("result") or {}
            tm = rs.get("timing") or {}
            ts = tm.get("image_stamp_s")
            if ts is None or ts < seq[0][0]:
                continue
            if (rs.get("scene") or {}).get("vehicles") and t_track is None:
                t_track = ts
            if rs.get("hazard") == "HAZARD" and t_hazard is None:
                t_hazard = ts
        row["perception"] = "vlm" if reqs else None
    row.update(t_track=t_track, t_hazard=t_hazard,
               lead_track_s=None if t_track is None or t_edge is None else round(t_edge - t_track, 2),
               lead_hazard_s=None if t_hazard is None or t_edge is None else round(t_edge - t_hazard, 2),
               hazard_delay_s=None if t_hazard is None else round(t_hazard - t_conf, 2),
               track_at_go=None if t_go is None else (t_track is not None and t_track <= t_go))
    return row


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--csv")
    ap.add_argument("--methods", default="M1,M2,M3,M4")
    a = ap.parse_args()
    rows = []
    for run in a.runs:
        for trial in sorted(glob.glob(os.path.join(run, "*", "*_rep*")) + glob.glob(os.path.join(run, "*_rep*"))):
            if ".prev-" in trial or ".err" in trial or not os.path.isdir(trial):
                continue
            if os.path.basename(trial).split("_")[-2] not in a.methods.split(","):
                continue
            rows.append(score_trial(trial))
    keys = ["trial", "cell", "method", "outcome", "vehicle", "t_gt_conflict", "t_gt_edge", "t_go", "perception", "t_track",
            "t_hazard", "lead_track_s", "lead_hazard_s", "hazard_delay_s", "track_at_go"]
    if a.csv:
        with open(a.csv, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=keys)
            w.writeheader()
            w.writerows(rows)
    # 요약: 셀 x 방법 중앙값
    by = {}
    for r in rows:
        if r.get("t_gt_edge") is None:
            continue
        by.setdefault((r["cell"], r["method"]), []).append(r)
    print(f"{'cell':6s} {'m':3s} {'n':>2s} {'lead_track med':>14s} {'lead_hazard med':>15s} {'no_track':>8s} {'no_hazard':>9s} {'track@GO':>8s}")
    for (cell, m), rs in sorted(by.items()):
        lt = [r["lead_track_s"] for r in rs if r["lead_track_s"] is not None]
        lh = [r["lead_hazard_s"] for r in rs if r["lead_hazard_s"] is not None]
        go = [r for r in rs if r["t_go"] is not None]
        tg = sum(1 for r in go if r["track_at_go"])
        print(f"{cell:6s} {m:3s} {len(rs):2d} {statistics.median(lt) if lt else float('nan'):14.2f} "
              f"{statistics.median(lh) if lh else float('nan'):15.2f} {len(rs) - len(lt):8d} {len(rs) - len(lh):9d} {tg:3d}/{len(go):<4d}")


if __name__ == "__main__":
    main()
