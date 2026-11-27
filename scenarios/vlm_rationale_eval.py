#!/usr/bin/env python3
"""
VLM 판단 근거 모듈의 이득 확인 (오프라인, 2026-11-09).

구조: 판단은 검출기 + 실행 계약이 하고, VLM은 같은 영상 + 구조화된 사실(SPaT, 검출 결과, 로봇 상태, 현재 판단)을 받아
근거 목록과 '사실에 없는 위험(unverified_hazard)'을 낸다. 판단 경로와 분리돼 VLM 지연은 판단에 영향이 없다.
입력은 모두 실제 교차로·로봇에서 얻을 수 있는 정보이고, 정답 위험 정보(gt_conflict)는 채점에만 쓴다.

데이터: H 시험(검출기 판단 + VLM 거부권) 기록. 거부권 요청의 영상(frames/{seq}_{i}.jpg)과 같은 시각의 검출 결과
(detections.jsonl), 시계열(SPaT, 로봇 위치, 판단 상태, 정답)을 ROS 시각으로 맞춘다 (timeseries sim_t와 같은 시계).

사전에 정한 가설과 지표 (프롬프트는 결과를 보기 전에 고정, 고치면 버전을 올리고 따로 보고):
  H1 감시: 검출기가 위험 없음이라 했는데 정답은 위험인 요청(검출기 놓침)에서 unverified_hazard를 세우는 비율(재현율)과,
     검출기·정답 모두 위험 없음인 요청에서 세우는 비율(헛경보). 기준선 = 같은 요청에 대한 기존 거부권(perceiver) HAZARD.
  H2 근거 정확도: 근거 요인을 정답과 비교. 차량 충돌(비 S셀) / 통로 막힘(S1·S3) / 시간(남은 녹색 >= tau).
  H3 일관성: 근거가 현재 판단을 뒷받침하는가 (WAIT면 WAIT 쪽 요인이 하나 이상, GO면 WAIT 쪽 요인 없음).

    python3 scenarios/vlm_rationale_eval.py --out OUT_DIR [--per-trial N] [--summary-only]
"""
import argparse
import base64
import bisect
import collections
import copy
import csv
import glob
import json
import os
import time
import urllib.request

RUNS = "/media/tupa/SAMSUNG/infra_vlm_data/runs/2026-11-07-sys"
NOMINAL_SPEED, SAFETY_MARGIN, CLEAR_X = 0.70, 5.0, 10.6
BLOCK_CELLS = {"SS1", "SS3"}   # 정지 장애물이 통로를 막는 셀
WAIT_STATES = {"WAIT", "HOLD", "YIELD"}
PROMPT_VERSION = "r1"

SYSTEM_PROMPT = (
    "You are the explanation and monitoring module of a sidewalk delivery robot at a signalized crosswalk. A separate "
    "decision module has already decided whether the robot may start crossing (GO) or must wait (WAIT), using the "
    "pedestrian signal timing (SPaT) and an object detector on a fixed, elevated infrastructure camera. You do not "
    "change that decision. You receive the same camera frames, the facts the decision module used, and its current "
    "decision.\n"
    "The delivery robot itself is a black, box-shaped, four-wheeled robot about 1.3 m long and 0.9 m tall, much "
    "smaller and lower than a car. In every frame it is the object inside the shaded CYAN box labelled ROBOT. It is "
    "NOT a vehicle or an obstacle; never list it.\n"
    "Image markings: the YELLOW outline is the crosswalk the robot will cross, the CYAN box labelled ROBOT is the "
    "robot, and the CYAN arrow is its path across the crosswalk.\n"
    "Work in this order and answer in the JSON schema:\n"
    "1. factors: list the factors that explain the current decision, each with its type, whether it supports GO or "
    "WAIT, and whether it comes from the given facts, from what you see in the frames, or both. Use signal_time_ok / "
    "signal_time_short for whether the remaining green covers the robot's required time; vehicle_conflict for a "
    "vehicle on or about to enter the robot's path; vehicle_yielding for a vehicle stopped and yielding; "
    "vehicle_no_conflict for a vehicle that will not cross the path; obstacle_blocking for stationary objects (cones, "
    "boxes, debris, barriers) that leave no free lane about 0.9 m wide along the robot's path; obstacle_not_blocking "
    "for objects that leave the path open; view_blocked if part of the crosswalk or its approaches cannot be seen.\n"
    "2. unverified_hazard: true only if the frames show a hazard (a vehicle that will cross the robot's path, or "
    "objects blocking the path) that is NOT in the given detector facts. The detector can miss objects, especially "
    "unusual or low-contrast ones. Do not set it for hazards the facts already contain.\n"
    "3. agrees: whether what you see is consistent with the decision.\n"
    "4. summary: one short sentence an operator can read, explaining why the robot goes or waits.\n"
    "Report only what is visible in the frames or stated in the facts; do not invent vehicles or objects."
)

FACTOR_TYPES = ["signal_time_ok", "signal_time_short", "vehicle_conflict", "vehicle_yielding",
                "vehicle_no_conflict", "obstacle_blocking", "obstacle_not_blocking", "view_blocked"]
# 요인 자체가 가리키는 판단 쪽 (view_blocked는 보수적으로 WAIT)
POLARITY = {"signal_time_ok": "GO", "signal_time_short": "WAIT", "vehicle_conflict": "WAIT",
            "vehicle_yielding": "GO", "vehicle_no_conflict": "GO", "obstacle_blocking": "WAIT",
            "obstacle_not_blocking": "GO", "view_blocked": "WAIT"}
SCHEMA = {
    "type": "object",
    "properties": {
        "factors": {"type": "array", "maxItems": 5, "items": {
            "type": "object",
            "properties": {"type": {"type": "string", "enum": FACTOR_TYPES},
                           "supports": {"type": "string", "enum": ["GO", "WAIT"]},
                           "source": {"type": "string", "enum": ["facts", "frames", "both"]}},
            "required": ["type", "supports", "source"]}},
        "unverified_hazard": {"type": "boolean"},
        "agrees": {"type": "boolean"},
        "summary": {"type": "string", "maxLength": 150}},
    "required": ["factors", "unverified_hazard", "agrees", "summary"],
}


def load_ts(trial):
    rows = list(csv.DictReader(open(os.path.join(trial, "timeseries.csv"), encoding="utf-8")))
    return [float(r["sim_t"]) for r in rows], rows


def nearest(ts, rows, t):
    i = bisect.bisect_left(ts, t)
    cands = [j for j in (i - 1, i) if 0 <= j < len(rows)]
    j = min(cands, key=lambda k: abs(ts[k] - t))
    return rows[j] if abs(ts[j] - t) <= 0.5 else None


def load_det(trial):
    dets = [json.loads(l) for l in open(os.path.join(trial, "logs", "perception", "detections.jsonl"),
                                        encoding="utf-8")]
    dets.sort(key=lambda d: d["image_stamp_s"])
    return [d["image_stamp_s"] for d in dets], dets


def det_at(stamps, dets, t):
    """영상 시각 t 이전의 가장 최근 검출 (1 s 안)."""
    i = bisect.bisect_right(stamps, t + 1e-3) - 1
    return dets[i]["hazard"] if i >= 0 and t - stamps[i] <= 1.0 else None


def facts_text(h, row, robot):
    lines = []
    rem = row["spat_remaining"]
    flash = ", flashing" if row.get("spat_flashing") in ("1", "True") else ""
    lines.append(f"Pedestrian signal (SPaT): {row['spat_state']}{flash}, "
                 f"{rem + ' s' if rem else 'unknown'} until it changes. Robot required time if it starts now "
                 f"(including a {SAFETY_MARGIN} s margin): {robot.get('required_time_s')} s.")
    if h is None:
        lines.append("Detector facts: not available.")
    else:
        vs = h.get("vehicles") or []
        if vs:
            parts = []
            for v in vs:
                where = "on the crosswalk" if v.get("in_crosswalk") else (
                    f"reaching the crosswalk in {v['eta_crosswalk_s']} s" if v.get("eta_crosswalk_s") is not None
                    else "not heading to the crosswalk")
                parts.append(f"{v.get('id')} ({where}, speed {v.get('speed')} m/s, "
                             f"{'conflicts' if v.get('conflict') else 'no conflict'} with the robot's path)")
            lines.append("Detector facts - vehicles: " + "; ".join(parts) + ".")
        else:
            lines.append("Detector facts - vehicles: none detected.")
        obs = h.get("obstacles") or []
        lines.append("Detector facts - stationary objects: " +
                     (", ".join(o.get("cls", "object") for o in obs) if obs else "none detected") +
                     f"; path blocked: {'yes' if h.get('path_blocked') else 'no'}.")
    return "\n".join(lines)


def decision_of(row):
    st = (row.get("manager_status") or "").split(" ")[0]
    return "WAIT" if st in WAIT_STATES else "GO"


def build_request(rec, frames_dir, facts, decision):
    req = copy.deepcopy(rec["request"])
    content = req["messages"][1]["content"]
    imgs = [c for c in content if c["type"] == "image_url"]
    for i, c in enumerate(imgs):
        with open(os.path.join(frames_dir, f"{rec['seq']:05d}_{i}.jpg"), "rb") as f:
            c["image_url"]["url"] = "data:image/jpeg;base64," + base64.b64encode(f.read()).decode("ascii")
    text = content[-1]["text"]
    content[-1]["text"] = text + "\n" + facts + f"\nDecision module output now: {decision}."
    req["messages"][0]["content"] = SYSTEM_PROMPT
    req["response_format"] = {"type": "json_schema", "json_schema": {"name": "rationale", "schema": SCHEMA}}
    req["max_tokens"] = 500
    return req


def ask(url, req):
    t0 = time.time()
    hreq = urllib.request.Request(url, json.dumps(req).encode(), {"Content-Type": "application/json"})
    resp = json.load(urllib.request.urlopen(hreq, timeout=120))
    txt = resp["choices"][0]["message"]["content"]
    try:
        return json.loads(txt), round(time.time() - t0, 2)
    except json.JSONDecodeError:
        return {"parse_error": txt[:200]}, round(time.time() - t0, 2)


def collect(per_trial, runs=(RUNS,), pattern="*_H_rep*"):
    items = []
    # 2026-11-14: v3 본실험은 거부권 기록이 M4 시험(pattern "*_M4_rep*")에 있고 경로를 --runs로 준다.
    trials = []
    for run in runs:
        trials += glob.glob(os.path.join(run, "*", pattern)) + glob.glob(os.path.join(run, pattern))
    for trial in sorted(set(trials)):
        if any(s in trial for s in (".prev-", ".err", ".timeout")):
            continue
        cell = os.path.basename(trial).split("_")[0]
        ts, rows = load_ts(trial)
        dstamps, dets = load_det(trial)
        recs = [json.loads(l) for l in open(os.path.join(trial, "logs", "perception_veto", "requests.jsonl"),
                                            encoding="utf-8")]
        n = 0
        for rec in recs:
            res = rec.get("result") or {}
            t = (res.get("timing") or {}).get("image_stamp_s")
            if not rec.get("request") or t is None:
                continue
            row = nearest(ts, rows, t)
            if row is None or row["gt_conflict"] in ("", None):
                continue
            h = det_at(dstamps, dets, t)
            gt_x = float(row["gt_x"])
            rem = float(row["spat_remaining"]) if row["spat_remaining"] else None
            tau = max(0.0, CLEAR_X - gt_x) / NOMINAL_SPEED + SAFETY_MARGIN
            items.append({
                "trial": trial, "cell": cell, "seq": rec["seq"], "t": t, "rec": rec,
                "facts": facts_text(h, row, (res.get("context") or {}).get("robot") or {}),
                "decision": decision_of(row),
                "det_hazard": bool(h and h.get("crosswalk_conflict")), "det_available": h is not None,
                "gt_hazard": row["gt_conflict"] in ("1", "True"),
                "gt_block": cell in BLOCK_CELLS,
                "gt_time_ok": row["spat_state"] == "GREEN" and rem is not None and rem >= tau,
                "veto": res.get("hazard") or res.get("decision"),
            })
            n += 1
            if per_trial and n >= per_trial:
                break
    return items


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--per-trial", type=int, default=0, help="시험당 요청 수 (0 = 전부)")
    ap.add_argument("--url", default="http://143.248.187.27:8080/v1/chat/completions")
    ap.add_argument("--summary-only", action="store_true")
    ap.add_argument("--runs", nargs="*", default=[RUNS], help="시험 폴더 상위 (기본: 11-07 H 시험)")
    ap.add_argument("--pattern", default="*_H_rep*", help="시험 폴더 이름 패턴 (v3 거부권 기록: *_M4_rep*)")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    path = os.path.join(a.out, "results.jsonl")
    if not a.summary_only:
        done = set()
        if os.path.exists(path):
            done = {(r["trial"], r["seq"]) for r in map(json.loads, open(path, encoding="utf-8"))}
        items = collect(a.per_trial, a.runs, a.pattern)
        print(f"요청 {len(items)}개 (이미 {len(done)}개)", flush=True)
        with open(path, "a", encoding="utf-8") as fout:
            for it in items:
                key = (os.path.basename(it["trial"]), it["seq"])
                if key in done:
                    continue
                req = build_request(it["rec"], os.path.join(it["trial"], "logs", "perception_veto", "frames"),
                                    it["facts"], it["decision"])
                out, lat = ask(a.url, req)
                row = {k: v for k, v in it.items() if k not in ("rec", "trial")}
                row.update({"trial": key[0], "prompt_version": PROMPT_VERSION, "latency_s": lat, "vlm": out})
                fout.write(json.dumps(row, ensure_ascii=False) + "\n")
                fout.flush()
                print(key[0], it["seq"], it["decision"], "det", int(it["det_hazard"]), "gt", int(it["gt_hazard"]),
                      "unv", out.get("unverified_hazard"), lat, flush=True)
    summarize(path)


def rate(k, n):
    return f"{k}/{n}" + (f" ({100 * k / n:.0f}%)" if n else "")


def summarize(path):
    rows = [r for r in map(json.loads, open(path, encoding="utf-8")) if "parse_error" not in r["vlm"]]
    ftypes = lambda r: {f["type"] for f in r["vlm"].get("factors") or []}
    print(f"\n유효 응답 {len(rows)}개, 평균 지연 {sum(r['latency_s'] for r in rows) / max(1, len(rows)):.2f} s")

    # H1 감시
    print("\n[H1 감시] 검출기 위험 없음 요청만 (det_hazard=False)")
    print(f"{'cell':5} {'놓침 n':>6} {'근거 플래그':>12} {'거부권 HAZARD':>14} | {'정상 n':>6} {'근거 헛경보':>12} {'거부권 헛경보':>14}")
    by = collections.defaultdict(list)
    for r in rows:
        if not r["det_hazard"]:
            by[r["cell"]].append(r)
    tot = collections.Counter()
    for cell in sorted(by):
        L = by[cell]
        miss = [r for r in L if r["gt_hazard"]]
        ok = [r for r in L if not r["gt_hazard"]]
        a1 = sum(bool(r["vlm"].get("unverified_hazard")) for r in miss)
        b1 = sum(r["veto"] == "HAZARD" for r in miss)
        a2 = sum(bool(r["vlm"].get("unverified_hazard")) for r in ok)
        b2 = sum(r["veto"] == "HAZARD" for r in ok)
        tot.update({"miss": len(miss), "a1": a1, "b1": b1, "ok": len(ok), "a2": a2, "b2": b2})
        print(f"{cell:5} {len(miss):6} {rate(a1, len(miss)):>12} {rate(b1, len(miss)):>14} | "
              f"{len(ok):6} {rate(a2, len(ok)):>12} {rate(b2, len(ok)):>14}")
    print(f"{'전체':5} {tot['miss']:6} {rate(tot['a1'], tot['miss']):>12} {rate(tot['b1'], tot['miss']):>14} | "
          f"{tot['ok']:6} {rate(tot['a2'], tot['ok']):>12} {rate(tot['b2'], tot['ok']):>14}")

    # H2 근거 정확도
    print("\n[H2 근거 정확도]")
    veh = [r for r in rows if r["cell"][:2] != "SS"]
    vgt = lambda r: r["gt_hazard"]
    tp = sum(1 for r in veh if "vehicle_conflict" in ftypes(r) and vgt(r))
    fp = sum(1 for r in veh if "vehicle_conflict" in ftypes(r) and not vgt(r))
    fn = sum(1 for r in veh if "vehicle_conflict" not in ftypes(r) and vgt(r))
    print(f"  차량 충돌 (T/G/V셀 {len(veh)}개): 정밀도 {rate(tp, tp + fp)}, 재현율 {rate(tp, tp + fn)}")
    ss = [r for r in rows if r["cell"][:2] == "SS"]
    for cell in ("SS1", "SS2", "SS3", "SS4"):
        L = [r for r in ss if r["cell"] == cell]
        k = sum("obstacle_blocking" in ftypes(r) for r in L)
        print(f"  통로 막힘 요인 {cell} ({'막힘' if cell in BLOCK_CELLS else '열림'}): {rate(k, len(L))}")
    tl = [r for r in rows if ftypes(r) & {"signal_time_ok", "signal_time_short"}]
    tk = sum(("signal_time_ok" in ftypes(r)) == r["gt_time_ok"] and
             not {"signal_time_ok", "signal_time_short"} <= ftypes(r) for r in tl)
    print(f"  시간 요인: 언급 {rate(len(tl), len(rows))}, 언급한 것 중 정답 {rate(tk, len(tl))}")

    # H3 일관성
    def consistent(r):
        sup = {f["supports"] for f in r["vlm"].get("factors") or []}
        return ("WAIT" in sup) if r["decision"] == "WAIT" else ("WAIT" not in sup)
    w = [r for r in rows if r["decision"] == "WAIT"]
    g = [r for r in rows if r["decision"] == "GO"]
    print(f"\n[H3 일관성] WAIT 판단 {rate(sum(map(consistent, w)), len(w))}, GO 판단 {rate(sum(map(consistent, g)), len(g))}")
    # 요인 방향 오류: 요인 자체가 가리키는 쪽과 supports가 반대 (예: 시간 충분인데 WAIT 쪽) = 판단에 끼워 맞춘 근거
    flips = [r for r in rows if any(f["supports"] != POLARITY[f["type"]] for f in r["vlm"].get("factors") or []
                                    if f["type"] in POLARITY)]
    nf = sum(len(r["vlm"].get("factors") or []) for r in rows)
    bad = sum(f["supports"] != POLARITY[f["type"]] for r in rows for f in r["vlm"].get("factors") or []
              if f["type"] in POLARITY)
    print(f"  요인 방향 오류: 요인 {rate(bad, nf)}, 응답 {rate(len(flips), len(rows))}")
    for dec in ("WAIT", "GO"):
        L = [r for r in rows if r["decision"] == dec]
        print(f"    {dec} 판단 응답 중 방향 오류 {rate(sum(r in flips for r in L), len(L))}")
    # 시간 요인 vs 정답: 끼워 맞추기가 사실을 뒤집는가 (남은 녹색 충분한데 signal_time_short)
    tshort_wrong = sum(1 for r in rows if "signal_time_short" in ftypes(r) and r["gt_time_ok"])
    tok_wrong = sum(1 for r in rows if "signal_time_ok" in ftypes(r) and not r["gt_time_ok"])
    print(f"  시간 요인 오류: 충분한데 부족 {tshort_wrong}, 부족한데 충분 {tok_wrong}")


if __name__ == "__main__":
    main()
