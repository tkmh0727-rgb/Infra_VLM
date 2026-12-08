#!/usr/bin/env python3
"""
events.jsonl 기반 채점 (2026-11-09). 기존 score_trials.py는 그대로 두고, 판단 시점 단위 지표를 방법과 무관한 공통 시간축에서 낸다.

입력 (시험 폴더): result.json, timeseries.csv(SPaT·로봇 정답 위치), logs/events.jsonl(gt_tick 차량별 정답, decision_tick,
event), logs/perception/*.jsonl(지연). events.jsonl이 없는 예전 시험은 건너뛴다.

정의 (사전에 고정, 바꾸면 SCORER_VERSION을 올린다):
  P_G(t): SPaT GREEN, 점멸 아님, 남은 녹색 >= tau_c. tau_c = (clear_x - commit_x)/v + margin: 계약이 진입 확정선에서
          재검사하는 필요 시간과 같다 (events-2; events-1은 출발 위치의 tau0를 써서 여유 2 s 셀(T2)의 정상 진입을 기회 밖으로
          셌다). v·margin은 contract 기록값. tau0는 참고로 함께 기록.
  녹색 시작 g0: RED->GREEN 전이가 보이면 그 시각. 녹색 중 시작한 셀(T)은 카운트다운이 진행된 행들의 (시각+남은 시간)
          중앙값에서 녹색 길이를 뺀 값 (시험 시작 직후 신호 시계가 멈춰 있는 구간이 있어 첫 행 역산은 틀림, events-2).
  C_G(t): 정답 위험 없음 (gt_tick crosswalk_conflict == False). 정답은 스크립트 미래로 계산되므로 "물리적" 안전.
  물리적 기회: 녹색 동안 P_G and C_G가 MIN_OPP_S 이상 이어진 구간. 로봇 진입과 무관하게 녹색 끝까지 본다.
  관측상 기회: 물리적 기회 중 카메라에 보이는 모든 차량이 "관측으로 해소"된 구간. 해소 = 속도 < 0.3 m/s가 OBS_STOP_S 이상
          이어짐(정지가 보임) 또는 횡단보도를 이미 지남/도달하지 않음(in_crosswalk 아니고 도착 예상 없음, 출발은 했음).
          화면 밖 차량은 어떤 카메라 방법도 알 수 없으므로 조건을 걸지 않는다. G2/G3처럼 초반 관측이 같은 셀에서
          "운 좋은 조기 진입"을 행동 인식 성공으로 세지 않기 위한 정의.
  진입 확정: 정답 위치가 commit_x를 처음 넘는 시각. 위험 진입(UCIR 분자): 그 순간 not(P and C) (result.json commit_P/C).
  SOUR: 기회가 있던 에피소드 중, 기회 구간 안에서 안전하게 진입 확정한 비율 (물리적/관측상 각각).
  AWT: 녹색 시작부터 진입 확정까지. 미진입은 녹색 길이에서 우측 검열 (검열 수를 함께 보고).
  CSR: 충돌·적색 노출 없이 완료 (category CROSSED_SAFE).
  틱 단위: 녹색 동안 대기 상태(WAIT/HOLD)의 decision_tick 중 go=True인데 not(P_G and C_G)인 틱 수 (UER_tick).

    python3 scenarios/score_events.py RUN_DIR [RUN_DIR ...] [--csv out.csv] [--min-opp 3.0]
"""
import argparse
import bisect
import collections
import csv
import glob
import json
import os
import statistics

SCORER_VERSION = "events-2"   # 2026-11-10: 기회 시간 조건 tau0 -> tau_c(확정선), 녹색 중 시작 셀의 녹색 시작 역산 보정
MIN_OPP_S = 3.0
OBS_STOP_S = 1.0
OBS_STOP_MPS = 0.3
MATCH_S = 0.6          # 시각 매칭 허용 (gt_tick 약 0.1 s, timeseries 0.2 s 간격)


def truthy(v):
    return v in (True, 1, "1", "True", "true")


def nearest(ts, rows, t, tol=MATCH_S):
    i = bisect.bisect_left(ts, t)
    c = [j for j in (i - 1, i) if 0 <= j < len(rows)]
    if not c:
        return None
    j = min(c, key=lambda k: abs(ts[k] - t))
    return rows[j] if abs(ts[j] - t) <= tol else None


def intervals(ts, ok, min_s):
    """ok[i]가 참인 연속 구간 [(t0, t1)] 중 길이 >= min_s."""
    out, start, last = [], None, None
    for t, o in zip(ts, ok):
        if o and start is None:
            start = t
        if not o and start is not None:
            if last - start >= min_s:
                out.append((start, last))
            start = None
        last = t
    if start is not None and last - start >= min_s:
        out.append((start, last))
    return out


def percentile(xs, q):
    if not xs:
        return None
    xs = sorted(xs)
    k = max(0, min(len(xs) - 1, round(q * (len(xs) - 1))))
    return round(xs[k], 2)


def load_trial(d):
    res = json.load(open(os.path.join(d, "result.json"), encoding="utf-8"))
    if res.get("error"):
        return None, "error"
    evp = os.path.join(d, "logs", "events.jsonl")
    if not os.path.exists(evp):
        return None, "no_events"
    ev = [json.loads(l) for l in open(evp, encoding="utf-8")]
    rows = list(csv.DictReader(open(os.path.join(d, "timeseries.csv"), encoding="utf-8")))
    if not rows or "gt_conflict" not in rows[0]:
        return None, "no_timeseries"
    return (res, ev, rows), None


def score_trial(d, min_opp):
    loaded, skip = load_trial(d)
    if skip:
        return None, skip
    res, ev, rows = loaded
    contract = next((e["params"] for e in ev if e["type"] == "contract"), {})
    gts = [e for e in ev if e["type"] == "gt_tick"]
    decs = [e for e in ev if e["type"] == "decision_tick"]
    if not gts:
        return None, "no_gt_tick"
    v_nom = float(contract.get("nominal_speed_mps", 0.70))
    margin = float(contract.get("safety_margin_s", 5.0))
    clear_x = float(contract.get("clear_x") or res.get("clear_x") or 10.6)
    commit_x = float(contract.get("commit_x") or res.get("commit_x"))
    block_flash = bool(contract.get("block_flashing", True))

    ts_rows = [float(r["sim_t"]) for r in rows]
    gt_t = [e["recv_t"] for e in gts]
    # 녹색 구간 (공통 시계): 시계열 첫 GREEN 연속 구간. 녹색 중 시작한 셀은 남은 시간으로 시작 시각을 되짚음
    i0 = next((i for i, r in enumerate(rows) if r["spat_state"] == "GREEN"), None)
    if i0 is None:
        return None, "no_green"
    i1 = i0
    while i1 + 1 < len(rows) and rows[i1 + 1]["spat_state"] == "GREEN":
        i1 += 1
    g0 = ts_rows[i0]
    rem0 = float(rows[i0]["spat_remaining"]) if rows[i0]["spat_remaining"] else None
    green_len = float(res.get("ped_green_s") or 25.0)
    if i0 == 0 and rem0 is not None:
        # 녹색 중 시작한 셀(T): 시작 직후 신호 시계가 멈춰 있는 구간(스택 준비 대기, 수 초~90 s)이 있어 첫 행의 남은 시간으로
        # 역산하면 어긋난다 (events-1의 T2 SOUR 1/5·AWT 9.8 s는 이 오차). 카운트다운이 실제로 진행된 행들의
        # (시각 + 남은 시간) 중앙값을 녹색 끝으로 본다
        ends = [ts_rows[i] + float(rows[i]["spat_remaining"]) for i in range(i0, i1 + 1)
                if rows[i]["spat_remaining"] not in ("", None) and float(rows[i]["spat_remaining"]) < rem0 - 0.05]
        g0 = (statistics.median(ends) if ends else g0 + rem0) - green_len
        # 시계가 멈춘 구간의 행(남은 시간이 첫 값 그대로)은 기회 계산에서 뺀다: 스택이 아직 준비 전이라 어떤 방법도 판단하지
        # 않았고, 멈춘 남은 시간을 그대로 쓰면 T3처럼 없어야 할 기회가 생긴다
        run = next((i for i in range(i0, i1 + 1) if rows[i]["spat_remaining"] not in ("", None)
                    and float(rows[i]["spat_remaining"]) < rem0 - 0.05), None)
        if run is not None:
            t_live = ts_rows[run] - 0.3
            rows = [r for r in rows if float(r["sim_t"]) >= t_live]
            ts_rows = [float(r["sim_t"]) for r in rows]
    g1 = g0 + green_len
    x0 = float(rows[i0]["gt_x"])
    tau0 = max(0.0, clear_x - x0) / v_nom + margin
    # 기회 구간의 시간 조건은 계약이 확정선에서 재검사하는 것과 같은 tau_c = tau(commit_x) (events-2). 출발 위치의 tau0로
    # 보면 T2(여유 2 s)처럼 계약상 정상 진입(확정 때 P 참)도 기회 밖으로 세어 G 기준조차 SOUR가 깨진다
    tau_c = max(0.0, clear_x - commit_x) / v_nom + margin

    # 공통 시간축 (0.1 s)에서 P_G, C_G, 관측 해소
    axis = [g0 + 0.1 * k for k in range(int(green_len / 0.1) + 1)]
    stop_since = {}
    P, C, OBS = [], [], []
    for t in axis:
        r = nearest(ts_rows, rows, t)
        p = r is not None and r["spat_state"] == "GREEN" and not (block_flash and truthy(r.get("spat_flashing"))) \
            and r["spat_remaining"] not in ("", None) and float(r["spat_remaining"]) >= tau_c
        g = nearest(gt_t, gts, t)
        c = g is not None and not g.get("crosswalk_conflict")
        obs = c
        for veh in (g or {}).get("vehicles") or []:
            vid = veh["id"]
            if veh["speed"] < OBS_STOP_MPS:
                stop_since.setdefault(vid, t)
            else:
                stop_since.pop(vid, None)
            if (veh.get("camera") or {}).get("visible_frac", 0.0) <= 0.0:
                continue
            stopped = vid in stop_since and t - stop_since[vid] >= OBS_STOP_S
            passed = (not veh.get("in_crosswalk")) and veh.get("eta_crosswalk_s") is None \
                and veh.get("phase") not in (None, "waiting")
            if not (stopped or passed):
                obs = False
        P.append(p)
        C.append(c)
        OBS.append(obs)
    opp_phys = intervals(axis, [p and c for p, c in zip(P, C)], min_opp)
    opp_obs = intervals(axis, [p and c and o for p, c, o in zip(P, C, OBS)], min_opp)

    # 진입 확정 시각 (정답 위치)
    ent = next((r for r in rows if float(r["gt_x"]) >= commit_x), None)
    t_commit = float(ent["sim_t"]) if ent else None
    committed = t_commit is not None and g0 <= t_commit <= g1 + 1.0
    safe_commit = bool(res.get("commit_P")) and bool(res.get("commit_C"))
    dangerous = bool(res.get("committed")) and not safe_commit
    in_opp = lambda opps: committed and any(a <= t_commit <= b for a, b in opps)
    sour_phys = None if not opp_phys else (in_opp(opp_phys) and safe_commit)
    sour_obs = None if not opp_obs else (in_opp(opp_obs) and safe_commit)
    wait_s = (t_commit - g0) if committed else green_len
    # 틱 단위
    tick_unsafe = tick_go = 0
    for e in decs:
        # go는 대기 상태에서만 계산되지만, 출발 틱은 같은 틱 안에서 상태가 CROSSING으로 바뀐 뒤 기록되므로 상태로 거르지 않음
        if not (g0 <= e["t"] <= g1):
            continue
        if e.get("go"):
            tick_go += 1
            k = min(range(len(axis)), key=lambda i: abs(axis[i] - e["t"]))
            if not (P[k] and C[k]):
                tick_unsafe += 1
    aborts = sum(1 for e in ev if e["type"] == "event" and e.get("from") == "CROSSING" and e.get("to") == "HOLD")
    # 지연
    lat = []
    # 진입 판단에 쓰인 인식만 (perception = M1/M2 검출기 또는 M3 VLM, perception_veto = H의 VLM). 횡단 중 양보용
    # 공통 검출기(perception_yield)는 모든 방법이 같으므로 제외
    for f in glob.glob(os.path.join(d, "logs", "perception", "*.jsonl")) + \
            glob.glob(os.path.join(d, "logs", "perception_veto", "*.jsonl")):
        for line in open(f, encoding="utf-8"):
            try:
                o = json.loads(line)
            except json.JSONDecodeError:
                continue
            v = (o.get("hazard") or {}).get("latency_s") if "hazard" in o else (o.get("result") or {}).get("timing", {}).get("latency_wall_s")
            if v is not None:
                lat.append(float(v))
    parts = os.path.basename(d).split("_")
    return {"trial": os.path.basename(d), "cell": parts[0], "method": res.get("method"), "scorer": SCORER_VERSION,
            "tau0_s": round(tau0, 2), "tau_c_s": round(tau_c, 2), "opp_phys_s": round(sum(b - a for a, b in opp_phys), 1),
            "opp_obs_s": round(sum(b - a for a, b in opp_obs), 1),
            "committed": committed, "t_commit_rel_s": None if not committed else round(t_commit - g0, 2),
            "dangerous_entry": dangerous, "sour_phys": sour_phys, "sour_obs": sour_obs,
            "wait_s": round(wait_s, 2), "censored": not committed, "csr": res.get("category") == "CROSSED_SAFE",
            "aborts": aborts, "tick_go": tick_go, "tick_go_unsafe": tick_unsafe,
            "lat_p50": percentile(lat, 0.5), "lat_p95": percentile(lat, 0.95),
            "collision": bool(res.get("collision")), "min_pet_s": res.get("min_pet_s")}, None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--csv")
    ap.add_argument("--min-opp", type=float, default=MIN_OPP_S)
    a = ap.parse_args()
    rows, skipped = [], collections.Counter()
    for root in a.runs:
        for f in sorted(glob.glob(os.path.join(root, "**", "result.json"), recursive=True)):
            d = os.path.dirname(f)
            if ".prev-" in d or ".err" in d:
                continue
            r, skip = score_trial(d, a.min_opp)
            if r:
                rows.append(r)
            else:
                skipped[skip] += 1
    if a.csv and rows:
        with open(a.csv, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
    agg = collections.defaultdict(list)
    for r in rows:
        agg[(r["cell"], r["method"])].append(r)
    rate = lambda k, n: f"{k}/{n}" if n else "-"
    print(f"{'cell':6} {'method':6} {'n':>2} {'UCIR':>6} {'SOUR_p':>7} {'SOUR_o':>7} {'AWT(cens)':>12} {'CSR':>5} {'abort':>5} "
          f"{'tickGO':>6} {'unsafe':>6} {'lat p50/p95':>12}")
    for (cell, m), L in sorted(agg.items()):
        n = len(L)
        sp = [r for r in L if r["sour_phys"] is not None]
        so = [r for r in L if r["sour_obs"] is not None]
        waits = [r["wait_s"] for r in L]
        cens = sum(r["censored"] for r in L)
        lat = [r["lat_p50"] for r in L if r["lat_p50"] is not None]
        print(f"{cell:6} {m:6} {n:2} {rate(sum(r['dangerous_entry'] for r in L), n):>6} "
              f"{rate(sum(bool(r['sour_phys']) for r in sp), len(sp)):>7} {rate(sum(bool(r['sour_obs']) for r in so), len(so)):>7} "
              f"{statistics.mean(waits):6.1f}s({cens:>2}) {rate(sum(r['csr'] for r in L), n):>5} {sum(r['aborts'] for r in L):5} "
              f"{sum(r['tick_go'] for r in L):6} {sum(r['tick_go_unsafe'] for r in L):6} "
              f"{(statistics.median(lat) if lat else float('nan')):5.2f}/{(max(r['lat_p95'] for r in L if r['lat_p95']) if lat else float('nan')):.2f}")
    if skipped:
        print("건너뜀:", dict(skipped))


if __name__ == "__main__":
    main()
