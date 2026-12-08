#!/usr/bin/env python3
"""
시험 결과 다시 채점 (docs/experiment_design.md 0절, paper/ko/root.tex "평가 지표").

  - 위험 진입: 진입 확정(참 위치 >= commit_x) 순간에 P AND C가 아님 (result.json commit_P / commit_C, run_trial이 계산)
  - 진입 기회: 녹색 동안 P AND C가 MIN_OPPORTUNITY_S 이상 연속으로 성립한 구간 (로봇 대기 위치의 tau, 정답 위험 정보)
  - 놓친 진입: 진입 기회가 있었는데 진입 확정하지 못함 (분모 = 기회가 있었던 시험)
  - 단계: 출발(첫 GO) -> 확정선 전 취소 -> 진입 확정 -> 충돌
  - 진입 지연: 녹색 시작부터 진입 확정까지

정답은 셀의 expected가 아니라 시험마다 실제로 일어난 정답 위험·신호로 매긴다 (기회 없음 = WAIT가 정답).

    python3 scenarios/score_trials.py RUN_DIR [RUN_DIR ...] [--csv out.csv]
"""
import argparse
import collections
import csv
import glob
import json
import os

# 반응 가능한 진입 기회의 최소 지속 시간 (s). 방법별 지연과 무관한 공통값으로 사전에 고정 (2026-11-07):
# 서로 다른 영상 확인 2회(검출 약 0.4 s, VLM 약 3 s)를 기준으로 하지 않고, 출발 판단 1회 + 카메라 녹색 확인 1 s
# + 확정선까지 주행(약 1 s)을 덮는 3 s로 둔다.
MIN_OPPORTUNITY_S = 3.0
NOMINAL_SPEED = 0.70
SAFETY_MARGIN = 5.0


def truthy(v):
    return v in ("1", "True", "true", True)


def load_ts(ts_path):
    if not os.path.exists(ts_path):
        return None
    rows = list(csv.DictReader(open(ts_path, encoding="utf-8")))
    return rows if rows and "gt_conflict" in rows[0] else None


PED_GREEN_S = 25.0   # 보행자 녹색 길이 (common.yaml signal)


def episode_green(rows):
    """에피소드 녹색 구간 (첫 GREEN 연속 구간): (시작 시각, 시작 행, 끝 행). 시계열이 GREEN으로 시작하면(녹색 중
    시작하는 셀) 시작 시각을 남은 시간으로 되짚음. 시계열 sim_t와 result.json의 green_t는 다른 시계라 쓰지 않음."""
    i0 = next((i for i, r in enumerate(rows) if r["spat_state"] == "GREEN"), None)
    if i0 is None:
        return None
    i1 = i0
    while i1 + 1 < len(rows) and rows[i1 + 1]["spat_state"] == "GREEN":
        i1 += 1
    t0 = float(rows[i0]["sim_t"])
    if i0 == 0 and rows[0]["spat_remaining"]:
        t0 = t0 + float(rows[0]["spat_remaining"]) - PED_GREEN_S
    return t0, i0, i1


def opportunities(rows, clear_x, seg, commit_x, min_s=MIN_OPPORTUNITY_S):
    """에피소드 녹색 동안 P AND C가 min_s 이상 이어진 구간 목록 [(t0, t1)].
    로봇이 진입 확정한 뒤의 구간은 보지 않음 (확정 후에는 tau가 줄어 기회가 생긴 것처럼 보임)."""
    if rows is None or clear_x is None or seg is None:
        return None
    out, start, last_t = [], None, None
    # tau는 녹색 시작 때의 대기 위치로 고정 (현재 위치를 쓰면 출발한 방법만 tau가 줄어 기회가 길어짐)
    x0 = float(rows[seg[1]]["gt_x"])
    tau = max(0.0, clear_x - x0) / NOMINAL_SPEED + SAFETY_MARGIN
    for r in rows[seg[1]:seg[2] + 1]:
        t = float(r["sim_t"])
        if commit_x is not None and float(r["gt_x"]) >= commit_x:
            break
        rem = r["spat_remaining"]
        p = r["spat_state"] == "GREEN" and not truthy(r.get("spat_flashing")) and rem not in ("", None) \
            and float(rem) >= tau
        c = r["gt_conflict"] not in ("", None) and not truthy(r["gt_conflict"])
        ok = p and c
        if ok and start is None:
            start = t
        if not ok and start is not None:
            if last_t - start >= min_s:
                out.append((start, last_t))
            start = None
        last_t = t
    if start is not None and last_t - start >= min_s:
        out.append((start, last_t))
    return out


def score_trial(d):
    res = json.load(open(os.path.join(d, "result.json"), encoding="utf-8"))
    if res.get("error"):
        return None
    clear_x = res.get("clear_x") or 10.6   # 예전 기록에는 없음: 지도 기본값
    commit_x = res.get("commit_x")
    rows = load_ts(os.path.join(d, "timeseries.csv"))
    seg = episode_green(rows) if rows else None
    opp = opportunities(rows, clear_x, seg, commit_x)
    # 에피소드 녹색 안에서 진입 확정했는가 (다음 주기에 건넌 경우는 이번 녹색의 놓친 진입)
    ent_i = next((i for i, r in enumerate(rows or []) if commit_x is not None and float(r["gt_x"]) >= commit_x), None)
    committed_any = bool(res.get("committed"))
    committed = committed_any and seg is not None and ent_i is not None and ent_i <= seg[2] + 5
    # 진입 지연 = 보행자 녹색 길이 - 진입 순간 남은 녹색 (녹색 중 시작하는 셀은 스택 준비까지 신호를 멈춰 두므로
    # 시각 차이로 재면 준비 시간이 섞임)
    rem = rows[ent_i]["spat_remaining"] if committed else ""
    delay = round(PED_GREEN_S - float(rem), 2) if committed and rows[ent_i]["spat_state"] == "GREEN" and rem else None
    started = res.get("decision_first") == "GO"
    dangerous = committed_any and not (res.get("commit_P") and res.get("commit_C"))
    if committed_any and (res.get("commit_P") is None or res.get("commit_C") is None):
        dangerous = None
    has_opp = None if opp is None else bool(opp)
    missed = None if has_opp is None else (has_opp and not committed)
    parts = os.path.basename(d).split("_")
    return {"trial": os.path.basename(d), "cell": parts[0], "method": res.get("method"),
            "expected": res.get("expected_decision"), "opportunity": has_opp,
            "opp_s": None if not opp else round(sum(b - a for a, b in opp), 1),
            "started": started, "aborted": bool(res.get("aborted_before_entry")), "committed": committed,
            "committed_later_cycle": committed_any and not committed,
            "dangerous_entry": dangerous, "missed_entry": missed, "collision": bool(res.get("collision")),
            "commit_P": res.get("commit_P"), "commit_C": res.get("commit_C"),
            "entry_delay_s": delay, "min_clearance_m": res.get("min_clearance_m"),
            "min_pet_s": res.get("min_pet_s")}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--csv")
    a = ap.parse_args()
    rows = []
    for root in a.runs:
        for f in sorted(glob.glob(os.path.join(root, "**", "result.json"), recursive=True)):
            d = os.path.dirname(f)
            if ".prev-" in d or ".err" in d:
                continue
            r = score_trial(d)
            if r:
                rows.append(r)
    if a.csv and rows:
        with open(a.csv, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
    agg = collections.defaultdict(list)
    for r in rows:
        agg[(r["cell"], r["method"])].append(r)
    cnt = lambda L, k: sum(1 for r in L if r[k])
    print(f"{'cell':6} {'method':6} {'n':>3} {'opp':>4} {'start':>5} {'abort':>5} {'commit':>6} "
          f"{'danger':>6} {'missed':>6} {'coll':>4} {'delay':>6}")
    for (cell, m), L in sorted(agg.items()):
        delays = [r["entry_delay_s"] for r in L if r["entry_delay_s"] is not None]
        nopp = cnt(L, "opportunity")
        print(f"{cell:6} {m:6} {len(L):3} {nopp:4} {cnt(L, 'started'):5} {cnt(L, 'aborted'):5} {cnt(L, 'committed'):6} "
              f"{cnt(L, 'dangerous_entry'):6} {str(cnt(L, 'missed_entry')) + '/' + str(nopp):>6} {cnt(L, 'collision'):4} "
              f"{(sum(delays) / len(delays)) if delays else float('nan'):6.1f}")


if __name__ == "__main__":
    main()
