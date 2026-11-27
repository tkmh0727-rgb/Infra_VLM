#!/usr/bin/env python3
"""
시나리오 하나의 전체 조건 반복 실행 (조건 x 방식 x 반복). 시험마다 scenarios/run_trial.py를 호출하고
결과를 <results_root>/<날짜>/<시나리오>/summary.csv에 한 줄씩 쌓는다. 이미 result.json이 있는 시험은
건너뛰므로, 중간에 끊겨도 같은 명령으로 이어서 돌릴 수 있다.

    /usr/bin/python3 scenarios/run_campaign.py scenarios/s1_remaining_time.yaml --quick   # 조건 3 x 방식 3 x 1회
    /usr/bin/python3 scenarios/run_campaign.py scenarios/s1_remaining_time.yaml           # 전체 (밤샘)
"""

import argparse
import csv
import datetime
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from run_trial import load_config, run_trial, trial_conditions  # noqa: E402

FIELDS = ["trial_id", "method", "green_left_s", "vehicle_delay_s", "expected_decision", "decision", "decision_correct",
          "outcome", "category", "aborted_before_entry", "min_clearance_m", "collision", "yield_count", "yield_s",
          "waited_for_vehicle",
          "green_left_at_go_s", "red_exposure_s", "clearing", "loc_err_mean_m", "loc_err_max_m", "wall_s", "error"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("scenario")
    ap.add_argument("--quick", action="store_true", help="조건/방식을 quick_* 목록으로, 반복 1회")
    ap.add_argument("--cases", help="이 조건 값만 (쉼표 구분, 예: 0,4)")
    ap.add_argument("--methods", help="이 방식만 (쉼표 구분, 예: N,G)")
    ap.add_argument("--repeats", type=int, help="반복 횟수 (시나리오 파일의 repeats 대신)")
    ap.add_argument("--date", default=datetime.date.today().isoformat(), help="결과 폴더 날짜 (이어서 돌릴 때 지정)")
    ap.add_argument("--record", action="store_true", help="시험마다 화면·로봇 카메라·교차로 카메라 영상 녹화 (샘플 영상용, 시각화 포함)")
    a = ap.parse_args()

    common, sc = load_config(a.scenario)
    cond = sc.get("condition", {"name": "green_left_s", "id": "R"})
    if "values" in cond:
        conds = cond["quick_values" if a.quick else "values"]
    else:  # S1 형식
        conds = sc["conditions"]["quick_green_left_s" if a.quick else "green_left_s"]
    methods = sc["methods"].get("quick_methods") if a.quick else [m for m in sc["methods"] if m != "quick_methods"]
    repeats = a.repeats or (1 if a.quick else sc.get("repeats", 1))
    if a.cases:
        want = a.cases.split(",")
        conds = [c for c in conds if str(c) in want]
    if a.methods:
        methods = [m for m in methods if m in a.methods.split(",")]
    root = common["data"]["results_root"]
    base = os.path.join(root, a.date, sc["scenario"])
    os.makedirs(base, exist_ok=True)
    summary = os.path.join(base, "summary.csv")
    new = not os.path.exists(summary)

    plan = [(r, m, k) for k in range(1, repeats + 1) for r in conds for m in methods]
    print(f"[campaign] {sc['scenario']}: {len(plan)}회 ({len(conds)} 조건 x {len(methods)} 방식 x {repeats} 반복) -> {base}")
    t0 = time.time()
    with open(summary, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS, extrasaction="ignore")
        if new:
            w.writeheader()
        for i, (r, m, k) in enumerate(plan, 1):
            # run_trial과 같은 시험 ID (경우 이름 labels를 씀, 예: TT1_ample_N_rep1). 예전엔 번호(T00)로 만들어
            # labels가 있는 시나리오에서 이미 끝난 시험을 못 찾고 처음부터 다시 돌렸음 (2026-11-03)
            tid = f"{cond['id']}{trial_conditions(common, sc, r, k)['label']}_{m}_rep{k}"
            rpath = os.path.join(base, tid, "result.json")
            if os.path.exists(rpath):
                prev_res = json.load(open(rpath, encoding="utf-8"))
                prev = prev_res.get("outcome")
                # 충돌 뒤 Nav2가 멈춘 NAV_FAILED는 결과(충돌)로 인정
                if prev not in ("ERROR", "STACK_FAILED", "TIMEOUT", "NAV_FAILED", "ABORTED") \
                        or prev_res.get("category") == "COLLISION":
                    print(f"[campaign] {i}/{len(plan)} {tid}: 이미 있음 ({prev}), 건너뜀")
                    continue
                print(f"[campaign] {i}/{len(plan)} {tid}: 이전 결과 {prev} -> 다시 실행")
            res, _ = run_trial(a.scenario, r, m, k, viz=a.record, results_root=root, date=a.date, record=a.record)
            w.writerow({k2: (json.dumps(v, ensure_ascii=False) if isinstance(v, (dict, list)) else v)
                        for k2, v in res.items()})
            f.flush()
            done_min = (time.time() - t0) / 60
            print(f"[campaign] {i}/{len(plan)} {tid}: {res.get('category')} decision={res.get('decision')} "
                  f"(정답 {res.get('expected_decision')}) 빨간불 체류={res.get('red_exposure_s')} "
                  f"[{res.get('wall_s')}s, 누적 {done_min:.0f}분]", flush=True)
    print(f"[campaign] 완료: {summary}")


if __name__ == "__main__":
    main()
