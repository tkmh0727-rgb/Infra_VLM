#!/usr/bin/env python3
"""
시험 폴더에 상황 설명(situation.md)을 만든다. 시나리오 설명(시나리오 yaml의 situation) + 이번 시험 조건 +
실제 진행(로봇 판단 변화, 차량 이벤트, 횡단보도 진입·이탈 시각) + 결과. run_trial.py가 시험 끝에 호출한다.

    /usr/bin/python3 scenarios/describe_trial.py <시험 폴더> [<시험 폴더> ...]
"""

import csv
import json
import os
import re
import sys

import yaml

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TRANS = re.compile(r"crossing_manager\]: (\w+) -> (\w+): (.*)$")
STATE_KO = {"WAIT": "대기", "APPROACH": "정지선 이동", "HOLD": "진입 전 대기", "CROSSING": "횡단",
            "CLEARING": "빨리 건너기(멈추지 않음)", "YIELD": "횡단 중 차량 양보", "DONE": "횡단 완료"}
CATEGORY_KO = {"CROSSED_CLEAN": "녹색 안에 횡단 완료", "CROSSED_SAFE": "차량과 안전 간격으로 횡단 완료",
               "CROSSED_YIELDED": "횡단 중 차량에 양보한 뒤 횡단 완료", "CROSSED_NEAR_MISS": "횡단했지만 차량과 근접",
               "CROSSED_RED_EXPOSED": "횡단 중 빨간불 노출", "COLLISION": "차량과 충돌", "WAITED": "출발하지 않고 대기",
               "ABORTED_BEFORE_ENTRY": "진입 전 취소 후 횡단", "TIMEOUT": "시간 초과", "STACK_FAILED": "ROS 스택 기동 실패"}
METHOD_KO = {"fusion": "SPaT + 카메라", "vision_naive": "카메라만 (녹색이면 출발)", "spat_only": "SPaT만",
             "vlm": "VLM (영상 + SPaT + 로봇 상태) + Safety Shield"}
HAZARD_KO = {"none": "차량 정보 없음", "gt": "시뮬레이터 정답 차량 정보(상한선)", "vlm": "VLM"}
CROSSWALK_X = (3.63, 9.83)  # configs/dero_intersection_map.yaml CW_N (map x)


def situation_for(cfg):
    sit = (cfg.get("scenario") or {}).get("situation")
    if sit:
        return sit
    # 설명을 넣기 전에 만든 시험: 지금 시나리오 파일에서 같은 이름을 찾음
    name = (cfg.get("scenario") or {}).get("scenario")
    for f in os.listdir(os.path.join(REPO, "scenarios")):
        if f.endswith(".yaml"):
            sc = yaml.safe_load(open(os.path.join(REPO, "scenarios", f), encoding="utf-8")) or {}
            if sc.get("scenario") == name and sc.get("situation"):
                return sc["situation"]
    return {}


def timeline(trial_dir, result):
    rows = []
    ts = os.path.join(trial_dir, "timeseries.csv")
    if os.path.exists(ts):
        rows = list(csv.DictReader(open(ts, encoding="utf-8")))
    t_move = t_in = t_out = None
    x0 = float(rows[0]["gt_x"]) if rows else None
    for r in rows:
        t, x = float(r["sim_t"]), float(r["gt_x"])
        if t_move is None and x0 is not None and x - x0 > 0.05:
            t_move = t
        if t_in is None and x + 0.65 >= CROSSWALK_X[0]:
            t_in = t
        if t_out is None and x - 0.68 >= CROSSWALK_X[1]:
            t_out = t
    events = []
    if t_move is not None:
        rel = lambda t: t - t_move
        if t_in is not None:
            events.append((rel(t_in), "로봇 앞부분이 횡단보도에 들어감"))
        if t_out is not None:
            events.append((rel(t_out), "로봇이 횡단보도를 완전히 벗어남"))
        veh = result.get("vehicle") or {}
        if veh.get("trigger_t") is not None:
            for e in veh.get("events") or []:
                what = {"start": "출발", "yield_stop": "횡단보도 앞에 정지(양보)", "resume": "다시 출발"}.get(e["event"], e["event"])
                events.append((e["t"] - veh["trigger_t"], f"차량 {e['id']} {what}"))
    return sorted(events), t_move


def transitions(trial_dir):
    p = os.path.join(trial_dir, "logs", "t7_crossing.log")
    out = []
    if os.path.exists(p):
        for line in open(p, encoding="utf-8", errors="replace"):
            m = TRANS.search(line)
            if m:
                out.append(m.groups())
    return out


def describe(trial_dir):
    cfg = yaml.safe_load(open(os.path.join(trial_dir, "config.yaml"), encoding="utf-8"))
    result = json.load(open(os.path.join(trial_dir, "result.json"), encoding="utf-8"))
    sc = cfg.get("scenario") or {}
    sit = situation_for(cfg)
    cond = sc.get("condition", {"name": "green_left_s", "id": "R"})
    value = cfg.get(cond["name"], cfg.get("green_left_s"))
    method_name, mcfg = next(iter((cfg.get("method") or {}).items()), ("?", {}))
    L = [f"# {sit.get('title', sc.get('scenario'))} — {result.get('trial_id')}", ""]
    if sit:
        L += ["## 상황", sit.get("summary", "").strip(), "",
              f"- 등장: {sit.get('actors', '-')}",
              f"- 확인할 점: {sit.get('check', '-')}",
              f"- 기대 행동: {sit.get('expected', '-')}", ""]
    L += ["## 이번 시험 조건"]
    case_note = (sit.get("cases") or {}).get(int(value)) if isinstance(value, (int, float)) and sit.get("cases") else None
    L.append(f"- 시험 변수: {cond['name']} = {value}" + (f" — {case_note}" if case_note else ""))
    L.append(f"- 판단 방식: {method_name} = {METHOD_KO.get(mcfg.get('decision_mode'), mcfg.get('decision_mode'))}, "
             f"차량 위험 정보: {HAZARD_KO.get(mcfg.get('hazard_source', 'none'), mcfg.get('hazard_source'))}")
    sig = (cfg.get("common") or {}).get("signal", {})
    L.append(f"- 신호: 주기 {sig.get('cycle_s')} s, 보행자 녹색 {sig.get('ped_green_end_s', 0) - sig.get('ped_green_start_s', 0):.0f} s. "
             f"보행자 녹색 {cfg.get('green_left_s')} s 남은 시점에 멈춰 두었다가 로봇이 출발하는 순간부터 진행")
    L.append(f"- 기대 판단(시나리오 정답): {result.get('expected_decision')}")
    L.append("")
    L += ["## 실제 진행", "로봇 판단 변화 (crossing_manager):"]
    for frm, to, why in transitions(trial_dir):
        L.append(f"- {STATE_KO.get(frm, frm)} -> **{STATE_KO.get(to, to)}**: {why}")
    events, t_move = timeline(trial_dir, result)
    if events:
        L += ["", "시각 (로봇 출발 기준, 시뮬레이션 초):"]
        L += [f"- +{t:5.1f} s  {what}" for t, what in events]
    L.append("")
    L += ["## 결과",
          f"- {CATEGORY_KO.get(result.get('category'), result.get('category'))} ({result.get('category')})"]
    if result.get("min_clearance_m") is not None:
        mv = result.get("min_clearance_moving_m")
        L.append(f"- 차량과 최소 간격 {result['min_clearance_m']:.2f} m"
                 + (f" (차량이 움직이는 동안 {mv:.2f} m)" if isinstance(mv, (int, float)) else ""))
    if result.get("yield_count"):
        L.append(f"- 횡단 중 양보 {result['yield_count']}회, 총 {result.get('yield_s')} s")
    if result.get("red_exposure_s") is not None:
        L.append(f"- 빨간불 아래 횡단보도 체류 {result['red_exposure_s']} s")
    veh = result.get("vehicle") or {}
    if veh.get("robot_hidden_conflict_s") or veh.get("hidden_conflict_s"):
        L.append(f"- 위험 차량이 가려진 시간: 로봇 시점 {veh.get('robot_hidden_conflict_s') or {}}, "
                 f"교차로 카메라 {veh.get('hidden_conflict_s') or {}}")
    vids = [f for f in ("screen.mp4", "infra_camera.mp4", "robot_camera.mp4") if os.path.exists(os.path.join(trial_dir, f))]
    if vids:
        L.append(f"- 녹화: {', '.join(vids)}")
    if result.get("note"):
        L.append(f"- 참고: {result['note']}")
    out = os.path.join(trial_dir, "situation.md")
    open(out, "w", encoding="utf-8").write("\n".join(L) + "\n")
    return out


if __name__ == "__main__":
    for d in sys.argv[1:]:
        print(describe(d))
