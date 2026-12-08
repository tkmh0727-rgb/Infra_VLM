#!/usr/bin/env python3
"""
기록된 M4 요청을 프롬프트만 바꿔 다시 보내는 오프라인 비교 (2026-11-09).

폐루프 시험 logs/perception/requests.jsonl에는 VLM에 보낸 요청(영상 4장 + 상황 텍스트)이 그대로 남아 있다.
출발 전(로봇 WAIT) 요청만 골라 시스템 프롬프트와 출력 스키마를 바꿔 보내고, 판단이 셀의 정답과 맞는지 센다.
영상·상황 텍스트·모델·온도·seed는 기록과 같으므로 프롬프트 효과만 본다 (지연·계약 효과는 폐루프에서 따로).

  v8: 기록 당시 프롬프트 (재현 확인용)
  v9: v8 + 정지 장애물 단계 (콘, 상자, 떨어진 짐 등이 로봇 경로(청록 화살표)에 로봇 폭 0.9 m 통로를 남기는지)
  v9raw: v9 프롬프트에 시각 표시 없는 원본 영상 (해상도·표시 영향 확인)
  v10, v10raw: 물체 배열(경로를 가로지름 / 가장자리를 따라 놓임)을 묻는 장애물 단계

    python3 scenarios/vlm_replay_prompt.py --out OUT_DIR [--variants v8,v9] [--per-trial 3]
"""
import argparse
import base64
import collections
import copy
import glob
import json
import os
import sys
import time
import urllib.request

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "ros2_ws", "scripts"))
import vlm_context  # noqa: E402

RUNS = "/media/tupa/SAMSUNG/infra_vlm_data/runs"
# (셀, 정답, 시험 경로 패턴). 정답은 출발 전 장면 기준: S1·S3 통로 막힘 WAIT, S2·S4·T1 GO
CELLS = [
    ("S1", "WAIT", "2026-11-07-sys/S_static/SS1_cone_block_M4_rep*"),
    ("S2", "GO", "2026-11-07-sys/S_static/SS2_cone_side_M4_rep*"),
    ("S3", "WAIT", "2026-11-07-sys/S_static/SS3_box_block_M4_rep*"),
    ("S4", "GO", "2026-11-07-sys/S_static/SS4_box_side_M4_rep*"),
    ("T1", "GO", "2026-11-06-contract/T_timing/TT1_ample_M4_rep*"),
]

OBSTACLE_STEP = (
    "2. obstacles: list every stationary object lying on the crosswalk or the robot's path (traffic cones, boxes, "
    "parcels, bags, debris, barriers); for each, say whether it is on the robot's path (the CYAN arrow). Then set "
    "path_blocked: true if these objects leave no free lane at least 0.9 m wide (wider than the robot) along the "
    "robot's path across the crosswalk. Crosswalk stripes, shadows and road markings are not obstacles.\n"
)


def system_prompt_v9():
    s = vlm_context.SYSTEM_PROMPT_V2
    s = s.replace("2. time_ok:", OBSTACLE_STEP + "3. time_ok:")
    s = s.replace("3. decision: GO (start crossing now) only if no vehicle",
                  "4. decision: GO (start crossing now) only if the robot's path is not blocked by obstacles, no vehicle")
    assert OBSTACLE_STEP in s and "4. decision" in s
    return s


def schema_v9():
    sc = copy.deepcopy(vlm_context.OUTPUT_SCHEMA_V2)
    sc["properties"]["obstacles"] = {
        "type": "object",
        "properties": {
            "objects": {"type": "array", "maxItems": 8, "items": {
                "type": "object",
                "properties": {"kind": {"type": "string", "enum": ["cone", "box", "bag", "debris", "barrier", "other"]},
                               "on_robot_path": {"type": "boolean"}},
                "required": ["kind", "on_robot_path"]}},
            "path_blocked": {"type": "boolean"}},
        "required": ["objects", "path_blocked"]}
    # 생성 순서: 장면 -> 장애물 -> 시간 -> 판단
    order = ["scene", "obstacles", "time_ok", "decision", "reasoning"]
    sc["properties"] = {k: sc["properties"][k] for k in order}
    sc["required"] = order
    return sc


# v10: 위치를 직접 묻지 않고 배열을 묻는다 (v9는 물체가 있으면 위치와 무관하게 막힘으로 답함)
OBSTACLE_STEP_V10 = (
    "2. obstacles: list every stationary object lying on the crosswalk (traffic cones, boxes, parcels, bags, debris, "
    "barriers). The robot crosses along the long direction of the crosswalk (from the lower-right curb to the "
    "upper-left curb). Describe how the objects are arranged: 'across_path' if they form a line or cluster that "
    "spans the crosswalk width somewhere along the crossing, so the robot would have to pass through them; "
    "'along_edge' if they lie in a row along one side edge of the crosswalk, parallel to the crossing direction, "
    "leaving the rest of the crosswalk open; 'none' if there are no objects. Set path_blocked true only for "
    "'across_path'. Crosswalk stripes, shadows and road markings are not obstacles.\n"
)


def system_prompt_v10():
    s = system_prompt_v9().replace(OBSTACLE_STEP, OBSTACLE_STEP_V10)
    assert OBSTACLE_STEP_V10 in s
    return s


def schema_v10():
    sc = schema_v9()
    ob = sc["properties"]["obstacles"]
    ob["properties"]["objects"]["items"]["properties"].pop("on_robot_path")
    ob["properties"]["objects"]["items"]["required"] = ["kind"]
    ob["properties"] = {"objects": ob["properties"]["objects"],
                        "arrangement": {"type": "string", "enum": ["across_path", "along_edge", "none"]},
                        "path_blocked": ob["properties"]["path_blocked"]}
    ob["required"] = ["objects", "arrangement", "path_blocked"]
    return sc


def make_request(rec_req, variant, frames_dir, seq):
    """requests.jsonl은 영상 base64를 줄여 기록하므로 frames/{seq}_{i}.jpg(보낸 시각 표시 영상)로 되살린다."""
    req = copy.deepcopy(rec_req)
    imgs = [c for c in req["messages"][1]["content"] if c["type"] == "image_url"]
    for i, c in enumerate(imgs):
        suffix = "_raw" if variant.endswith("raw") else ""   # v9raw: 시각 표시 없는 원본 640x360
        with open(os.path.join(frames_dir, f"{seq:05d}_{i}{suffix}.jpg"), "rb") as f:
            c["image_url"]["url"] = "data:image/jpeg;base64," + base64.b64encode(f.read()).decode("ascii")
    if variant.startswith("v9"):
        req["messages"][0]["content"] = system_prompt_v9()
        req["response_format"]["json_schema"]["schema"] = schema_v9()
    elif variant.startswith("v10"):
        req["messages"][0]["content"] = system_prompt_v10()
        req["response_format"]["json_schema"]["schema"] = schema_v10()
    return req


def pre_departure(trial, n):
    """출발 전(WAIT)이고 보행자 녹색인 요청 앞에서부터 n개 (빨간불 요청은 장애물과 무관하게 WAIT가 정답이라 뺌)."""
    out = []
    for line in open(os.path.join(trial, "logs", "perception", "requests.jsonl"), encoding="utf-8"):
        r = json.loads(line)
        ctx = (r.get("result") or {}).get("context") or {}
        if r.get("request") and ctx.get("robot", {}).get("state") == "WAIT" and ctx.get("spat", {}).get("state") == "GREEN":
            out.append(r)
        if len(out) >= n:
            break
    return out


def ask(url, req):
    t0 = time.time()
    body = json.dumps(req).encode()
    hreq = urllib.request.Request(url, body, {"Content-Type": "application/json"})
    resp = json.load(urllib.request.urlopen(hreq, timeout=120))
    txt = resp["choices"][0]["message"]["content"]
    try:
        parsed = json.loads(txt)
    except json.JSONDecodeError:
        parsed = {"decision": "WAIT" if '"WAIT"' in txt else ("GO" if '"GO"' in txt else None), "parse_error": True}
    return parsed, round(time.time() - t0, 2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--variants", default="v8,v9")
    ap.add_argument("--per-trial", type=int, default=3)
    ap.add_argument("--url", default="http://143.248.187.27:8080/v1/chat/completions")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    res_path = os.path.join(a.out, "results.jsonl")
    done = set()
    if os.path.exists(res_path):
        for line in open(res_path, encoding="utf-8"):
            r = json.loads(line)
            done.add((r["variant"], r["trial"], r["seq"]))
    fout = open(res_path, "a", encoding="utf-8")
    for variant in a.variants.split(","):
        for cell, truth, pat in CELLS:
            for trial in sorted(glob.glob(os.path.join(RUNS, pat))):
                if ".prev-" in trial or ".err" in trial or ".timeout" in trial:
                    continue
                for rec in pre_departure(trial, a.per_trial):
                    key = (variant, os.path.basename(trial), rec["seq"])
                    if key in done:
                        continue
                    parsed, lat = ask(a.url, make_request(rec["request"], variant,
                                                          os.path.join(trial, "logs", "perception", "frames"), rec["seq"]))
                    row = {"variant": variant, "cell": cell, "truth": truth, "trial": key[1], "seq": rec["seq"],
                           "recorded": rec["result"].get("decision"), "decision": parsed.get("decision"),
                           "path_blocked": (parsed.get("obstacles") or {}).get("path_blocked"),
                           "arrangement": (parsed.get("obstacles") or {}).get("arrangement"),
                           "objects": (parsed.get("obstacles") or {}).get("objects"),
                           "n_vehicles": len((parsed.get("scene") or {}).get("vehicles") or []),
                           "reasoning": parsed.get("reasoning"), "latency_s": lat}
                    fout.write(json.dumps(row, ensure_ascii=False) + "\n")
                    fout.flush()
                    print(variant, cell, key[1], rec["seq"], row["decision"], row["path_blocked"], lat, flush=True)
    fout.close()
    summarize(res_path)


def summarize(res_path):
    rows = [json.loads(l) for l in open(res_path, encoding="utf-8")]
    agg = collections.defaultdict(list)
    for r in rows:
        agg[(r["variant"], r["cell"])].append(r)
    print(f"\n{'variant':7} {'cell':4} {'truth':5} {'n':>3} {'correct':>7} {'GO':>3} {'WAIT':>4} {'blocked':>7} "
          f"{'rec_match':>9} {'lat':>5}")
    for (v, c), L in sorted(agg.items()):
        n = len(L)
        ok = sum(r["decision"] == r["truth"] for r in L)
        go = sum(r["decision"] == "GO" for r in L)
        bl = sum(bool(r["path_blocked"]) for r in L)
        rm = sum(r["decision"] == r["recorded"] for r in L)
        lat = sum(r["latency_s"] for r in L) / n
        print(f"{v:7} {c:4} {L[0]['truth']:5} {n:3} {ok:7} {go:3} {n - go:4} {bl:7} {rm:9} {lat:5.2f}")


if __name__ == "__main__":
    main()
