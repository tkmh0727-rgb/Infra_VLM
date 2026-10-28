#!/usr/bin/env python3
"""
VLM 횡단 판단 오프라인 평가. 실시간 노드와 같은 vlm_context 함수로 요청을 만든다.

입력 (둘 중 하나):
  --requests <log_dir>/requests.jsonl  vlm_decision_node가 남긴 기록 (영상 + 그때의 context)
  --image <jpg> --context <json>       영상 1장과 context 1개
실험:
  ablation  같은 영상·로봇 상태에서 SPaT 있음 / 없음 -> VLM 원래 GO/WAIT 비교 (RQ1)
  sweep     같은 영상에서 SPaT 잔여시간만 바꿈 (--remaining 3 6 10 ...) -> 판단이 적절히 바뀌는지
출력: <out>.jsonl (한 줄 = 한 요청: 실험, 변수, VLM 판단·근거·위험요인, 지연, context)

    /usr/bin/python3 scenarios/vlm_offline_eval.py --image f.jpg --context ctx.json --exp sweep \\
        --server http://localhost:11434/v1/chat/completions --model qwen2.5vl:3b --out sweep
    ... --dry-run   # 서버에 보내지 않고 실제 요청 본문(이미지 제외)과 프롬프트만 출력
"""

import argparse
import copy
import json
import os
import sys
import time
import urllib.request

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "ros2_ws", "scripts"))
import vlm_context as vc  # noqa: E402


def load_inputs(a):
    if a.requests:
        base = os.path.dirname(a.requests)
        for line in open(a.requests, encoding="utf-8"):
            rec = json.loads(line)
            ctx = rec["result"]["context"]
            img = os.path.join(base, "frames", f"{rec['seq']:05d}.jpg")
            if os.path.exists(img):
                yield f"{os.path.basename(base)}/seq{rec['seq']}", open(img, "rb").read(), ctx
    else:
        yield os.path.basename(a.image), open(a.image, "rb").read(), json.load(open(a.context, encoding="utf-8"))


def variants(ctx, exp, remaining_list, state):
    """(이름, 변형 context, include_spat)"""
    spat = {k: v for k, v in ctx["spat"].items() if k not in ("provided", "age_s")} if ctx["spat"].get("provided") else None
    if exp == "ablation":
        yield "with_spat", spat, True
        yield "without_spat", spat, False
    else:
        for r in remaining_list:
            s = dict(spat or {"signal_group": "Pedestrian_South", "stamp_s": ctx["image"].get("stamp_s")})
            s.update(state=state, remaining_s=float(r), min_end_s=float(r), max_end_s=float(r))
            yield f"remaining_{r:g}", s, True


def shield(spat, robot, margin_s, clear_margin_m):
    """crossing_manager.shield_check와 같은 규칙 (VLM과 독립, 항상 실제 SPaT 사용). (OK|BLOCK, 사유)"""
    if not spat:
        return "BLOCK", ["SPaT 없음"]
    if spat.get("state") != "GREEN":
        return "BLOCK", [f"SPaT {spat.get('state')}"]
    need = (robot["distance_to_clear_m"] + clear_margin_m) / robot["nominal_speed_mps"] + margin_s
    if spat.get("remaining_s") is None or spat["remaining_s"] < need:
        return "BLOCK", [f"남은 녹색 {spat.get('remaining_s')}s < 필요 {need:.1f}s"]
    return "OK", []


def ask(server, req, timeout):
    t0 = time.time()
    http = urllib.request.Request(server, data=json.dumps(req).encode(), headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(http, timeout=timeout) as r:
        raw = json.loads(r.read().decode())
    return raw, time.time() - t0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--requests")
    ap.add_argument("--image")
    ap.add_argument("--context")
    ap.add_argument("--exp", choices=["ablation", "sweep"], default="ablation")
    ap.add_argument("--remaining", type=float, nargs="+", default=[3, 6, 10, 15, 20, 25, 30, 35, 40, 50])
    ap.add_argument("--state", default="GREEN", help="sweep에서 쓸 신호 상태")
    ap.add_argument("--server", default="http://localhost:11434/v1/chat/completions")
    ap.add_argument("--model", default="qwen2.5vl:3b")
    ap.add_argument("--robot-state", help="기록된 로봇 주행 상태 대신 쓸 값 (예: WAIT)")
    ap.add_argument("--safety-margin-s", type=float, default=5.0, help="Shield 여유 (crossing_manager safety_margin_s)")
    ap.add_argument("--clear-margin-m", type=float, default=0.09, help="crossing_manager clear_margin_m")
    ap.add_argument("--repeats", type=int, default=1, help="같은 입력 반복 (응답 일관성 확인)")
    ap.add_argument("--timeout", type=float, default=300)
    ap.add_argument("--out", default="vlm_eval")
    ap.add_argument("--extra-body", default="{}",
                    help='서버별 추가 요청 필드 (JSON). 예: llama.cpp 재현성 \'{"cache_prompt": false, "seed": 0}\'')
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args()

    out = None if a.dry_run else open(a.out + ".jsonl", "a", encoding="utf-8")
    for name, jpg, ctx in load_inputs(a):
        if a.robot_state:
            ctx["robot"] = dict(ctx["robot"], state=a.robot_state)
        for var, spat, inc in variants(ctx, a.exp, a.remaining, a.state):
            c = vc.build_context(robot=ctx["robot"], image_meta=ctx["image"], intersection=ctx["intersection"],
                                 spat=spat, include_spat=inc)
            req = dict(vc.build_request(c, jpg, model=a.model), **json.loads(a.extra_body))
            # Shield는 VLM 입력에 SPaT를 줬든 안 줬든 실제(이 변형의) SPaT로 재검사
            sh, sh_why = shield(spat, c["robot"], a.safety_margin_s, a.clear_margin_m)
            if a.dry_run:
                print(f"===== {name} / {var}")
                print(json.dumps(vc.redact_image(req), ensure_ascii=False, indent=2))
                continue
            for k in range(a.repeats):
                try:
                    raw, lat = ask(a.server, req, a.timeout)
                    text = raw["choices"][0]["message"]["content"]
                    res = vc.parse_response(text)
                except Exception as e:
                    text, lat, res = None, None, {"decision": "ERROR", "parse_error": repr(e)}
                row = {"input": name, "exp": a.exp, "variant": var, "include_spat": inc, "repeat": k,
                       "spat": c["spat"], "true_spat": spat, "robot": c["robot"],
                       "decision": res.get("decision"),                       # VLM 원래 판단
                       "shield": sh, "shield_reasons": sh_why,
                       "final_decision": "GO" if (res.get("decision") == "GO" and sh == "OK") else "WAIT",
                       "reasoning": res.get("reasoning"), "risk_factors": res.get("risk_factors"),
                       "scene_description": res.get("scene_description"), "vehicles": res.get("vehicles"),
                       "pedestrians": res.get("pedestrians"), "crosswalk_clear": res.get("crosswalk_clear"),
                       "confidence": res.get("confidence"),
                       "parse_error": res.get("parse_error"), "response_text": text,
                       "prompt_version": vc.PROMPT_VERSION, "latency_s": None if lat is None else round(lat, 2),
                       "model": a.model}
                out.write(json.dumps(row, ensure_ascii=False) + "\n")
                out.flush()
                print(f"{name} {var} #{k}: VLM {row['decision']} / Shield {sh} / final {row['final_decision']} ({row['latency_s']} s) {str(row['reasoning'])[:100]}",
                      flush=True)


if __name__ == "__main__":
    main()
