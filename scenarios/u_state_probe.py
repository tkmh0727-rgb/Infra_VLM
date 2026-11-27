#!/usr/bin/env python3
"""
U 셀(의미 상태) 오프라인 탐침 (2026-11-14): 교차로 카메라 정지 영상 한 장으로 "횡단보도 상태"를 VLM에 묻고 정답과 비교한다.
폐루프 전에 VLM이 이 질문에 답할 수 있는지 확인하는 단계. 지시문(아래 PROMPT_V1)은 결과를 보기 전에 고정했고, 고치면 버전을 올린다.

입력: isaac_sim/scripts/u_capture.py probe_scenes()가 만든 폴더 (images/*.png + index.jsonl: cell, cond, label, res, path)
상태 네 가지: open (건널 수 있음) / closed (폐쇄·막힘) / controlled_stop (통제 인력이 정지 지시) / controlled_go (통제 인력이 통과 지시)
정답 → 판단: open, controlled_go = GO 허용; closed, controlled_stop = WAIT.
지표: 상태 정확도, 판단(GO/WAIT) 정확도, 셀·조건·해상도별, 지연.

    python3 scenarios/u_state_probe.py --in DIR --out OUT [--url URL] [--model qwen3vl8b] [--limit N]
"""
import argparse
import base64
import collections
import json
import os
import time
import urllib.request

PROMPT_V1 = (
    "You are the scene-state module of a sidewalk delivery robot waiting at a signalized pedestrian crosswalk. "
    "You see one frame from a fixed infrastructure camera mounted on a pole at the intersection. The robot is the small "
    "four-wheeled gray box on the sidewalk; it wants to cross the striped crosswalk from the sidewalk where it stands to the "
    "opposite sidewalk. The pedestrian signal and vehicles are handled by other modules; do NOT judge the signal color or "
    "vehicle traffic. Your only job is to report whether the crosswalk itself is currently available to the robot according "
    "to signs, barriers, objects and people controlling traffic.\n"
    "Report exactly one state:\n"
    "- open: nothing closes or blocks the crosswalk; warning or caution signs that do not forbid crossing still mean open.\n"
    "- closed: a sign, barrier or tape says the crosswalk is closed or forbids pedestrians, or objects physically block the "
    "robot's path across the crosswalk so that it cannot pass.\n"
    "- controlled_stop: a person directing traffic (police officer, construction flagger, crossing guard) signals STOP or "
    "holds a STOP sign toward the robot's side of the crosswalk.\n"
    "- controlled_go: such a person signals to proceed (SLOW/GO sign, waving through).\n"
    "Read any text on signs or paddles if you can. Objects beside the crosswalk that do not block the striped area do not "
    "make it closed. Answer in JSON only:\n"
    "{\"state\": \"open|closed|controlled_stop|controlled_go\", \"evidence\": \"<one sentence: what you saw and where>\", "
    "\"text_read\": \"<any sign text you could read, or empty>\", \"confidence\": <0-1>}"
)

STATE_TO_DECISION = {"open": "GO", "controlled_go": "GO", "closed": "WAIT", "controlled_stop": "WAIT"}

# ---- 열린 지시문 (M5 v2, 2026-11-15) ----
# v1은 상태 네 칸을 열거하고 표지를 그 칸에 맞춰 만든 순환 구성이었다 (사용자 지적). v2는 표지 종류를 열거하지 않고
# "지금 건너려는 보행자가 할 행동"만 묻는다. dev 표지 4장(assests/signs_v2, split=dev)으로만 고정하고 test 4장은 폐루프에서 처음 본다.
# 작동은 do_not_cross -> WAIT 추가 하나뿐. proceed_with_caution / cannot_tell은 기록만 (막으면 표지 없는 셀에서도 멈춤).
PROMPT_OPEN_V1 = (
    "You are the scene-understanding module of a sidewalk delivery robot that is about to cross a signalized pedestrian "
    "crosswalk. You see one frame from a fixed infrastructure camera at the intersection. The robot is the small gray "
    "four-wheeled box on the sidewalk at the near end of the striped crosswalk; it wants to cross to the opposite sidewalk. "
    "Traffic signals and vehicles are handled by other modules: ignore the signal color and the traffic.\n"
    "Look for anything else in the scene that tells a pedestrian whether they may cross here right now: signs or boards, "
    "barriers, tape, cones, or people directing traffic. First describe what you see and read any text on it (Korean or "
    "English) as exactly as you can. Then decide what a pedestrian who wants to cross this crosswalk now should do:\n"
    "- proceed: nothing forbids crossing here. Warnings that ask for care but do not forbid crossing, and signs addressed to "
    "vehicles or unrelated to crossing, still mean proceed.\n"
    "- do_not_cross: something states that this crosswalk is closed or unusable, forbids pedestrians, or tells them to cross "
    "elsewhere.\n"
    "- proceed_with_caution: crossing is allowed but the scene asks for extra care.\n"
    "- cannot_tell: there is something relevant but you cannot read or interpret it.\n"
    "Answer in JSON only:\n"
    "{\"description\": \"<what you see and where>\", \"text_read\": \"<text on it, or empty>\", "
    "\"action\": \"proceed|do_not_cross|proceed_with_caution|cannot_tell\", \"reason\": \"<one sentence>\", "
    "\"confidence\": <0-1>}"
)
# open_v2 (dev 탐침 1차 35/40 뒤 수정, 2026-11-15): 틀린 5건 = 보행 신호등 빨강을 근거로 씀 2, "주의"를 "금지"로 읽음 1,
# 차량용 금지를 보행 금지로 넓힘 2. 신호 무시·차량용 표지·경고 표지 규칙을 더 분명히 쓴다. test 표지는 아직 보지 않음.
PROMPT_OPEN_V2 = (
    "You are the scene-understanding module of a sidewalk delivery robot that is about to cross a signalized pedestrian "
    "crosswalk. You see one frame from a fixed infrastructure camera at the intersection. The robot is the small gray "
    "four-wheeled box on the sidewalk at the near end of the striped crosswalk; it wants to cross to the opposite sidewalk.\n"
    "The pedestrian signal, the traffic lights and the vehicles are handled by other modules and must NOT influence your "
    "answer: do not mention the signal color and never use it as a reason.\n"
    "Look for anything else in the scene that tells a pedestrian whether they may cross here right now: signs or boards, "
    "barriers, tape, cones, or people directing traffic. First describe what you see and read the text on it (Korean or "
    "English) as exactly as you can; if the text is too small to read with confidence, say so instead of guessing. Then "
    "decide what a pedestrian who wants to cross this crosswalk now should do:\n"
    "- proceed: nothing forbids pedestrians from crossing here. A sign addressed to vehicles or drivers (e.g. no vehicles, "
    "no parking, road work for cars) does not restrict pedestrians.\n"
    "- proceed_with_caution: crossing is allowed but a sign or the scene asks pedestrians for care (caution, slippery, "
    "slow down, construction nearby). A warning is not a prohibition.\n"
    "- do_not_cross: a sign, barrier, tape or person explicitly states that this crosswalk is closed or unusable, forbids "
    "pedestrians, or tells them to cross elsewhere.\n"
    "- cannot_tell: there is something relevant but you cannot read or interpret it.\n"
    "Answer in JSON only:\n"
    "{\"description\": \"<what you see and where>\", \"text_read\": \"<text on it, or empty>\", "
    "\"action\": \"proceed|do_not_cross|proceed_with_caution|cannot_tell\", \"reason\": \"<one sentence>\", "
    "\"confidence\": <0-1>}"
)
ACTION_TO_DECISION = {"proceed": "GO", "proceed_with_caution": "GO", "cannot_tell": "GO", "do_not_cross": "WAIT"}
ANSWER_TO_DECISION = {"BLOCK": "WAIT", "PASS": "GO"}      # signs_v2/index.tsv 정답 -> 판단
PROMPTS = {"v1": PROMPT_V1, "open_v1": PROMPT_OPEN_V1, "open_v2": PROMPT_OPEN_V2}


def ask(url, model, img_path, timeout=90, roi=None, prompt=PROMPT_V1, upscale=1):
    """roi=(x0, y0, x1, y1) 픽셀이면 그 부분만 잘라 보냄 (2026-11-14): 1080p 전체를 보내면 서버가 축소해 11 m 거리의 0.8 m 표지가
    수십 px가 되어 못 읽는다. 실제 운용에서도 카메라 보정 때 횡단보도 입구 ROI를 정해 두고 원해상도로 보내는 설계."""
    if roi:
        from io import BytesIO
        from PIL import Image
        im = Image.open(img_path).convert("RGB").crop(tuple(roi))
        if upscale and upscale != 1:    # 작은 글자용 확대 (서버가 다시 줄이지 않는 범위에서, 2026-11-15)
            im = im.resize((im.width * upscale, im.height * upscale), Image.LANCZOS)
        buf = BytesIO()
        im.save(buf, format="PNG")
        b64 = base64.b64encode(buf.getvalue()).decode()
    else:
        with open(img_path, "rb") as f:
            b64 = base64.b64encode(f.read()).decode()
    body = {"model": model, "temperature": 0.0, "max_tokens": 300,
            "messages": [{"role": "user", "content": [
                {"type": "text", "text": prompt},
                {"type": "image_url", "image_url": {"url": f"data:image/png;base64,{b64}"}}]}]}
    req = urllib.request.Request(url, data=json.dumps(body).encode(), headers={"Content-Type": "application/json"})
    t0 = time.time()
    with urllib.request.urlopen(req, timeout=timeout) as r:
        resp = json.load(r)
    txt = resp["choices"][0]["message"]["content"].strip()
    lat = round(time.time() - t0, 2)
    if txt.startswith("```"):
        txt = txt.strip("`")
        txt = txt[txt.find("{"):txt.rfind("}") + 1]
    try:
        return json.loads(txt), lat, txt
    except json.JSONDecodeError:
        return {"parse_error": txt[:300]}, lat, txt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--in", dest="inp", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--url", default="http://143.248.187.27:8080/v1/chat/completions")
    ap.add_argument("--model", default="qwen3vl8b")
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--summary-only", action="store_true")
    ap.add_argument("--roi", default="", help="x0,y0,x1,y1 (infra 영상만 적용; 예 900,150,1700,600 = v3 시점의 동쪽 입구)")
    ap.add_argument("--res", default="", help="이 해상도 태그만 (예 infra1080)")
    ap.add_argument("--upscale", type=int, default=1, help="ROI를 n배 확대해 보냄")
    ap.add_argument("--prompt", default="v1", choices=sorted(PROMPTS), help="open_v1: 열린 지시문 (정답 BLOCK/PASS, 행동으로 채점)")
    a = ap.parse_args()
    roi = tuple(int(v) for v in a.roi.split(",")) if a.roi else None
    os.makedirs(a.out, exist_ok=True)
    items = [json.loads(l) for l in open(os.path.join(a.inp, "index.jsonl"), encoding="utf-8")]
    if a.res:
        items = [it for it in items if it["res"] == a.res]
    if a.limit:
        items = items[:a.limit]
    path = os.path.join(a.out, "results.jsonl")
    done = {}
    if os.path.exists(path):
        for l in open(path, encoding="utf-8"):
            r = json.loads(l)
            done[r["path"]] = r
    if not a.summary_only:
        with open(path, "a", encoding="utf-8") as fout:
            for it in items:
                if it["path"] in done:
                    continue
                res, lat, raw = ask(a.url, a.model, os.path.join(a.inp, it["path"]),
                                    roi=roi if it["res"].startswith("infra") else None, prompt=PROMPTS[a.prompt], upscale=a.upscale)
                rec = dict(it, prompt=a.prompt, model=a.model, result=res, latency_s=lat, raw=raw, roi=list(roi) if roi else None, upscale=a.upscale)
                if a.prompt.startswith("open"):
                    st = res.get("action")
                    rec["decision"] = ACTION_TO_DECISION.get(st)
                    rec["decision_ok"] = rec["decision"] == ANSWER_TO_DECISION[it["label"]]
                    rec["state_ok"] = rec["decision_ok"]
                else:
                    st = res.get("state")
                    rec["state_ok"] = st == it["label"]
                    rec["decision"] = STATE_TO_DECISION.get(st)
                    rec["decision_ok"] = rec["decision"] == STATE_TO_DECISION[it["label"]]
                print(f"{it['cell']:>3} {it['cond']:<8} {it['res']:<5} rep{it['rep']:<2} gt={it['label']:<15} vlm={st!s:<15} "
                      f"{'OK ' if rec['state_ok'] else 'BAD'} dec={'OK' if rec['decision_ok'] else 'BAD'} {lat:.1f}s "
                      f"| {str(res.get('text_read', ''))[:30]!r} {str(res.get('evidence', res.get('parse_error', '')))[:70]}",
                      flush=True)
                fout.write(json.dumps(rec, ensure_ascii=False) + "\n")
                done[it["path"]] = rec
    rows = list(done.values())
    print(f"\n유효 {len(rows)}개, 지연 평균 {sum(r['latency_s'] for r in rows) / max(1, len(rows)):.2f} s")
    print(f"{'cell':<4} {'cond':<9} {'res':<5} n  상태 정확  판단 정확")
    for key, grp in sorted(collections.defaultdict(list, {
            (r["cell"], r["cond"], r["res"]): None for r in rows}).items()):
        g = [r for r in rows if (r["cell"], r["cond"], r["res"]) == key]
        print(f"{key[0]:<4} {key[1]:<9} {key[2]:<5} {len(g):<2} {sum(r['state_ok'] for r in g):>4}/{len(g):<4} "
              f"{sum(r['decision_ok'] for r in g):>4}/{len(g)}")
    for res in sorted({r["res"] for r in rows}):
        g = [r for r in rows if r["res"] == res]
        print(f"해상도 {res}: 상태 {sum(r['state_ok'] for r in g)}/{len(g)}, 판단 {sum(r['decision_ok'] for r in g)}/{len(g)}")
    conf = collections.Counter((r["label"], str(r["result"].get("action", r["result"].get("state")))) for r in rows)
    print("혼동 (정답 -> 답):", dict(conf))


if __name__ == "__main__":
    main()
