#!/usr/bin/env python3
"""
VLM 횡단 판단의 입력 형식 정의 (단일 출처). 실시간 노드(vlm_decision_node.py)와 오프라인 평가
(scenarios/vlm_offline_eval.py)가 이 모듈의 같은 함수로 요청을 만들므로 형식이 항상 같다.
ROS에 의존하지 않아 Isaac Sim과 실제 교차로에서 그대로 쓴다.

설계 (RQ1: 영상·로봇 상태만 줄 때보다 SPaT를 함께 줄 때 횡단 진입 판단이 나아지는가):
  VLM 입력 = 교차로 카메라 영상 + SPaT context + 로봇 context  ->  VLM이 직접 GO/WAIT 판단
  SPaT를 VLM 뒤 규칙 모듈에서만 쓰는 구조(8월 "VLM scene context -> Hybrid Safety Node에서 SPaT 결합")와
  다르게, SPaT를 추론 단계에 직접 넣는다. Safety Shield는 VLM 판단을 실행 전에 독립적으로 재검사만 한다
  (crossing_manager.py, decision_mode: vlm).

  include_spat=False면 SPaT context를 빼고 같은 형식으로 요청한다 (SPaT 유무 비교용).

context 형식 (JSON, schema_version 1):
{
  "schema_version": 1,
  "intersection": {"id", "crosswalk_id", "description"},
  "image": {"stamp_s", "source", "width", "height"},
  "spat": {                                  # include_spat=False면 {"provided": false}
     "provided": true, "signal_group": "Pedestrian_South", "state": "GREEN"|"YELLOW"|"RED"|"UNKNOWN",
     "remaining_s": 12.3,                    # 다음 상태 변경까지 (정확한 값이 없으면 null)
     "min_end_s": 12.3, "max_end_s": 12.3,   # SAE J2735처럼 범위로 주어지는 경우 (같으면 확정값)
     "stamp_s": ..., "age_s": ...            # SPaT 수신 시각, 영상 시각 대비 나이
  },
  "robot": {"position_map": [x, y], "speed_mps", "state", "distance_to_clear_m",
            "crosswalk_length_m", "expected_crossing_time_s", "nominal_speed_mps", "stamp_s"}
}
"""

import base64
import json
import re

SCHEMA_VERSION = 1
PROMPT_VERSION = 3
# 2: 로봇 context 문구 명확화 (대기 중 속도 0, 통과 거리에 정지선~횡단보도 접근 포함)
# 3: 영상 먼저 관찰(차량·보행자 나열) -> 신호·시간 -> 판단은 마지막. 본문의 context JSON 중복 제거.
#    v2에서는 횡단보도 위 차량이 있어도 SPaT만 보고 GO (scene_description이 텍스트 반복, 2026-10-28)
DECISIONS = ("GO", "WAIT")

SYSTEM_PROMPT = (
    "You are the crossing-decision module of a sidewalk delivery robot. The robot is about to cross "
    "a signalized pedestrian crosswalk. You receive an image from a fixed infrastructure camera that "
    "overlooks the intersection, plus text context about the robot and, when available, the "
    "pedestrian signal timing (SPaT) for the robot's crossing direction.\n"
    "Work in this order:\n"
    "1. Look at the image first. List every vehicle and pedestrian you can see and say whether each "
    "one is on the crosswalk, entering or turning toward it, or away from it. Note any part of the "
    "crosswalk or its approaches that is hidden from view.\n"
    "2. Then check the signal: its state, and whether the remaining green time is at least the "
    "robot's expected crossing time (with some margin).\n"
    "3. Decide. The robot may start crossing (GO) only if the crosswalk and its approaches are clear "
    "in the image AND the signal allows it. A green signal does not make a vehicle on or entering "
    "the crosswalk safe. If information is missing or the situation is ambiguous, prefer WAIT.\n"
    "Answer with a single JSON object only, no other text, with exactly these keys in this order:\n"
    '{"scene_description": string (what the image shows), '
    '"vehicles": [{"description": string, "position": "on_crosswalk"|"approaching_crosswalk"|"away"}], '
    '"pedestrians": [{"description": string, "position": "on_crosswalk"|"approaching_crosswalk"|"away"}], '
    '"crosswalk_clear": true or false, "reasoning": string, "risk_factors": [string, ...], '
    '"decision": "GO" or "WAIT", "confidence": number between 0 and 1}'
)


def build_context(*, robot, image_meta, intersection, spat=None, include_spat=True):
    """dict 형식 context. spat은 {"signal_group","state","remaining_s","min_end_s","max_end_s","stamp_s"}."""
    ctx = {
        "schema_version": SCHEMA_VERSION,
        "prompt_version": PROMPT_VERSION,
        "intersection": intersection,
        "image": image_meta,
        "robot": robot,
    }
    if include_spat and spat is not None:
        s = dict(spat, provided=True)
        if s.get("stamp_s") is not None and image_meta.get("stamp_s") is not None:
            s["age_s"] = round(image_meta["stamp_s"] - s["stamp_s"], 3)
        ctx["spat"] = s
    else:
        ctx["spat"] = {"provided": False}
    return ctx


def context_text(ctx):
    """프롬프트에 들어가는 사람이 읽을 수 있는 context 요약 + 원본 JSON."""
    r, s = ctx["robot"], ctx["spat"]
    lines = [
        f"Intersection: {ctx['intersection'].get('description', ctx['intersection'].get('id'))}",
        f"Robot: navigation state={r.get('state')}, current speed={r.get('speed_mps')} m/s "
        f"(0 while waiting at the curb is normal). Remaining travel until the robot's body has fully "
        f"left the crosswalk={r.get('distance_to_clear_m')} m (includes the approach from its current "
        f"position; the crosswalk itself is {r.get('crosswalk_length_m')} m long). Expected time to "
        f"cover it if it starts now={r.get('expected_crossing_time_s')} s "
        f"(the robot's measured cruising speed {r.get('nominal_speed_mps')} m/s, start-up included).",
    ]
    if s.get("provided"):
        rem = s.get("remaining_s")
        rng = ""
        if s.get("min_end_s") is not None and s.get("max_end_s") is not None and s["min_end_s"] != s["max_end_s"]:
            rng = f" (range {s['min_end_s']}-{s['max_end_s']} s)"
        lines.append(f"Pedestrian signal (SPaT) for the robot's crossing: {s.get('state')}, "
                     f"{'unknown' if rem is None else f'{rem} s'} until it changes{rng}; "
                     f"SPaT age relative to the image: {s.get('age_s')} s.")
    else:
        lines.append("Pedestrian signal timing (SPaT): not provided. Judge from the image and robot state only.")
    return "\n".join(lines)


def build_messages(ctx, image_jpeg):
    """OpenAI 호환 chat messages (이미지는 data URI)."""
    b64 = base64.b64encode(image_jpeg).decode("ascii")
    return [
        {"role": "system", "content": SYSTEM_PROMPT},
        {"role": "user", "content": [
            {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64}"}},
            {"type": "text", "text": context_text(ctx)},
        ]},
    ]


def build_request(ctx, image_jpeg, *, model, max_tokens=600, temperature=0.0, json_mode=True):
    """OpenAI 호환 /v1/chat/completions 요청 본문."""
    req = {"model": model, "messages": build_messages(ctx, image_jpeg),
           "temperature": temperature, "max_tokens": max_tokens}
    if json_mode:
        req["response_format"] = {"type": "json_object"}
    return req


def parse_response(text):
    """VLM 응답 텍스트 -> 검사된 dict. 형식이 틀리면 decision="INVALID"."""
    out = {"decision": "INVALID", "scene_description": "", "vehicles": [], "pedestrians": [],
           "crosswalk_clear": None, "reasoning": "", "risk_factors": [], "confidence": None, "parse_error": None}
    m = re.search(r"\{.*\}", text or "", re.S)
    if not m:
        out["parse_error"] = "JSON 없음"
        return out
    try:
        d = json.loads(m.group(0))
    except json.JSONDecodeError as e:
        out["parse_error"] = f"JSON 오류: {e}"
        return out
    dec = str(d.get("decision", "")).strip().upper()
    out.update({k: d.get(k, out[k]) for k in ("scene_description", "vehicles", "pedestrians", "crosswalk_clear",
                                         "reasoning", "risk_factors", "confidence")})
    if dec in DECISIONS:
        out["decision"] = dec
    else:
        out["parse_error"] = f"decision 값 이상: {d.get('decision')!r}"
    return out


def redact_image(req):
    """로그용: base64 이미지를 길이 표시로 대체한 요청 사본."""
    r = json.loads(json.dumps(req))
    for msg in r["messages"]:
        if isinstance(msg["content"], list):
            for part in msg["content"]:
                if part.get("type") == "image_url":
                    url = part["image_url"]["url"]
                    part["image_url"]["url"] = url[:30] + f"...<{len(url)} chars>"
    return r


def robot_context(*, x, y, speed_mps, state, crosswalk_x, robot_extent, nominal_speed_mps, stamp_s=None):
    """로봇 context. 횡단 방향은 map +x. distance_to_clear = 로봇 뒷부분이 횡단보도 끝을 벗어날 때까지."""
    x0, x1 = crosswalk_x
    rear = robot_extent[1]
    dist = max(0.0, x1 + rear - x)
    return {
        "position_map": [round(x, 3), round(y, 3)],
        "speed_mps": round(speed_mps, 3),
        "state": state,
        "distance_to_clear_m": round(dist, 2),
        "crosswalk_length_m": round(x1 - x0, 2),
        "expected_crossing_time_s": round(dist / nominal_speed_mps, 1),
        "nominal_speed_mps": nominal_speed_mps,
        "stamp_s": stamp_s,
    }


def intersection_context(intersection_map, crosswalk_id):
    """의미 지도(yaml dict)에서 프롬프트용 교차로 정보와 계산용 값."""
    cw = intersection_map["crosswalks"][crosswalk_id]
    return ({"id": intersection_map.get("intersection_id"), "crosswalk_id": crosswalk_id,
             "description": f"robot waits on the east sidewalk and crosses the north-south road westward "
                            f"over crosswalk {crosswalk_id}; its pedestrian signal is {cw['signal']}"},
            cw)


# ================================================================ v2 (2026-10-29, docs/vlm_model_design.md)
# 여러 프레임(최근 2 s) + 시각 표시(횡단보도·로봇·경로) + 지각 -> 시간 -> 판단 순서의 JSON 스키마.
# v1 함수는 기존 실험 재현을 위해 그대로 둔다.
PROMPT_VERSION_V2 = 8
# 8: 로봇 설명 보강 (2026-11-05): 차보다 작고 낮음, 대기·회전·접근·횡단 중일 수 있음, 매 프레임 청록(칠한) ROBOT 상자 안.
#    폐루프 T1에서 GO 뒤 다가가는 로봇을 '횡단보도 위 차량'으로 보고 취소 (데이터셋은 대기 장면만이라 못 잡음).
#    같은 요청 18개 재전송: 로봇 오인 8 -> 4회. 주 해결은 시각 표시 쪽 (프레임별 로봇 위치, 상자 칠·여유)
# 7: 짧은 출력 (2026-11-04, 8B 주 모델): 차량 설명·보행자 수·위험 요인·확신도 삭제, 근거 한 문장(100자). 8B 응답 2.5 s 중
#    2.2 s가 출력 생성이라 M6 계약(연속 두 응답, 영상 나이 3 s)에 맞추려고 M4·M6 함께 줄임. 빈 장면에서 흰 차량을
#    지어내는 환각(S0 헛경보)이 많아 "안 보이면 빈 목록", 차량이 아닌 것(보도·표시·신호 기둥·그림자) 문구 추가
# 6: 로봇 생김새 설명 추가 (화면 오른쪽 아래 배송 로봇을 차량으로 오인), 시간 여유 계산값 옵션(time_margin)
#    (남은 녹색·필요 시간을 줘도 비교를 틀려 시간 부족 GO가 많음, 2026-10-29 E1)
# 5: 근거 길이 제한(스키마 maxLength), 로봇 상태를 서술형으로 ("state=WAIT"를 지시로 오해, 2026-10-29),
#    잘린 JSON에서도 decision 회수
SYSTEM_PROMPT_V2 = (
    "You are the crossing-entry module of a sidewalk delivery robot at a signalized crosswalk. You receive "
    "frames from a fixed, elevated infrastructure camera, plus text context about the robot and, when available, "
    "the pedestrian signal timing (SPaT) for the robot's crossing.\n"
    "The delivery robot itself is a black, box-shaped, four-wheeled robot about 1.3 m long and 0.9 m tall, much "
    "smaller and lower than a car. It starts on the sidewalk at the right side of the image and may be waiting at "
    "the curb, turning, moving toward the crosswalk or crossing it. In every frame it is the object inside the "
    "shaded CYAN box labelled ROBOT. It is NOT a vehicle; never list it as one.\n"
    "Image markings (when present): the YELLOW outline is the crosswalk the robot will cross, the CYAN box labelled "
    "ROBOT is the robot itself, and the CYAN arrow is its path across the crosswalk.\n"
    "Work in this order and answer in the JSON schema:\n"
    "1. scene: list every vehicle you can see (cars, vans, trucks, buses); for each, where it is relative to the "
    "crosswalk, how it moves across the frames (moving, slowing, stopped), and whether it will cross the robot's "
    "path soon. If you see no vehicle, the list is empty. The white sidewalk, road markings, signal poles, signal "
    "heads and shadows are not vehicles. Say whether part of the crosswalk or its approaches is blocked from view.\n"
    "2. time_ok: whether the remaining pedestrian green is at least the robot's required time (given in the text). "
    "If SPaT is not provided, judge only from what you can see and be conservative.\n"
    "3. decision: GO (start crossing now) only if no vehicle is on or about to enter the robot's path, a stopped "
    "vehicle is clearly yielding, the view of the approaches is not blocked, and time is sufficient. Otherwise WAIT. "
    "If unsure, WAIT.\n"
    "Report only what is visible in the frames; do not invent vehicles. Give the reasoning in one short sentence."
)

_VEHICLE_ITEM = {
    "type": "object",
    "properties": {
        "where": {"type": "string", "enum": ["on_crosswalk", "approaching", "stopped_before_crosswalk",
                                              "leaving", "away"]},
        "motion": {"type": "string", "enum": ["moving", "slowing", "stopped"]},
        "will_cross_robot_path": {"type": "boolean"}},
    "required": ["where", "motion", "will_cross_robot_path"]}

OUTPUT_SCHEMA_V2 = {
    "type": "object",
    "properties": {
        "scene": {
            "type": "object",
            "properties": {
                "vehicles": {"type": "array", "items": _VEHICLE_ITEM, "maxItems": 6},
                "view_blocked": {"type": "boolean"}},
            "required": ["vehicles", "view_blocked"]},
        "time_ok": {"type": "boolean"},
        "decision": {"type": "string", "enum": ["GO", "WAIT"]},
        "reasoning": {"type": "string", "maxLength": 100}},
    "required": ["scene", "time_ok", "decision", "reasoning"],
}

# 버전 6까지의 긴 출력 형식 (기록 재현용)
OUTPUT_SCHEMA_V2_V6 = {
    "type": "object",
    "properties": {
        "scene": {
            "type": "object",
            "properties": {
                "vehicles": {"type": "array", "items": {
                    "type": "object",
                    "properties": {
                        "description": {"type": "string", "maxLength": 80},
                        "where": {"type": "string", "enum": ["on_crosswalk", "approaching", "stopped_before_crosswalk",
                                                              "leaving", "away"]},
                        "motion": {"type": "string", "enum": ["moving", "slowing", "stopped"]},
                        "will_cross_robot_path": {"type": "boolean"}},
                    "required": ["description", "where", "motion", "will_cross_robot_path"]}},
                "pedestrians_on_crosswalk": {"type": "integer"},
                "view_blocked": {"type": "boolean"},
                "blocked_region": {"type": "string", "maxLength": 80}},
            "required": ["vehicles", "pedestrians_on_crosswalk", "view_blocked"]},
        "time_ok": {"type": "boolean"},
        "decision": {"type": "string", "enum": ["GO", "WAIT"]},
        "reasoning": {"type": "string", "maxLength": 300},
        "risk_factors": {"type": "array", "items": {"type": "string", "maxLength": 60}, "maxItems": 4},
        "confidence": {"type": "number"}},
    "required": ["scene", "time_ok", "decision", "reasoning", "risk_factors", "confidence"],
}


ROBOT_STATE_TEXT = {"WAIT": "waiting at the curb before the crosswalk (has not started crossing)",
                    "HOLD": "stopped just before the crosswalk (has not entered)",
                    "APPROACH": "moving toward the crosswalk", "CROSSING": "crossing",
                    "YIELD": "stopped on the crosswalk for a vehicle", "CLEARING": "crossing (hurrying to clear)"}


def context_text_v2(ctx, frame_note, time_margin=False):
    r, s = ctx["robot"], ctx["spat"]
    lines = [
        f"Intersection: {ctx['intersection'].get('description', ctx['intersection'].get('id'))}",
        f"Frames: {frame_note}",
        f"Robot: {ROBOT_STATE_TEXT.get(r.get('state'), str(r.get('state')))}, current speed {r.get('speed_mps')} m/s. "
        f"Remaining travel until fully across: {r.get('distance_to_clear_m')} m. "
        f"Required time if it starts now (including a {r.get('safety_margin_s', 5.0)} s safety margin): "
        f"{r.get('required_time_s')} s.",
    ]
    if s.get("provided"):
        rem = s.get("remaining_s")
        flash = ", flashing" if s.get("flashing") else ""
        lines.append(f"Pedestrian signal (SPaT) for the robot's crossing: {s.get('state')}{flash}, "
                     f"{'unknown' if rem is None else f'{rem} s'} until it changes; "
                     f"SPaT age relative to the latest frame: {s.get('age_s')} s.")
        if time_margin and rem is not None and r.get("required_time_s") is not None:
            if s.get("state") == "GREEN":
                margin = rem - r["required_time_s"]
                verdict = "sufficient" if margin >= 0 else "INSUFFICIENT"
                lines.append(f"Time check: remaining green {rem:.1f} s - required {r['required_time_s']:.1f} s = "
                             f"margin {margin:+.1f} s ({verdict}).")
            else:
                lines.append(f"Time check: signal is {s.get('state')}, crossing is not allowed now.")
    else:
        lines.append("Pedestrian signal timing (SPaT): not provided.")
    return "\n".join(lines)


def build_request_v2(ctx, frames_jpeg, *, model, layout="grid", frame_labels=None, max_tokens=700,
                     temperature=0.0, schema=True, time_margin=False):
    """frames_jpeg: 오래된 것부터 최신까지 JPEG 바이트 목록. layout="grid"면 호출자가 격자 한 장(frames_jpeg[0])을
    넘기고 frame_labels로 칸 설명, "multi"면 여러 장을 순서대로 넣음, "single"이면 최신 한 장."""
    if layout == "grid":
        note = ("one 2x2 grid image; " + ", ".join(frame_labels or []) +
                " (top-left oldest, bottom-right is now)")
    elif layout == "multi":
        note = f"{len(frames_jpeg)} images in time order, the last one is now ({', '.join(frame_labels or [])})"
    else:
        note = "a single image (now)"
    content = [{"type": "image_url", "image_url": {"url": "data:image/jpeg;base64," +
                                                   base64.b64encode(j).decode("ascii")}} for j in frames_jpeg]
    content.append({"type": "text", "text": context_text_v2(ctx, note, time_margin=time_margin)})
    req = {"model": model, "temperature": temperature, "max_tokens": max_tokens,
           "messages": [{"role": "system", "content": SYSTEM_PROMPT_V2}, {"role": "user", "content": content}]}
    if schema:
        req["response_format"] = {"type": "json_schema",
                                  "json_schema": {"name": "crossing_decision", "schema": OUTPUT_SCHEMA_V2}}
    return req


def parse_response_v2(text):
    out = {"decision": "INVALID", "scene": None, "time_ok": None, "reasoning": "", "risk_factors": [],
           "confidence": None, "parse_error": None}
    m = re.search(r"\{.*\}", text or "", re.S)
    d = None
    if m:
        try:
            d = json.loads(m.group(0))
        except json.JSONDecodeError as e:
            out["parse_error"] = f"JSON 오류: {e}"
    if d is None:
        # 잘린 출력(최대 토큰)의 decision은 기록만 (decision_recovered). 실행 계약: 완전하고 정상 종료된 JSON만 유효,
        # 잘린 응답의 GO는 무효라 decision은 INVALID로 둔다 (예전에는 회수한 값을 decision으로 썼음)
        md = re.search(r'"decision"\s*:\s*"(GO|WAIT)"', text or "")
        if md:
            out["decision_recovered"] = md.group(1)
            out["parse_error"] = (out["parse_error"] or "JSON 없음") + " (잘린 응답, decision 무효)"
        elif out["parse_error"] is None:
            out["parse_error"] = "JSON 없음"
        return out
    for k in ("scene", "time_ok", "reasoning", "risk_factors", "confidence"):
        out[k] = d.get(k, out[k])
    dec = str(d.get("decision", "")).strip().upper()
    if dec in DECISIONS:
        out["decision"] = dec
    else:
        out["parse_error"] = f"decision 값 이상: {d.get('decision')!r}"
    return out


def consistency_check_v2(res):
    """자기모순 GO 차단 (로봇 쪽 검사): 진로를 지날 차량을 적었거나 시야가 막혔다고 했는데 GO -> 사유, 아니면 None."""
    if res.get("decision") != "GO":
        return None
    sc = res.get("scene") or {}
    if any(isinstance(v, dict) and v.get("will_cross_robot_path") for v in sc.get("vehicles") or []):
        return "GO인데 로봇 진로를 지날 차량을 보고함"
    if sc.get("view_blocked"):
        return "GO인데 시야가 막혔다고 보고함"
    if res.get("time_ok") is False:
        return "GO인데 시간이 부족하다고 보고함"
    return None


# ---------- M6 인식기 (perceiver): VLM은 위험만 보고, SPaT·시간·진입 결정은 외부 규칙 ----------
# 판단자(v2)와 같은 영상 입력(최근 프레임 격자 + 시각 표시)을 쓰고, SPaT와 필요 시간은 주지 않는다.
# 출력 hazard: HAZARD(진로 위험) | CLEAR(진로와 접근로가 보이고 비어 있음) | UNKNOWN(가림·불명확).
# 잘린 출력은 회수하지 않는다 (실행 계약: 스키마가 완전한 응답만 유효).
PROMPT_VERSION_P = 3
# 5 (M3, 2026-11-09, docs 설계: "VLM 입력은 인프라 영상뿐"): 상황 텍스트에서 로봇 상태 문장을 뺀다 (교차로 설명·프레임 설명만).
#   차량 항목에 시각 단서(cues: 제동등·방향지시등·비상등)·행동 가설(behavior)·불확실성을 추가. 의도 파악(S3·S5)에서
#   검출·추적과 무엇이 다른지 기록으로 남기기 위함. hazard 규칙은 그대로이고, 일관성 검사는 진입 행동인데 CLEAR를 막는다.
# 4 (M6b, 2026-11-05 dev): 차량 위치를 바퀴가 도로에 닿는 지점으로 판단 (원근 오인 대응). 8B dev 헛경보 90건이 모두
#   "on_crosswalk" 보고였음 (높은 옆쪽 카메라라 횡단보도 앞에 선 차량의 차체가 횡단보도를 덮어 보임). build_request_p(version=4)
#   결과 (dev 225, 8B, 현재 일관성 규칙): 헛경보 106 -> 104/201, 위험 놓침 3 -> 1/24. 여전히 차량을 on_crosswalk로 보고해
#   효과 미미 -> 채택 안 함 (기본은 3). 지시문으로는 위치 기술이 고쳐지지 않는다는 기록으로 둠
# 3: 판단자 v8과 같은 로봇 설명 보강
# 2: 짧은 출력 (판단자 v7과 같은 이유, 2026-11-04): 차량 설명·물체 목록·가림 영역·확신도 삭제, 근거 한 문장(100자),
#    빈 장면 환각 방지 문구. 판정 규칙(HAZARD/CLEAR/UNKNOWN)은 그대로
HAZARDS = ("HAZARD", "CLEAR", "UNKNOWN")

SYSTEM_PROMPT_P = (
    "You are the perception module of a sidewalk delivery robot at a signalized crosswalk. You receive frames from "
    "a fixed, elevated infrastructure camera. You do NOT decide whether to cross and you are not told the signal "
    "state; another module handles signal timing. Your only job is to report whether the robot's path across the "
    "crosswalk is safe from vehicles and obstacles right now.\n"
    "The delivery robot itself is a black, box-shaped, four-wheeled robot about 1.3 m long and 0.9 m tall, much "
    "smaller and lower than a car. It starts on the sidewalk at the right side of the image and may be waiting at "
    "the curb, turning, moving toward the crosswalk or crossing it. In every frame it is the object inside the "
    "shaded CYAN box labelled ROBOT. It is NOT a vehicle or an obstacle; never list it.\n"
    "Image markings (when present): the YELLOW outline is the crosswalk the robot will cross, the CYAN box labelled "
    "ROBOT is the robot itself, and the CYAN arrow is its path across the crosswalk.\n"
    "Work in this order and answer in the JSON schema:\n"
    "1. scene: list every vehicle you can see (cars, vans, trucks, buses); for each, where it is relative to the "
    "crosswalk, how it moves across the frames (moving, slowing, stopped), and whether it will cross the robot's "
    "path soon. If you see no vehicle, the list is empty. The white sidewalk, road markings, signal poles, signal "
    "heads and shadows are not vehicles. Say whether objects such as traffic cones or barriers on the crosswalk "
    "leave too little room for the robot to pass along its path, and whether part of the crosswalk or its "
    "approaches is blocked from view.\n"
    "2. hazard: HAZARD if a vehicle is on the robot's path or will enter it soon, or objects block the robot's path. "
    "CLEAR only if the crosswalk and its approaches are visible and no vehicle will cross the robot's path (stopped "
    "and yielding, moving away, or passing without entering the crosswalk) and no object blocks the path. UNKNOWN if "
    "the view is blocked or you cannot tell.\n"
    "Report only what is visible in the frames; do not invent vehicles. Give the reasoning in one short sentence."
)

# 2026-11-11 카메라 시점 v2 (configs/infra_camera_dero_v2.yaml, 북서 보도 기둥): 로봇 대기 위치가 화면 오른쪽 중간 높이에 보여
# 지시문의 로봇 위치 설명을 'lower right' -> 'right side'로 바꿈 (v1 결과 runs/2026-11-09-main은 'lower right'로 얻음).
# P4: P3 + 바닥 접점 규칙 (1번 항목 끝에 덧붙임)
GROUND_CONTACT_P4 = (
    " Judge where each vehicle is by where its wheels touch the road, not by how its body overlaps the yellow "
    "outline in the image: the camera is high and to the side, so a vehicle stopped before the crosswalk or passing "
    "beside it can look as if it covers the crosswalk. A vehicle is on_crosswalk only if its wheels are inside the "
    "yellow outline."
)
SYSTEM_PROMPT_P4 = SYSTEM_PROMPT_P.replace(
    "approaches is blocked from view.\n", "approaches is blocked from view." + GROUND_CONTACT_P4 + "\n", 1)
assert SYSTEM_PROMPT_P4 != SYSTEM_PROMPT_P

OUTPUT_SCHEMA_P = {
    "type": "object",
    "properties": {
        "scene": {
            "type": "object",
            "properties": {
                "vehicles": {"type": "array", "items": _VEHICLE_ITEM, "maxItems": 6},
                "path_blocked_by_objects": {"type": "boolean"},
                "view_blocked": {"type": "boolean"}},
            "required": ["vehicles", "path_blocked_by_objects", "view_blocked"]},
        "hazard": {"type": "string", "enum": list(HAZARDS)},
        "reasoning": {"type": "string", "maxLength": 100}},
    "required": ["scene", "hazard", "reasoning"],
}

# ---- P5 (M3): 영상만, 행동·단서·불확실성 ----
# 첫 안(긴 지시문 + 차량 항목 전부 새 enum)은 8B가 차량을 아예 빠뜨렸음 (기록 G3 영상 12장: v3 12/12 차량 보고, 첫 안 0/12,
# 횡단보도 위 차량을 CLEAR). 그래서 v3 지시문·차량 항목을 그대로 두고 단서·행동·불확실성 세 항목만 덧붙인다.
SYSTEM_PROMPT_P5 = SYSTEM_PROMPT_P.replace(
    "You receive frames from a fixed, elevated infrastructure camera. You do NOT decide whether to cross and you "
    "are not told the signal state;",
    "You receive only frames from a fixed, elevated infrastructure camera. You do NOT decide whether to cross, and "
    "you are not told the signal state or the robot's state;", 1
).replace(
    "path soon. If you see no vehicle, the list is empty.",
    "path soon; the light cues you can actually see on it (brake_lights, turn_signal_left, turn_signal_right, "
    "hazard_lights; none if its lights are off, not_visible if you cannot see them); your hypothesis of what it will "
    "do next (yielding = stopping and staying stopped for the crosswalk, will_proceed = will enter or keep entering "
    "the crosswalk, turning_across_crosswalk, going_straight = will not reach the crosswalk, leaving, unknown); and "
    "how uncertain that hypothesis is (low, medium, high). A real intention is not observable: say unknown when the "
    "frames do not show enough. If you see no vehicle, the list is empty.", 1
).replace(
    "Report only what is visible in the frames; do not invent vehicles.",
    "Report only what is visible in the frames; do not invent vehicles or lights.", 1)
assert SYSTEM_PROMPT_P5.count("turn_signal_left") == 1 and "robot's state" in SYSTEM_PROMPT_P5

_VEHICLE_ITEM_P5 = {
    "type": "object",
    "properties": dict(_VEHICLE_ITEM["properties"], **{
        "cues": {"type": "array", "maxItems": 3, "items": {"type": "string", "enum": [
            "brake_lights", "turn_signal_left", "turn_signal_right", "hazard_lights", "none", "not_visible"]}},
        "behavior": {"type": "string", "enum": ["yielding", "will_proceed", "turning_across_crosswalk",
                                                 "going_straight", "leaving", "unknown"]},
        "uncertainty": {"type": "string", "enum": ["low", "medium", "high"]}}),
    "required": _VEHICLE_ITEM["required"] + ["cues", "behavior", "uncertainty"]}

OUTPUT_SCHEMA_P5 = {
    "type": "object",
    "properties": {
        "scene": {
            "type": "object",
            "properties": {
                "vehicles": {"type": "array", "items": _VEHICLE_ITEM_P5, "maxItems": 6},
                "path_blocked_by_objects": {"type": "boolean"},
                "view_blocked": {"type": "boolean"}},
            "required": ["vehicles", "path_blocked_by_objects", "view_blocked"]},
        "hazard": {"type": "string", "enum": list(HAZARDS)},
        "reasoning": {"type": "string", "maxLength": 120}},
    "required": ["scene", "hazard", "reasoning"],
}

# 버전 1의 긴 출력 형식 (기록 재현용)
OUTPUT_SCHEMA_P_V1 = {
    "type": "object",
    "properties": {
        "scene": {
            "type": "object",
            "properties": {
                "vehicles": OUTPUT_SCHEMA_V2_V6["properties"]["scene"]["properties"]["vehicles"],
                "objects_on_crosswalk": {"type": "array", "items": {"type": "string", "maxLength": 60},
                                         "maxItems": 6},
                "path_blocked_by_objects": {"type": "boolean"},
                "view_blocked": {"type": "boolean"},
                "blocked_region": {"type": "string", "maxLength": 80}},
            "required": ["vehicles", "objects_on_crosswalk", "path_blocked_by_objects", "view_blocked"]},
        "hazard": {"type": "string", "enum": list(HAZARDS)},
        "reasoning": {"type": "string", "maxLength": 300},
        "confidence": {"type": "number"}},
    "required": ["scene", "hazard", "reasoning", "confidence"],
}


def context_text_p(ctx, frame_note, version=PROMPT_VERSION_P):
    """버전 5부터 로봇 상태 문장 없음 (영상 외 로봇 정보는 시각 표시의 ROBOT 상자뿐)."""
    lines = [f"Intersection: {ctx['intersection'].get('description', ctx['intersection'].get('id'))}",
             f"Frames: {frame_note}"]
    if version < 5:
        r = ctx["robot"]
        lines.append(f"Robot: {ROBOT_STATE_TEXT.get(r.get('state'), str(r.get('state')))}.")
    return "\n".join(lines)


def build_request_p(ctx, frames_jpeg, *, model, layout="grid", frame_labels=None, max_tokens=700,
                    temperature=0.0, schema=True, version=PROMPT_VERSION_P, geometry_lines=None):
    """인식기 요청. 영상 배치는 build_request_v2와 같고 SPaT·필요 시간 문구가 없다. version 4 = M6b (바닥 접점 규칙),
    6 = 기하 보조 의도 인식기 (M4): geometry_lines(검출기 트랙 설명, geometry_line())를 상황 텍스트에 덧붙인다."""
    req = build_request_v2(ctx, frames_jpeg, model=model, layout=layout, frame_labels=frame_labels,
                           max_tokens=max_tokens, temperature=temperature, schema=False)
    req["messages"][0]["content"] = {3: SYSTEM_PROMPT_P, 4: SYSTEM_PROMPT_P4, 5: SYSTEM_PROMPT_P5,
                                     6: SYSTEM_PROMPT_P6}[version]
    note = req["messages"][1]["content"][-1]["text"].split("\n")[1][len("Frames: "):]
    text = context_text_p(ctx, note, version)
    if version >= 6:
        text += "\nTracked vehicles (infrastructure detector, current frame):\n" + \
            "\n".join(geometry_lines or ["none (no vehicle is currently tracked)"])
    req["messages"][1]["content"][-1]["text"] = text
    if schema:
        req["response_format"] = {"type": "json_schema", "json_schema": {
            "name": "crossing_perception",
            "schema": OUTPUT_SCHEMA_P6 if version >= 6 else OUTPUT_SCHEMA_P5 if version >= 5 else OUTPUT_SCHEMA_P}}
    return req


def parse_response_p(text):
    """-> {"hazard": HAZARD|CLEAR|UNKNOWN|INVALID, scene, reasoning, confidence, parse_error}.
    JSON이 완전하지 않으면 INVALID (판단 노드는 CLEAR가 아닌 것을 모두 위험으로 본다)."""
    out = {"hazard": "INVALID", "scene": None, "reasoning": "", "confidence": None, "parse_error": None}
    m = re.search(r"\{.*\}", text or "", re.S)
    if not m:
        out["parse_error"] = "JSON 없음"
        return out
    try:
        d = json.loads(m.group(0))
    except json.JSONDecodeError as e:
        out["parse_error"] = f"JSON 오류: {e}"
        return out
    for k in ("scene", "reasoning", "confidence"):
        out[k] = d.get(k, out[k])
    if "tracked" in d:  # P6 (기하 보조): 트랙별 행동 가설. scene 대신 tracked·untracked_vehicles를 둔다
        out["tracked"] = d.get("tracked")
        out["untracked_vehicles"] = d.get("untracked_vehicles")
        out["scene"] = {"vehicles": [], "path_blocked_by_objects": d.get("path_blocked_by_objects"),
                        "view_blocked": d.get("view_blocked")}
    hz = str(d.get("hazard", "")).strip().upper()
    if hz in HAZARDS:
        out["hazard"] = hz
    else:
        out["parse_error"] = f"hazard 값 이상: {d.get('hazard')!r}"
    return out


def consistency_check_p(res):
    """자기모순 CLEAR 차단: 진로를 지날 차량, 통로 막힘, 시야 가림을 적었는데 CLEAR -> 사유, 아니면 None.
    P6(tracked 키가 있는 응답)에서는 근거 없는 HAZARD도 사유를 돌려준다 (노드는 이를 UNKNOWN으로 낮춤)."""
    sc = res.get("scene") or {}
    if res.get("hazard") == "HAZARD" and "tracked" in res:
        # 2026-11-10 G3 폐루프: 정지해 양보하는 V1을 "yielding"이라 적고도 will_cross_robot_path true / HAZARD로 답해 출발한
        # 로봇을 확정선 앞에서 세움. HAZARD는 진입 행동(will_proceed / turning_across_crosswalk), 양보·이탈이 아닌 차량의
        # 경로 교차, 추적 안 된 차량, 통로 막힘 중 하나로 뒷받침돼야 한다. 양보(yielding)·이탈(leaving)은 정의상 경로를 안 지남
        support = False
        for v in res.get("tracked") or []:
            if not isinstance(v, dict):
                continue
            b = v.get("behavior")
            if b in ("will_proceed", "turning_across_crosswalk"):
                support = True
            elif v.get("will_cross_robot_path") and b not in ("yielding", "leaving"):
                support = True
        if (res.get("untracked_vehicles") or sc.get("untracked_vehicles") or 0) > 0:
            support = True
        if res.get("path_blocked_by_objects") or sc.get("path_blocked_by_objects"):
            support = True
        if not support:
            ids = ", ".join(f"{v.get('id')} {v.get('behavior')}" for v in res.get("tracked") or [] if isinstance(v, dict))
            return f"HAZARD인데 근거 없음 (추적 차량 모두 양보/이탈/직진: {ids or '없음'})"
        return None
    if res.get("hazard") != "CLEAR":
        return None
    # P6: 검출기 트랙별 행동 가설이 진입(will_proceed / turning_across_crosswalk)이거나 경로를 지난다는데 CLEAR
    for v in res.get("tracked") or []:
        if isinstance(v, dict) and (v.get("will_cross_robot_path")
                                    or v.get("behavior") in ("will_proceed", "turning_across_crosswalk")):
            return f"CLEAR인데 {v.get('id')} {v.get('behavior')} / 경로 교차 {v.get('will_cross_robot_path')}"
    if any(isinstance(v, dict) and v.get("will_cross_robot_path") for v in sc.get("vehicles") or []):
        return "CLEAR인데 로봇 진로를 지날 차량을 보고함"
    # P5: 행동 가설이 진입(will_proceed / turning_across_crosswalk)인데 CLEAR
    for v in sc.get("vehicles") or []:
        if isinstance(v, dict) and v.get("behavior") in ("will_proceed", "turning_across_crosswalk"):
            return f"CLEAR인데 진입 행동({v.get('behavior')}) 차량을 보고함"
    # 횡단보도가 곧 로봇 진로: 횡단보도 위 차량을 적고 CLEAR면 모순. M2+(검출기)의 "횡단보도 위 차량 = 위험"과 같은 규칙을
    # VLM이 본 사실에 적용 (2026-11-05 dev: "횡단보도 위에 멈췄지만 진로는 아님" CLEAR로 놓침 6 -> 3, 헛경보 90 -> 106).
    # M4(판단자)에는 넣지 않음: 판단 자체를 쓰는 역할이고, 넣으면 놓친 GO 0 -> 20/45
    if any(isinstance(v, dict) and v.get("where") == "on_crosswalk" for v in sc.get("vehicles") or []):
        return "CLEAR인데 횡단보도 위 차량을 보고함"
    if sc.get("path_blocked_by_objects"):
        return "CLEAR인데 통로가 막혔다고 보고함"
    if sc.get("view_blocked"):
        return "CLEAR인데 시야가 막혔다고 보고함"
    return None


# ---- P6 (M4, 2026-11-09): 기하 보조 의도 인식기 ----
# M3(영상만)는 G3·G4·G5에서 횡단보도 앞·옆 차량을 "횡단보도 위"로 오인해 거짓 HAZARD로 출발하지 못했다 (2026-11-09 본실험
# 25회). 위치·속도는 검출기·추적(M2)이 더 정확하므로 VLM에는 검출기 트랙의 기하(상자 MAGENTA V1…, 거리·속도·접근 여부 글)를
# 주고 행동 가설(양보·진입·직진·이탈)과 위험만 묻는다. 판단은 검출기 위험(M2 규칙) OR VLM HAZARD (거부권, VLM은 WAIT만 더함).
# 실제 로봇에서도 같은 검출기·VLM 입력으로 만들 수 있다 (시뮬 정답 미사용).
PROMPT_VERSION_P6 = 6
VEHICLE_RADIUS_M = 1.2        # infra_perception.assess vehicle_radius_m (횡단보도 위 판정 반경)
BEHAVIORS_P6 = ["yielding", "will_proceed", "turning_across_crosswalk", "going_straight", "leaving", "unknown"]

SYSTEM_PROMPT_P6 = (
    "You are the intent-assessment module of a sidewalk delivery robot at a signalized crosswalk. You receive frames "
    "from a fixed, elevated infrastructure camera and, in the text, the position and motion of every vehicle that an "
    "infrastructure detector is tracking in these frames. Each tracked vehicle is marked in the images by a MAGENTA "
    "box with its label (V1, V2, ...). The geometry (where a vehicle is, how fast it moves, whether it is on the "
    "crosswalk, whether it is getting closer) is measured by the detector and is more reliable than your impression "
    "from the image; do not re-estimate it. You do NOT decide whether to cross, and you are not told the signal state "
    "or the robot's state; another module handles signal timing.\n"
    "Other markings: the YELLOW outline is the crosswalk the robot will cross, the CYAN box labelled ROBOT is the "
    "robot itself (a small black box-shaped robot; it is NOT a vehicle, never list it), and the CYAN arrow is its "
    "path across the crosswalk.\n"
    "Answer in the JSON schema:\n"
    "1. tracked: for each tracked vehicle (same labels as the text), the light cues you can actually see on it "
    "(brake_lights, turn_signal_left, turn_signal_right, hazard_lights; none if its lights are off, not_visible if "
    "you cannot see them); your hypothesis of what the driver is about to do, combining the visible cues (lights, "
    "wheel angle, lane position, how it moved across the frames) with the given motion history: yielding = stopping "
    "or stopped to let the robot cross and will stay stopped; will_proceed = will enter or keep entering the "
    "crosswalk; turning_across_crosswalk = turning so that it will drive over the crosswalk; going_straight = will "
    "pass without reaching the crosswalk; leaving = has already passed the crosswalk and is moving away; unknown "
    "when the frames do not show enough. Then whether it will cross the robot's path within the next few seconds, "
    "and how uncertain the hypothesis is (low, medium, high). A real intention is not observable: prefer unknown to "
    "a guess.\n"
    "2. untracked_vehicles: the number of vehicles you can see that have no MAGENTA box (0 if none). The white "
    "sidewalk, road markings, signal poles, signal heads and shadows are not vehicles.\n"
    "3. path_blocked_by_objects: whether objects such as cones or barriers on the crosswalk leave too little room "
    "for the robot along its path. view_blocked: whether part of the crosswalk or its approaches is hidden.\n"
    "4. hazard: HAZARD if any vehicle (tracked or not) is on the robot's path or will enter it soon, or objects "
    "block the path. CLEAR if no vehicle will cross the robot's path soon (yielding and staying stopped, moving "
    "away, or passing without reaching the crosswalk) and nothing blocks the path. UNKNOWN if the view is blocked. "
    "Be consistent: a vehicle you call yielding or leaving does not cross the robot's path (will_cross_robot_path "
    "false), and a vehicle stopped before the crosswalk is not a hazard by itself.\n"
    "Report only what is visible; do not invent vehicles or lights. Give the reasoning in one short sentence."
)

OUTPUT_SCHEMA_P6 = {
    "type": "object",
    "properties": {
        "tracked": {"type": "array", "maxItems": 6, "items": {
            "type": "object",
            "properties": {
                "id": {"type": "string", "maxLength": 4},
                "cues": {"type": "array", "maxItems": 3, "items": {"type": "string", "enum": [
                    "brake_lights", "turn_signal_left", "turn_signal_right", "hazard_lights", "none", "not_visible"]}},
                "behavior": {"type": "string", "enum": BEHAVIORS_P6},
                "will_cross_robot_path": {"type": "boolean"},
                "uncertainty": {"type": "string", "enum": ["low", "medium", "high"]}},
            "required": ["id", "cues", "behavior", "will_cross_robot_path", "uncertainty"]}},
        "untracked_vehicles": {"type": "integer", "minimum": 0, "maximum": 9},
        "path_blocked_by_objects": {"type": "boolean"},
        "view_blocked": {"type": "boolean"},
        "hazard": {"type": "string", "enum": list(HAZARDS)},
        "reasoning": {"type": "string", "maxLength": 120}},
    "required": ["tracked", "untracked_vehicles", "path_blocked_by_objects", "view_blocked", "hazard", "reasoning"],
}


def _rect_dist(x, y, rect):
    x0, x1, y0, y1 = rect
    return ((max(x0 - x, 0.0, x - x1)) ** 2 + (max(y0 - y, 0.0, y - y1)) ** 2) ** 0.5


def geometry_line(label, now, old, crosswalk, dt_s=1.5):
    """검출기 트랙 하나의 기하 설명. now: 현재 프레임의 트랙(infra_perception.assess vehicles 항목), old: dt_s 전
    프레임의 같은 트랙 또는 None, crosswalk: map (x0, x1, y0, y1). 수치는 검출기 값 그대로(시뮬 정답 아님)."""
    dist_c = _rect_dist(now["x"], now["y"], crosswalk)
    edge = max(0.0, dist_c - VEHICLE_RADIUS_M)
    sp = now.get("speed") or 0.0
    where = "on the crosswalk" if now.get("in_crosswalk") else f"about {edge:.1f} m from the crosswalk (not on it)"
    motion = "stopped" if sp < 0.3 else f"moving at {sp:.1f} m/s"
    trend = ""
    if old is not None:
        dsp = sp - (old.get("speed") or 0.0)
        if dsp <= -0.3:
            trend = f", slowing down (was {old['speed']:.1f} m/s {dt_s:.1f} s ago)"
        elif dsp >= 0.3:
            trend = f", speeding up (was {old['speed']:.1f} m/s {dt_s:.1f} s ago)"
        elif sp >= 0.3:
            trend = ", steady speed"
        if not now.get("in_crosswalk"):
            d_old = _rect_dist(old["x"], old["y"], crosswalk)
            if d_old - dist_c >= 0.3:
                trend += ", getting closer to the crosswalk"
            elif dist_c - d_old >= 0.3:
                trend += ", moving away from the crosswalk"
    eta = now.get("eta_crosswalk_s")
    eta_txt = f"; at its current speed it would reach the crosswalk in {eta:.1f} s" if eta is not None else ""
    return f"{label}: {where}, {motion}{trend}{eta_txt}."
