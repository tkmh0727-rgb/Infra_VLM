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
    "smaller and lower than a car. It starts on the sidewalk at the lower right of the image and may be waiting at "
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
    "smaller and lower than a car. It starts on the sidewalk at the lower right of the image and may be waiting at "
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


def context_text_p(ctx, frame_note):
    r = ctx["robot"]
    return "\n".join([
        f"Intersection: {ctx['intersection'].get('description', ctx['intersection'].get('id'))}",
        f"Frames: {frame_note}",
        f"Robot: {ROBOT_STATE_TEXT.get(r.get('state'), str(r.get('state')))}.",
    ])


def build_request_p(ctx, frames_jpeg, *, model, layout="grid", frame_labels=None, max_tokens=700,
                    temperature=0.0, schema=True, version=PROMPT_VERSION_P):
    """인식기 요청. 영상 배치는 build_request_v2와 같고 SPaT·필요 시간 문구가 없다. version 4 = M6b (바닥 접점 규칙)"""
    req = build_request_v2(ctx, frames_jpeg, model=model, layout=layout, frame_labels=frame_labels,
                           max_tokens=max_tokens, temperature=temperature, schema=False)
    req["messages"][0]["content"] = {3: SYSTEM_PROMPT_P, 4: SYSTEM_PROMPT_P4}[version]
    note = req["messages"][1]["content"][-1]["text"].split("\n")[1][len("Frames: "):]
    req["messages"][1]["content"][-1]["text"] = context_text_p(ctx, note)
    if schema:
        req["response_format"] = {"type": "json_schema",
                                  "json_schema": {"name": "crossing_perception", "schema": OUTPUT_SCHEMA_P}}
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
    hz = str(d.get("hazard", "")).strip().upper()
    if hz in HAZARDS:
        out["hazard"] = hz
    else:
        out["parse_error"] = f"hazard 값 이상: {d.get('hazard')!r}"
    return out


def consistency_check_p(res):
    """자기모순 CLEAR 차단: 진로를 지날 차량, 통로 막힘, 시야 가림을 적었는데 CLEAR -> 사유, 아니면 None."""
    if res.get("hazard") != "CLEAR":
        return None
    sc = res.get("scene") or {}
    if any(isinstance(v, dict) and v.get("will_cross_robot_path") for v in sc.get("vehicles") or []):
        return "CLEAR인데 로봇 진로를 지날 차량을 보고함"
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
