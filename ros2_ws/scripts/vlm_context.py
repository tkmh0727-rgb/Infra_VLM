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
