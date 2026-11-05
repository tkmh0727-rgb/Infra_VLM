"""
Play 중에 신호 컨트롤러(phase8_traffic_light_phases.py)의 누적 시간을 바꾼다. 시나리오 시험에서
신호 주기를 기다리지 않고 원하는 시점(예: 보행자 녹색 5초 전)으로 바로 가기 위한 도구.
SPaT(/infra/spat)와 차량 게이트도 이 시간을 따르므로 함께 맞춰진다.

ScriptNode 전역은 스크립트 모듈이 아니라 공유 이름 공간에 있어서 import로는 닿지 않는다.
phase8의 함수(_p8_reset_state)가 들고 있는 __globals__를 찾아 _p8_elapsed를 직접 바꾼다.

Isaac Sim MCP execute_script에서:
    p = "/home/tupa/infra_vlm_isaacsim/isaac_sim/scripts/signal_time_jump.py"
    exec(compile(open(p, encoding="utf-8").read(), p, "exec"), {"__name__": "signal_time_jump"})
    # 기본: 보행자 녹색 5초 전. 다른 시점은 아래 PED_GREEN_START - LEAD_S 대신 원하는 값을 넣는다.
"""

import gc
import types

PED_GREEN_START = 90.0  # 4현시 시작 (주기 120 s, 2026-10-29~). scenarios/common.yaml signal과 같게
LEAD_S = 5.0


def jump_signal_time(t):
    fn = next((o for o in gc.get_objects()
               if type(o) is types.FunctionType and o.__name__ == "_p8_reset_state"), None)
    if fn is None:
        raise RuntimeError("phase8 신호 컨트롤러를 찾지 못함 (Play 중인지, 그래프가 로드됐는지 확인)")
    g = fn.__globals__
    before = g["_p8_elapsed"] or 0.0  # None = Play 직후 아직 시작 시점 미정
    g["_p8_elapsed"] = float(t)
    print(f"[signal_time_jump] elapsed {before:.1f} -> {t:.1f}")
    return before


if __name__ == "signal_time_jump":
    jump_signal_time(PED_GREEN_START - LEAD_S)
