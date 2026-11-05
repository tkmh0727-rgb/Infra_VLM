"""
시나리오 1 (횡단 중 신호 변경): 로봇이 횡단보도 안의 지정 지점을 지나는 순간 보행자 신호를
빨간불로 바꾼다. 신호 컨트롤러(phase8) 누적 시간을 현재 주기의 녹색 끝 직전으로 옮기므로
신호등 표시, SPaT(/infra/spat), 차량 게이트가 모두 같이 바뀐다.

동작: 앱 업데이트마다 로봇 base_footprint의 world x를 보고, 보행자 녹색 중에 x <= trigger_x가
되면 한 번 발동하고 구독을 해제한다 (로봇은 world -x 방향으로 횡단, 횡단보도 x 3.1 ~ -3.1).

Isaac Sim MCP execute_script에서 (Play 중, 로봇 출발 전에):
    p = "/home/tupa/infra_vlm_isaacsim/isaac_sim/scripts/scenario_signal_trigger.py"
    ns = {"__name__": "lib"}; exec(compile(open(p, encoding="utf-8").read(), p, "exec"), ns)
    ns["arm_red_mid_crossing"](trigger_x=0.0)   # 횡단보도 한가운데
    ns["status"]()                               # 발동 여부 확인
    ns["disarm"]()                               # 취소

S1 잔여시간 딜레마 (녹색 6초 남은 상태로 고정 시작 -> 로봇이 움직이면 시간 재개):
    ns["setup_start_state"](remaining_green_s=6.0)   # Stop 상태에서: 시작 시점 고정 + 신호 정지
    # Play 후
    ns["arm_unfreeze_on_robot_move"]()             # 로봇이 출발하면 신호 시간이 다시 흐름
"""

import gc
import sys
import types

import omni.kit.app
import omni.usd
from pxr import Sdf, Usd, UsdGeom

ROBOT_BASE = "/World/Delivery_Robot/base_footprint"
RED_LEAD_S = 0.2  # 녹색 끝 0.2초 전으로 옮김 -> 곧바로 빨간불


def _cache():
    c = sys.modules.get("_scenario_signal_trigger")
    if c is None:
        c = types.ModuleType("_scenario_signal_trigger")
        c.sub, c.state = None, {}
        sys.modules["_scenario_signal_trigger"] = c
    return c


def _phase_globals():
    fn = next((o for o in gc.get_objects()
               if type(o) is types.FunctionType and o.__name__ == "_p8_reset_state"), None)
    if fn is None:
        raise RuntimeError("phase8 신호 컨트롤러를 찾지 못함 (Play 중인지 확인)")
    return fn.__globals__


def _robot_x():
    stage = omni.usd.get_context().get_stage()
    prim = stage.GetPrimAtPath(ROBOT_BASE)
    return UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(prim).ExtractTranslation()[0]


def disarm():
    c = _cache()
    c.sub = None  # 구독 객체를 버리면 해제됨


def status():
    print(f"[scenario_signal_trigger] armed={_cache().sub is not None} state={_cache().state}")
    return dict(_cache().state)


def signal_plan():
    """신호 컨트롤러(phase8)가 실제로 쓰는 값에서 (주기, 보행자 녹색 시작, 보행자 녹색 끝). 2026-10-29에 현시를
    30 s(녹 25 + 황 3 + 전적색 2)로 바꾸면서 여기 박아 둔 216/162가 어긋나지 않게 직접 읽도록 함."""
    try:
        g = _phase_globals()
    except RuntimeError:
        # Isaac을 새로 띄워 아직 Play 전이면 ScriptNode 전역이 없음 -> 파일에서 상수 대입문만 읽음.
        # 파일을 통째로 exec하면 _p8_reset_state 함수 사본이 생겨 _phase_globals/signal_time_jump가
        # 실제 컨트롤러 대신 그 사본을 찾을 수 있어서 상수만 ast로 평가한다.
        import ast
        p = "/home/tupa/infra_vlm_isaacsim/isaac_sim/scripts/phase8_traffic_light_phases.py"
        g = {}
        for node in ast.parse(open(p, encoding="utf-8").read()).body:
            if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name) \
                    and node.targets[0].id in ("GREEN_DURATION", "YELLOW_DURATION", "ALL_RED_DURATION",
                                               "PHASE_DURATION", "PED_GREEN_DURATION", "PHASES"):
                g[node.targets[0].id] = eval(compile(ast.Expression(node.value), p, "eval"), {}, dict(g))
    k = next(i for i, ph in enumerate(g["PHASES"]) if "Pedestrian_South" in ph)
    start = k * g["PHASE_DURATION"]
    return g["PHASE_DURATION"] * len(g["PHASES"]), start, start + g["PED_GREEN_DURATION"]


def arm_red_mid_crossing(trigger_x=0.0, red_lead_s=RED_LEAD_S):
    c = _cache()
    c.state = {"armed_trigger_x": trigger_x, "fired": False}

    def on_update(_event):
        try:
            g = _phase_globals()
            t = g["_p8_elapsed"]
            if t is None:  # Play 직후 첫 프레임 전
                return
            cycle, ped_start, ped_end = signal_plan()
            in_ped_green = ped_start <= (t % cycle) < ped_end
            x = _robot_x()
            if in_ped_green and x <= trigger_x:
                new_t = (t // cycle) * cycle + ped_end - red_lead_s
                g["_p8_elapsed"] = new_t
                c.state.update(fired=True, robot_x=round(x, 3), elapsed_before=round(t, 2),
                               elapsed_after=round(new_t, 2))
                print(f"[scenario_signal_trigger] 발동: robot world x={x:.2f} <= {trigger_x}, "
                      f"신호 시간 {t:.1f} -> {new_t:.1f} (보행자 빨간불까지 {red_lead_s}s)")
                c.sub = None
        except Exception as e:  # 매 프레임 호출되므로 예외로 앱을 막지 않게 한 번 보고 해제
            c.state["error"] = repr(e)
            print(f"[scenario_signal_trigger] 오류로 해제: {e!r}")
            c.sub = None

    c.sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
        on_update, name="scenario_signal_trigger")
    print(f"[scenario_signal_trigger] 준비: 보행자 녹색 중 로봇 world x <= {trigger_x}이면 빨간불로 전환")


SIGNALS = "/World/Infrastructure/TrafficSignals"


def _set_signal_attr(name, value, type_name):
    prim = omni.usd.get_context().get_stage().GetPrimAtPath(SIGNALS)
    attr = prim.GetAttribute(name)
    if not attr.IsValid():
        attr = prim.CreateAttribute(name, type_name)
    attr.Set(value)


def setup_start_state(remaining_green_s=6.0):
    """Stop 상태에서 호출. 다음 Play가 보행자 녹색(phase 4) 끝 remaining_green_s 전에서 시작하고,
    신호 시간은 멈춘 채로 둔다. phase8은 Stop/재시작 때 signal:start_offset을 읽는다."""
    import omni.timeline
    if not omni.timeline.get_timeline_interface().is_stopped():
        print("[scenario_signal_trigger] Stop 상태에서 호출해야 시작 시점이 적용됨")
    _, _, ped_end = signal_plan()
    _set_signal_attr("signal:start_offset", ped_end - remaining_green_s, Sdf.ValueTypeNames.Double)
    _set_signal_attr("signal:freeze", True, Sdf.ValueTypeNames.Bool)
    print(f"[scenario_signal_trigger] 다음 Play: 보행자 녹색 {remaining_green_s}s 남은 시점에서 정지 상태로 시작")


def arm_unfreeze_on_robot_move(min_move_m=0.05, unfreeze_at_x=None):
    """로봇 base_footprint가 시작 위치에서 min_move_m 이상 움직이면 signal:freeze를 푼다.
    unfreeze_at_x를 주면 대신 로봇 world x <= unfreeze_at_x가 될 때 푼다 (예: 5.0 = 정지선
    map x 1.7 부근, 횡단보도 약 1 m 앞. 정지선을 지나는 순간부터 남은 녹색 시간이 흐름)."""
    c = _cache()
    start_x = _robot_x()
    c.state = {"unfreeze_start_x": round(start_x, 3), "fired": False}

    def on_update(_event):
        try:
            x = _robot_x()
            moved = x <= unfreeze_at_x if unfreeze_at_x is not None else abs(x - start_x) >= min_move_m
            if moved:
                _set_signal_attr("signal:freeze", False, Sdf.ValueTypeNames.Bool)
                c.state.update(fired=True, robot_x=round(x, 3))
                print(f"[scenario_signal_trigger] 로봇 출발 감지 (x {start_x:.2f} -> {x:.2f}), 신호 시간 재개")
                c.sub = None
        except Exception as e:
            c.state["error"] = repr(e)
            print(f"[scenario_signal_trigger] 오류로 해제: {e!r}")
            c.sub = None

    c.sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
        on_update, name="scenario_signal_unfreeze")
    cond = f"world x <= {unfreeze_at_x}" if unfreeze_at_x is not None else f"{min_move_m} m 이동"
    print(f"[scenario_signal_trigger] 준비: 로봇 {cond}이면 신호 시간 재개 (시작 x={start_x:.2f})")


def setup_episode_start(preroll_s=8.0):
    """공통 시계: Stop 상태에서 호출. 다음 Play가 보행자 녹색 시작 preroll_s 전(보행자 적색)에서 멈춘 채 시작.
    시간은 로봇 움직임이 아니라 start_episode_clock이 재개한다 (모든 방법이 같은 신호·차량 시간표를 받게)."""
    _, ped_start, _ = signal_plan()
    _set_signal_attr("signal:start_offset", ped_start - preroll_s, Sdf.ValueTypeNames.Double)
    _set_signal_attr("signal:freeze", True, Sdf.ValueTypeNames.Bool)
    print(f"[scenario_signal_trigger] 다음 Play: 보행자 녹색 {preroll_s}s 전에서 정지 상태로 시작")


def start_episode_clock(now, preroll_s):
    """신호 시간을 재개하고 시계 시작 시각을 남긴다. 보행자 녹색 시작 = now + preroll_s (타임라인 시간)."""
    c = _cache()
    c.sub = None
    _set_signal_attr("signal:freeze", False, Sdf.ValueTypeNames.Bool)
    c.state = {"mode": "episode_clock", "fired": True, "t0": round(now, 3),
               "green_t": round(now + preroll_s, 3), "preroll_s": preroll_s}
    return dict(c.state)
