import omni.usd
import omni.timeline
from pxr import UsdShade, Gf, Sdf

# Isaac ScriptNode들은 같은 전역 이름 공간을 공유한다(2026-10-15 확인: 이 파일의 STOP 콜백이
# pedestrian_crossing_controller.py의 _reset_state를 호출해 TypeError, _last_wall_time은
# vehicle_traffic_controller.py와 매 프레임 서로 덮어씀). 그래서 setup/compute를 제외한 모듈
# 수준 이름은 전부 _p8_ 접두어를 쓴다.
BASE = "/World/Infrastructure/TrafficSignals"
LENS_BASE = "/World/Infrastructure/TrafficSignalLenses"

# time.time() measured from OUTSIDE Isaac Sim (a plain shell `date`) does not
# track a fixed ratio against time.time() read INSIDE this Isaac Sim process --
# two back-to-back measurements gave a ~16x speedup, then a ~2.7x slowdown, in
# the same session. That inconsistency means the two are very likely reading
# two different system clocks entirely (this Isaac Sim process and the shell
# are probably in separate containers/environments), so no fixed correction
# factor on time.time() can be reliable here.
# Using the simulation's OWN timeline time instead: it doesn't match a real
# stopwatch exactly (it lags behind wall-clock when rendering is heavy, since
# it advances with actual simulated frames), but it IS internally exact and
# consistent -- 14.0 here always means exactly 14 simulated seconds, the same
# clock vehicle_traffic_controller.py's gate check reads via this script's
# active_vehicles/sub_state output, so the light and the vehicle it gates
# always agree with each other even if neither matches a human's stopwatch
# perfectly.
# TO ADJUST BY HAND: just change GREEN_DURATION/YELLOW_DURATION below to
# whatever feels right when you watch it live, then have Claude (or you,
# following the same delete_object+create_action_graph recreation pattern
# used throughout this session) recreate this ScriptNode's Action Graph --
# a plain Stop/Play does not reliably pick up an edited script file here.
GREEN_DURATION = 50.0
YELLOW_DURATION = 4.0
PHASE_DURATION = GREEN_DURATION + YELLOW_DURATION

PHASES = [
    ["Vehicle_South"],
    ["Vehicle_West"],
    ["Vehicle_North"],
    ["Vehicle_East", "Pedestrian_South", "Pedestrian_North"],
]

ALL_SIGNALS = ["Vehicle_South", "Vehicle_West", "Vehicle_North", "Vehicle_East",
               "Pedestrian_South", "Pedestrian_North"]

# bright HDR-style emissive values so the change reads clearly even under daylight lighting
RED_EMISSIVE_ON = Gf.Vec3f(30.0, 0.2, 0.2)
RED_EMISSIVE_OFF = Gf.Vec3f(0.0, 0.0, 0.0)
GREEN_EMISSIVE_ON = Gf.Vec3f(0.2, 30.0, 1.5)
GREEN_EMISSIVE_OFF = Gf.Vec3f(0.0, 0.0, 0.0)

# diffuse color also swaps; OFF keeps a dim tint of the lens's own color (like a dark
# tinted-glass lens catching ambient light) instead of flat near-black, so an unlit bulb
# still reads as "a red/green lens" rather than a plain dark sphere
RED_DIFFUSE_ON = Gf.Vec3f(0.9, 0.0, 0.0)
GREEN_DIFFUSE_ON = Gf.Vec3f(0.0, 0.9, 0.1)
RED_DIFFUSE_OFF = Gf.Vec3f(0.14, 0.02, 0.02)
GREEN_DIFFUSE_OFF = Gf.Vec3f(0.02, 0.14, 0.04)

YELLOW_EMISSIVE_ON = Gf.Vec3f(30.0, 22.0, 0.0)
YELLOW_EMISSIVE_OFF = Gf.Vec3f(0.0, 0.0, 0.0)
YELLOW_DIFFUSE_ON = Gf.Vec3f(0.9, 0.7, 0.0)
YELLOW_DIFFUSE_OFF = Gf.Vec3f(0.14, 0.11, 0.02)

# pedestrian panels keep their baked pictogram texture; only emissive glow + diffuse
# brightness are toggled on the duplicated OmniPBR-style shader (Ped_Red_Mat/Ped_Green_Mat).
# Red's background grid (unlike green's naturally-dark backdrop) is diffuse-bright in the
# source texture, so its ON-state diffuse is kept low to preserve figure/background contrast.
PED_EMISSIVE_OFF = 0.0
PED_DIFFUSE_OFF = Gf.Vec3f(0.15, 0.15, 0.15)
PED_GREEN_EMISSIVE_ON = 2000.0
PED_GREEN_DIFFUSE_ON = Gf.Vec3f(0.8, 0.8, 0.8)
PED_RED_EMISSIVE_ON = 3000.0
PED_RED_DIFFUSE_ON = Gf.Vec3f(0.30, 0.12, 0.12)

# SPaT(Signal Phase and Timing): 각 신호의 현재 상태와 다음 변경까지 남은 시간(sim 초)을
# std_msgs/String(JSON)으로 발행. 인프라 정보로서 crossing_manager가 GO/WAIT 판단에 쓴다.
#   {"t": 누적 시간, "cycle_t": 주기 내 시간, "phase": 1-4, "sub_state": "green"|"yellow",
#    "signals": {"Pedestrian_South": {"state": "GREEN"|"YELLOW"|"RED", "remaining": 초}, ...}}
SPAT_TOPIC = "/infra/spat"
SPAT_PERIOD = 0.1  # sim 초

_p8_elapsed = 0.0
_p8_last_state = None
_p8_shaders = {}
_p8_last_wall_time = None
_p8_timeline_sub = None
_p8_last_spat_t = None


def _p8_spat_publisher():
    """Isaac 내부 rclpy로 만든 SPaT publisher. 스크립트가 다시 로드돼도 노드가 중복 생성되지
    않도록 sys.modules에 캐시한다. 실패하면 None (신호 제어 자체는 계속 동작)."""
    import sys
    import types
    cache = sys.modules.get("_infra_spat_cache")
    if cache is None:
        cache = types.ModuleType("_infra_spat_cache")
        cache.pub, cache.msg_type, cache.failed = None, None, False
        sys.modules["_infra_spat_cache"] = cache
    if cache.pub is None and not cache.failed:
        try:
            import rclpy
            from std_msgs.msg import String
            if not rclpy.ok():
                rclpy.init()
            node = rclpy.create_node("infra_spat_publisher")
            cache.pub, cache.msg_type, cache.node = node.create_publisher(String, SPAT_TOPIC, 10), String, node
        except Exception as e:
            cache.failed = True
            print(f"[phase8_traffic_light_phases] SPaT publisher disabled: {e!r}")
    return cache.pub, cache.msg_type


def _p8_build_spat(phase_idx, t, t_in_phase, sub_state):
    signals = {}
    for name in ALL_SIGNALS:
        k = next(i for i, ph in enumerate(PHASES) if name in ph)
        if k == phase_idx:
            if name.startswith("Pedestrian"):
                # 보행자 신호는 차량 황색 4초 동안에도 녹색 유지
                state, remaining = "GREEN", PHASE_DURATION - t_in_phase
            elif sub_state == "green":
                state, remaining = "GREEN", GREEN_DURATION - t_in_phase
            else:
                state, remaining = "YELLOW", PHASE_DURATION - t_in_phase
        else:
            state = "RED"
            remaining = ((k - phase_idx) % len(PHASES)) * PHASE_DURATION - t_in_phase
        signals[name] = {"state": state, "remaining": round(remaining, 2)}
    return {"t": round(_p8_elapsed, 3), "cycle_t": round(t, 3), "phase": phase_idx + 1,
            "sub_state": sub_state, "signals": signals}


def _p8_get_shader(stage, signal_name, color_name):
    key = (signal_name, color_name)
    shader = _p8_shaders.get(key)
    if shader is not None:
        return shader
    # vehicle signals use separate bulb spheres (RedMat/GreenMat/YellowMat);
    # pedestrian signals have no controllable LED currently
    path = f"{LENS_BASE}/{signal_name}/{color_name}Mat/Shader"
    prim = stage.GetPrimAtPath(path)
    if prim.IsValid():
        shader = UsdShade.Shader(prim)
        _p8_shaders[key] = shader
        return shader
    return None


def _p8_get_ped_shader(stage, signal_name, color_name):
    key = ("ped", signal_name, color_name)
    shader = _p8_shaders.get(key)
    if shader is not None:
        return shader
    path = f"{BASE}/{signal_name}/Looks/Ped_{color_name}_Mat/Pedestrian_Traffic_Ligh"
    prim = stage.GetPrimAtPath(path)
    if prim.IsValid():
        shader = UsdShade.Shader(prim)
        _p8_shaders[key] = shader
        return shader
    return None


def _p8_start_offset():
    """Play(재시작) 후 첫 프레임의 신호 시간 시작점. TrafficSignals 프림의 signal:start_offset 속성:
    음수면 매번 [0, 주기) 랜덤, 0 이상이면 그 시점 고정, 속성이 없으면 0 (phase 1부터).
    고른 값은 debug:start_offset에 남겨 시험을 재현할 수 있게 한다."""
    import random
    cycle = PHASE_DURATION * len(PHASES)
    offset = 0.0
    try:
        prim = omni.usd.get_context().get_stage().GetPrimAtPath(BASE)
        attr = prim.GetAttribute("signal:start_offset") if prim.IsValid() else None
        value = attr.Get() if attr and attr.IsValid() else None
        if value is not None:
            offset = random.uniform(0.0, cycle) if value < 0 else float(value) % cycle
        if prim.IsValid():
            dbg = prim.GetAttribute("debug:start_offset")
            if not dbg.IsValid():
                dbg = prim.CreateAttribute("debug:start_offset", Sdf.ValueTypeNames.Double)
            dbg.Set(offset)
    except Exception as e:
        print(f"[phase8_traffic_light_phases] start_offset 읽기 실패, 0에서 시작: {e!r}")
        offset = 0.0
    phase = int(offset // PHASE_DURATION) + 1
    print(f"[phase8_traffic_light_phases] start offset {offset:.1f}s (phase {phase}/4)")
    return offset


def _p8_reset_state():
    global _p8_elapsed, _p8_last_state, _p8_last_wall_time, _p8_last_spat_t
    # 시작 시점은 Play 후 첫 compute에서 정한다 (Stop 중에 signal:start_offset을 바꿔도 반영되게)
    _p8_elapsed = None
    _p8_last_state = None
    _p8_last_wall_time = None
    _p8_last_spat_t = None


def _p8_on_timeline_event(event):
    import omni.timeline
    if event.type == int(omni.timeline.TimelineEventType.STOP):
        _p8_reset_state()


def setup(db):
    global _p8_shaders, _p8_timeline_sub
    _p8_reset_state()
    _p8_shaders = {}
    timeline = omni.timeline.get_timeline_interface()
    _p8_timeline_sub = timeline.get_timeline_event_stream().create_subscription_to_pop(_p8_on_timeline_event)


def compute(db):
    global _p8_elapsed, _p8_last_state, _p8_last_wall_time

    global _p8_last_spat_t
    now = omni.timeline.get_timeline_interface().get_current_time()  # sim time, not wall clock -- see note above
    if _p8_last_wall_time is not None and now < _p8_last_wall_time - 0.5:
        # Stop->Play로 타임라인이 0으로 돌아감. STOP 콜백이 이름 충돌로 실패해 신호 시간이 이전
        # Play에서 계속 이어지던 문제(2026-10-15)의 안전장치: 콜백이 안 돌아도 여기서 초기화.
        _p8_reset_state()
    if _p8_last_wall_time is None:
        dt = 0.0
    else:
        dt = now - _p8_last_wall_time
        dt = max(0.0, min(dt, 0.5))  # guard against huge/negative gaps (stall, or a Stop/Play reset) throwing the clock off
    _p8_last_wall_time = now

    # signal:freeze=True면 신호 시간을 멈춘다 (시나리오에서 로봇 준비가 끝날 때까지 특정 시점에
    # 고정해 두는 용도, 해제는 scenario_signal_trigger.arm_unfreeze_on_robot_move 등).
    freeze_prim = omni.usd.get_context().get_stage().GetPrimAtPath(BASE)
    freeze_attr = freeze_prim.GetAttribute("signal:freeze") if freeze_prim.IsValid() else None
    if freeze_attr and freeze_attr.IsValid() and freeze_attr.Get():
        dt = 0.0

    if _p8_elapsed is None:
        _p8_elapsed = _p8_start_offset()
    _p8_elapsed += dt
    cycle_len = PHASE_DURATION * len(PHASES)
    t = _p8_elapsed % cycle_len
    phase_idx = int(t // PHASE_DURATION)
    t_in_phase = t - phase_idx * PHASE_DURATION
    sub_state = "yellow" if t_in_phase >= GREEN_DURATION else "green"

    stage = omni.usd.get_context().get_stage()
    debug_prim = stage.GetPrimAtPath(BASE)
    if debug_prim.IsValid():
        for attr_name, val in [("debug:elapsed", _p8_elapsed), ("debug:dt", dt), ("debug:wallnow", now)]:
            attr = debug_prim.GetAttribute(attr_name)
            if not attr.IsValid():
                attr = debug_prim.CreateAttribute(attr_name, Sdf.ValueTypeNames.Double)
            attr.Set(val)

    active_set = set(PHASES[phase_idx])
    active_vehicles = {n for n in active_set if n.startswith("Vehicle")}
    active_peds = {n for n in active_set if n.startswith("Pedestrian")}

    # exposed for other independent ScriptNodes (e.g. vehicle_traffic_controller.py) to
    # gate on -- written every tick (not just on state change) so a freshly-attached
    # reader never has to wait for the next phase transition to see current state
    if debug_prim.IsValid():
        for attr_name, val in [
            ("debug:active_vehicles", ",".join(sorted(active_vehicles))),
            ("debug:sub_state", sub_state),
        ]:
            attr = debug_prim.GetAttribute(attr_name)
            if not attr.IsValid():
                attr = debug_prim.CreateAttribute(attr_name, Sdf.ValueTypeNames.String)
            attr.Set(val)

    # 발행 주기는 타임라인 시간 기준 (signal:freeze로 신호 시간이 멈춰 있어도 SPaT는 계속 나가게)
    if _p8_last_spat_t is None or not 0.0 <= now - _p8_last_spat_t < SPAT_PERIOD:
        _p8_last_spat_t = now
        pub, msg_type = _p8_spat_publisher()
        if pub is not None:
            import json
            pub.publish(msg_type(data=json.dumps(_p8_build_spat(phase_idx, t, t_in_phase, sub_state))))

    state = (phase_idx, sub_state)
    if state == _p8_last_state:
        return True
    _p8_last_state = state

    for name in ALL_SIGNALS:
        if name.startswith("Pedestrian"):
            is_active = name in active_peds
            red_shader = _p8_get_ped_shader(stage, name, "Red")
            green_shader = _p8_get_ped_shader(stage, name, "Green")
            if red_shader is not None:
                red_shader.GetInput("emissive_intensity").Set(PED_EMISSIVE_OFF if is_active else PED_RED_EMISSIVE_ON)
                red_shader.GetInput("diffuse_color_constant").Set(PED_DIFFUSE_OFF if is_active else PED_RED_DIFFUSE_ON)
            if green_shader is not None:
                green_shader.GetInput("emissive_intensity").Set(PED_GREEN_EMISSIVE_ON if is_active else PED_EMISSIVE_OFF)
                green_shader.GetInput("diffuse_color_constant").Set(PED_GREEN_DIFFUSE_ON if is_active else PED_DIFFUSE_OFF)
            continue

        is_green = name in active_vehicles and sub_state == "green"
        is_yellow = name in active_vehicles and sub_state == "yellow"
        is_red = not (is_green or is_yellow)

        red_shader = _p8_get_shader(stage, name, "Red")
        green_shader = _p8_get_shader(stage, name, "Green")
        yellow_shader = _p8_get_shader(stage, name, "Yellow")
        if red_shader is not None:
            red_shader.GetInput("emissiveColor").Set(RED_EMISSIVE_ON if is_red else RED_EMISSIVE_OFF)
            red_shader.GetInput("diffuseColor").Set(RED_DIFFUSE_ON if is_red else RED_DIFFUSE_OFF)
        if green_shader is not None:
            green_shader.GetInput("emissiveColor").Set(GREEN_EMISSIVE_ON if is_green else GREEN_EMISSIVE_OFF)
            green_shader.GetInput("diffuseColor").Set(GREEN_DIFFUSE_ON if is_green else GREEN_DIFFUSE_OFF)
        if yellow_shader is not None:
            yellow_shader.GetInput("emissiveColor").Set(YELLOW_EMISSIVE_ON if is_yellow else YELLOW_EMISSIVE_OFF)
            yellow_shader.GetInput("diffuseColor").Set(YELLOW_DIFFUSE_ON if is_yellow else YELLOW_DIFFUSE_OFF)

    print(f"[phase8_traffic_light_phases] phase {phase_idx + 1}/4 [{sub_state}] -> vehicles: {sorted(active_vehicles)}")
    return True
