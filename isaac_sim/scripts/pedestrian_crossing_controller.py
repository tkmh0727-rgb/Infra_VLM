"""
Pedestrian_01 crossing motion controller.

/World/Actors/Pedestrians/Pedestrian_01 의 root transform을 매 tick마다 점진적으로
이동시켜, South waiting area에서 /World/Scenario/Waypoints/Pedestrian_01 의
5개 Waypoint(SouthWait -> SouthEntry -> CrosswalkCenter -> NorthExit ->
NorthArrival)를 순서대로 따라가도록 한다.

ScriptNode(OnPlaybackTick -> ScriptNode)로 연결해서 사용하며, 아래 setup(db)/
compute(db) 인터페이스를 따른다. module-level global로 상태를 유지하고,
timeline이 정지되면 상태를 리셋한다.

State machine: WAITING -> CROSSING -> ARRIVED, RESET 명령으로 언제든 WAITING(SouthWait)으로
복귀 가능하다.

Command 인터페이스 (Pedestrian_01의 custom attribute):
    command: "WAIT" | "START" | "STOP" | "RESET"
    state:   "WAITING" | "CROSSING" | "ARRIVED" (읽기 전용, controller가 갱신)
    speed:   목표 이동 속도(m/s), 0.8~1.2 범위 권장
    current_waypoint_index: 0~4 (controller가 갱신)
    active:  False면 controller가 아무 것도 하지 않음
"""

# Isaac ScriptNode들은 전역 이름 공간 하나를 같이 쓴다. 이름이 겹치면 다른 스크립트의 함수가 불린다
# (2026-10: 이 파일과 vehicle_traffic_controller.py의 _reset_state가 충돌해 Stop 때마다 TypeError, 직후
# Isaac이 멈추는 일이 반복됨). 그래서 setup/compute를 제외한 모듈 수준 이름은 모두 _pc_ 접두어를 쓴다.

import time
import omni.usd
import omni.timeline
from pxr import Usd, UsdGeom, UsdSkel, Gf

_pc_PEDESTRIAN_PATH = "/World/Actors/Pedestrians/Pedestrian_01"
_pc_WAYPOINTS_ROOT = "/World/Scenario/Waypoints/Pedestrian_01"
# TEMP(검증용): 실제 South/North 경로는 아직 사용자가 직접 설계 예정. 지금은 애니메이션/
# 이동 파이프라인이 정상 동작하는지 확인하기 위해, Stage에 이미 있는 West/East 경로를 사용.
# 최종 경로가 확정되면 이 리스트를 다시 South/North 이름으로 되돌릴 것.
_pc_WAYPOINT_ORDER = ["WestSidewalk", "WestEntry", "CrosswalkCenter", "EastEntry", "EastSidewalk"]
_pc_ARRIVAL_TOLERANCE = 0.05  # m
_pc_WARMUP_SECONDS = 0.5  # ~30 frames @ 60fps, 실제 tick 호출 횟수가 아니라 경과 시간 기준

# biped_demo 걷기 애니메이션 (bake_walk_loop.py로 미리 구워둔 SkelAnimation).
# Step A(inspect_biped_demo.py) 결과: biped_demo에는 SkelRoot가 없어 CharacterVisual 하위에
# SkelRoot 타입 wrapper(BipedDemoRoot)를 새로 만들어 참조를 걸었음 - 그게 실제 SkelRoot 경로.
_pc_SKEL_ROOT_PATH = f"{_pc_PEDESTRIAN_PATH}/CharacterVisual/BipedDemoRoot"
_pc_WALK_ANIM_PRIM_PATH = f"{_pc_SKEL_ROOT_PATH}/WalkLoopBaked"
_pc_WALK_CLIP_URL = ("https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.0/"
                  "Isaac/People/Animations/stand_walk_loop_in_place.skelanim.usd")
_pc_WALK_CYCLE_SECONDS = 1.0  # 걷기 1주기(양발) 길이. 자연스러운 보행 속도 기준 근사치.

# module-level persistent state
_pc_frame_count = 0
_pc_warmed_up = False
_pc_last_command = None
_pc_last_time = None
_pc_sim_start_time = None
_pc_last_anim_state = None
_pc_crossing_start_time = None
# 원본 81프레임 walk clip의 raw pose 캐시. set_current_time()로 전역 stage 시간을
# 세션 내내 끝없이 밀어올리기 때문에(아래 참조), 고정 길이로 미리 구워둔 애니메이션은
# 세션이 길어지면 반드시 그 길이를 넘어서 마지막 프레임에 얼어붙는다(원인 확인됨).
# 그래서 pre-bake 대신, 매 tick 현재 walk 위상에 해당하는 프레임 하나만 계산해서
# 그 순간의(아무리 큰 값이어도) 전역 timecode 위치에 직접 덮어쓰는 방식으로 대체한다.
_pc_walk_clip_cache = None  # {"rotations": [...], "translations": [...], "scales": [...] or None, "loop_len": int}


def _pc_load_walk_clip_cache(stage):
    global _pc_walk_clip_cache
    if _pc_walk_clip_cache is not None:
        return _pc_walk_clip_cache
    tmp_path = f"{_pc_SKEL_ROOT_PATH}/_walk_clip_src_tmp_live"
    tmp_prim = stage.DefinePrim(tmp_path, "SkelAnimation")
    tmp_prim.GetReferences().AddReference(_pc_WALK_CLIP_URL)
    src_anim = UsdSkel.Animation(tmp_prim)
    trans_attr = src_anim.GetTranslationsAttr()
    rot_attr = src_anim.GetRotationsAttr()
    scale_attr = src_anim.GetScalesAttr()
    times = trans_attr.GetTimeSamples()
    if not times:
        stage.RemovePrim(tmp_path)
        raise RuntimeError("walk clip에 timeSample이 없음")
    has_scale = scale_attr.HasAuthoredValue()
    cache = {
        "rotations": [rot_attr.Get(t) for t in times],
        "translations": [trans_attr.Get(t) for t in times],
        "scales": [scale_attr.Get(t) for t in times] if has_scale else None,
        "loop_len": len(times),
    }
    stage.RemovePrim(tmp_path)
    _pc_walk_clip_cache = cache
    print(f"[pedestrian_crossing_controller] walk clip 캐시 완료: {cache['loop_len']} frame")
    return cache


def _pc_update_walk_pose(stage, walk_elapsed_seconds, current_stage_time_code):
    """현재 walk 위상(0~WALK_CYCLE_SECONDS 반복)에 해당하는 프레임 하나만 계산해서,
    지금 이 순간의(끝없이 커지는) 전역 timecode 위치에 덮어쓴다 - 길이 제한 없는 루프."""
    cache = _pc_load_walk_clip_cache(stage)
    loop_len = cache["loop_len"]
    phase = (walk_elapsed_seconds % _pc_WALK_CYCLE_SECONDS) / _pc_WALK_CYCLE_SECONDS
    idx = int(phase * loop_len) % loop_len

    anim_prim = stage.GetPrimAtPath(_pc_WALK_ANIM_PRIM_PATH)
    if not anim_prim.IsValid():
        return
    anim = UsdSkel.Animation(anim_prim)
    tc = Usd.TimeCode(current_stage_time_code)
    # 매 tick 값을 계속 커지는 timecode에 Set()하면 기존 샘플을 덮어쓰는 게 아니라
    # 새 timeSample이 계속 누적된다(확인됨: 15000개 이상 쌓여 씬 전체가 느려짐).
    # Clear()로 이전 샘플을 지우고 현재 값 하나만 남겨서 항상 O(1) 샘플을 유지한다.
    rot_attr = anim.CreateRotationsAttr()
    rot_attr.Clear()
    rot_attr.Set(cache["rotations"][idx], tc)
    trans_attr = anim.CreateTranslationsAttr()
    trans_attr.Clear()
    trans_attr.Set(cache["translations"][idx], tc)
    if cache["scales"] is not None:
        scale_attr = anim.CreateScalesAttr()
        scale_attr.Clear()
        scale_attr.Set(cache["scales"][idx], tc)


def _pc_get_waypoint_positions(stage):
    positions = []
    for name in _pc_WAYPOINT_ORDER:
        prim = stage.GetPrimAtPath(f"{_pc_WAYPOINTS_ROOT}/{name}")
        if not prim.IsValid():
            return None
        pos = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0).ExtractTranslation()
        positions.append(Gf.Vec3d(pos[0], pos[1], pos[2]))
    return positions


def _pc_reset_state(stage, pedestrian_prim, waypoints):
    """SouthWait(인덱스 0)으로 즉시 복귀. RESET은 순간 이동으로 처리한다(점진 이동 대상 아님)."""
    south_wait = waypoints[0]
    xformable = UsdGeom.Xformable(pedestrian_prim)
    ops = xformable.GetOrderedXformOps()
    translate_op = None
    rotate_op = None
    for op in ops:
        if op.GetOpType() == UsdGeom.XformOp.TypeTranslate:
            translate_op = op
        elif op.GetOpType() == UsdGeom.XformOp.TypeRotateXYZ:
            rotate_op = op
    if translate_op:
        translate_op.Set(south_wait)
    if rotate_op:
        rotate_op.Set(Gf.Vec3d(0, 0, 0))  # North-facing (local +Y = forward 컨벤션)

    pedestrian_prim.GetAttribute("state").Set("WAITING")
    pedestrian_prim.GetAttribute("current_waypoint_index").Set(0)
    pedestrian_prim.GetAttribute("command").Set("WAIT")
    print("[pedestrian_crossing_controller] RESET 완료 -> SouthWait, state=WAITING")


def _pc_sync_walk_animation(stage, state):
    """state가 CROSSING이면 baked walk clip을 skel:animationSource로 바인딩하고,
    그 외 상태(WAITING/ARRIVED)에서는 바인딩을 해제해 bind pose로 되돌린다.
    상태가 바뀔 때만 호출되므로 매 tick 비용은 없다."""
    global _pc_last_anim_state
    if state == _pc_last_anim_state:
        return
    _pc_last_anim_state = state

    skel_root_prim = stage.GetPrimAtPath(_pc_SKEL_ROOT_PATH)
    if not skel_root_prim.IsValid():
        return  # 캐릭터 asset이 아직 교체되지 않은 상태일 수 있음 - 조용히 스킵

    binding_api = UsdSkel.BindingAPI(skel_root_prim)
    anim_source_rel = binding_api.CreateAnimationSourceRel()

    if state == "CROSSING":
        walk_prim = stage.GetPrimAtPath(_pc_WALK_ANIM_PRIM_PATH)
        if not walk_prim.IsValid():
            print(f"[pedestrian_crossing_controller] WARNING: {_pc_WALK_ANIM_PRIM_PATH} 없음 - "
                  f"bake_walk_loop.py를 먼저 실행할 것")
            return
        anim_source_rel.SetTargets([_pc_WALK_ANIM_PRIM_PATH])
    else:
        anim_source_rel.SetTargets([])  # 바인딩 해제 -> bind pose


def _pc_face_direction(delta_xy):
    """이동 방향(world +Y 기준)을 바라보도록 yaw(degrees)를 계산한다.
    local +Y = forward 컨벤션이므로, 이동 방향이 정확히 +Y일 때 yaw=0."""
    import math
    dx, dy = delta_xy[0], delta_xy[1]
    if abs(dx) < 1e-6 and abs(dy) < 1e-6:
        return None
    # local forward(+Y)가 world (dx,dy) 방향을 향하도록 하는 Z 회전각
    yaw_rad = math.atan2(-dx, dy)
    return math.degrees(yaw_rad)


def setup(db):
    global _pc_frame_count, _pc_warmed_up, _pc_last_command, _pc_last_time, _pc_sim_start_time, _pc_last_anim_state
    global _pc_crossing_start_time
    _pc_frame_count = 0
    _pc_warmed_up = False
    _pc_last_command = None
    _pc_last_time = None
    _pc_sim_start_time = None
    _pc_last_anim_state = None
    _pc_crossing_start_time = None
    print("[pedestrian_crossing_controller] setup() 호출됨")


def compute(db):
    global _pc_frame_count, _pc_warmed_up, _pc_last_command, _pc_last_time, _pc_sim_start_time
    global _pc_crossing_start_time

    stage = omni.usd.get_context().get_stage()
    if stage is None:
        return True

    pedestrian_prim = stage.GetPrimAtPath(_pc_PEDESTRIAN_PATH)
    if not pedestrian_prim.IsValid():
        # 필수 prim이 없으면 조용히 스킵 (크래시 방지)
        return True

    waypoints = _pc_get_waypoint_positions(stage)
    if waypoints is None:
        print("[pedestrian_crossing_controller] WARNING: Waypoint prim 누락, 이번 tick 스킵")
        return True

    # wall-clock(time.time()) 기준으로 dt를 계산한다. timeline current_time은 step_simulation으로는
    # 실제로 진행되지 않음이 확인됨 (phase8_traffic_light_phases.py와 동일한 이유로 wall-clock 사용).
    current_time = time.time()
    _pc_frame_count += 1

    if _pc_sim_start_time is None:
        _pc_sim_start_time = current_time
    if _pc_last_time is None:
        _pc_last_time = current_time

    dt = current_time - _pc_last_time
    _pc_last_time = current_time
    dt = min(max(dt, 0.0), 0.5)  # 방어적 clamp (편집기 stall 등으로 인한 큰 gap 방지)

    # step_simulation으로는 timeline의 current_time(=stage time code)이 실제로 진행되지 않음이
    # 확인됨. SkelAnimation 재생은 stage time code를 기준으로 평가되므로, wall-clock 경과 시간을
    # 직접 timeline에 밀어넣어 스켈레톤 애니메이션이 실제로 진행되도록 한다.
    # omni.timeline의 current_time 단위는 초(seconds)이며, stage의 timeCodesPerSecond를 통해
    # 내부적으로 USD time code로 환산되어 SkelAnimation 평가에 쓰인다.
    omni.timeline.get_timeline_interface().set_current_time(current_time - _pc_sim_start_time)

    # WARMUP: 실제 경과 시간 기준으로 초기 구간은 이동 로직을 실행하지 않는다.
    if (current_time - _pc_sim_start_time) < _pc_WARMUP_SECONDS:
        return True
    _pc_warmed_up = True

    active_attr = pedestrian_prim.GetAttribute("active")
    if active_attr.IsValid() and active_attr.Get() is False:
        return True

    command_attr = pedestrian_prim.GetAttribute("command")
    command = command_attr.Get() if command_attr.IsValid() else "WAIT"

    if command == "RESET":
        _pc_reset_state(stage, pedestrian_prim, waypoints)
        _pc_sync_walk_animation(stage, "WAITING")
        _pc_crossing_start_time = None
        _pc_last_command = command
        return True

    state_attr = pedestrian_prim.GetAttribute("state")
    state = state_attr.Get() if state_attr.IsValid() else "WAITING"
    index_attr = pedestrian_prim.GetAttribute("current_waypoint_index")
    index = index_attr.Get() if index_attr.IsValid() else 0
    speed_attr = pedestrian_prim.GetAttribute("speed")
    speed = speed_attr.Get() if speed_attr.IsValid() else 1.0

    if command == "STOP":
        # 현재 위치에서 즉시 정지 (state는 WAITING으로 표기, 위치는 유지)
        if state == "CROSSING":
            state = "WAITING"
            state_attr.Set("WAITING")
        _pc_sync_walk_animation(stage, state)
        _pc_crossing_start_time = None
        _pc_last_command = command
        return True

    if command == "START" and state == "WAITING" and index == 0:
        state = "CROSSING"
        state_attr.Set("CROSSING")
        _pc_crossing_start_time = current_time

    if state != "CROSSING":
        _pc_sync_walk_animation(stage, state)
        _pc_last_command = command
        return True

    _pc_sync_walk_animation(stage, state)

    if _pc_crossing_start_time is None:
        _pc_crossing_start_time = current_time
    walk_elapsed_seconds = current_time - _pc_crossing_start_time
    current_stage_time_code = (current_time - _pc_sim_start_time) * stage.GetTimeCodesPerSecond()
    try:
        _pc_update_walk_pose(stage, walk_elapsed_seconds, current_stage_time_code)
    except Exception as exc:
        print(f"[pedestrian_crossing_controller] _update_walk_pose 오류: {exc}")

    # dt는 위에서 timeline current_time 차이로 이미 계산됨 (실제 경과 시간 기반)
    if dt <= 0.0:
        return True

    target_index = min(index + 1, len(waypoints) - 1)
    target = waypoints[target_index]

    xformable = UsdGeom.Xformable(pedestrian_prim)
    ops = xformable.GetOrderedXformOps()
    translate_op = None
    rotate_op = None
    for op in ops:
        if op.GetOpType() == UsdGeom.XformOp.TypeTranslate:
            translate_op = op
        elif op.GetOpType() == UsdGeom.XformOp.TypeRotateXYZ:
            rotate_op = op
    if translate_op is None:
        print("[pedestrian_crossing_controller] WARNING: translate op 없음, 이동 불가")
        return True

    current_pos = translate_op.Get()
    to_target = Gf.Vec3d(target[0] - current_pos[0], target[1] - current_pos[1], 0.0)
    dist = to_target.GetLength()

    if dist <= _pc_ARRIVAL_TOLERANCE:
        # Waypoint 도착 -> 다음 인덱스로 전환
        new_pos = Gf.Vec3d(target[0], target[1], current_pos[2])
        translate_op.Set(new_pos)
        index = target_index
        index_attr.Set(index)
        if index >= len(waypoints) - 1:
            state = "ARRIVED"
            state_attr.Set("ARRIVED")
            _pc_sync_walk_animation(stage, state)
            print("[pedestrian_crossing_controller] NorthArrival 도착, state=ARRIVED")
    else:
        step = min(speed * dt, dist)
        direction = Gf.Vec3d(to_target[0] / dist, to_target[1] / dist, 0.0)
        new_pos = Gf.Vec3d(
            current_pos[0] + direction[0] * step,
            current_pos[1] + direction[1] * step,
            current_pos[2],  # Z 높이는 이동 중 유지
        )
        translate_op.Set(new_pos)

        if rotate_op is not None:
            yaw = _pc_face_direction((direction[0], direction[1]))
            if yaw is not None:
                rotate_op.Set(Gf.Vec3d(0, 0, yaw))

    _pc_last_command = command
    return True
