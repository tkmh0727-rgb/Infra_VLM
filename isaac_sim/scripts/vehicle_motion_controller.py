"""
Vehicle_Moving_01 East-to-West crossing motion controller.

/World/Actors/Vehicles/Vehicle_Moving_01 의 root transform을 매 tick마다
점진적으로 이동시켜, /World/Scenario/Waypoints/Vehicle_Moving_01 의 6개
Waypoint(EastSpawn -> EastApproach -> EastStopLine -> IntersectionCenter ->
WestExit -> WestDespawn)를 순서대로 따라가도록 한다.

ScriptNode(OnPlaybackTick -> ScriptNode)로 연결해서 사용하며, 아래 setup(db)/
compute(db) 인터페이스를 따른다. module-level global로 상태를 유지한다.

State machine: WAITING -> APPROACHING -> CROSSING -> EXITING -> ARRIVED,
RESET 명령으로 언제든 WAITING(EastSpawn)으로 복귀 가능하다.

Command 인터페이스 (Vehicle_Moving_01의 custom attribute):
    command: "WAIT" | "START" | "STOP" | "RESET"
    state:   "WAITING" | "APPROACHING" | "CROSSING" | "EXITING" | "ARRIVED" (읽기 전용)
    speed:   목표 이동 속도(m/s), 기본 4.0, 테스트 허용 범위 2.0~5.0
    current_waypoint_index: 0~5 (controller가 갱신)
    active:  False면 controller가 아무 것도 하지 않음
"""

import omni.usd
import omni.timeline
from pxr import UsdGeom, Gf

VEHICLE_PATH = "/World/Actors/Vehicles/Vehicle_Moving_01"
WAYPOINTS_ROOT = "/World/Scenario/Waypoints/Vehicle_Moving_01"
WAYPOINT_ORDER = ["EastSpawn", "EastApproach", "EastStopLine", "IntersectionCenter", "WestExit", "WestDespawn"]
ARRIVAL_TOLERANCE = 0.05  # m
WARMUP_SECONDS = 0.5

# segment index -> state name while traveling TO that index
SEGMENT_STATE = {
    1: "APPROACHING",
    2: "APPROACHING",
    3: "CROSSING",
    4: "CROSSING",
    5: "EXITING",
}

_warmed_up = False
_last_command = None
_last_time = None
_sim_start_time = None


def _get_waypoint_positions(stage):
    positions = []
    for name in WAYPOINT_ORDER:
        prim = stage.GetPrimAtPath(f"{WAYPOINTS_ROOT}/{name}")
        if not prim.IsValid():
            return None
        pos = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0).ExtractTranslation()
        positions.append(Gf.Vec3d(pos[0], pos[1], pos[2]))
    return positions


def _reset_state(vehicle_prim, waypoints):
    """EastSpawn(인덱스 0)으로 즉시 복귀. RESET은 순간 이동으로 처리한다."""
    spawn = waypoints[0]
    xformable = UsdGeom.Xformable(vehicle_prim)
    translate_op = None
    rotate_op = None
    for op in xformable.GetOrderedXformOps():
        if op.GetOpType() == UsdGeom.XformOp.TypeTranslate:
            translate_op = op
        elif op.GetOpType() == UsdGeom.XformOp.TypeRotateXYZ:
            rotate_op = op
    if translate_op:
        translate_op.Set(spawn)
    if rotate_op:
        rotate_op.Set(Gf.Vec3d(0, 0, 0))  # native forward(+X)를 그대로 향함 (동쪽)

    vehicle_prim.GetAttribute("state").Set("WAITING")
    vehicle_prim.GetAttribute("current_waypoint_index").Set(0)
    vehicle_prim.GetAttribute("command").Set("WAIT")
    print("[vehicle_motion_controller] RESET 완료 -> EastSpawn, state=WAITING")


def _face_direction(delta_xy):
    """이동 방향(world +X 기준)을 바라보도록 yaw(degrees)를 계산한다.
    local +X = forward 컨벤션이므로, 이동 방향이 정확히 +X일 때 yaw=0."""
    import math
    dx, dy = delta_xy[0], delta_xy[1]
    if abs(dx) < 1e-6 and abs(dy) < 1e-6:
        return None
    yaw_rad = math.atan2(dy, dx)
    return math.degrees(yaw_rad)


def setup(db):
    global _warmed_up, _last_command, _last_time, _sim_start_time
    _warmed_up = False
    _last_command = None
    _last_time = None
    _sim_start_time = None
    print("[vehicle_motion_controller] setup() 호출됨")


def compute(db):
    global _warmed_up, _last_command, _last_time, _sim_start_time

    stage = omni.usd.get_context().get_stage()
    if stage is None:
        return True

    vehicle_prim = stage.GetPrimAtPath(VEHICLE_PATH)
    if not vehicle_prim.IsValid():
        return True

    waypoints = _get_waypoint_positions(stage)
    if waypoints is None:
        print("[vehicle_motion_controller] WARNING: Waypoint prim 누락, 이번 tick 스킵")
        return True

    current_time = omni.timeline.get_timeline_interface().get_current_time()

    if _sim_start_time is None:
        _sim_start_time = current_time
    if _last_time is None:
        _last_time = current_time

    dt = current_time - _last_time
    _last_time = current_time
    if dt < 0.0 or dt > 1.0:
        dt = 0.0

    if (current_time - _sim_start_time) < WARMUP_SECONDS:
        return True
    _warmed_up = True

    active_attr = vehicle_prim.GetAttribute("active")
    if active_attr.IsValid() and active_attr.Get() is False:
        return True

    command_attr = vehicle_prim.GetAttribute("command")
    command = command_attr.Get() if command_attr.IsValid() else "WAIT"

    if command == "RESET":
        _reset_state(vehicle_prim, waypoints)
        _last_command = command
        return True

    state_attr = vehicle_prim.GetAttribute("state")
    state = state_attr.Get() if state_attr.IsValid() else "WAITING"
    index_attr = vehicle_prim.GetAttribute("current_waypoint_index")
    index = index_attr.Get() if index_attr.IsValid() else 0
    speed_attr = vehicle_prim.GetAttribute("speed")
    speed = speed_attr.Get() if speed_attr.IsValid() else 4.0

    if command == "STOP":
        if state != "WAITING" and state != "ARRIVED":
            state_attr.Set("WAITING")
        _last_command = command
        return True

    if command == "START" and state == "WAITING" and index == 0:
        state = SEGMENT_STATE.get(1, "APPROACHING")
        state_attr.Set(state)

    if state not in ("APPROACHING", "CROSSING", "EXITING"):
        _last_command = command
        return True

    if dt <= 0.0:
        return True

    target_index = min(index + 1, len(waypoints) - 1)
    target = waypoints[target_index]

    xformable = UsdGeom.Xformable(vehicle_prim)
    translate_op = None
    rotate_op = None
    for op in xformable.GetOrderedXformOps():
        if op.GetOpType() == UsdGeom.XformOp.TypeTranslate:
            translate_op = op
        elif op.GetOpType() == UsdGeom.XformOp.TypeRotateXYZ:
            rotate_op = op
    if translate_op is None:
        print("[vehicle_motion_controller] WARNING: translate op 없음, 이동 불가")
        return True

    current_pos = translate_op.Get()
    to_target = Gf.Vec3d(target[0] - current_pos[0], target[1] - current_pos[1], 0.0)
    dist = to_target.GetLength()

    if dist <= ARRIVAL_TOLERANCE:
        new_pos = Gf.Vec3d(target[0], target[1], current_pos[2])
        translate_op.Set(new_pos)
        index = target_index
        index_attr.Set(index)
        if index >= len(waypoints) - 1:
            state = "ARRIVED"
            state_attr.Set("ARRIVED")
            print("[vehicle_motion_controller] WestDespawn 도착, state=ARRIVED")
        else:
            next_state = SEGMENT_STATE.get(index + 1, state)
            if next_state != state:
                state = next_state
                state_attr.Set(state)
    else:
        step = min(speed * dt, dist)
        direction = Gf.Vec3d(to_target[0] / dist, to_target[1] / dist, 0.0)
        new_pos = Gf.Vec3d(
            current_pos[0] + direction[0] * step,
            current_pos[1] + direction[1] * step,
            current_pos[2],  # Z 높이는 이동 중 유지 (roll/pitch 변경 없음)
        )
        translate_op.Set(new_pos)

        if rotate_op is not None:
            yaw = _face_direction((direction[0], direction[1]))
            if yaw is not None:
                rotate_op.Set(Gf.Vec3d(0, 0, yaw))

    _last_command = command
    return True
