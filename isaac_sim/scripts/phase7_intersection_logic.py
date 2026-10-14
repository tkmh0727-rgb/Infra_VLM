"""
Phase 7 재설계: T자형(주도로+측도로) 현실적 로드사이드 횡단보도 통합 컨트롤러 로직.

이 파일은 별도의 일반 Python 모듈로 두고, ScriptNode의 scriptPath 대상은
`phase6_combined_controller.py`(아주 작은 thin wrapper)만 가리키게 한다.
Kit ScriptNode의 scriptPath 파일이 일정 크기/복잡도(약 300줄 이상)를 넘으면
예외 로그 없이 조용히 tick을 멈추는 현상이 이 프로젝트에서 반복 확인되었기
때문이다 (일반 Python import는 이 제한의 영향을 받지 않는다).

설계 변경 (이전 4-way 교차로 -> T자 교차로):
- 주도로(main road, EW)는 신호 없이 자유 통행 (실제 T자 교차로의 우선도로처럼).
- 측도로(side road, 남행/북쪽에서 진입)에만 차량 신호(RED/YELLOW/GREEN) 존재.
- 횡단보도는 측도로 위, 정지선 바로 앞에 위치 (교차로 중앙이 아님).
- 보행자 신호는 차량(측도로) 신호와 상호 배타적으로 조율되는 6단계 마스터
  사이클로 관리한다 (SIDE_GREEN -> SIDE_YELLOW -> ALL_RED -> PED_GREEN ->
  PED_CLEAR -> ALL_RED -> 반복).
"""

import omni.usd
import omni.timeline
from pxr import UsdGeom, UsdShade, Gf
import math

PEDESTRIAN_PATH = "/World/Actors/Pedestrians/Pedestrian_01"
PED_WAYPOINTS_ROOT = "/World/Scenario/Waypoints/Pedestrian_01"
PED_WAYPOINT_ORDER = ["WestSidewalk", "WestEntry", "CrosswalkCenter", "EastEntry", "EastSidewalk"]

# 각 차량: group=None 이면 신호 게이팅 없이 항상 자유 통행(주도로).
# group="SIDE" 이면 waypoint index==STOP_LINE_INDEX(정지선)에서 신호를 확인한다.
STOP_LINE_INDEX = 2
VEHICLE_CONFIGS = [
    {
        "path": "/World/Actors/Vehicles/Vehicle_Moving_01",
        "waypoints_root": "/World/Scenario/Waypoints/Vehicle_Moving_01",
        "order": ["EastSpawn", "EastApproach", "EastStopLine", "IntersectionCenter", "WestExit", "WestDespawn"],
        "group": None,
    },
    {
        "path": "/World/Actors/Vehicles/Vehicle_Moving_02",
        "waypoints_root": "/World/Scenario/Waypoints/Vehicle_Moving_02",
        "order": ["SideSpawn", "SideApproach", "SideStopLine", "JunctionCenter", "Despawn"],
        "group": "SIDE",
    },
]
VEH_SEGMENT_STATE = {1: "APPROACHING", 2: "APPROACHING", 3: "CROSSING", 4: "EXITING"}

OCCLUDER_PATH = "/World/Actors/Vehicles/Vehicle_Occluder_01"

SCENARIO_CONTROLLER_PATH = "/World/Scenario/ScenarioController"
SIGNAL_CONTROLLER_PATH = "/World/Scenario/SignalController"
INTERSECTION_CONTROLLER_PATH = "/World/Scenario/IntersectionController"
VEHICLE_SIGNAL_CONTROLLER_PATH = "/World/Scenario/VehicleSignalController"

PED_RED_LENS_MAT = "/World/Infrastructure/TrafficSignals/Materials/RedLensMat"
PED_GREEN_LENS_MAT = "/World/Infrastructure/TrafficSignals/Materials/GreenLensMat"

# 남은 차량 신호(SideRoad approach, 이전 세션의 NorthApproach 프리즘을 재배치한 것)는
# NS 재질 세트를 그대로 사용한다 (Material 자체는 재생성하지 않고 재사용).
VEH_SIGNAL_MATS = {
    "SIDE": {
        "RED": "/World/Infrastructure/TrafficSignals/Materials/NSRedMat",
        "YELLOW": "/World/Infrastructure/TrafficSignals/Materials/NSYellowMat",
        "GREEN": "/World/Infrastructure/TrafficSignals/Materials/NSGreenMat",
    },
}
VEH_SIGNAL_BASE_COLORS = {
    "RED": Gf.Vec3f(0.9, 0.03, 0.03),
    "YELLOW": Gf.Vec3f(0.95, 0.75, 0.05),
    "GREEN": Gf.Vec3f(0.03, 0.8, 0.12),
}

ARRIVAL_TOLERANCE = 0.05
WARMUP_SECONDS = 0.5

# --- 6단계 마스터 신호 사이클 (측도로 차량 <-> 보행자, 상호 배타) ---
MASTER_ORDER = ["SIDE_GREEN", "SIDE_YELLOW", "ALL_RED_1", "PED_GREEN", "PED_CLEAR", "ALL_RED_2"]
MASTER_DURATIONS = {
    "SIDE_GREEN": 10.0, "SIDE_YELLOW": 3.0, "ALL_RED_1": 2.0,
    "PED_GREEN": 10.0, "PED_CLEAR": 3.0, "ALL_RED_2": 2.0,
}
MASTER_CYCLE_TIME = sum(MASTER_DURATIONS.values())  # 30.0
MASTER_NEXT = {p: MASTER_ORDER[(i + 1) % len(MASTER_ORDER)] for i, p in enumerate(MASTER_ORDER)}
# 각 마스터 phase에서 (측도로 차량신호, 보행자신호) 표시값
PHASE_TO_LIGHTS = {
    "SIDE_GREEN":  ("GREEN",  "RED"),
    "SIDE_YELLOW": ("YELLOW", "RED"),
    "ALL_RED_1":   ("RED",    "RED"),
    "PED_GREEN":   ("RED",    "GREEN"),
    "PED_CLEAR":   ("RED",    "FLASHING_RED"),
    "ALL_RED_2":   ("RED",    "RED"),
}
FLASH_INTERVAL = 0.5

_sim_start_time = None
_last_time = None

_scenario_start_time = None

SPAT_LOG_INTERVAL = 0.1
_spat_log = []
_last_spat_log_time = None


def get_spat_log():
    return list(_spat_log)


def clear_spat_log():
    global _spat_log, _last_spat_log_time
    _spat_log = []
    _last_spat_log_time = None


def _export_spat_log(csv_path, json_path, clear_after):
    import csv
    import json

    fields = ["timestamp", "signal_id", "phase", "remaining_time", "next_phase",
              "cycle_time", "is_valid", "data_age", "sequence_number"]
    if csv_path:
        with open(csv_path, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fields)
            writer.writeheader()
            for row in _spat_log:
                writer.writerow(row)
    if json_path:
        phase_counts = {}
        for row in _spat_log:
            phase_counts[row["phase"]] = phase_counts.get(row["phase"], 0) + 1
        summary = {
            "record_count": len(_spat_log),
            "signal_id": "Pedestrian_Crosswalk_SideRoad",
            "cycle_time": MASTER_CYCLE_TIME,
            "timestamp_range": [_spat_log[0]["timestamp"], _spat_log[-1]["timestamp"]] if _spat_log else None,
            "sequence_number_range": [_spat_log[0]["sequence_number"], _spat_log[-1]["sequence_number"]] if _spat_log else None,
            "phase_record_counts": phase_counts,
            "csv_path": csv_path,
        }
        with open(json_path, "w") as f:
            json.dump(summary, f, indent=2)
    print(f"[phase7_intersection_logic] SPaT log exported: {len(_spat_log)} records -> {csv_path}, {json_path}")
    if clear_after:
        clear_spat_log()


_waypoint_cache = {}


def _get_positions(stage, root, order):
    """정적 waypoint의 월드 트랜스폼을 최초 1회만 계산하고 캐시한다 (매 tick 반복
    계산이 ScriptNode 성능/워치독 문제의 원인 중 하나로 의심되어 도입됨)."""
    cache_key = (root, tuple(order))
    cached = _waypoint_cache.get(cache_key)
    if cached is not None:
        return cached
    positions = []
    for name in order:
        prim = stage.GetPrimAtPath(f"{root}/{name}")
        if not prim.IsValid():
            return None
        p = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0).ExtractTranslation()
        positions.append(Gf.Vec3d(p[0], p[1], p[2]))
    _waypoint_cache[cache_key] = positions
    return positions


def _get_ops(prim):
    t_op = None
    r_op = None
    for op in UsdGeom.Xformable(prim).GetOrderedXformOps():
        if op.GetOpType() == UsdGeom.XformOp.TypeTranslate:
            t_op = op
        elif op.GetOpType() == UsdGeom.XformOp.TypeRotateXYZ:
            r_op = op
    return t_op, r_op


def _face_dir_y_forward(dx, dy):
    if abs(dx) < 1e-6 and abs(dy) < 1e-6:
        return None
    return math.degrees(math.atan2(-dx, dy))


def _face_dir_x_forward(dx, dy):
    if abs(dx) < 1e-6 and abs(dy) < 1e-6:
        return None
    return math.degrees(math.atan2(dy, dx))


def _initial_yaw(waypoints, face_dir_fn):
    """RESET 시 정지 자세가 실제 이동 방향(첫 구간 waypoints[0]->waypoints[1])을
    향하도록 계산한다. 이전에는 RESET마다 rotateXYZ를 무조건 (0,0,0)으로 되돌려,
    차량/보행자가 실제로는 반대 방향을 향한 채 대기하는 문제가 있었다."""
    if len(waypoints) < 2:
        return 0.0
    p0, p1 = waypoints[0], waypoints[1]
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    yaw = face_dir_fn(dx, dy)
    return yaw if yaw is not None else 0.0


def _step_pedestrian(stage, dt):
    ped = stage.GetPrimAtPath(PEDESTRIAN_PATH)
    if not ped.IsValid():
        return
    waypoints = _get_positions(stage, PED_WAYPOINTS_ROOT, PED_WAYPOINT_ORDER)
    if waypoints is None:
        return

    active_attr = ped.GetAttribute("active")
    if active_attr.IsValid() and active_attr.Get() is False:
        return

    command = ped.GetAttribute("command").Get()
    state_attr = ped.GetAttribute("state")
    state = state_attr.Get()
    index_attr = ped.GetAttribute("current_waypoint_index")
    index = index_attr.Get()
    speed = ped.GetAttribute("speed").Get()

    t_op, r_op = _get_ops(ped)

    if command == "RESET":
        t_op.Set(waypoints[0])
        rest_yaw = _initial_yaw(waypoints, _face_dir_y_forward)
        r_op.Set(Gf.Vec3d(0, 0, rest_yaw))
        state_attr.Set("WAITING")
        index_attr.Set(0)
        ped.GetAttribute("command").Set("WAIT")
        return

    if command == "STOP":
        if state == "CROSSING":
            state_attr.Set("WAITING")
        return

    if command == "START" and state == "WAITING" and index == 0:
        state = "CROSSING"
        state_attr.Set("CROSSING")

    if state != "CROSSING" or dt <= 0.0:
        return

    target_index = min(index + 1, len(waypoints) - 1)
    target = waypoints[target_index]
    current_pos = t_op.Get()
    to_target = Gf.Vec3d(target[0] - current_pos[0], target[1] - current_pos[1], 0.0)
    dist = to_target.GetLength()

    if dist <= ARRIVAL_TOLERANCE:
        t_op.Set(Gf.Vec3d(target[0], target[1], current_pos[2]))
        index = target_index
        index_attr.Set(index)
        if index >= len(waypoints) - 1:
            state_attr.Set("ARRIVED")
    else:
        step = min(speed * dt, dist)
        direction = Gf.Vec3d(to_target[0] / dist, to_target[1] / dist, 0.0)
        new_pos = Gf.Vec3d(current_pos[0] + direction[0] * step, current_pos[1] + direction[1] * step, current_pos[2])
        t_op.Set(new_pos)
        yaw = _face_dir_y_forward(direction[0], direction[1])
        if yaw is not None:
            r_op.Set(Gf.Vec3d(0, 0, yaw))


def _step_vehicle(stage, dt, veh_cfg, group_signal_color):
    """단일 차량의 상태 전이/이동을 처리한다. group이 None이면(주도로) 신호와
    무관하게 항상 자유 통행한다. group이 있으면(측도로) 정지선(index==
    STOP_LINE_INDEX) 도착 시 그 그룹의 신호가 GREEN이 아니면 대기하고, GREEN이
    되면 재출발한다. 일단 정지선을 통과하면 이후 신호와 무관하게 끝까지 진행한다."""
    veh = stage.GetPrimAtPath(veh_cfg["path"])
    if not veh.IsValid():
        return
    waypoints = _get_positions(stage, veh_cfg["waypoints_root"], veh_cfg["order"])
    if waypoints is None:
        return

    active_attr = veh.GetAttribute("active")
    if active_attr.IsValid() and active_attr.Get() is False:
        return

    group = veh_cfg["group"]

    command = veh.GetAttribute("command").Get()
    state_attr = veh.GetAttribute("state")
    state = state_attr.Get()
    index_attr = veh.GetAttribute("current_waypoint_index")
    index = index_attr.Get()
    speed = veh.GetAttribute("speed").Get()

    t_op, r_op = _get_ops(veh)

    if command == "RESET":
        t_op.Set(waypoints[0])
        rest_yaw = _initial_yaw(waypoints, _face_dir_x_forward)
        r_op.Set(Gf.Vec3d(0, 0, rest_yaw))
        state_attr.Set("WAITING")
        index_attr.Set(0)
        veh.GetAttribute("command").Set("WAIT")
        return

    if command == "STOP":
        if state not in ("WAITING", "ARRIVED"):
            state_attr.Set("WAITING")
        return

    if command == "START" and state == "WAITING" and index == 0:
        state = VEH_SEGMENT_STATE.get(1, "APPROACHING")
        state_attr.Set(state)

    if state == "STOPPED_AT_LINE":
        if group is None or group_signal_color == "GREEN":
            state_attr.Set(VEH_SEGMENT_STATE.get(STOP_LINE_INDEX + 1, "CROSSING"))
        else:
            return

    if state not in ("APPROACHING", "CROSSING", "EXITING") or dt <= 0.0:
        return

    target_index = min(index + 1, len(waypoints) - 1)
    target = waypoints[target_index]
    current_pos = t_op.Get()
    to_target = Gf.Vec3d(target[0] - current_pos[0], target[1] - current_pos[1], 0.0)
    dist = to_target.GetLength()

    if dist <= ARRIVAL_TOLERANCE:
        if group is not None and target_index == STOP_LINE_INDEX and group_signal_color != "GREEN":
            t_op.Set(Gf.Vec3d(target[0], target[1], current_pos[2]))
            index_attr.Set(STOP_LINE_INDEX)
            state_attr.Set("STOPPED_AT_LINE")
            return

        t_op.Set(Gf.Vec3d(target[0], target[1], current_pos[2]))
        index = target_index
        index_attr.Set(index)
        if index >= len(waypoints) - 1:
            state_attr.Set("ARRIVED")
        else:
            next_state = VEH_SEGMENT_STATE.get(index + 1, state)
            if next_state != state:
                state_attr.Set(next_state)
    else:
        step = min(speed * dt, dist)
        direction = Gf.Vec3d(to_target[0] / dist, to_target[1] / dist, 0.0)
        new_pos = Gf.Vec3d(current_pos[0] + direction[0] * step, current_pos[1] + direction[1] * step, current_pos[2])
        t_op.Set(new_pos)
        yaw = _face_dir_x_forward(direction[0], direction[1])
        if yaw is not None:
            r_op.Set(Gf.Vec3d(0, 0, yaw))


_shader_cache = {}


def _set_lens_material_state(stage, mat_path, base_color, active):
    shader = _shader_cache.get(mat_path)
    if shader is None:
        mat_prim = stage.GetPrimAtPath(mat_path)
        if not mat_prim.IsValid():
            return
        for child in mat_prim.GetChildren():
            if child.IsA(UsdShade.Shader):
                shader = UsdShade.Shader(child)
                break
        if shader is None:
            return
        _shader_cache[mat_path] = shader
    if active:
        shader.GetInput("diffuseColor").Set(Gf.Vec3f(base_color))
        shader.GetInput("emissiveColor").Set(Gf.Vec3f(base_color[0] * 2.0, base_color[1] * 2.0, base_color[2] * 2.0))
    else:
        dim = Gf.Vec3f(base_color[0] * 0.15, base_color[1] * 0.15, base_color[2] * 0.15)
        shader.GetInput("diffuseColor").Set(dim)
        shader.GetInput("emissiveColor").Set(Gf.Vec3f(0.0, 0.0, 0.0))


_last_ped_signal_state = None


def _apply_ped_signal_visual(stage, ped_color, elapsed_in_master_phase):
    global _last_ped_signal_state
    if ped_color == "FLASHING_RED":
        blink_on = int(elapsed_in_master_phase / FLASH_INTERVAL) % 2 == 0
        key = ("FLASHING_RED", blink_on)
    else:
        key = (ped_color, None)
    if _last_ped_signal_state == key:
        return
    _last_ped_signal_state = key

    if ped_color == "GREEN":
        _set_lens_material_state(stage, PED_RED_LENS_MAT, VEH_SIGNAL_BASE_COLORS["RED"], False)
        _set_lens_material_state(stage, PED_GREEN_LENS_MAT, VEH_SIGNAL_BASE_COLORS["GREEN"], True)
    elif ped_color == "FLASHING_RED":
        blink_on = key[1]
        _set_lens_material_state(stage, PED_RED_LENS_MAT, VEH_SIGNAL_BASE_COLORS["RED"], blink_on)
        _set_lens_material_state(stage, PED_GREEN_LENS_MAT, VEH_SIGNAL_BASE_COLORS["GREEN"], False)
    else:  # RED
        _set_lens_material_state(stage, PED_RED_LENS_MAT, VEH_SIGNAL_BASE_COLORS["RED"], True)
        _set_lens_material_state(stage, PED_GREEN_LENS_MAT, VEH_SIGNAL_BASE_COLORS["GREEN"], False)


_last_vehicle_signal_color = {}


def _apply_vehicle_signal_visual(stage, group, color):
    if _last_vehicle_signal_color.get(group) == color:
        return
    _last_vehicle_signal_color[group] = color
    mats = VEH_SIGNAL_MATS[group]
    for c, path in mats.items():
        _set_lens_material_state(stage, path, VEH_SIGNAL_BASE_COLORS[c], c == color)


def _reset_master(stage, ic):
    ic.GetAttribute("master_phase").Set(MASTER_ORDER[0])
    ic.GetAttribute("elapsed_in_master_phase").Set(0.0)
    ic.GetAttribute("remaining_time").Set(MASTER_DURATIONS[MASTER_ORDER[0]])
    ic.GetAttribute("next_master_phase").Set(MASTER_NEXT[MASTER_ORDER[0]])
    ic.GetAttribute("running").Set(False)

    sig = stage.GetPrimAtPath(SIGNAL_CONTROLLER_PATH)
    if sig.IsValid():
        sig.GetAttribute("spat_sequence_number").Set(0)


def _force_master_phase(ic, phase):
    ic.GetAttribute("master_phase").Set(phase)
    ic.GetAttribute("elapsed_in_master_phase").Set(0.0)
    ic.GetAttribute("remaining_time").Set(MASTER_DURATIONS[phase])
    ic.GetAttribute("next_master_phase").Set(MASTER_NEXT[phase])
    ic.GetAttribute("running").Set(True)


def _step_intersection(stage, dt, current_time):
    ic = stage.GetPrimAtPath(INTERSECTION_CONTROLLER_PATH)
    vsc = stage.GetPrimAtPath(VEHICLE_SIGNAL_CONTROLLER_PATH)
    sig = stage.GetPrimAtPath(SIGNAL_CONTROLLER_PATH)
    if not ic.IsValid():
        return

    command = ic.GetAttribute("command").Get()

    if command == "RESET":
        _reset_master(stage, ic)
        ic.GetAttribute("command").Set("WAIT")
    elif command == "START":
        ic.GetAttribute("running").Set(True)
        ic.GetAttribute("command").Set("WAIT")
    elif command == "PAUSE":
        ic.GetAttribute("running").Set(False)
        ic.GetAttribute("command").Set("WAIT")
    elif command == "SET_PHASE":
        requested = ic.GetAttribute("requested_phase").Get()
        if requested in MASTER_DURATIONS:
            _force_master_phase(ic, requested)
        ic.GetAttribute("command").Set("WAIT")
    elif command == "SET_REMAINING_TIME":
        requested_t = ic.GetAttribute("requested_remaining_time").Get()
        if requested_t is not None and requested_t >= 0.0:
            ic.GetAttribute("remaining_time").Set(requested_t)
            phase = ic.GetAttribute("master_phase").Get()
            elapsed = max(0.0, MASTER_DURATIONS.get(phase, requested_t) - requested_t)
            ic.GetAttribute("elapsed_in_master_phase").Set(elapsed)
        ic.GetAttribute("command").Set("WAIT")
    elif command == "EXPORT_SPAT_LOG" and sig.IsValid():
        csv_path = sig.GetAttribute("export_csv_path").Get() or ""
        json_path = sig.GetAttribute("export_json_path").Get() or ""
        clear_after = sig.GetAttribute("export_clear_after").Get()
        try:
            _export_spat_log(csv_path, json_path, bool(clear_after))
        except Exception as e:
            print("[phase7_intersection_logic] SPaT export error:", e)
        ic.GetAttribute("command").Set("WAIT")

    running = ic.GetAttribute("running").Get()
    phase = ic.GetAttribute("master_phase").Get()
    elapsed = ic.GetAttribute("elapsed_in_master_phase").Get()

    if running and dt > 0.0:
        elapsed += dt
        duration = MASTER_DURATIONS[phase]
        while elapsed >= duration:
            elapsed -= duration
            phase = MASTER_NEXT[phase]
            duration = MASTER_DURATIONS[phase]
        ic.GetAttribute("master_phase").Set(phase)
        ic.GetAttribute("elapsed_in_master_phase").Set(elapsed)
        ic.GetAttribute("remaining_time").Set(duration - elapsed)
        ic.GetAttribute("next_master_phase").Set(MASTER_NEXT[phase])

    remaining_now = ic.GetAttribute("remaining_time").Get()
    side_color, ped_color = PHASE_TO_LIGHTS[phase]

    if vsc.IsValid():
        vsc.GetAttribute("side_phase").Set(side_color)
        vsc.GetAttribute("remaining_time").Set(remaining_now)
    _apply_vehicle_signal_visual(stage, "SIDE", side_color)
    _apply_ped_signal_visual(stage, ped_color, elapsed)

    if sig.IsValid():
        seq = sig.GetAttribute("spat_sequence_number").Get()
        seq = 0 if seq is None else seq
        probe_phase = MASTER_NEXT[phase]
        for _ in range(len(MASTER_ORDER)):
            _, probe_ped = PHASE_TO_LIGHTS[probe_phase]
            if probe_ped != ped_color:
                break
            probe_phase = MASTER_NEXT[probe_phase]
        next_ped_color = probe_ped

        sig.GetAttribute("phase").Set(ped_color)
        sig.GetAttribute("elapsed_in_phase").Set(elapsed)
        sig.GetAttribute("remaining_time").Set(remaining_now)
        sig.GetAttribute("running").Set(running)
        sig.GetAttribute("spat_timestamp").Set(current_time)
        sig.GetAttribute("spat_next_phase").Set(next_ped_color)
        sig.GetAttribute("spat_cycle_time").Set(MASTER_CYCLE_TIME)
        sig.GetAttribute("spat_is_valid").Set(True)
        sig.GetAttribute("spat_data_age").Set(0.0)
        sig.GetAttribute("spat_sequence_number").Set(seq + 1)

        global _last_spat_log_time
        if _last_spat_log_time is None or (current_time - _last_spat_log_time) >= SPAT_LOG_INTERVAL:
            _last_spat_log_time = current_time
            _spat_log.append({
                "timestamp": current_time,
                "signal_id": "Pedestrian_Crosswalk_SideRoad",
                "phase": ped_color,
                "remaining_time": remaining_now,
                "next_phase": next_ped_color,
                "cycle_time": MASTER_CYCLE_TIME,
                "is_valid": True,
                "data_age": 0.0,
                "sequence_number": seq + 1,
            })


def _reset_all_scenario(stage, controller_prim):
    global _scenario_start_time
    ped = stage.GetPrimAtPath(PEDESTRIAN_PATH)
    occ = stage.GetPrimAtPath(OCCLUDER_PATH)
    ic = stage.GetPrimAtPath(INTERSECTION_CONTROLLER_PATH)

    if ped.IsValid():
        ped.GetAttribute("command").Set("RESET")
    for cfg in VEHICLE_CONFIGS:
        veh = stage.GetPrimAtPath(cfg["path"])
        if veh.IsValid():
            veh.GetAttribute("command").Set("RESET")
    if occ.IsValid():
        occ.GetAttribute("state").Set("PARKED")
    if ic.IsValid():
        _reset_master(stage, ic)

    _scenario_start_time = None

    controller_prim.GetAttribute("scenario_state").Set("READY")
    controller_prim.GetAttribute("command").Set("WAIT")
    print("[phase7_intersection_logic] scenario RESET 완료")


def _step_scenario_controller(stage, current_time):
    controller_prim = stage.GetPrimAtPath(SCENARIO_CONTROLLER_PATH)
    if not controller_prim.IsValid():
        return

    command_attr = controller_prim.GetAttribute("command")
    command = command_attr.Get() if command_attr.IsValid() else "WAIT"

    ped = stage.GetPrimAtPath(PEDESTRIAN_PATH)
    veh1 = stage.GetPrimAtPath(VEHICLE_CONFIGS[0]["path"])
    veh2 = stage.GetPrimAtPath(VEHICLE_CONFIGS[1]["path"])
    occ = stage.GetPrimAtPath(OCCLUDER_PATH)
    ic = stage.GetPrimAtPath(INTERSECTION_CONTROLLER_PATH)

    if command == "RESET":
        _reset_all_scenario(stage, controller_prim)
        return

    if command == "STOP":
        if ped.IsValid():
            ped.GetAttribute("command").Set("STOP")
        if veh1.IsValid():
            veh1.GetAttribute("command").Set("STOP")
        if veh2.IsValid():
            veh2.GetAttribute("command").Set("STOP")
        if ic.IsValid():
            ic.GetAttribute("running").Set(False)
        controller_prim.GetAttribute("scenario_state").Set("STOPPED")
        controller_prim.GetAttribute("command").Set("WAIT")
        return

    if command == "START_INTERSECTION":
        if ic.IsValid():
            ic.GetAttribute("running").Set(True)
        controller_prim.GetAttribute("command").Set("WAIT")
        return

    if command in ("SET_SIDE_GREEN", "SET_PED_GREEN", "SET_ALL_RED"):
        target = {
            "SET_SIDE_GREEN": "SIDE_GREEN",
            "SET_PED_GREEN": "PED_GREEN",
            "SET_ALL_RED": "ALL_RED_1",
        }[command]
        if ic.IsValid():
            _force_master_phase(ic, target)
        controller_prim.GetAttribute("command").Set("WAIT")
        return

    if command == "START_PEDESTRIAN":
        if ped.IsValid():
            ped.GetAttribute("command").Set("START")
        controller_prim.GetAttribute("command").Set("WAIT")
        return

    if command in ("START_VEHICLE", "START_VEHICLE_1"):
        if veh1.IsValid():
            veh1.GetAttribute("command").Set("START")
        controller_prim.GetAttribute("command").Set("WAIT")
        return

    if command == "START_VEHICLE_2":
        if veh2.IsValid():
            veh2.GetAttribute("command").Set("START")
        controller_prim.GetAttribute("command").Set("WAIT")
        return

    if command == "SET_OCCLUDER_ACTIVE":
        if occ.IsValid():
            occ.GetAttribute("active").Set(True)
        controller_prim.GetAttribute("command").Set("WAIT")
        return

    if command == "SET_OCCLUDER_INACTIVE":
        if occ.IsValid():
            occ.GetAttribute("active").Set(False)
        controller_prim.GetAttribute("command").Set("WAIT")
        return


def setup(db):
    global _sim_start_time, _last_time, _scenario_start_time
    global _last_vehicle_signal_color, _last_ped_signal_state
    _sim_start_time = None
    _last_time = None
    _scenario_start_time = None
    _waypoint_cache.clear()
    _shader_cache.clear()
    _last_vehicle_signal_color = {}
    _last_ped_signal_state = None
    clear_spat_log()
    print("[phase7_intersection_logic] setup() 호출됨")


def compute(db):
    global _sim_start_time, _last_time

    try:
        stage = omni.usd.get_context().get_stage()
        if stage is None:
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

        try:
            _step_scenario_controller(stage, current_time)
        except Exception as e:
            print("[phase7_intersection_logic] scenario controller step error:", e)

        try:
            _step_intersection(stage, dt, current_time)
        except Exception as e:
            print("[phase7_intersection_logic] intersection step error:", e)

        try:
            vsc = stage.GetPrimAtPath(VEHICLE_SIGNAL_CONTROLLER_PATH)
            side_color = vsc.GetAttribute("side_phase").Get() if vsc.IsValid() else "RED"
        except Exception as e:
            print("[phase7_intersection_logic] vehicle signal read error:", e)
            side_color = "RED"
        group_colors = {"SIDE": side_color}

        try:
            _step_pedestrian(stage, dt)
        except Exception as e:
            print("[phase7_intersection_logic] pedestrian step error:", e)

        for cfg in VEHICLE_CONFIGS:
            try:
                gcolor = group_colors.get(cfg["group"]) if cfg["group"] else None
                _step_vehicle(stage, dt, cfg, gcolor)
            except Exception as e:
                print(f"[phase7_intersection_logic] vehicle step error ({cfg['path']}):", e)

        return True
    except Exception as e:
        print("[phase7_intersection_logic] TOP-LEVEL compute() error:", e)
        return True
