"""
Phase 8: 통합 동적 신호등 + 액터 제어 로직.

이 파일은 별도의 일반 Python 모듈로 두고, ScriptNode의 scriptPath 대상은
`phase8_integrated_intersection_controller.py`(얇은 wrapper)만 가리키게 한다.
Kit ScriptNode의 scriptPath 파일이 일정 크기(약 300줄)를 넘으면 예외 없이 조용히
tick을 멈추는 현상이 이 프로젝트에서 반복 확인되었기 때문이다.

설계: 기존 T자 교차로(주도로=무신호 우선도로, 측도로=신호 있음, 횡단보도는
측도로 위)를 그대로 유지한다. 8단계 상태 머신(MAIN_ROAD_PRIORITY/
TRANSITION_TO_SIDE_ROAD/SIDE_ROAD_*/PEDESTRIAN_*)을 이 환경에 맞게 적용: 실제
주도로 차량 신호등 prim은 존재하지 않으므로(Fixed Constraint: 기존 신호 위치/
방향 변경 금지, 신규 신호 생성도 하지 않음) 물리적인 초록/노란불을 암시하는
이름 대신 MAIN_ROAD_PRIORITY(주도로 우선 통행 구간)/TRANSITION_TO_SIDE_ROAD
(측도로로 넘어가기 전 정리 구간)로 명명했다. 이 2단계는 논리적으로는 존재하되
시각적으로는 아무 신호도 바꾸지 않는다(주도로는 항상 자유 통행, 측도로/보행자
신호는 계속 RED). 측도로 차량 신호와 보행자 신호만 실제 재질 변경을 담당한다.

신규 기능(Phase 8 핵심 gap): 보행자 이동을 신호와 실제로 연동한다. 이전
phase7 로직은 ScenarioController의 START_PEDESTRIAN 커맨드만으로 신호 상태와
무관하게 즉시 출발했다. 이제는 PEDESTRIAN_GREEN 상태이면서, 남은 시간(현재
페이즈 잔여시간 + 뒤이은 PEDESTRIAN_FLASHING 전체 길이)이 실제 횡단에 필요한
시간(횡단 거리 / 속도, waypoint 기하에서 직접 계산) 이상일 때만 출발을 허용한다.
조건이 충족되지 않으면 다음 PEDESTRIAN_GREEN 시작 시점(항상 전체 GREEN+FLASHING
길이가 확보됨)까지 대기하며 command는 소비되지 않고 유지된다.

보행자 점멸 신호(PEDESTRIAN_FLASHING)는 실제 도로교통법의 점멸 보행신호를
반영해 GreenLens 자체가 주기적으로 켜졌다 꺼지는 FLASHING_GREEN으로 표시한다
(RedLens는 점멸 내내 꺼져 있음). 대기 중인 보행자는 이 동안 새로 진입하지
않고(_step_pedestrian의 출발 게이트가 PEDESTRIAN_GREEN에서만 허용), 이미
횡단 중인 보행자는 phase 전환과 무관하게 완주한다.
"""

import omni.usd
import omni.timeline
from pxr import UsdGeom, UsdShade, Gf, Sdf
import math
import os

# motion_profiles.py(가속/감속 speed ramping + yaw smoothing, Motion Realism
# Refinement)는 절대 `import motion_profiles`로 불러오지 않는다 -- 이 환경은
# 세션 중 한번 import된 모듈을 이후 편집해도 예전 바이트코드를 반환하는 현상이
# 재현되었기 때문에(phase9_validate_baseline.py에서도 동일 확인), 이 파일
# 자신이 로드되는 방식과 동일하게 소스 텍스트를 직접 읽어 exec()한다.
_MOTION_PROFILES_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "motion_profiles.py")
_mp_ns = None


def _get_mp():
    global _mp_ns
    if _mp_ns is None:
        with open(_MOTION_PROFILES_PATH, "r") as f:
            source = f.read()
        ns = {"__name__": "motion_profiles", "__file__": _MOTION_PROFILES_PATH}
        exec(compile(source, _MOTION_PROFILES_PATH, "exec"), ns)
        _mp_ns = ns
    return _mp_ns

PEDESTRIAN_PATH = "/World/Actors/Pedestrians/Pedestrian_01"
PED_WAYPOINTS_ROOT = "/World/Scenario/Waypoints/Pedestrian_01"
PED_WAYPOINT_ORDER = ["WestSidewalk", "WestEntry", "CrosswalkCenter", "EastEntry", "EastSidewalk"]

# AMR은 Phase 8에서 정지 관측 플랫폼(움직이지 않음)이지만, 차량 충돌회피
# 관점에서는 여전히 "주변 객체" 중 하나이므로 감지 대상에 포함한다.
AMR_PATH = "/World/Robots/AMR_Mobile_Test"

# group=None 이면 신호 게이팅 없이 항상 자유 통행(주도로, 우선도로).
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
        # White Vehicle Turn Refinement: restored to its Vehicle Merge
        # Clearance Refinement role (the Lead/Turn Refinement's reassignment
        # of this vehicle to a lead/turn role has been reverted -- that role
        # now belongs to the new, dedicated Vehicle_Moving_03 instead, per
        # explicit instruction not to reuse this vehicle for it). Waits at
        # SideStopLine (index 2), then -- once SIDE_ROAD_GREEN -- crosses the
        # crosswalk and turns right (TurnEntry/TurnMid1/TurnMid2 arc) onto
        # the main road, merging at MainRoadWest and continuing west to
        # Despawn (at x=-14, kept clear of Vehicle_Moving_01's resting point).
        "order": [
            "SideSpawn", "SideApproach", "SideStopLine",
            "TurnEntry", "TurnMid1", "TurnMid2", "MainRoadWest", "Despawn",
        ],
        "group": "SIDE",
        "segment_state": {
            1: "APPROACHING", 2: "APPROACHING", 3: "CROSSING",
            4: "TURNING", 5: "TURNING", 6: "MERGING", 7: "EXITING",
        },
    },
    {
        "path": "/World/Actors/Vehicles/Vehicle_Moving_03",
        "waypoints_root": "/World/Scenario/Waypoints/Vehicle_Moving_03",
        # White Vehicle Turn Refinement + turn-naturalism fix (2026-08-04):
        # spawns ahead of Vehicle_Moving_01 on the main road (WhiteSpawn
        # x=10 vs Vehicle_Moving_01's EastSpawn x=18), drives straight, then
        # turns right off the main road onto the side road, landing at
        # x=0.0 (1.5m clear of Vehicle_Moving_02's x=-1.5 transit line;
        # Vehicle_Occluder_01 no longer exists so that clearance constraint
        # is gone). Turn radius widened 2.0m -> 4.0m and arc resolution
        # raised from 2 to 5 interior points: at speed=4.0 and the old
        # r=2.0, the required yaw rate (v/r ~= 114.6 deg/s) sat close to
        # VEH_MAX_TURN_RATE_DEG (150 deg/s), causing visible lag/jerkiness
        # ("very unnatural" turn, reported directly). At r=4.0 the required
        # rate drops to ~57.3 deg/s, comfortably under the cap, and the
        # finer polyline further smooths the visual arc.
        "order": [
            "WhiteSpawn", "WhiteApproach", "WhiteTurnEntry",
            "WhiteTurnMid1", "WhiteTurnMid2", "WhiteTurnMid3",
            "WhiteTurnMid4", "WhiteTurnMid5", "WhiteSideMerge",
            "WhiteSideNorth", "WhiteDespawn",
        ],
        "group": None,
        "segment_state": {
            1: "APPROACHING", 2: "APPROACHING", 3: "TURNING",
            4: "TURNING", 5: "TURNING", 6: "TURNING", 7: "TURNING",
            8: "MERGING", 9: "EXITING", 10: "EXITING",
        },
        # Pedestrian-yield refinement: a right-turning vehicle is not gated
        # by any vehicle signal (there isn't one for this turn), but must
        # still yield to a pedestrian actually in the crosswalk. index 6 is
        # WhiteTurnMid4 (2.036, 4.0) -- just short of the crosswalk zone
        # (y=4.3-7.3) the turn crosses through right after. Arrival there
        # triggers the yield check in _step_vehicle.
        "yield_checkpoint_index": 6,
    },
]

# How long a yielding vehicle pauses at its checkpoint before proceeding when
# no pedestrian is actually crossing -- a brief "stop, look, go" rather than
# an instant pass-through. If the pedestrian IS crossing, the vehicle simply
# keeps waiting past this (checked fresh every tick) until they clear.
YIELD_DWELL_SECONDS = 1.5
VEH_SEGMENT_STATE = {1: "APPROACHING", 2: "APPROACHING", 3: "CROSSING", 4: "EXITING"}

# Dynamic Occlusion Refinement: Vehicle_Occluder_01 (static prop) removed --
# S3_OCCLUSION is now Vehicle_Moving_02 (SIDE-gated) dynamically occluding the
# AMR FrontCamera's view of the crosswalk while it waits at the stop line and
# transits south through the crosswalk zone en route to its turn. No separate
# occluder prim/path/commands exist any more.

SCENARIO_CONTROLLER_PATH = "/World/Scenario/ScenarioController"
SIGNAL_CONTROLLER_PATH = "/World/Scenario/SignalController"
INTERSECTION_CONTROLLER_PATH = "/World/Scenario/IntersectionController"
VEHICLE_SIGNAL_CONTROLLER_PATH = "/World/Scenario/VehicleSignalController"

# Phase 9 scenario setup (S1_DAY/S2_NIGHT_BACKLIGHT/S3_DYNAMIC_OCCLUSION) --
# see isaac_sim/config/phase9_scenarios.yaml. Only lighting differs between
# scenarios; geometry, camera poses, AMR pose, and signal timing are never
# touched here. S1_DAY and S3_DYNAMIC_OCCLUSION share the same daytime
# preset -- S3's occlusion is a geometric side effect of Vehicle_Moving_02's
# existing, unmodified SIDE-gated path (see
# docs/phase9_dynamic_occlusion_revision.md), not a lighting change.
DAY_KEY_LIGHT_PATH = "/World/Infrastructure/Lighting/DayKeyLight"
DAY_FILL_LIGHT_PATH = "/World/Infrastructure/Lighting/DayFillLight"
LIGHTING_PRESETS = {
    "S1_DAY": {
        "key_intensity": 600.0, "key_color": Gf.Vec3f(1.0, 0.98, 0.92),
        "fill_intensity": 120.0, "fill_color": Gf.Vec3f(0.8, 0.85, 1.0),
    },
    "S2_NIGHT_BACKLIGHT": {
        # Dim overall illumination (~1/4 of daytime) plus a cooler, bluer
        # tint on both lights to read as night/backlight rather than just
        # "dim day" -- intensity and color only, no light repositioning.
        "key_intensity": 150.0, "key_color": Gf.Vec3f(0.55, 0.6, 0.85),
        "fill_intensity": 20.0, "fill_color": Gf.Vec3f(0.2, 0.25, 0.4),
    },
    "S3_DYNAMIC_OCCLUSION": {
        "key_intensity": 600.0, "key_color": Gf.Vec3f(1.0, 0.98, 0.92),
        "fill_intensity": 120.0, "fill_color": Gf.Vec3f(0.8, 0.85, 1.0),
    },
}


def _apply_scenario_lighting(stage, scenario_name):
    preset = LIGHTING_PRESETS.get(scenario_name)
    if preset is None:
        return
    key = stage.GetPrimAtPath(DAY_KEY_LIGHT_PATH)
    fill = stage.GetPrimAtPath(DAY_FILL_LIGHT_PATH)
    if key.IsValid():
        key.GetAttribute("inputs:intensity").Set(preset["key_intensity"])
        key.GetAttribute("inputs:color").Set(preset["key_color"])
    if fill.IsValid():
        fill.GetAttribute("inputs:intensity").Set(preset["fill_intensity"])
        fill.GetAttribute("inputs:color").Set(preset["fill_color"])

ARRIVAL_TOLERANCE = 0.05
WARMUP_SECONDS = 0.5

# --- Motion Realism Refinement: 컨트롤러-레벨 speed ramping / yaw smoothing ---
# waypoint 경로/신호 게이팅 로직은 그대로 두고, "이미 허용된 이동"이 얼마나
# 부드럽게 일어나는지만 바꾼다. speed 속성(현재 최대 속도)은 그대로 유지하며,
# 여기 추가되는 값은 그 최대 속도로 가속/감속하는 비율과 yaw 회전 속도 제한이다.
PED_ACCEL = 1.2                 # m/s^2 -- 보행자 출발 가속
PED_DECEL = 1.5                 # m/s^2 -- 보행자 도착 근처 감속
PED_MAX_TURN_RATE_DEG = 360.0   # deg/s -- yaw smoothing
PED_BOB_AMPLITUDE = 0.0         # m -- 기본 비활성화(과제 요구사항: optional, disabled by default)
PED_BOB_WAVELENGTH = 0.9        # m

VEH_ACCEL = 2.0                 # m/s^2 -- 출발/재출발 가속
VEH_DECEL = 3.0                 # m/s^2 -- 정지선/도착 전 감속
VEH_MAX_TURN_RATE_DEG = 150.0   # deg/s -- yaw smoothing

# --- 주변 객체 충돌회피 (라이다 대체: 이 환경에서 RTX Lidar 센서 데이터가
# 실제로 나오지 않는 것을 확인함, 대신 매 tick 실시간 위치 조회로 동일한
# 기능을 구현) ---
# 이 프로젝트의 표준 커맨드 시퀀스 하에서는 설계상 항상 1.5m 이상의 여유가
# 있으므로(각 리파인먼트 리포트에서 검증됨), 아래 두 값은 그보다 확실히
# 작게 잡아 정상 시나리오에서는 절대 발동하지 않는 "보험" 역할만 하도록 한다.
SAFETY_STOP_DISTANCE = 0.8      # m -- 이 이하로 가까워지면 완전 정지
SAFETY_SLOW_DISTANCE = 1.2      # m -- 이 이하부터 선형으로 감속 시작
# 최대 속도(약 4.0 m/s) 기준 SAFETY_SLOW_DISTANCE(1.2m) 안에서 완전히 서려면
# 물리적으로 필요한 감속도는 v^2/(2*d) = 16/2.4 ~= 6.67 m/s^2 -- 여기에
# 여유를 두어 10.0으로 설정(실측: 기존 VEH_DECEL=3.0으로는 멈추기 전에
# 장애물을 거의 스치듯 지나쳐버리는 것을 확인했음).
EMERGENCY_DECEL = 10.0          # m/s^2 -- 안전거리 이내에서만 적용하는 급제동

_actor_motion_state = {}


# 전방 원뿔의 절반각 -- 이 각도 밖(특히 뒤쪽)에 있는 물체는 "장애물"로 보지
# 않는다. 처음 버전은 방향을 전혀 고려하지 않는 단순 최단거리였는데, 그
# 때문에 뒤에서 따라오는 차량이 가까워지면 "앞서가는" 차량까지도 같이
# 멈춰버리는 데드락이 실제로 재현됨(빨간 차량이 흰색 차량 뒤에 붙었더니
# 흰색 차량도 정지 -- 방향 구분이 없어 뒤쪽 물체도 장애물로 간주했기 때문).
FORWARD_CONE_HALF_ANGLE_DEG = 70.0


def _nearest_obstacle_distance(stage, self_path, pos, forward_dir=None):
    """self_path를 제외한 다른 모든 차량/보행자/AMR 중, forward_dir 방향
    전방 원뿔(FORWARD_CONE_HALF_ANGLE_DEG) 안에 있는 것들과의 최단 거리만
    반환한다(원점 기준, 이 프로젝트의 기존 clearance 체크와 동일한 단순화).
    forward_dir가 없으면(정지 상태 등) 방향 구분 없이 전체 최단거리를 반환한다.
    """
    other_paths = [AMR_PATH, PEDESTRIAN_PATH] + [
        cfg["path"] for cfg in VEHICLE_CONFIGS if cfg["path"] != self_path
    ]
    cos_half_angle = math.cos(math.radians(FORWARD_CONE_HALF_ANGLE_DEG))
    nearest = None
    for other_path in other_paths:
        other = stage.GetPrimAtPath(other_path)
        if not other.IsValid():
            continue
        other_pos = other.GetAttribute("xformOp:translate").Get()
        if other_pos is None:
            continue
        dx = other_pos[0] - pos[0]
        dy = other_pos[1] - pos[1]
        d = (dx * dx + dy * dy) ** 0.5
        if forward_dir is not None and d > 1e-6:
            cos_angle = (dx * forward_dir[0] + dy * forward_dir[1]) / d
            if cos_angle < cos_half_angle:
                continue  # 전방 원뿔 밖(옆/뒤) -- 장애물로 취급하지 않음
        if nearest is None or d < nearest:
            nearest = d
    return nearest if nearest is not None else float("inf")

# --- 8단계 마스터 신호 사이클 (주도로/측도로/보행자, 상호 배타) ---
# 주도로는 실제 신호 prim이 없는 무신호 우선도로이다. 이전 버전은 이를
# "MAIN_ROAD_GREEN"/"MAIN_ROAD_YELLOW"라는, 존재하지 않는 물리 신호를 암시하는
# 이름으로 표현했으나, 실제로는 물리적인 초록/노란불이 아니라 "측도로 차량과
# 보행자가 정지하고 주도로 차량이 자유 통행하는 시간"이므로 MAIN_ROAD_PRIORITY
# (주도로 우선 통행 구간) + TRANSITION_TO_SIDE_ROAD(측도로로 넘어가기 전 정리
# 구간, 기존 YELLOW+ALL_RED_AFTER_MAIN을 하나로 합침)로 이름을 바꿨다. 이
# 두 단계 동안에도 시각적으로는 여전히 no-op(측도로/보행자 신호 모두 RED 유지,
# 실제 렌즈 색 갱신 자체를 스킵)이며 논리적 타이밍/로그용으로만 존재한다.
MASTER_ORDER = [
    "MAIN_ROAD_PRIORITY", "TRANSITION_TO_SIDE_ROAD",
    "SIDE_ROAD_GREEN", "SIDE_ROAD_YELLOW", "ALL_RED_AFTER_SIDE",
    "PEDESTRIAN_GREEN", "PEDESTRIAN_FLASHING", "ALL_RED_AFTER_PEDESTRIAN",
]
MASTER_DURATIONS = {
    "MAIN_ROAD_PRIORITY": 10.0, "TRANSITION_TO_SIDE_ROAD": 5.0,
    "SIDE_ROAD_GREEN": 10.0, "SIDE_ROAD_YELLOW": 3.0, "ALL_RED_AFTER_SIDE": 2.0,
    "PEDESTRIAN_GREEN": 15.0, "PEDESTRIAN_FLASHING": 3.0, "ALL_RED_AFTER_PEDESTRIAN": 2.0,
}
MASTER_CYCLE_TIME = sum(MASTER_DURATIONS.values())  # 50.0 (PEDESTRIAN_GREEN 10->15로 변경됨)
MASTER_NEXT = {p: MASTER_ORDER[(i + 1) % len(MASTER_ORDER)] for i, p in enumerate(MASTER_ORDER)}
# 각 마스터 phase에서 (측도로 차량신호, 보행자신호) 표시값. MAIN_ROAD_PRIORITY/
# TRANSITION_TO_SIDE_ROAD 동안은 측도로/보행자 모두 RED(주도로가 우선 통행
# 중이므로 나머지는 전부 정지).
# 보행자 점멸은 "GREEN에서 RED로 즉시 전환"이 아니라 실제 도로교통법의
# 점멸 보행 신호(GreenLens가 주기적으로 켜졌다 꺼짐, 새로 진입 금지·이미
# 진입한 보행자는 완주)를 반영해 FLASHING_GREEN으로 표현한다.
PHASE_TO_LIGHTS = {
    "MAIN_ROAD_PRIORITY":      ("RED",    "RED"),
    "TRANSITION_TO_SIDE_ROAD": ("RED",    "RED"),
    "SIDE_ROAD_GREEN":         ("GREEN",  "RED"),
    "SIDE_ROAD_YELLOW":        ("YELLOW", "RED"),
    "ALL_RED_AFTER_SIDE":      ("RED",    "RED"),
    "PEDESTRIAN_GREEN":        ("RED",    "GREEN"),
    "PEDESTRIAN_FLASHING":     ("RED",    "FLASHING_GREEN"),
    "ALL_RED_AFTER_PEDESTRIAN":("RED",    "RED"),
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
    print(f"[phase8_intersection_logic] SPaT log exported: {len(_spat_log)} records -> {csv_path}, {json_path}")
    if clear_after:
        clear_spat_log()


_waypoint_cache = {}


def _get_positions(stage, root, order):
    """정적 waypoint의 월드 트랜스폼을 최초 1회만 계산하고 캐시한다."""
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


_ped_crossing_time_cache = None


def _get_ped_crossing_time(stage, speed):
    """보행자 전체 경로 길이 / 속도 = 횡단에 필요한 총 시간. waypoint 기하에서
    직접 계산(하드코딩 금지) 후 캐시."""
    global _ped_crossing_time_cache
    if _ped_crossing_time_cache is not None:
        return _ped_crossing_time_cache
    waypoints = _get_positions(stage, PED_WAYPOINTS_ROOT, PED_WAYPOINT_ORDER)
    if waypoints is None or speed <= 0.0:
        return None
    total = 0.0
    for i in range(len(waypoints) - 1):
        a, b = waypoints[i], waypoints[i + 1]
        total += math.hypot(b[0] - a[0], b[1] - a[1])
    _ped_crossing_time_cache = total / speed
    return _ped_crossing_time_cache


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
    if len(waypoints) < 2:
        return 0.0
    p0, p1 = waypoints[0], waypoints[1]
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    yaw = face_dir_fn(dx, dy)
    return yaw if yaw is not None else 0.0


def _step_pedestrian(stage, dt, ped_phase, ped_phase_remaining):
    """ped_phase: 현재 마스터 phase 이름. ped_phase_remaining: 그 phase의
    남은 시간(초). PEDESTRIAN_GREEN 중일 때만, 지금 출발해도 GREEN 잔여 +
    뒤이은 PEDESTRIAN_FLASHING 전체 길이 안에 완주 가능한 경우에만 출발을
    허용한다(안전한 클리어런스 보장). 조건 미충족 시 command는 소비하지 않고
    다음 GREEN까지 대기."""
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
        _actor_motion_state[PEDESTRIAN_PATH] = {"speed": 0.0, "yaw": rest_yaw, "dist_traveled": 0.0}
        return

    if command == "STOP":
        if state == "CROSSING":
            state_attr.Set("WAITING")
        motion = _actor_motion_state.get(PEDESTRIAN_PATH)
        if motion is not None:
            motion["speed"] = 0.0
        return

    if command == "START" and state == "WAITING" and index == 0:
        crossing_time = _get_ped_crossing_time(stage, speed)
        available = 0.0
        if ped_phase == "PEDESTRIAN_GREEN":
            available = ped_phase_remaining + MASTER_DURATIONS["PEDESTRIAN_FLASHING"]
        if crossing_time is not None and available >= crossing_time:
            state = "CROSSING"
            state_attr.Set("CROSSING")
        # else: 아직 조건 미충족 -- command="START" 유지, 다음 tick에 재평가.
        # 다음 PEDESTRIAN_GREEN 시작 시점에는 available이 항상 GREEN+FLASHING
        # 전체 길이(13s)가 되어 crossing_time(현재 8.4s)보다 크므로 반드시 출발함.

    if state != "CROSSING" or dt <= 0.0:
        return

    motion = _actor_motion_state.setdefault(PEDESTRIAN_PATH, {"speed": 0.0, "yaw": None, "dist_traveled": 0.0})
    mp = _get_mp()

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
            motion["speed"] = 0.0
    else:
        is_final_approach = target_index >= len(waypoints) - 1
        target_speed = mp["target_speed_for_approach"](dist, speed, PED_DECEL, is_final_approach)
        motion["speed"] = mp["ramp_speed"](motion["speed"], target_speed, PED_ACCEL, PED_DECEL, dt)
        step = min(motion["speed"] * dt, dist)
        direction = Gf.Vec3d(to_target[0] / dist, to_target[1] / dist, 0.0)
        motion["dist_traveled"] += step
        bob = mp["vertical_bob_offset"](motion["dist_traveled"], PED_BOB_AMPLITUDE, PED_BOB_WAVELENGTH)
        new_pos = Gf.Vec3d(current_pos[0] + direction[0] * step, current_pos[1] + direction[1] * step, current_pos[2] + bob)
        t_op.Set(new_pos)
        yaw_target = _face_dir_y_forward(direction[0], direction[1])
        motion["yaw"] = mp["smooth_yaw_deg"](motion["yaw"], yaw_target, PED_MAX_TURN_RATE_DEG, dt)
        if motion["yaw"] is not None:
            r_op.Set(Gf.Vec3d(0, 0, motion["yaw"]))


def _step_vehicle(stage, dt, veh_cfg, group_signal_color):
    """group이 None이면(주도로) 신호와 무관하게 항상 자유 통행한다. group이
    있으면(측도로) 정지선(index==STOP_LINE_INDEX) 도착 시 그 그룹의 신호가
    GREEN이 아니면 대기하고, GREEN이 되면 재출발한다. 일단 정지선을 통과하면
    이후 신호와 무관하게 끝까지 진행한다."""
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
        _actor_motion_state[veh_cfg["path"]] = {"speed": 0.0, "yaw": rest_yaw}
        return

    if command == "STOP":
        if state not in ("WAITING", "ARRIVED"):
            state_attr.Set("WAITING")
        motion = _actor_motion_state.get(veh_cfg["path"])
        if motion is not None:
            motion["speed"] = 0.0
        return

    segment_state = veh_cfg.get("segment_state", VEH_SEGMENT_STATE)

    if command == "START" and state == "WAITING" and index == 0:
        state = segment_state.get(1, "APPROACHING")
        state_attr.Set(state)

    if state == "STOPPED_AT_LINE":
        if group is None or group_signal_color == "GREEN":
            state_attr.Set(segment_state.get(STOP_LINE_INDEX + 1, "CROSSING"))
        else:
            return

    yield_checkpoint_index = veh_cfg.get("yield_checkpoint_index")

    if state == "YIELDING_PEDESTRIAN":
        # Pedestrian-yield refinement: not gated by any vehicle signal --
        # only by whether a pedestrian is actually in the crosswalk right
        # now. Re-checked fresh every tick, so an already-waiting vehicle
        # keeps waiting for as long as the pedestrian keeps crossing,
        # however long that takes.
        ped_prim = stage.GetPrimAtPath(PEDESTRIAN_PATH)
        ped_crossing = ped_prim.IsValid() and ped_prim.GetAttribute("state").Get() == "CROSSING"
        motion = _actor_motion_state.setdefault(veh_cfg["path"], {"speed": 0.0, "yaw": None})
        if ped_crossing:
            motion["yield_timer"] = YIELD_DWELL_SECONDS  # reset -- re-dwell once they clear
            return
        motion["yield_timer"] = motion.get("yield_timer", YIELD_DWELL_SECONDS) - dt
        if motion["yield_timer"] > 0.0:
            return
        state_attr.Set(segment_state.get(yield_checkpoint_index + 1, state))
        motion.pop("yield_timer", None)

    # 이동을 멈춰야 하는 상태만 명시적으로 나열(그 외 모든 in-transit 라벨은
    # 계속 이동). Vehicle Role Refinement에서 segment_state로 "TURNING"/
    # "MERGING" 같은 새 라벨을 추가했는데, 예전에는 여기서 "APPROACHING"/
    # "CROSSING"/"EXITING" 세 값만 화이트리스트로 허용했었다 -- 새 라벨이
    # 그 목록에 없어 도착하자마자 영구적으로 멈추는 버그가 있었음(수정됨).
    if state in ("WAITING", "ARRIVED", "STOPPED_AT_LINE", "YIELDING_PEDESTRIAN") or dt <= 0.0:
        return

    motion = _actor_motion_state.setdefault(veh_cfg["path"], {"speed": 0.0, "yaw": None})
    mp = _get_mp()

    target_index = min(index + 1, len(waypoints) - 1)
    target = waypoints[target_index]
    current_pos = t_op.Get()
    to_target = Gf.Vec3d(target[0] - current_pos[0], target[1] - current_pos[1], 0.0)
    dist = to_target.GetLength()

    must_stop_at_target = (
        target_index >= len(waypoints) - 1
        or (group is not None and target_index == STOP_LINE_INDEX and group_signal_color != "GREEN")
        or (yield_checkpoint_index is not None and target_index == yield_checkpoint_index)
    )

    if dist <= ARRIVAL_TOLERANCE:
        if group is not None and target_index == STOP_LINE_INDEX and group_signal_color != "GREEN":
            t_op.Set(Gf.Vec3d(target[0], target[1], current_pos[2]))
            index_attr.Set(STOP_LINE_INDEX)
            state_attr.Set("STOPPED_AT_LINE")
            motion["speed"] = 0.0
            return

        if yield_checkpoint_index is not None and target_index == yield_checkpoint_index:
            t_op.Set(Gf.Vec3d(target[0], target[1], current_pos[2]))
            index_attr.Set(yield_checkpoint_index)
            state_attr.Set("YIELDING_PEDESTRIAN")
            motion["speed"] = 0.0
            motion["yield_timer"] = YIELD_DWELL_SECONDS
            return

        t_op.Set(Gf.Vec3d(target[0], target[1], current_pos[2]))
        index = target_index
        index_attr.Set(index)
        if index >= len(waypoints) - 1:
            state_attr.Set("ARRIVED")
            motion["speed"] = 0.0
        else:
            next_state = segment_state.get(index + 1, state)
            if next_state != state:
                state_attr.Set(next_state)
    else:
        target_speed = mp["target_speed_for_approach"](dist, speed, VEH_DECEL, must_stop_at_target)
        direction = Gf.Vec3d(to_target[0] / dist, to_target[1] / dist, 0.0)

        # 충돌회피 안전 클램프 -- 정상 시나리오에서는 절대 발동하지 않아야
        # 하는 보험 레이어이므로, 기존 waypoint/신호 게이팅 로직이 정한
        # target_speed를 낮추는 방향으로만 작용한다(절대 올리지 않음). 이 구간
        # 안에서는 감속도도 기존 VEH_DECEL 대신 EMERGENCY_DECEL(급제동)을 써서
        # -- 실측 결과 VEH_DECEL로는 SAFETY_SLOW_DISTANCE 진입 시점 속도에서
        # 완전히 멈추기 전에 장애물을 스치듯 지나쳐버리는 것을 확인했다.
        # 진행 방향(direction) 전방 원뿔 안의 장애물만 고려 -- 방향 구분이
        # 없으면 뒤에서 따라오는 차량 때문에 앞차까지 같이 멈추는 데드락이
        # 실측으로 재현됨(라이브 시나리오에서 빨간/흰색 차량이 서로를 막고
        # 영구 정지).
        decel_for_this_tick = VEH_DECEL
        nearest_dist = _nearest_obstacle_distance(stage, veh_cfg["path"], current_pos, direction)
        if nearest_dist <= SAFETY_STOP_DISTANCE:
            target_speed = 0.0
            decel_for_this_tick = EMERGENCY_DECEL
        elif nearest_dist < SAFETY_SLOW_DISTANCE:
            slow_scale = (nearest_dist - SAFETY_STOP_DISTANCE) / (SAFETY_SLOW_DISTANCE - SAFETY_STOP_DISTANCE)
            target_speed = min(target_speed, speed * slow_scale)
            decel_for_this_tick = EMERGENCY_DECEL

        motion["speed"] = mp["ramp_speed"](motion["speed"], target_speed, VEH_ACCEL, decel_for_this_tick, dt)
        step = min(motion["speed"] * dt, dist)
        new_pos = Gf.Vec3d(current_pos[0] + direction[0] * step, current_pos[1] + direction[1] * step, current_pos[2])
        t_op.Set(new_pos)
        yaw_target = _face_dir_x_forward(direction[0], direction[1])
        motion["yaw"] = mp["smooth_yaw_deg"](motion["yaw"], yaw_target, VEH_MAX_TURN_RATE_DEG, dt)
        if motion["yaw"] is not None:
            r_op.Set(Gf.Vec3d(0, 0, motion["yaw"]))


def _reset_master(stage, ic):
    ic.GetAttribute("master_phase").Set(MASTER_ORDER[0])
    ic.GetAttribute("elapsed_in_master_phase").Set(0.0)
    ic.GetAttribute("remaining_time").Set(MASTER_DURATIONS[MASTER_ORDER[0]])
    ic.GetAttribute("next_master_phase").Set(MASTER_NEXT[MASTER_ORDER[0]])
    ic.GetAttribute("running").Set(False)
    if ic.GetAttribute("cycle_time").IsValid():
        ic.GetAttribute("cycle_time").Set(MASTER_CYCLE_TIME)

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
        return None, 0.0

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
            print("[phase8_intersection_logic] SPaT export error:", e)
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

    return phase, remaining_now


def _reset_all_scenario(stage, controller_prim):
    global _scenario_start_time
    ped = stage.GetPrimAtPath(PEDESTRIAN_PATH)
    ic = stage.GetPrimAtPath(INTERSECTION_CONTROLLER_PATH)

    if ped.IsValid():
        ped.GetAttribute("command").Set("RESET")
    for cfg in VEHICLE_CONFIGS:
        veh = stage.GetPrimAtPath(cfg["path"])
        if veh.IsValid():
            veh.GetAttribute("command").Set("RESET")
    if ic.IsValid():
        _reset_master(stage, ic)

    _scenario_start_time = None

    controller_prim.GetAttribute("scenario_state").Set("READY")
    controller_prim.GetAttribute("command").Set("WAIT")
    print("[phase8_intersection_logic] scenario RESET 완료")


def _step_scenario_controller(stage, current_time):
    controller_prim = stage.GetPrimAtPath(SCENARIO_CONTROLLER_PATH)
    if not controller_prim.IsValid():
        return

    command_attr = controller_prim.GetAttribute("command")
    command = command_attr.Get() if command_attr.IsValid() else "WAIT"

    ped = stage.GetPrimAtPath(PEDESTRIAN_PATH)
    veh1 = stage.GetPrimAtPath(VEHICLE_CONFIGS[0]["path"])
    veh2 = stage.GetPrimAtPath(VEHICLE_CONFIGS[1]["path"])
    veh3 = stage.GetPrimAtPath(VEHICLE_CONFIGS[2]["path"]) if len(VEHICLE_CONFIGS) > 2 else None
    ic = stage.GetPrimAtPath(INTERSECTION_CONTROLLER_PATH)

    if command == "RESET":
        _reset_all_scenario(stage, controller_prim)
        return

    if command in ("SET_SCENARIO_S1_DAY", "SET_SCENARIO_S2_NIGHT_BACKLIGHT", "SET_SCENARIO_S3_DYNAMIC_OCCLUSION"):
        scenario_name = command[len("SET_SCENARIO_"):]
        # 1. reset actor states (reuse the existing, already-validated reset path)
        _reset_all_scenario(stage, controller_prim)
        # 2. apply scenario lighting (intensity/color only -- no repositioning)
        _apply_scenario_lighting(stage, scenario_name)
        # 3. scenario-specific vehicle behavior parameters: S1_DAY and
        # S3_DYNAMIC_OCCLUSION use Vehicle_Moving_02's existing, unmodified
        # SIDE-gated path unchanged -- S3's occlusion is a side effect of
        # that path, not a special-cased behavior, so no parameter change is
        # needed here (see docs/phase9_dynamic_occlusion_revision.md).
        current_scenario_attr = controller_prim.GetAttribute("current_scenario")
        if not current_scenario_attr.IsValid():
            current_scenario_attr = controller_prim.CreateAttribute("current_scenario", Sdf.ValueTypeNames.String)
        current_scenario_attr.Set(scenario_name)
        # 4/5. no protected prim poses touched, no USD file saved from here.
        controller_prim.GetAttribute("command").Set("WAIT")
        return

    if command == "STOP":
        if ped.IsValid():
            ped.GetAttribute("command").Set("STOP")
        if veh1.IsValid():
            veh1.GetAttribute("command").Set("STOP")
        if veh2.IsValid():
            veh2.GetAttribute("command").Set("STOP")
        if veh3 is not None and veh3.IsValid():
            veh3.GetAttribute("command").Set("STOP")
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

    if command in ("SET_MAIN_GREEN", "SET_SIDE_GREEN", "SET_PED_GREEN", "SET_ALL_RED"):
        target = {
            "SET_MAIN_GREEN": "MAIN_ROAD_PRIORITY",
            "SET_SIDE_GREEN": "SIDE_ROAD_GREEN",
            "SET_PED_GREEN": "PEDESTRIAN_GREEN",
            "SET_ALL_RED": "ALL_RED_AFTER_SIDE",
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

    if command == "START_VEHICLE_3":
        if veh3 is not None and veh3.IsValid():
            veh3.GetAttribute("command").Set("START")
        controller_prim.GetAttribute("command").Set("WAIT")
        return


def setup(db):
    global _sim_start_time, _last_time, _scenario_start_time
    global _ped_crossing_time_cache
    global _mp_ns
    _sim_start_time = None
    _last_time = None
    _scenario_start_time = None
    _waypoint_cache.clear()
    _ped_crossing_time_cache = None
    _actor_motion_state.clear()
    _mp_ns = None  # motion_profiles.py를 다음 사용 시점에 강제로 다시 읽음
    clear_spat_log()
    print("[phase8_intersection_logic] setup() 호출됨")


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
            print("[phase8_intersection_logic] scenario controller step error:", e)

        ped_phase, ped_phase_remaining = None, 0.0
        try:
            ped_phase, ped_phase_remaining = _step_intersection(stage, dt, current_time)
        except Exception as e:
            print("[phase8_intersection_logic] intersection step error:", e)

        try:
            vsc = stage.GetPrimAtPath(VEHICLE_SIGNAL_CONTROLLER_PATH)
            side_color = vsc.GetAttribute("side_phase").Get() if vsc.IsValid() else "RED"
        except Exception as e:
            print("[phase8_intersection_logic] vehicle signal read error:", e)
            side_color = "RED"
        group_colors = {"SIDE": side_color}

        try:
            _step_pedestrian(stage, dt, ped_phase, ped_phase_remaining)
        except Exception as e:
            print("[phase8_intersection_logic] pedestrian step error:", e)

        for cfg in VEHICLE_CONFIGS:
            try:
                gcolor = group_colors.get(cfg["group"]) if cfg["group"] else None
                _step_vehicle(stage, dt, cfg, gcolor)
            except Exception as e:
                print(f"[phase8_intersection_logic] vehicle step error ({cfg['path']}):", e)

        # AMR은 Phase 8에서 정지 관측 플랫폼으로만 유지 -- 어떠한 이동/명령도
        # 여기서 다루지 않는다 (grounding 문제가 아직 해결되지 않았기 때문).

        return True
    except Exception as e:
        print("[phase8_intersection_logic] TOP-LEVEL compute() error:", e)
        return True
