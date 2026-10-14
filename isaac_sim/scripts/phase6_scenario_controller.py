"""
Phase 6B/6C Scenario Controller.

/World/Scenario/ScenarioController 라는 단일 제어 prim을 통해 아래 3개
시나리오를 로드/시작/정지/리셋한다. 이 컨트롤러 자체는 물리적 이동을 하지 않고,
Pedestrian_01 / Vehicle_Moving_01 / Vehicle_Occluder_01 의 기존 command
인터페이스에 명령을 위임(delegate)하는 오케스트레이터 역할만 수행한다.

SCENARIO_1_VEHICLE_ONLY:
    - Pedestrian: WAIT (움직이지 않음)
    - Moving Vehicle: START
    - Occluder: inactive
    - AMR: stationary (이 컨트롤러는 AMR에 어떤 명령도 보내지 않음)

SCENARIO_2_PEDESTRIAN_AND_VEHICLE:
    - Pedestrian: START
    - Moving Vehicle: START
    - Occluder: inactive
    - AMR: stationary

SCENARIO_3_OCCLUSION:
    - Pedestrian: START (구성된 지연 시간 이후)
    - Moving Vehicle: WAIT (움직이지 않음)
    - Occluder: active, PARKED (이미 배치된 위치에 정차)
    - AMR: stationary

Command 인터페이스 (ScenarioController의 custom attribute):
    command: "LOAD_SCENARIO_1" | "LOAD_SCENARIO_2" | "LOAD_SCENARIO_3" |
             "START" | "STOP" | "RESET"
    scenario_state: "READY" | "RUNNING" | "STOPPED" (읽기 전용, controller가 갱신)
    active_scenario: "" | "SCENARIO_1_VEHICLE_ONLY" | "SCENARIO_2_PEDESTRIAN_AND_VEHICLE" |
                     "SCENARIO_3_OCCLUSION"
    pedestrian_start_delay: SCENARIO_3에서 START 이후 Pedestrian START 명령을 지연시키는 시간(초)
"""

import omni.usd
import omni.timeline

CONTROLLER_PATH = "/World/Scenario/ScenarioController"
PEDESTRIAN_PATH = "/World/Actors/Pedestrians/Pedestrian_01"
VEHICLE_PATH = "/World/Actors/Vehicles/Vehicle_Moving_01"
OCCLUDER_PATH = "/World/Actors/Vehicles/Vehicle_Occluder_01"

SCENARIOS = {
    "LOAD_SCENARIO_1": "SCENARIO_1_VEHICLE_ONLY",
    "LOAD_SCENARIO_2": "SCENARIO_2_PEDESTRIAN_AND_VEHICLE",
    "LOAD_SCENARIO_3": "SCENARIO_3_OCCLUSION",
}

_last_command = None
_scenario_start_time = None
_pedestrian_started_in_s3 = False


def _reset_all(stage, controller_prim):
    """모든 actor를 초기 상태로 되돌린다. 이동 controller들의 자체 RESET 로직에 위임한다."""
    ped = stage.GetPrimAtPath(PEDESTRIAN_PATH)
    veh = stage.GetPrimAtPath(VEHICLE_PATH)
    occ = stage.GetPrimAtPath(OCCLUDER_PATH)

    if ped.IsValid():
        ped.GetAttribute("command").Set("RESET")
    if veh.IsValid():
        veh.GetAttribute("command").Set("RESET")
    if occ.IsValid():
        occ.GetAttribute("state").Set("PARKED")
        occ.GetAttribute("active").Set(False)

    controller_prim.GetAttribute("scenario_state").Set("READY")
    controller_prim.GetAttribute("command").Set("WAIT")
    print("[phase6_scenario_controller] RESET 완료 -> 모든 actor READY 상태")


def _load_scenario(stage, controller_prim, scenario_name):
    ped = stage.GetPrimAtPath(PEDESTRIAN_PATH)
    veh = stage.GetPrimAtPath(VEHICLE_PATH)
    occ = stage.GetPrimAtPath(OCCLUDER_PATH)

    if ped.IsValid():
        ped.GetAttribute("command").Set("RESET")
    if veh.IsValid():
        veh.GetAttribute("command").Set("RESET")

    if scenario_name == "SCENARIO_1_VEHICLE_ONLY":
        if occ.IsValid():
            occ.GetAttribute("active").Set(False)
            occ.GetAttribute("state").Set("PARKED")
    elif scenario_name == "SCENARIO_2_PEDESTRIAN_AND_VEHICLE":
        if occ.IsValid():
            occ.GetAttribute("active").Set(False)
            occ.GetAttribute("state").Set("PARKED")
    elif scenario_name == "SCENARIO_3_OCCLUSION":
        if occ.IsValid():
            occ.GetAttribute("active").Set(True)
            occ.GetAttribute("state").Set("PARKED")

    controller_prim.GetAttribute("active_scenario").Set(scenario_name)
    controller_prim.GetAttribute("scenario_state").Set("READY")
    print(f"[phase6_scenario_controller] {scenario_name} 로드 완료")


def _start_scenario(stage, controller_prim, scenario_name):
    global _scenario_start_time, _pedestrian_started_in_s3
    ped = stage.GetPrimAtPath(PEDESTRIAN_PATH)
    veh = stage.GetPrimAtPath(VEHICLE_PATH)

    _scenario_start_time = omni.timeline.get_timeline_interface().get_current_time()
    _pedestrian_started_in_s3 = False

    if scenario_name == "SCENARIO_1_VEHICLE_ONLY":
        if ped.IsValid():
            ped.GetAttribute("command").Set("WAIT")
        if veh.IsValid():
            veh.GetAttribute("command").Set("START")
    elif scenario_name == "SCENARIO_2_PEDESTRIAN_AND_VEHICLE":
        if ped.IsValid():
            ped.GetAttribute("command").Set("START")
        if veh.IsValid():
            veh.GetAttribute("command").Set("START")
    elif scenario_name == "SCENARIO_3_OCCLUSION":
        if veh.IsValid():
            veh.GetAttribute("command").Set("WAIT")
        # Pedestrian START는 pedestrian_start_delay 이후 compute()에서 지연 실행

    controller_prim.GetAttribute("scenario_state").Set("RUNNING")
    print(f"[phase6_scenario_controller] {scenario_name} 시작")


def setup(db):
    global _last_command, _scenario_start_time, _pedestrian_started_in_s3
    _last_command = None
    _scenario_start_time = None
    _pedestrian_started_in_s3 = False
    print("[phase6_scenario_controller] setup() 호출됨")


def compute(db):
    global _last_command, _scenario_start_time, _pedestrian_started_in_s3

    stage = omni.usd.get_context().get_stage()
    if stage is None:
        return True

    controller_prim = stage.GetPrimAtPath(CONTROLLER_PATH)
    if not controller_prim.IsValid():
        return True

    command_attr = controller_prim.GetAttribute("command")
    command = command_attr.Get() if command_attr.IsValid() else "WAIT"

    if command == "RESET":
        _reset_all(stage, controller_prim)
        _last_command = command
        return True

    if command in SCENARIOS:
        _load_scenario(stage, controller_prim, SCENARIOS[command])
        controller_prim.GetAttribute("command").Set("WAIT")
        _last_command = command
        return True

    if command == "START":
        scenario_attr = controller_prim.GetAttribute("active_scenario")
        scenario_name = scenario_attr.Get() if scenario_attr.IsValid() else ""
        state_attr = controller_prim.GetAttribute("scenario_state")
        if scenario_name and state_attr.Get() != "RUNNING":
            _start_scenario(stage, controller_prim, scenario_name)
        controller_prim.GetAttribute("command").Set("WAIT")
        _last_command = command
        return True

    if command == "STOP":
        ped = stage.GetPrimAtPath(PEDESTRIAN_PATH)
        veh = stage.GetPrimAtPath(VEHICLE_PATH)
        if ped.IsValid():
            ped.GetAttribute("command").Set("STOP")
        if veh.IsValid():
            veh.GetAttribute("command").Set("STOP")
        controller_prim.GetAttribute("scenario_state").Set("STOPPED")
        controller_prim.GetAttribute("command").Set("WAIT")
        _last_command = command
        return True

    # SCENARIO_3 지연 보행자 출발 처리
    scenario_attr = controller_prim.GetAttribute("active_scenario")
    scenario_name = scenario_attr.Get() if scenario_attr.IsValid() else ""
    state_attr = controller_prim.GetAttribute("scenario_state")
    if (
        scenario_name == "SCENARIO_3_OCCLUSION"
        and state_attr.Get() == "RUNNING"
        and not _pedestrian_started_in_s3
        and _scenario_start_time is not None
    ):
        current_time = omni.timeline.get_timeline_interface().get_current_time()
        delay_attr = controller_prim.GetAttribute("pedestrian_start_delay")
        delay = delay_attr.Get() if delay_attr.IsValid() else 1.0
        if (current_time - _scenario_start_time) >= delay:
            ped = stage.GetPrimAtPath(PEDESTRIAN_PATH)
            if ped.IsValid():
                ped.GetAttribute("command").Set("START")
            _pedestrian_started_in_s3 = True
            print("[phase6_scenario_controller] SCENARIO_3 지연 시간 경과, Pedestrian START")

    _last_command = command
    return True
