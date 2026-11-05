"""
시나리오 시험 조건을 Isaac 장면에 적용한다 (scenarios/run_trial.py가 MCP 소켓으로 호출).
장면(USD)은 하나만 쓰고, 시험마다 다른 조건은 여기서 실행 중인 장면에만 적용한다 (저장하지 않음).

Isaac Sim MCP execute_script에서:
    p = "/home/tupa/infra_vlm_isaacsim/isaac_sim/scripts/scenario_apply.py"
    ns = {"__name__": "lib"}; exec(compile(open(p, encoding="utf-8").read(), p, "exec"), ns)
    ns["prepare"](cfg)   # Stop 상태에서: 그래프 점검, 신호 시작 상태, 차량, 로봇 시작 자세, 복구 스크립트
    # Play 후
    ns["arm"](cfg)       # 로봇 출발 시 신호 재개 트리거
    ns["start_episode"](cfg)  # unfreeze: episode_clock이면 ROS 스택 준비 뒤 공통 시계 시작
    ns["status"]()       # 신호/로봇/트리거 상태 (dict)

cfg (dict, run_trial.py가 시나리오 yaml에서 만들어 넘김):
    green_left_s, cycle_s, ped_green_end_s, vehicles_enabled, unfreeze ("on_robot_move"|"at_world_x"|"none"|
    "episode_clock"), episode_preroll_s, ped_green_start_s,
    unfreeze_min_move_m, unfreeze_at_x, root_prim, nominal_start {x,y,z,yaw_deg}, jitter {dx,dy,dyaw_deg}
    s2_vehicle (S2 우회전 차량 1대), actors (S3/S4 차량 여러 대·속도 변화, scenario_vehicles.py)
"""

# 시나리오 전용 차량 중 이번 시험에서 안 쓰면 숨길 것 (실행 중 장면에만 추가된 것 포함)
SCENARIO_ONLY_PRIMS = ["/World/Actors/Vehicles/Occluder_Ambulance"]

import io
import math
import contextlib

import omni.graph.core as og
import omni.timeline
import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom

SCRIPTS = "/home/tupa/infra_vlm_isaacsim/isaac_sim/scripts"
VEHICLE_GRAPH = "/World/ActionGraphs/VehicleTrafficGraph"
SIGNALS = "/World/Infrastructure/TrafficSignals"


def _load(name):
    path = f"{SCRIPTS}/{name}"
    ns = {"__name__": "lib"}
    exec(compile(open(path, encoding="utf-8").read(), path, "exec"), ns)
    return ns


def _set_root_pose(root_prim, x, y, z, yaw_deg):
    prim = omni.usd.get_context().get_stage().GetPrimAtPath(root_prim)
    half = math.radians(yaw_deg) / 2.0
    for op in UsdGeom.Xformable(prim).GetOrderedXformOps():
        if op.GetOpName() == "xformOp:translate":
            op.Set(Gf.Vec3d(x, y, z))
        elif op.GetOpName() == "xformOp:orient":
            op.Set(Gf.Quatd(math.cos(half), Gf.Vec3d(0.0, 0.0, math.sin(half))))


def prepare(cfg):
    tl = omni.timeline.get_timeline_interface()
    if not tl.is_stopped():
        raise RuntimeError("prepare는 Stop 상태에서 호출해야 함")
    report = {}

    # 1) 그래프 전체 활성화 (2026-10-27: 장면을 열었더니 그래프 12개가 전부 disabled로 열려
    #    ROS 토픽과 신호 컨트롤러가 모두 멈춘 적이 있음), S1처럼 차량을 끄는 시나리오는 차량 그래프만 끔
    enabled = 0
    for g in og.get_all_graphs():
        if g.is_disabled():
            g.set_disabled(False)
            enabled += 1
    vg = og.get_graph_by_path(VEHICLE_GRAPH)
    if vg is not None and vg.is_valid():
        vg.set_disabled(not cfg.get("vehicles_enabled", True))
    report["graphs_reenabled"] = enabled
    report["vehicles_enabled"] = bool(cfg.get("vehicles_enabled", True))

    # 2) 신호: 다음 Play가 "보행자 녹색 green_left_s초 남음"에서 멈춘 채 시작
    #    공통 시계(unfreeze: episode_clock)면 "보행자 녹색 시작 preroll_s 전"에서 멈춘 채 시작
    trig = _load("scenario_signal_trigger.py")
    with contextlib.redirect_stdout(io.StringIO()):
        if cfg.get("unfreeze") == "episode_clock":
            trig["setup_episode_start"](preroll_s=float(cfg["episode_preroll_s"]))
        else:
            trig["setup_start_state"](remaining_green_s=float(cfg["green_left_s"]))
    if cfg.get("unfreeze") == "episode_clock":
        report["signal_start_offset"] = cfg["ped_green_start_s"] - float(cfg["episode_preroll_s"])
    else:
        report["signal_start_offset"] = cfg.get("ped_green_end_s", cfg["cycle_s"]) - float(cfg["green_left_s"])

    # 3) 로봇 시작 자세 = 기본 + 흔들림 (world 기준)
    n, j = cfg["nominal_start"], cfg.get("jitter", {})
    x, y = n["x"] + j.get("dx", 0.0), n["y"] + j.get("dy", 0.0)
    yaw = n["yaw_deg"] + j.get("dyaw_deg", 0.0)
    _set_root_pose(cfg["root_prim"], x, y, n["z"], yaw)
    report["robot_start_world"] = [round(x, 3), round(y, 3), round(yaw, 2)]

    # 3-1) 이전 시험의 차량 구동기 해제 (같은 Isaac 세션에서 시나리오를 바꿔 돌릴 때 두 구동기가 V01을
    #      함께 움직이지 않게), 이번 시험에서 안 쓰는 시나리오 전용 차량은 숨김
    import sys
    for mod in ("_scenario_s2_vehicle", "_scenario_vehicles"):
        if sys.modules.get(mod) is not None:
            sys.modules[mod].sub = None
    used = {v["prim"] for v in (cfg.get("actors") or {}).get("vehicles", []) if v.get("enabled", True) is not False}
    sv = _load("scenario_vehicles.py")
    for path in SCENARIO_ONLY_PRIMS:
        if path not in used:
            sv["hide"](path)
    if cfg.get("actors"):
        sv["place_at_start"](cfg["actors"])
        report["actors"] = [v["id"] for v in cfg["actors"]["vehicles"]]

    # 3-2) S2: 시나리오 전용 우회전 차량을 시작 위치에 둠
    if cfg.get("s2_vehicle"):
        _load("scenario_s2_vehicle.py")["place_at_start"](cfg["s2_vehicle"].get("start", (16.0, 3.0)))

    # 3-3) 교차로(인프라) 카메라 영상 ROS 발행 (VLM 데이터용, 실행 중인 장면에만 생성)
    if cfg.get("infra_camera"):
        report["infra_camera"] = ensure_infra_camera_graph(**cfg["infra_camera"])

    # 4) 복구 스크립트 (ScriptNode 경로, ROS domain, 센서, ZED, 렌더 60 fps)
    with contextlib.redirect_stdout(io.StringIO()):
        _load("reset_script_nodes.py")  # 파일 끝에서 run_full() 실행
    return report


def arm(cfg):
    # 화면 녹화용: Isaac 뷰포트를 교차로(인프라) 카메라 시점으로
    try:
        from omni.kit.viewport.utility import get_active_viewport
        get_active_viewport().camera_path = cfg.get("viewport_camera", "/World/Infrastructure/Cameras/IntersectionCamera")
    except Exception:
        pass
    s2 = None
    if cfg.get("s2_vehicle"):
        s2 = _load("scenario_s2_vehicle.py")["arm"](dict(cfg["s2_vehicle"], world_to_map=cfg["world_to_map"]))
    actors = None
    if cfg.get("actors"):
        actors = _load("scenario_vehicles.py")["arm"](dict(cfg["actors"], world_to_map=cfg["world_to_map"]))
    trig = _load("scenario_signal_trigger.py")
    with contextlib.redirect_stdout(io.StringIO()):
        if cfg.get("unfreeze", "on_robot_move") in ("none", "episode_clock"):  # episode_clock: start_episode가 재개
            pass
        elif cfg.get("unfreeze", "on_robot_move") == "at_world_x":
            trig["arm_unfreeze_on_robot_move"](unfreeze_at_x=float(cfg["unfreeze_at_x"]))
        else:
            trig["arm_unfreeze_on_robot_move"](min_move_m=float(cfg.get("unfreeze_min_move_m", 0.05)))
    return {"signal": trig["status"](), "s2_vehicle": s2, "actors": actors}


def start_episode(cfg):
    """공통 시계 시작: 신호 재개와 차량 시간표 시작을 같은 타임라인 시각으로 (실행기가 ROS 스택 READY 뒤 호출).
    로봇 출발과 무관하게 흐르므로 모든 판단 방법이 같은 신호·차량 시간표를 받는다."""
    now = omni.timeline.get_timeline_interface().get_current_time()
    sig = _load("scenario_signal_trigger.py")["start_episode_clock"](now, float(cfg["episode_preroll_s"]))
    veh = _load("scenario_vehicles.py")["start_episode"](now) if cfg.get("actors") else None
    return {"signal": sig, "vehicles_trigger_t": veh}


def status():
    import sys
    stage = omni.usd.get_context().get_stage()
    sig = stage.GetPrimAtPath(SIGNALS)
    get = lambda name: sig.GetAttribute(name).Get() if sig.GetAttribute(name) else None
    cache = sys.modules.get("_scenario_signal_trigger")
    s2 = sys.modules.get("_scenario_s2_vehicle")
    sv = sys.modules.get("_scenario_vehicles")
    bf = stage.GetPrimAtPath("/World/Delivery_Robot/base_footprint")
    m = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(bf)
    t, fwd = m.ExtractTranslation(), m.TransformDir(Gf.Vec3d(1, 0, 0))
    tl = omni.timeline.get_timeline_interface()
    return {
        "playing": tl.is_playing(), "timeline_t": round(tl.get_current_time(), 3),
        "signal_elapsed": get("debug:elapsed"), "signal_freeze": get("signal:freeze"),
        "trigger": dict(cache.state) if cache is not None else None,
        "robot_world": [round(t[0], 3), round(t[1], 3), round(math.atan2(fwd[1], fwd[0]), 4)],  # x, y, yaw(rad)
        "disabled_graphs": [g.get_path_to_graph() for g in og.get_all_graphs() if g.is_disabled()],
        "s2_vehicle": ({k: v for k, v in s2.state.items()} if s2 is not None and s2.state else None),
        "actors": ({k: v for k, v in sv.state.items()} if sv is not None and sv.state and sv.sub is not None
                   else None),
    }


INFRA_CAM = "/World/Infrastructure/Cameras/IntersectionCamera"
INFRA_CAM_GRAPH = "/World/Infrastructure/Graphs/InfraCameraROS"


def ensure_infra_camera_graph(width=640, height=360, topic="/infra/camera/image", frame_skip=5):
    """교차로 카메라 -> ROS 이미지 발행 그래프 (없으면 생성). frame_skip=5면 60 fps 중 10 Hz(sim)."""
    stage = omni.usd.get_context().get_stage()
    if stage.GetPrimAtPath(INFRA_CAM_GRAPH).IsValid():
        return {"graph": INFRA_CAM_GRAPH, "created": False}
    keys = og.Controller.Keys
    og.Controller.edit({"graph_path": INFRA_CAM_GRAPH, "evaluator_name": "execution"}, {
        keys.CREATE_NODES: [
            ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
            ("RenderProduct", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
            ("RGBPublish", "isaacsim.ros2.bridge.ROS2CameraHelper"),
        ],
        keys.CONNECT: [
            ("OnPlaybackTick.outputs:tick", "RenderProduct.inputs:execIn"),
            ("RenderProduct.outputs:execOut", "RGBPublish.inputs:execIn"),
            ("RenderProduct.outputs:renderProductPath", "RGBPublish.inputs:renderProductPath"),
            ("Context.outputs:context", "RGBPublish.inputs:context"),
        ],
        keys.SET_VALUES: [
            ("Context.inputs:domain_id", 42),
            ("RenderProduct.inputs:cameraPrim", [Sdf.Path(INFRA_CAM)]),
            ("RenderProduct.inputs:width", int(width)),
            ("RenderProduct.inputs:height", int(height)),
            ("RGBPublish.inputs:topicName", topic),
            ("RGBPublish.inputs:frameId", "infra_camera"),
            ("RGBPublish.inputs:type", "rgb"),
            ("RGBPublish.inputs:frameSkipCount", int(frame_skip)),
        ],
    })
    return {"graph": INFRA_CAM_GRAPH, "created": True, "topic": topic, "size": [width, height]}
