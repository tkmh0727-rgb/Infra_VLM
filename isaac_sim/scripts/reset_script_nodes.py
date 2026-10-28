"""
Isaac Sim 재시작(또는 Stop/Play 반복) 후 필요한 복구를 전부 한 번에 처리하는 스크립트.

1) ScriptNode들의 usePath/scriptPath가 Fabric 상에서 초기화(usePath=False,
   scriptPath="")되어 실제 컨트롤러 코드가 전혀 실행되지 않는 상태가 되는 문제 복구.
   USD에는 원래 값이 저장되어 있어도, 그래프가 다시 로드될 때 이 두 속성만
   스키마 기본값으로 리셋되고 실제 파일을 다시 읽어오지 않는 것으로 보인다
   (CmdVel/real_motor_model, TrafficLightPhaseGraph/PhaseController,
   PedestrianCrossingGraph/ScriptNode 전부 동일 증상으로 재발함).
2) ROS2Context 노드들의 domain_id=42 재적용 (USD 저장돼 있어도 라이브 Fabric에는
   반영 안 되는 경우가 있음).
3) Ouster LiDAR 마운트 높이 / TF / fullScan 값 재적용.
4) /Render 밑에 쌓인 orphan RenderProduct 정리 (라이다 그래프가 실제 쓰는 것만
   남기고 나머지 삭제) — 지금 쓰는 것과 이름이 다른 옛 렌더 프로덕트가 파일에
   저장돼 있으면 SDG 파이프라인이 등록만 되고 안 도는 문제(§ Notion 7)로 재발한다.

Isaac Sim MCP execute_script에서:
    import sys
    sys.path.insert(0, "/home/tupa/infra_vlm_isaacsim/isaac_sim/scripts")
    import reset_script_nodes
    reset_script_nodes.run_full()   # 전체 복구 (권장)
    # 또는 reset_script_nodes.run()  # ScriptNode만
"""

import omni.usd
import omni.graph.core as og

SCRIPTS_DIR = "/home/tupa/infra_vlm_isaacsim/isaac_sim/scripts"

# node_path -> script file to bind
NODE_SCRIPT_MAP = {
    "/World/Delivery_Robot/Graphs/CmdVel/real_motor_model":
        f"{SCRIPTS_DIR}/delivery_robot_diff_can_motor_model.py",
    "/World/ActionGraphs/TrafficLightPhaseGraph/PhaseController":
        f"{SCRIPTS_DIR}/phase8_traffic_light_phases.py",
    "/World/ActionGraphs/PedestrianCrossingGraph/ScriptNode":
        f"{SCRIPTS_DIR}/pedestrian_crossing_controller.py",
    "/World/ActionGraphs/VehicleTrafficGraph/ScriptNode":
        f"{SCRIPTS_DIR}/vehicle_traffic_controller.py",
}

DOMAIN_ID_CONTEXTS = [
    "/World/Delivery_Robot/Graphs/Odometry/Context",
    "/World/Delivery_Robot/Graphs/JointStates/Context",
    "/World/Delivery_Robot/Graphs/CmdVel/ros2_context",
    "/World/Delivery_Robot/Graphs/OusterLidar/Context",
    "/World/Delivery_Robot/Graphs/OusterIMU/ros2_context",
    "/World/Delivery_Robot/Graphs/OusterTF/Context",
    "/Graphs/ROS_Clock/Context",
    "/World/Delivery_Robot/Graphs/ZED2i_Left/Context",
    "/World/Delivery_Robot/Graphs/ZED2i_Right/Context",
]

# 신호 인식용 전방 카메라: 왼쪽 RGB만 켜고 오른쪽(RGB+depth)은 RTF를 위해 끈다.
# enabled 변경은 Play 중에는 반영되지 않으므로 Stop 상태에서 실행 후 Play.
ZED_LEFT_NODES = ["RenderProduct", "RGBPublish", "CameraInfoPublish"]
ZED_RIGHT_NODES = ["RenderProduct", "RGBPublish", "CameraInfoPublish", "DepthPublish"]
ZED_LEFT_CAMERA_INFO_TOPIC = "/zed2i/zed_node/rgb/color/rect/camera_info"

# 시뮬레이션 속도: 물리는 PhysicsScene 60 Hz 그대로 두고 렌더 프레임만 30 fps로 낮춘다
# (한 프레임에 물리 2스텝). GUI 뷰포트 해상도도 낮춘다. 2026-10-15 실측 RTF (ROS 노드 없이):
#   기본 60 fps + 뷰포트 1280x720 0.25 / 뷰포트 끔 0.46 / 30 fps + 뷰포트 끔 0.69
#   / 30 fps + 뷰포트 640x360 0.56 / 20 fps는 30 fps보다 빠르지 않고 LiDAR 주기가 흔들림.
# 30 fps에서도 sim 기준 IMU 60 Hz, LiDAR 10 Hz, ZED ~13-15 Hz 유지.
# 단, 30 fps에서는 LiDAR 한 바퀴가 여러 프레임 조각으로 들어와 isaac_ouster_lio_bridge의
# 점별 시간 재구성이 깨진다 (clamped 비율 60 fps ~0.7% -> 30 fps ~10%). 그 결과 FAST-LIO2
# 자세가 틀어지고(실측: z +0.42 m, 기울기 9 deg) costmap에 바닥이 장애물로 찍혀 Nav2가 경로를
# 못 만들었다 (2026-10-15). 브리지를 고치기 전까지는 60 fps를 쓴다.
# 타임라인 프레임률은 Stop 상태에서만 바뀐다.
RENDER_FPS = 60.0
VIEWPORT_RESOLUTION = (640, 360)

OUSTER_MOUNT_PATH = "/World/Delivery_Robot/base_footprint/ouster_mount"
OUSTER_MOUNT_TRANSLATE = (0, 0, 0.58996)
OUSTER_TF_PUBLISH_PATH = "/World/Delivery_Robot/Graphs/OusterTF/PublishTF"
OUSTER_TF_TRANSLATE = (0, 0, 0.62618)
OUSTER_LIDAR_PUBLISH_PATH = "/World/Delivery_Robot/Graphs/OusterLidar/PointCloudPublish"


def run():
    stage = omni.usd.get_context().get_stage()
    results = {}
    for node_path, script_path in NODE_SCRIPT_MAP.items():
        prim = stage.GetPrimAtPath(node_path)
        if not prim.IsValid():
            results[node_path] = "SKIP (prim not found)"
            continue

        graph_path = node_path.rsplit("/", 1)[0]
        graph = og.get_graph_by_path(graph_path)
        node = graph.get_node(node_path)
        if node is None or not node.is_valid():
            results[node_path] = "SKIP (node not found in graph)"
            continue

        og.Controller.set(og.Controller.attribute("inputs:usePath", node), True)
        og.Controller.set(og.Controller.attribute("inputs:scriptPath", node), script_path)

        use_path = og.Controller.attribute("inputs:usePath", node).get()
        script_path_now = og.Controller.attribute("inputs:scriptPath", node).get()
        results[node_path] = f"usePath={use_path} scriptPath={script_path_now}"

    for k, v in results.items():
        print(f"[reset_script_nodes] {k} -> {v}")
    return results


def fix_domain_and_sensors():
    stage = omni.usd.get_context().get_stage()

    for p in DOMAIN_ID_CONTEXTS:
        prim = stage.GetPrimAtPath(p)
        if prim.IsValid():
            prim.GetAttribute("inputs:domain_id").Set(42)
            print(f"[reset_script_nodes] {p} domain_id=42")
        else:
            print(f"[reset_script_nodes] {p} -> SKIP (not found)")

    mount = stage.GetPrimAtPath(OUSTER_MOUNT_PATH)
    if mount.IsValid():
        mount.GetAttribute("xformOp:translate").Set(OUSTER_MOUNT_TRANSLATE)
        print(f"[reset_script_nodes] ouster_mount translate={OUSTER_MOUNT_TRANSLATE}")

    tf = stage.GetPrimAtPath(OUSTER_TF_PUBLISH_PATH)
    if tf.IsValid():
        tf.GetAttribute("inputs:translation").Set(OUSTER_TF_TRANSLATE)
        print(f"[reset_script_nodes] OusterTF/PublishTF translation={OUSTER_TF_TRANSLATE}")

    pub = stage.GetPrimAtPath(OUSTER_LIDAR_PUBLISH_PATH)
    if pub.IsValid():
        pub.GetAttribute("inputs:fullScan").Set(True)
        print("[reset_script_nodes] OusterLidar/PointCloudPublish fullScan=True")


def configure_zed(left=True, right=False):
    stage = omni.usd.get_context().get_stage()
    for side, names, on in (("Left", ZED_LEFT_NODES, left), ("Right", ZED_RIGHT_NODES, right)):
        for n in names:
            prim = stage.GetPrimAtPath(f"/World/Delivery_Robot/Graphs/ZED2i_{side}/{n}")
            if prim.IsValid():
                prim.GetAttribute("inputs:enabled").Set(on)
        print(f"[reset_script_nodes] ZED2i_{side} enabled={on}")

    # 좌/우 CameraInfo가 둘 다 상대 토픽 'camera_info'로 겹쳐 있어서 왼쪽 것을 분리
    info = stage.GetPrimAtPath("/World/Delivery_Robot/Graphs/ZED2i_Left/CameraInfoPublish")
    if info.IsValid():
        info.GetAttribute("inputs:topicName").Set(ZED_LEFT_CAMERA_INFO_TOPIC)


def clean_orphan_render_products():
    """Delete every RenderProduct under HydraTextures except the viewport's own
    and the one(s) currently referenced by live IsaacCreateRenderProduct nodes.
    Leftover old render products saved into the file are what caused the SDG
    pipeline to register but never actually fire (see Notion §7)."""
    import omni.graph.core as og

    stage = omni.usd.get_context().get_stage()
    ht = stage.GetPrimAtPath("/Render/OmniverseKit/HydraTextures")
    if not ht.IsValid():
        return

    keep = {str(ht.GetPath()) + "/omni_kit_widget_viewport_ViewportTexture_0"}
    for prim in stage.Traverse():
        t = prim.GetAttribute("node:type")
        if t.IsValid() and t.Get() == "isaacsim.core.nodes.IsaacCreateRenderProduct":
            graph_path = str(prim.GetPath()).rsplit("/", 1)[0]
            graph = og.get_graph_by_path(graph_path)
            node = graph.get_node(str(prim.GetPath())) if graph else None
            if node is not None and node.is_valid():
                live_path = og.Controller.get(og.Controller.attribute("outputs:renderProductPath", node))
                if live_path:
                    keep.add(str(live_path))

    removed = []
    for c in list(ht.GetChildren()):
        p = str(c.GetPath())
        if p not in keep:
            stage.RemovePrim(p)
            removed.append(p)
    print(f"[reset_script_nodes] removed {len(removed)} orphan render products, kept {keep}")


def configure_speed(render_fps=RENDER_FPS, viewport_resolution=VIEWPORT_RESOLUTION):
    """viewport_resolution=None이면 뷰포트를 끈다 (가장 빠르지만 GUI 화면이 멈춤)."""
    import omni.timeline
    from omni.kit.viewport.utility import get_active_viewport

    tl = omni.timeline.get_timeline_interface()
    if not tl.is_stopped():
        print("[reset_script_nodes] configure_speed: Stop 상태에서만 프레임률 변경 가능, 건너뜀")
    else:
        tl.set_target_framerate(render_fps)
        tl.set_time_codes_per_second(render_fps)
        print(f"[reset_script_nodes] render {render_fps:.0f} fps (physics는 PhysicsScene 설정 유지)")

    vp = get_active_viewport()
    if vp is not None:
        if viewport_resolution is None:
            vp.updates_enabled = False
        else:
            vp.resolution = viewport_resolution
            vp.updates_enabled = True
        print(f"[reset_script_nodes] viewport {viewport_resolution or 'off'}")


def run_full():
    """Full post-restart recovery: ScriptNodes + domain_id + sensor mount/TF + ZED + speed + orphan cleanup."""
    run()
    fix_domain_and_sensors()
    configure_zed()
    configure_speed()
    clean_orphan_render_products()


run_full()
