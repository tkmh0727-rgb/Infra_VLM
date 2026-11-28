#!/usr/bin/env python3
"""
mock_infra.py 단위 점검 (로봇·Isaac 없이). 반드시 실험용 도메인과 다른 ROS_DOMAIN_ID로 실행할 것 (기본 77):
    source /opt/ros/humble/setup.bash && ROS_DOMAIN_ID=77 /usr/bin/python3 scenarios/test_mock_infra.py
확인 항목:
  1. /infra/spat, /infra/det/hazard, /crossing_signal/state 메시지 형식이 crossing_manager의 파서(on_spat/on_hazard/on_camera)를 통과하는지
     (실제 CrossingManager 노드를 띄워 콜백에 메시지를 넣고 signal_permission / hazard_now / crosswalk_hazard_reason 결과를 본다)
  2. r_start 19 -> 실제값으로 x0=0.73에서 P 거짓, 관리자 편향 +4 s(e3)에서는 P 참, 편향 해제 뒤 거짓
  3. 점멸: remaining <= 6 s에서 flashing true, P 거짓
  4. late_hazard: 가짜 TF map->base_footprint를 0.5 m 움직이면 hazard_delay_s 뒤 crosswalk_conflict true, 관리자 crosswalk_hazard_reason 비None
"""
import json
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = os.path.join(HERE, "..", "ros2_ws", "scripts")
sys.path.insert(0, SCRIPTS)

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from geometry_msgs.msg import TransformStamped  # noqa: E402
from tf2_ros import TransformBroadcaster  # noqa: E402


def start_mock(args, log_dir):
    env = dict(os.environ, LOG_DIR=log_dir)
    return subprocess.Popen([sys.executable, "-u", os.path.join(SCRIPTS, "mock_infra.py"), "--ros-args"] + args,
                            stdout=open(os.path.join(log_dir, "mock_stdout.log"), "w"), stderr=subprocess.STDOUT, env=env)


class Probe(Node):
    def __init__(self):
        super().__init__("mock_probe")
        self.spat, self.hazard, self.cam = [], [], []
        self.create_subscription(String, "/infra/spat", lambda m: self.spat.append(m), 10)
        self.create_subscription(String, "/infra/det/hazard", lambda m: self.hazard.append(m), 10)
        self.create_subscription(String, "/crossing_signal/state", lambda m: self.cam.append(m), 10)
        self.tf = TransformBroadcaster(self)

    def send_tf(self, x):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg(); t.header.frame_id = "map"; t.child_frame_id = "base_footprint"
        t.transform.translation.x = float(x); t.transform.rotation.w = 1.0
        self.tf.sendTransform(t)


def spin_for(node, s):
    end = time.time() + s
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def main():
    assert os.environ.get("ROS_DOMAIN_ID") not in (None, "42"), "실험용 도메인(42)과 다른 ROS_DOMAIN_ID로 실행하세요 (예: 77)"
    log_dir = os.path.join("/tmp", f"mock_infra_test_{int(time.time())}")
    os.makedirs(log_dir)
    # 판단 노드 파라미터는 ROS 인자로 (생성자에서 declare되므로 뒤에 set_parameters로는 hazard 구독이 안 바뀜)
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=false", "-p", "hazard_source:=det", "-p", "hazard_topic:=/infra/det/hazard",
                     "-p", "yield_source:=det", "-p", "yield_topic:=/infra/det/hazard"])
    import crossing_manager as cm
    probe = Probe()
    mgr = cm.CrossingManager()   # 실제 판단 노드 (Nav2·TF 없이도 생성됨). 파서만 쓴다
    results = {}
    # ---- 1·2·3: r_start 19, 점멸 길이 6 -> 13 s 뒤 점멸. 빠르게 보기 위해 r_start 7 (점멸 1 s 뒤)도 따로
    mock = start_mock(["-p", "r_start:=19.0", "-p", "image_age_s:=0.3"], log_dir)
    try:
        spin_for(probe, 2.5)
        assert probe.spat and probe.hazard and probe.cam, "토픽 수신 실패"
        s = json.loads(probe.spat[-1].data)["signals"]["Pedestrian_South"]
        h = json.loads(probe.hazard[-1].data)
        results["spat_msg"] = s; results["hazard_msg"] = {k: h[k] for k in ("crosswalk_conflict", "reason", "vehicles", "image_stamp_s")}; results["cam_msg"] = probe.cam[-1].data
        assert s["state"] == "GREEN" and 16.0 < s["remaining"] <= 19.0 and s["flashing"] is False
        assert h["crosswalk_conflict"] is False and h["vehicles"] == [] and abs(mgr.now_s() - h["image_stamp_s"] - 0.3) < 1.0
        assert probe.cam[-1].data == "GREEN"
        # 관리자 파서 통과
        mgr.on_spat(probe.spat[-1]); mgr.on_hazard(probe.hazard[-1]); mgr.on_camera(probe.cam[-1])
        ok, why = mgr.signal_permission(0.73)
        results["P_x0_true_values"] = (ok, why)
        assert ok is False and "남은" in why, why                      # 19 - 경과 < τ(0.73)=19.1
        assert mgr.hazard_now() is not None and mgr.crosswalk_hazard_reason() is None
        assert mgr.cam == "GREEN"
        # e3 편향: +4 s -> P 참; 첫 GO 뒤 1.5 s가 지나면 편향 0 -> 거짓
        mgr.set_parameters([Parameter("spat_remaining_bias_s", value=4.0), Parameter("spat_bias_until_go_plus_s", value=1.5)])
        spin_for(probe, 0.3); mgr.on_spat(probe.spat[-1])
        ok_b, why_b = mgr.signal_permission(0.73); results["P_x0_biased"] = (ok_b, why_b)
        assert ok_b is True, why_b
        mgr.first_goal_sent_at = mgr.now_s() - 2.0      # GO가 2 s 전에 났다고 가정 -> 편향 해제
        spin_for(probe, 0.3); mgr.on_spat(probe.spat[-1])
        ok_c, why_c = mgr.signal_permission(0.73); results["P_x0_after_correction"] = (ok_c, why_c)
        assert ok_c is False, why_c
        mgr.set_parameters([Parameter("spat_remaining_bias_s", value=0.0)]); mgr.first_goal_sent_at = None; mgr.green_end_belief = None
    finally:
        mock.terminate(); mock.wait(timeout=5)
    # ---- 3: 점멸 (r_start 7 -> 1 s 뒤 flashing)
    probe.spat.clear()
    mock = start_mock(["-p", "r_start:=7.0"], log_dir)
    try:
        spin_for(probe, 2.5)
        s = json.loads(probe.spat[-1].data)["signals"]["Pedestrian_South"]
        results["flashing_msg"] = s
        assert s["state"] == "GREEN" and s["flashing"] is True and s["remaining"] <= 6.0
        mgr.on_spat(probe.spat[-1]); ok, why = mgr.signal_permission(0.73); results["P_flashing"] = (ok, why)
        assert ok is False and "점멸" in why, why
    finally:
        mock.terminate(); mock.wait(timeout=5)
    # ---- 4: late hazard with fake TF
    probe.hazard.clear()
    mock = start_mock(["-p", "r_start:=25.0", "-p", "late_hazard:=true", "-p", "move_trigger_m:=0.3", "-p", "hazard_delay_s:=1.0"], log_dir)
    try:
        for _ in range(20):      # 2 s 동안 정지 (x0 학습)
            probe.send_tf(0.73); spin_for(probe, 0.1)
        assert json.loads(probe.hazard[-1].data)["crosswalk_conflict"] is False
        for _ in range(10):      # 0.5 m 이동
            probe.send_tf(1.25); spin_for(probe, 0.1)
        t_move = time.time()
        for _ in range(25):
            probe.send_tf(1.25); spin_for(probe, 0.1)
        h = json.loads(probe.hazard[-1].data); results["late_hazard_msg"] = {k: h[k] for k in ("crosswalk_conflict", "reason", "vehicles")}
        assert h["crosswalk_conflict"] is True and h["vehicles"] and h["vehicles"][0]["conflict"] is True
        mgr.on_hazard(probe.hazard[-1]); results["hazard_reason"] = mgr.crosswalk_hazard_reason()
        assert mgr.crosswalk_hazard_reason() is not None
        # 양보(vehicle_ahead)는 가짜 차량이 멀리(x 20) 있어 걸리지 않음
        mgr.yield_info = mgr.hazard
        results["vehicle_ahead_at_x3"] = mgr.vehicle_ahead((3.0, 0.0, 0.0))
        assert results["vehicle_ahead_at_x3"] is None
        # 전이 로그
        lines = [json.loads(l) for l in open(os.path.join(log_dir, "mock_infra.jsonl"))]
        kinds = [l["type"] for l in lines]
        results["log_types"] = sorted(set(kinds))
        assert "transition" in kinds and "late_hazard_start" in kinds and "publish" in kinds
    finally:
        mock.terminate(); mock.wait(timeout=5)
    mgr.destroy_node(); probe.destroy_node(); rclpy.shutdown()
    print(json.dumps(results, ensure_ascii=False, indent=1, default=str))
    print("ALL_MOCK_TESTS_PASSED", log_dir)


if __name__ == "__main__":
    main()
