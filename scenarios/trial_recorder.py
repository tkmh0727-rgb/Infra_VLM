#!/usr/bin/env python3
"""
시험 1회 동안의 시계열 기록 (run_trial.py가 띄움). 0.2 s(sim)마다 한 줄 CSV:
  sim_t, est_x, est_y (TF map->base_footprint), gt_x, gt_y, gt_vx, err_xy,
  spat_state, spat_remaining, cam_state, manager_status, spat_flashing, gt_conflict
gt_conflict는 정답 위험 정보(/infra/gt/hazard)의 crosswalk_conflict (평가 전용, 진입 확정 시점 C 채점용).
1 s 넘게 안 들어왔으면 빈 값.
또 /infra/gt/hazard 메시지 전체(차량별 위치·속도·phase·가시율·ETA·충돌)를 <out 폴더>/logs/events.jsonl에
{"type": "gt_tick", "recv_t", ...메시지} 로 그대로 남긴다 (2026-11-09). 판단 시점 단위 지표(기회·관측 가능성·PET)를
Isaac 재실행 없이 다시 계산하기 위한 원본. 판단 노드도 같은 파일에 decision_tick/event를 쓴다.
gt는 /odom_gt(Play 시점 자세 기준 정답 주행거리)를 실행기가 넘긴 실제 시작 자세(map 좌표)에
얹어 만든다. 그래서 err_xy는 위치 추정의 절대 오차다. 시작 자세를 안 주면 첫 샘플에서 맞춘다
(그때는 시작 이후 누적 오차만 보임). /odom_gt는 평가용이며 로봇 제어에는 쓰이지 않는다.

    /usr/bin/python3 trial_recorder.py <out.csv> [start_map_x start_map_y start_map_yaw_rad]
"""

import csv
import json
import math
import os
import sys

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


class TrialRecorder(Node):
    def __init__(self, path, start=None):
        super().__init__("trial_recorder", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.f = open(path, "w", newline="", buffering=1)
        self.w = csv.writer(self.f)
        self.w.writerow(["sim_t", "est_x", "est_y", "gt_x", "gt_y", "gt_vx", "err_xy",
                         "spat_state", "spat_remaining", "cam_state", "manager_status", "spat_flashing", "gt_conflict"])
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.gt = None
        self.origin = start  # (x, y, yaw) map
        self.spat = ("", "", "")
        self.gt_hazard = None   # (crosswalk_conflict, 수신 시각)
        self.cam = ""
        self.status = ""
        self.create_subscription(Odometry, "/odom_gt", lambda m: setattr(self, "gt", m), 10)
        self.create_subscription(String, "/infra/spat", self.on_spat, 10)
        self.create_subscription(String, "/crossing_signal/state", lambda m: setattr(self, "cam", m.data), 10)
        self.create_subscription(String, "/crossing_manager/status", lambda m: setattr(self, "status", m.data), 10)
        self.create_subscription(String, "/infra/gt/hazard", self.on_gt_hazard, 10)
        ev_dir = os.path.join(os.path.dirname(os.path.abspath(path)), "logs")
        self.events = open(os.path.join(ev_dir, "events.jsonl"), "a", buffering=1) if os.path.isdir(ev_dir) else None
        self.create_timer(0.2, self.tick)

    def on_spat(self, msg):
        sig = json.loads(msg.data)["signals"].get("Pedestrian_South", {})
        self.spat = (sig.get("state", ""), sig.get("remaining", ""), int(bool(sig.get("flashing", False))))

    def on_gt_hazard(self, msg):
        d = json.loads(msg.data)
        now = self.get_clock().now().nanoseconds * 1e-9
        self.gt_hazard = (int(bool(d.get("crosswalk_conflict"))), now)
        if self.events is not None:   # TF 조회와 무관하게 수신 즉시 기록
            self.events.write(json.dumps({"type": "gt_tick", "recv_t": round(now, 3), **d}, ensure_ascii=False) + "\n")

    def tick(self):
        if self.gt is None:
            return
        try:
            t = self.tf.lookup_transform("map", "base_footprint", Time()).transform.translation
        except Exception:
            return
        gp = self.gt.pose.pose.position
        if self.origin is None:
            self.origin = (t.x - gp.x, t.y - gp.y, 0.0)
        ox, oy, oyaw = self.origin
        gx = ox + gp.x * math.cos(oyaw) - gp.y * math.sin(oyaw)
        gy = oy + gp.x * math.sin(oyaw) + gp.y * math.cos(oyaw)
        sim_t = self.get_clock().now().nanoseconds * 1e-9
        gtc = self.gt_hazard[0] if self.gt_hazard is not None and sim_t - self.gt_hazard[1] <= 1.0 else ""
        self.w.writerow([f"{sim_t:.2f}", f"{t.x:.3f}", f"{t.y:.3f}", f"{gx:.3f}", f"{gy:.3f}",
                         f"{self.gt.twist.twist.linear.x:.3f}", f"{math.hypot(t.x - gx, t.y - gy):.3f}",
                         self.spat[0], self.spat[1], self.cam, self.status, self.spat[2], gtc])


def main():
    rclpy.init()
    start = tuple(float(v) for v in sys.argv[2:5]) if len(sys.argv) >= 5 else None
    node = TrialRecorder(sys.argv[1], start)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.f.close()
    if node.events is not None:
        node.events.close()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
