#!/usr/bin/env python3
"""
시험 1회 동안의 시계열 기록 (run_trial.py가 띄움). 0.2 s(sim)마다 한 줄 CSV:
  sim_t, est_x, est_y (TF map->base_footprint), gt_x, gt_y, gt_vx, err_xy,
  spat_state, spat_remaining, cam_state, manager_status
gt는 /odom_gt(Play 시점 자세 기준 정답 주행거리)를 실행기가 넘긴 실제 시작 자세(map 좌표)에
얹어 만든다. 그래서 err_xy는 위치 추정의 절대 오차다. 시작 자세를 안 주면 첫 샘플에서 맞춘다
(그때는 시작 이후 누적 오차만 보임). /odom_gt는 평가용이며 로봇 제어에는 쓰이지 않는다.

    /usr/bin/python3 trial_recorder.py <out.csv> [start_map_x start_map_y start_map_yaw_rad]
"""

import csv
import json
import math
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
                         "spat_state", "spat_remaining", "cam_state", "manager_status"])
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.gt = None
        self.origin = start  # (x, y, yaw) map
        self.spat = ("", "")
        self.cam = ""
        self.status = ""
        self.create_subscription(Odometry, "/odom_gt", lambda m: setattr(self, "gt", m), 10)
        self.create_subscription(String, "/infra/spat", self.on_spat, 10)
        self.create_subscription(String, "/crossing_signal/state", lambda m: setattr(self, "cam", m.data), 10)
        self.create_subscription(String, "/crossing_manager/status", lambda m: setattr(self, "status", m.data), 10)
        self.create_timer(0.2, self.tick)

    def on_spat(self, msg):
        sig = json.loads(msg.data)["signals"].get("Pedestrian_South", {})
        self.spat = (sig.get("state", ""), sig.get("remaining", ""))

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
        self.w.writerow([f"{sim_t:.2f}", f"{t.x:.3f}", f"{t.y:.3f}", f"{gx:.3f}", f"{gy:.3f}",
                         f"{self.gt.twist.twist.linear.x:.3f}", f"{math.hypot(t.x - gx, t.y - gy):.3f}",
                         self.spat[0], self.spat[1], self.cam, self.status])


def main():
    rclpy.init()
    start = tuple(float(v) for v in sys.argv[2:5]) if len(sys.argv) >= 5 else None
    node = TrialRecorder(sys.argv[1], start)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.f.close()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
