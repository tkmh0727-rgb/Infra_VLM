#!/usr/bin/env python3
"""
실로봇 R2용 인프라 입력 모사 노드 (2026-11-28). 차량이 없는 닫힌 테스트베드에서 crossing_manager(v5)를 돌리기 위해
SPaT·차량 위험·전방 카메라 신호 상태를 ROS 2 토픽으로 흉내 낸다. 시계는 ROS 시각(실로봇 use_sim_time:=false → 벽시계).
e3 오차 주입은 crossing_manager 파라미터(spat_remaining_bias_s, spat_bias_until_go_plus_s)로 넣으므로 이 노드는 실제값만 낸다.

발행 (모두 std_msgs/String, crossing_manager가 읽는 형식 그대로):
  spat_topic   (기본 /infra/spat, 10 Hz)  {"t": <ROS s>, "signals": {<spat_signal>: {"state": "GREEN"|"RED", "remaining": <s>, "flashing": bool}}}
               remaining = GREEN이면 녹색 종료까지, RED면 다음 녹색까지. flashing = GREEN이고 remaining <= flash_s.
  hazard_topic (기본 /infra/det/hazard, 10 Hz) {"crosswalk_conflict": bool, "reason": str, "vehicles": [...], "image_stamp_s": now - image_age_s,
               "source": "mock", "latency_s": image_age_s}
  cam_topic    (기본 /crossing_signal/state, 10 Hz, publish_cam_state=true일 때) "GREEN" | "RED"
신호 시간표 (노드 시작 t0 기준): [start_delay_s 동안 RED] -> GREEN r_start 초 -> RED red_s 초 -> (repeat면 GREEN green_s …)
조건 D(late_hazard): TF map->base_footprint의 x가 처음 본 위치에서 move_trigger_m 이상 멀어진 뒤 hazard_delay_s 지나면
  crosswalk_conflict true + 가짜 차량 1대(fake_vehicle_x/y, conflict true)를 발행 (해제 없음). 가짜 차량 위치 기본값은 횡단보도 너머(x 20)라
  횡단 중 양보(vehicle_ahead: 전방 4.5 m·측방 2.5 m)에는 걸리지 않음. 횡단보도 위에 두려면 fake_vehicle_x 6.7 fake_vehicle_y 0.0.
기록: 환경변수 LOG_DIR이 있으면 LOG_DIR/mock_infra.jsonl에 상태 전이(녹색 시작·점멸 시작·적색·late hazard)와 매 발행(log_every_publish)을 남김.

    ros2 run … 또는 /usr/bin/python3 mock_infra.py --ros-args -p r_start:=19.0 -p late_hazard:=false
"""
import json
import os
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


class MockInfra(Node):
    def __init__(self):
        super().__init__("mock_infra")
        p = self.declare_parameter
        p("spat_signal", "Pedestrian_South")
        p("spat_topic", "/infra/spat")
        p("hazard_topic", "/infra/det/hazard")
        p("cam_topic", "/crossing_signal/state")
        p("rate_hz", 10.0)
        p("r_start", 25.0)          # 시작(또는 start_delay 뒤) GREEN의 잔여시간
        p("green_s", 25.0)          # 반복 주기의 녹색 길이
        p("flash_s", 6.0)           # 녹색 마지막 점멸 구간
        p("red_s", 95.0)            # 녹색 뒤 RED 길이
        p("repeat", True)           # RED 뒤 다시 GREEN(green_s)으로 반복. False면 RED 유지
        p("start_delay_s", 0.0)     # 이만큼 RED로 대기(remaining = 녹색까지) 뒤 GREEN
        p("publish_cam_state", True)
        p("image_age_s", 0.3)       # 위험 보고의 근거 영상 나이 (검출 지연 모사)
        p("late_hazard", False)
        p("move_trigger_m", 0.3)
        p("hazard_delay_s", 1.0)
        p("fake_vehicle_x", 20.0)
        p("fake_vehicle_y", 0.0)
        p("map_frame", "map")
        p("base_frame", "base_footprint")
        p("log_every_publish", True)
        g = lambda n: self.get_parameter(n).value
        self.pub_spat = self.create_publisher(String, g("spat_topic"), 10)
        self.pub_hz = self.create_publisher(String, g("hazard_topic"), 10)
        self.pub_cam = self.create_publisher(String, g("cam_topic"), 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.t0 = None
        self.last_state = None
        self.last_flashing = None
        self.robot_x0 = None
        self.moved_at = None
        self.hazard_on = False
        self.log_f = None
        log_dir = os.environ.get("LOG_DIR")
        if log_dir and os.path.isdir(log_dir):
            self.log_f = open(os.path.join(log_dir, "mock_infra.jsonl"), "a", buffering=1, encoding="utf-8")
            self.log({"type": "params", "params": {k: v.value for k, v in self.get_parameters_by_prefix("").items()}})
        self.create_timer(1.0 / float(g("rate_hz")), self.tick)
        self.get_logger().info(f"mock_infra: {g('spat_topic')} ({g('spat_signal')}), {g('hazard_topic')}, cam {g('cam_topic')} "
                               f"({'on' if g('publish_cam_state') else 'off'}), r_start {g('r_start')} s, late_hazard {g('late_hazard')}")

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def log(self, d):
        if self.log_f is not None:
            self.log_f.write(json.dumps({"t": round(self.now_s(), 3), **d}, ensure_ascii=False) + "\n")

    def signal_at(self, t):
        """노드 시작 뒤 경과 t(s)의 (state, remaining). 시간표: RED(start_delay) -> GREEN(r_start) -> RED(red_s) -> [GREEN(green_s) -> RED(red_s)]*"""
        g = lambda n: float(self.get_parameter(n).value)
        delay, r0, green, red = g("start_delay_s"), g("r_start"), g("green_s"), g("red_s")
        if t < delay:
            return "RED", delay - t
        t -= delay
        if t < r0:
            return "GREEN", r0 - t
        t -= r0
        if not self.get_parameter("repeat").value:
            return "RED", max(0.0, red - t) if t < red else 0.0
        cyc = green + red
        t = t % cyc
        if t < red:
            return "RED", red - t
        return "GREEN", cyc - t

    def robot_x(self):
        try:
            tr = self.tf_buffer.lookup_transform(self.get_parameter("map_frame").value, self.get_parameter("base_frame").value, rclpy.time.Time())
            return tr.transform.translation.x
        except Exception:  # noqa: BLE001 (TF 없음)
            return None

    def tick(self):
        now = self.now_s()
        if self.t0 is None:
            self.t0 = now
        g = lambda n: self.get_parameter(n).value
        state, remaining = self.signal_at(now - self.t0)
        flashing = state == "GREEN" and remaining <= float(g("flash_s"))
        if state != self.last_state or (state == "GREEN" and flashing and not self.last_flashing):
            self.log({"type": "transition", "state": state, "remaining": round(remaining, 2), "flashing": flashing,
                      "event": ("green_start" if state == "GREEN" and state != self.last_state else "flash_start" if flashing and not self.last_flashing else "red")})
            self.get_logger().info(f"signal {self.last_state} -> {state} remaining {remaining:.1f} flashing {flashing}")
        self.last_state, self.last_flashing = state, flashing
        spat = {"t": round(now, 3), "signals": {g("spat_signal"): {"state": state, "remaining": round(remaining, 2), "flashing": flashing}}}
        self.pub_spat.publish(String(data=json.dumps(spat)))
        if g("publish_cam_state"):
            self.pub_cam.publish(String(data="GREEN" if state == "GREEN" else "RED"))
        # late hazard (조건 D)
        if g("late_hazard") and not self.hazard_on:
            x = self.robot_x()
            if x is not None:
                if self.robot_x0 is None:
                    self.robot_x0 = x
                    self.log({"type": "robot_x0", "x": round(x, 3)})
                elif self.moved_at is None and abs(x - self.robot_x0) >= float(g("move_trigger_m")):
                    self.moved_at = now
                    self.log({"type": "move_trigger", "x": round(x, 3), "x0": round(self.robot_x0, 3)})
                if self.moved_at is not None and now - self.moved_at >= float(g("hazard_delay_s")):
                    self.hazard_on = True
                    self.log({"type": "late_hazard_start", "x": round(x, 3)})
                    self.get_logger().warn(f"late hazard ON (robot x {x:.2f})")
        vehicles = [{"id": "mock1", "x": float(g("fake_vehicle_x")), "y": float(g("fake_vehicle_y")), "conflict": True, "speed": 0.0}] if self.hazard_on else []
        hz = {"crosswalk_conflict": self.hazard_on, "reason": "mock late hazard" if self.hazard_on else "mock", "vehicles": vehicles, "obstacles": [],
              "path_blocked": False, "image_stamp_s": round(now - float(g("image_age_s")), 3), "source": "mock", "latency_s": float(g("image_age_s"))}
        self.pub_hz.publish(String(data=json.dumps(hz)))
        if g("log_every_publish"):
            self.log({"type": "publish", "spat": spat["signals"], "hazard": {"crosswalk_conflict": self.hazard_on, "image_stamp_s": hz["image_stamp_s"]},
                      "cam": ("GREEN" if state == "GREEN" else "RED") if g("publish_cam_state") else None})


def main():
    rclpy.init()
    node = MockInfra()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    if node.log_f is not None:
        node.log_f.close()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
