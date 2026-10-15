#!/usr/bin/env python3
"""
보행자 신호로 Nav2 횡단 목표를 보내고/취소하는 노드. 인프라 SPaT(/infra/spat)와 로봇 카메라
인식(/crossing_signal/state)을 융합해 GO/WAIT를 판단한다.

판단 모드 (decision_mode):
  fusion      (기본) SPaT 보행자 신호가 GREEN이고 남은 시간 >= crossing_time_s + safety_margin_s
              이며, 카메라도 GREEN이 green_hold_s 이상 유지될 때 GO. 둘이 다르면 WAIT.
              SPaT가 spat_timeout_s 이상 끊기면 vision_only 규칙으로 대체.
  spat_only   SPaT 조건만 본다.
  vision_only 카메라만 본다. 남은 시간을 모르므로 녹색 시작(RED->GREEN 전환)을 직접 봤고
              녹색 시작 후 max_green_age_s 이내일 때만 GO.

시작 방식 (start_mode):
  goal_first    (기본) 시작하자마자 움직인다. GO가 아니면 정지선(stop_line)을 Nav2 목표로 줘서
                거기서 Nav2가 감속해 멈추게 하고, GO가 되는 순간 최종 목표(goal)로 바꿔 건넌다.
                (최종 목표로 달리다 적신호에서 취소하면 0.8 m/s에서 1 m 넘게 미끄러지므로
                정지선을 목표로 주는 방식을 쓴다.)
  wait_at_start 시작 위치에서 GO까지 움직이지 않는다.

상태:
  WAIT     : 시작 위치에서 대기 (wait_at_start, 또는 Nav2 준비 전).
  APPROACH : 정지선으로 이동 중. 이 사이에 GO가 되면 바로 최종 목표로 바꾼다.
  HOLD     : 정지선에서 GO 조건을 기다림.
  CROSSING : 최종 목표로 이동 중. 횡단보도 진입 전(map x < commit_x)에 카메라 RED,
             또는 SPaT 보행자 신호가 GREEN이 아니게 되면 goal을 취소하고 HOLD로.
             진입 후에는 신호가 바뀌어도 끝까지 건넌다 (가까워지면 신호등이 화각 밖으로 나가
             카메라가 UNKNOWN이 되기도 함).
  DONE     : 횡단 완료.

출력: /crossing_manager/status (std_msgs/String, 상태 + 판단 근거)
실행 (ROS_DOMAIN_ID=42):
    /usr/bin/python3 crossing_manager.py --ros-args -p use_sim_time:=true
"""

import json
import math

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


class CrossingManager(Node):
    def __init__(self):
        super().__init__("crossing_manager")
        # 횡단보도 world x[-3.1, 3.1] -> map x[3.63, 9.83] (로봇 시작 world 5.996 = map 0.73).
        # 목표 11.7: 도착 허용오차 0.7 m 안에서 일찍 멈춰도 로봇 뒷부분(base 뒤 0.68 m)이
        # 횡단보도를 벗어나 건너편 보도 경사로 위에 선다.
        self.declare_parameter("goal", [11.7, -0.3, 0.0])  # map x, y, yaw
        # 정지선: 로봇 앞부분(base 앞 0.65 m)이 횡단보도(map x 3.63) 약 0.7 m 앞에 오는 위치.
        # Nav2 도착 허용오차 0.7 m 때문에 이보다 조금 앞에서 멈출 수 있다(안전한 쪽).
        self.declare_parameter("stop_line", [2.3, 0.0, 0.0])
        self.declare_parameter("start_mode", "goal_first")  # goal_first | wait_at_start
        self.declare_parameter("commit_x", 3.4)            # 이 x를 넘으면 신호가 바뀌어도 계속
        self.declare_parameter("decision_mode", "fusion")  # fusion | spat_only | vision_only
        self.declare_parameter("spat_signal", "Pedestrian_South")
        self.declare_parameter("spat_timeout_s", 1.0)
        # Nav2 횡단 실측 약 20~25 s (출발~x 9.7). 목표를 11.7로 옮겨 거리가 늘어난 만큼 보탬.
        self.declare_parameter("crossing_time_s", 28.0)
        self.declare_parameter("safety_margin_s", 5.0)
        self.declare_parameter("green_hold_s", 1.0)
        self.declare_parameter("max_green_age_s", 20.0)    # vision_only 전용
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_footprint")

        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(String, "/crossing_signal/state", self.on_camera, 10)
        self.create_subscription(String, "/infra/spat", self.on_spat, 10)
        self.pub_status = self.create_publisher(String, "/crossing_manager/status", 10)
        self.create_timer(0.2, self.tick)

        self.state = "WAIT"
        self.cam = "UNKNOWN"
        self.cam_green_since = None   # 카메라가 GREEN이 된 시각
        self.cam_onset_seen = False   # 그 GREEN이 RED->GREEN 전환을 직접 본 것인지
        self.spat = None              # (state, remaining, 수신 시각)
        self.goal_handle = None
        self.goal_kind = None         # "stop_line" | "goal"
        self.last_reason = None
        self.goal_sent_at = None
        self.get_logger().info(
            f"WAIT (decision={self.get_parameter('decision_mode').value}, "
            f"start={self.get_parameter('start_mode').value})")

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_state(self, state, why):
        self.get_logger().info(f"{self.state} -> {state}: {why}")
        self.state = state

    def robot_x(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.get_parameter("map_frame").value, self.get_parameter("base_frame").value, Time())
            return tf.transform.translation.x
        except Exception:
            return None

    def on_camera(self, msg):
        if msg.data == "GREEN" and self.cam != "GREEN":
            self.cam_green_since = self.now_s()
            self.cam_onset_seen = self.cam == "RED"
        elif msg.data != "GREEN":
            self.cam_green_since = None
            self.cam_onset_seen = False
        self.cam = msg.data

    def on_spat(self, msg):
        sig = json.loads(msg.data)["signals"].get(self.get_parameter("spat_signal").value)
        if sig is not None:
            self.spat = (sig["state"], float(sig["remaining"]), self.now_s())

    def spat_now(self):
        """(state, 지금 기준 남은 시간) 또는 SPaT가 끊겼으면 None."""
        if self.spat is None:
            return None
        state, remaining, stamp = self.spat
        age = self.now_s() - stamp
        if age > self.get_parameter("spat_timeout_s").value:
            return None
        return state, remaining - age

    def cam_green_held(self):
        if self.cam != "GREEN" or self.cam_green_since is None:
            return None
        return self.now_s() - self.cam_green_since

    def go_decision(self):
        """(GO 여부, 근거)"""
        mode = self.get_parameter("decision_mode").value
        spat = self.spat_now()
        if mode != "vision_only" and spat is not None:
            state, remaining = spat
            required = self.get_parameter("crossing_time_s").value + \
                self.get_parameter("safety_margin_s").value
            if state != "GREEN":
                return False, f"SPaT {state} (녹색까지 {remaining:.0f}s)"
            if remaining < required:
                return False, f"SPaT GREEN 남은 {remaining:.1f}s < 필요 {required:.0f}s"
            if mode == "spat_only":
                return True, f"SPaT GREEN 남은 {remaining:.1f}s"
            held = self.cam_green_held()
            if held is None:
                return False, f"SPaT GREEN 남은 {remaining:.1f}s, 카메라 {self.cam} 불일치"
            if held < self.get_parameter("green_hold_s").value:
                return False, f"SPaT GREEN, 카메라 GREEN 확인 중 ({held:.1f}s)"
            return True, f"SPaT GREEN 남은 {remaining:.1f}s + 카메라 GREEN {held:.1f}s"

        prefix = "SPaT 없음 -> 카메라 단독: " if mode != "vision_only" else ""
        held = self.cam_green_held()
        if held is None:
            return False, f"{prefix}카메라 {self.cam}"
        if not self.cam_onset_seen:
            return False, f"{prefix}녹색 시작을 못 봐서 남은 시간 모름, 다음 주기 대기"
        if held > self.get_parameter("max_green_age_s").value:
            return False, f"{prefix}녹색 시작 후 {held:.0f}s 경과, 다음 주기 대기"
        if held < self.get_parameter("green_hold_s").value:
            return False, f"{prefix}카메라 GREEN 확인 중 ({held:.1f}s)"
        return True, f"{prefix}녹색 시작 후 {held:.1f}s"

    def abort_reason(self, x):
        """횡단보도 진입 전이면 취소 사유, 아니면 None."""
        if x is None or x >= self.get_parameter("commit_x").value:
            return None
        if self.cam == "RED":
            return f"진입 전(x={x:.2f}) 카메라 RED"
        spat = self.spat_now()
        if self.get_parameter("decision_mode").value != "vision_only" and spat is not None \
                and spat[0] != "GREEN":
            return f"진입 전(x={x:.2f}) SPaT {spat[0]}"
        return None

    def tick(self):
        x = self.robot_x()
        reason = ""
        if self.state in ("WAIT", "APPROACH", "HOLD"):
            go, reason = self.go_decision()
            if go:
                self.send_goal("goal", "CROSSING", f"GO ({reason})")
            elif self.state == "WAIT" and self.get_parameter("start_mode").value == "goal_first":
                self.send_goal("stop_line", "APPROACH", f"WAIT 조건 ({reason})")
        elif self.state == "CROSSING" and self.goal_handle is not None:
            why = self.abort_reason(x)
            if why is not None:
                self.get_logger().warn(f"{why} -> 횡단 취소")
                self.goal_handle.cancel_goal_async()
                self.goal_handle = None
                self.set_state("HOLD", why)

        if reason and reason != self.last_reason:
            self.get_logger().info(f"[{self.state}] {reason}", throttle_duration_sec=2.0)
            self.last_reason = reason
        x_s = f"{x:.2f}" if x is not None else "?"
        self.pub_status.publish(String(data=f"{self.state} cam={self.cam} x={x_s} {reason}".strip()))

    def send_goal(self, kind, next_state, reason):
        """kind="stop_line"|"goal". 진행 중인 목표가 있으면 Nav2가 새 목표로 교체(preempt)한다."""
        if not self.nav.server_is_ready():
            self.get_logger().warn("navigate_to_pose 서버 대기 중", throttle_duration_sec=5.0)
            return
        gx, gy, gyaw = self.get_parameter(kind).value
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.get_parameter("map_frame").value
        goal.pose.pose.position.x = float(gx)
        goal.pose.pose.position.y = float(gy)
        goal.pose.pose.orientation.z = math.sin(gyaw / 2)
        goal.pose.pose.orientation.w = math.cos(gyaw / 2)
        self.goal_sent_at = self.now_s()
        self.goal_kind = kind
        self.goal_handle = None
        name = "정지선" if kind == "stop_line" else "횡단 목표"
        self.set_state(next_state, f"{reason} -> {name} ({gx}, {gy}) 전송")
        self.nav.send_goal_async(goal).add_done_callback(
            lambda f, k=kind: self.on_goal_response(f, k))

    def on_goal_response(self, future, kind):
        handle = future.result()
        if not handle.accepted:
            self.set_state("WAIT", "Nav2가 목표를 거절")
            return
        if kind != self.goal_kind or self.state not in ("APPROACH", "CROSSING"):
            return  # 그 사이 다른 목표로 바뀌었거나 취소됨 (Nav2가 이전 목표를 preempt)
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f, h=handle: self.on_result(f, h))

    def on_result(self, future, handle):
        if handle is not self.goal_handle:
            return  # 교체/취소된 이전 목표
        status = future.result().status
        self.goal_handle = None
        took = self.now_s() - self.goal_sent_at
        if status == GoalStatus.STATUS_SUCCEEDED:
            if self.goal_kind == "stop_line":
                self.set_state("HOLD", f"정지선 도착 ({took:.1f}s), 신호 대기")
            else:
                self.set_state("DONE", f"횡단 완료 ({took:.1f}s)")
        else:
            self.set_state("HOLD", f"Nav2 결과 status={status} ({took:.1f}s), 신호 대기")


def main():
    rclpy.init()
    node = CrossingManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
