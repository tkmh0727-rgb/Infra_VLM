#!/usr/bin/env python3
"""
VLM 횡단 판단 노드. 교차로 카메라 영상 + SPaT context + 로봇 context를 VLM 서버(OpenAI 호환
/v1/chat/completions: Ollama, llama.cpp server, vLLM 등)에 함께 보내 GO/WAIT를 받는다.
입력 형식은 vlm_context.py가 정의하고, Isaac Sim과 실제 교차로에서 같은 토픽·형식을 쓴다.

입력:  /infra/camera/image (sensor_msgs/Image)   교차로 카메라
       /infra/spat (std_msgs/String, JSON)        신호 상태·잔여시간 (signals[<보행자 신호>])
       TF map -> base_footprint                   로봇 위치 (속도는 위치 변화로 추정)
       /crossing_manager/status (std_msgs/String)  로봇 주행 상태 (첫 단어)
출력:  /infra/vlm/decision (std_msgs/String, JSON)
       {"decision": "GO"|"WAIT"|"INVALID"|"ERROR", "scene_description", "reasoning", "risk_factors",
        "confidence", "include_spat", "model",
        "timing": {"image_stamp_s", "spat_stamp_s", "request_s", "response_s",   # ROS 시계 (Isaac: sim 시간)
                   "latency_wall_s", "latency_ros_s", "image_age_at_response_s"},
        "context": {...}}                                                          # VLM에 준 context 그대로
기록:  log_dir/requests.jsonl (요청 사본[이미지 제외], 원 응답, 파싱 결과, 시각), log_dir/frames/<n>.jpg

    ROS_DOMAIN_ID=42 /usr/bin/python3 vlm_decision_node.py --ros-args -p use_sim_time:=true \\
        -p intersection_map:=.../configs/dero_intersection_map.yaml -p include_spat:=true \\
        -p server_url:=http://localhost:11434/v1/chat/completions -p model:=qwen2.5vl:3b
"""

import json
import os
import threading
import time
import urllib.request

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

import vlm_context as vc


class VlmDecisionNode(Node):
    def __init__(self):
        super().__init__("vlm_decision")
        p = self.declare_parameter
        p("image_topic", "/infra/camera/image")
        p("spat_topic", "/infra/spat")
        p("decision_topic", "/infra/vlm/decision")
        p("server_url", "http://localhost:11434/v1/chat/completions")
        p("model", "qwen2.5vl:3b")
        p("include_spat", True)            # False: 같은 형식에서 SPaT만 뺌 (RQ1 비교)
        p("intersection_map", "")
        p("crosswalk_id", "CW_N")
        p("robot_extent", [0.65, 0.68])
        p("nominal_speed_mps", 0.38)       # Nav2 횡단 평균 속도 실측 (S1/S2: 약 11 m를 27~30 s)
        p("min_period_s", 0.0)             # 요청 사이 최소 간격 (실제 시간). 0이면 응답 오면 바로 다음 요청
        p("request_timeout_s", 120.0)
        p("jpeg_quality", 85)
        p("log_dir", "")
        p("extra_body", "{}")              # 서버별 추가 요청 필드 (JSON). llama.cpp 재현성: {"cache_prompt": false, "seed": 0}
        g = lambda n: self.get_parameter(n).value

        with open(os.path.expanduser(g("intersection_map")), encoding="utf-8") as f:
            imap = yaml.safe_load(f)
        self.intersection, cw = vc.intersection_context(imap, g("crosswalk_id"))
        self.signal_group = cw["signal"]
        self.crosswalk_x = cw["x_range"]

        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.lock = threading.Lock()
        self.image = None          # (msg, 수신 ROS 시각)
        self.spat = None           # (signal dict, 신호 시간 t, 수신 ROS 시각)
        self.robot_state = "UNKNOWN"
        self.speed = 0.0
        self.last_pose = None      # (x, t)
        self.create_subscription(Image, g("image_topic"), self.on_image, qos_profile_sensor_data)
        self.create_subscription(String, g("spat_topic"), self.on_spat, 10)
        self.create_subscription(String, "/crossing_manager/status",
                                 lambda m: setattr(self, "robot_state", m.data.split(" ")[0] or "UNKNOWN"), 10)
        self.pub = self.create_publisher(String, g("decision_topic"), 10)
        self.create_timer(0.2, self.update_speed)

        self.log_dir = g("log_dir")
        if self.log_dir:
            os.makedirs(os.path.join(self.log_dir, "frames"), exist_ok=True)
            self.log_f = open(os.path.join(self.log_dir, "requests.jsonl"), "a", buffering=1, encoding="utf-8")
        self.n = 0
        threading.Thread(target=self.worker, daemon=True).start()
        self.get_logger().info(f"VLM {g('model')} @ {g('server_url')}, include_spat={g('include_spat')}, "
                               f"signal={self.signal_group}")

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_image(self, msg):
        with self.lock:
            self.image = (msg, self.now_s())

    def on_spat(self, msg):
        d = json.loads(msg.data)
        sig = d.get("signals", {}).get(self.signal_group)
        if sig is not None:
            with self.lock:
                self.spat = (sig, d.get("t"), self.now_s())

    def robot_pose(self):
        try:
            t = self.tf.lookup_transform("map", "base_footprint", Time()).transform.translation
            return t.x, t.y
        except Exception:
            return None

    def update_speed(self):
        pose, now = self.robot_pose(), self.now_s()
        if pose is None:
            return
        if self.last_pose is not None and now > self.last_pose[1]:
            inst = (pose[0] - self.last_pose[0]) / (now - self.last_pose[1])
            self.speed = 0.7 * self.speed + 0.3 * max(0.0, inst)
        self.last_pose = (pose[0], now)

    def snapshot(self):
        """한 시점의 입력 묶음 (영상, SPaT, 로봇). 영상이나 로봇 위치가 없으면 None."""
        with self.lock:
            image, spat = self.image, self.spat
        pose = self.robot_pose()
        if image is None or pose is None:
            return None
        msg, _ = image
        img_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        ch = 4 if msg.encoding.endswith("a8") else 3
        rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step // ch, ch)[:, :msg.width, :3]
        bgr = rgb[..., ::-1] if msg.encoding.startswith("rgb") else rgb
        ok, jpg = cv2.imencode(".jpg", np.ascontiguousarray(bgr),
                               [cv2.IMWRITE_JPEG_QUALITY, int(self.get_parameter("jpeg_quality").value)])
        g = lambda n: self.get_parameter(n).value
        robot = vc.robot_context(x=pose[0], y=pose[1], speed_mps=self.speed, state=self.robot_state,
                                 crosswalk_x=self.crosswalk_x, robot_extent=g("robot_extent"),
                                 nominal_speed_mps=g("nominal_speed_mps"), stamp_s=round(self.now_s(), 3))
        spat_ctx = None
        if spat is not None:
            sig, sig_t, spat_stamp = spat
            rem = sig.get("remaining")
            spat_ctx = {"signal_group": self.signal_group, "state": sig.get("state", "UNKNOWN"),
                        "remaining_s": rem, "min_end_s": sig.get("min_end", rem), "max_end_s": sig.get("max_end", rem),
                        "stamp_s": round(spat_stamp, 3), "controller_t": sig_t}
        image_meta = {"stamp_s": round(img_stamp, 3), "source": self.get_parameter("image_topic").value,
                      "width": msg.width, "height": msg.height}
        ctx = vc.build_context(robot=robot, image_meta=image_meta, intersection=self.intersection,
                               spat=spat_ctx, include_spat=bool(g("include_spat")))
        return ctx, jpg.tobytes()

    def worker(self):
        while rclpy.ok():
            t_start = time.time()
            snap = self.snapshot()
            if snap is None:
                time.sleep(0.2)
                continue
            ctx, jpg = snap
            self.ask(ctx, jpg)
            wait = self.get_parameter("min_period_s").value - (time.time() - t_start)
            if wait > 0:
                time.sleep(wait)

    def ask(self, ctx, jpg):
        g = lambda n: self.get_parameter(n).value
        req = dict(vc.build_request(ctx, jpg, model=g("model")), **json.loads(g("extra_body")))
        t_req_wall, t_req_ros = time.time(), self.now_s()
        raw, err = None, None
        try:
            http = urllib.request.Request(g("server_url"), data=json.dumps(req).encode(),
                                          headers={"Content-Type": "application/json"})
            with urllib.request.urlopen(http, timeout=g("request_timeout_s")) as r:
                raw = json.loads(r.read().decode())
            text = raw["choices"][0]["message"]["content"]
            parsed = vc.parse_response(text)
        except Exception as e:
            err = repr(e)
            parsed = {"decision": "ERROR", "scene_description": "", "reasoning": "", "risk_factors": [],
                      "confidence": None, "parse_error": err}
        t_res_wall, t_res_ros = time.time(), self.now_s()
        out = dict(parsed, include_spat=bool(g("include_spat")), model=g("model"), seq=self.n,
                   timing={"image_stamp_s": ctx["image"]["stamp_s"],
                           "spat_stamp_s": ctx["spat"].get("stamp_s"),
                           "request_s": round(t_req_ros, 3), "response_s": round(t_res_ros, 3),
                           "latency_wall_s": round(t_res_wall - t_req_wall, 3),
                           "latency_ros_s": round(t_res_ros - t_req_ros, 3),
                           "image_age_at_response_s": round(t_res_ros - ctx["image"]["stamp_s"], 3)},
                   context=ctx)
        self.pub.publish(String(data=json.dumps(out, ensure_ascii=False)))
        self.get_logger().info(f"#{self.n} {out['decision']} (wall {out['timing']['latency_wall_s']} s, "
                               f"ros {out['timing']['latency_ros_s']} s) {str(out.get('reasoning'))[:100]}")
        if self.log_dir:
            cv2.imwrite(os.path.join(self.log_dir, "frames", f"{self.n:05d}.jpg"),
                        cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR))
            self.log_f.write(json.dumps({"seq": self.n, "request": vc.redact_image(req), "response_raw": raw,
                                         "error": err, "result": out}, ensure_ascii=False) + "\n")
        self.n += 1


def main():
    rclpy.init()
    node = VlmDecisionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
