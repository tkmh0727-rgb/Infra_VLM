#!/usr/bin/env python3
"""
M2+ (VLM 없음) 인프라 검출 기준선: 교차로 카메라 영상에서 Grounding DINO Tiny(열린 어휘 검출, Apache-2.0)로
차량과 콘·차단물을 찾고, 지면으로 투영해 추적한 뒤 위험 정보를 낸다. 판단은 crossing_manager가
정답 위험 정보(G)와 같은 규칙으로 한다 (hazard_source:=det, hazard_topic:=/infra/det/hazard).
YOLO11(ultralytics, AGPL-3.0) 대신 쓰는 이유: 라이선스, 그리고 콘·차단물까지 한 모델로 찾기 위해 (2026-11-04).

입력:  /infra/camera/image (sensor_msgs/Image)   교차로 카메라
       TF map -> base_footprint                   로봇 위치 (로봇을 차량으로 오인한 검출 제거, 위험 시간 기준)
출력:  /infra/det/hazard (std_msgs/String, JSON)  infra_perception.assess 형식 + t, source, image_stamp_s, latency_s
기록:  log_dir/detections.jsonl (프레임마다 검출 상자·투영·판정)

    ROS_DOMAIN_ID=42 /usr/bin/python3 infra_detector_node.py --ros-args -p use_sim_time:=true \\
        -p intersection_map:=.../configs/dero_intersection_map.yaml -p calibration:=.../configs/infra_camera_dero.yaml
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

import infra_perception as ip
import vlm_overlay as vo

# 검출 문구 -> 클래스 (Grounding DINO는 문구 일부를 이어 붙인 라벨을 내므로 포함 여부로 판정)
CLASSES = [("cone", ("cone",)), ("barrier", ("barrier",)),
           ("vehicle", ("car", "truck", "bus", "van", "ambulance"))]


class InfraDetector(Node):
    def __init__(self):
        super().__init__("infra_detector")
        p = self.declare_parameter
        p("image_topic", "/infra/camera/image")
        p("hazard_topic", "/infra/det/hazard")
        p("intersection_map", "")
        p("crosswalk_id", "CW_N")
        p("calibration", "")
        # 추론 위치: server_url을 주면 원격 검출 서버(scenarios/det_server.py)로, 비우면 이 PC에서 직접.
        # 8 GB GPU에서는 Isaac 시험 중 메모리가 모자라 원격을 씀 (2026-11-04)
        p("server_url", "")
        p("request_timeout_s", 5.0)
        p("jpeg_quality", 90)
        p("model_id", "IDEA-Research/grounding-dino-tiny")
        p("device", "cuda")
        p("fp16", True)                  # autocast (가중치를 half로 바꾸면 Grounding DINO 내부 dtype이 어긋남)
        p("input_size", [360, 640])      # 전처리 짧은·긴 변. 기본(800, 1333)은 Isaac과 같이 쓰면 8 GB GPU 부족
        p("prompt", "car. truck. bus. van. traffic cone. barrier.")
        p("box_threshold", 0.3)
        p("text_threshold", 0.25)
        p("max_range_m", 30.0)           # 횡단보도에서 이보다 먼 지면 투영(신호등·간판 오검출 등)은 버림
        p("max_box_frac", 0.5)           # 영상 면적의 이 비율보다 큰 상자는 버림 (여러 물체를 묶은 상자)
        p("vehicle_depth_m", 2.2)        # 상자 아래 가운데 -> 차량 중심 (infra_perception.detection_to_ground)
        p("cone_depth_m", 0.15)
        p("robot_iou_drop", 0.3)         # 로봇 투영 상자와 이만큼 겹치는 검출은 버림
        p("robot_extent", [0.65, 0.68])  # 로봇 앞·뒤 길이 (crossing_manager와 같게)
        p("clear_margin_m", 0.09)
        p("nominal_speed_mps", 0.70)
        p("eta_horizon_s", 5.0)
        p("robot_width_m", 0.7)
        p("pass_margin_m", 0.2)
        p("publish_hz", 10.0)
        p("max_rate_hz", 5.0)
        p("road_margin_m", 1.0)            # 차도 영역(교차로 지도 roads) 밖 차량 검출을 버릴 때 여유 (바닥 투영 오차)
        p("pose_delay_s", 0.1)             # 로봇 위치 통신 지연 (vlm_decision_node와 같음)
        p("clock_offset_s", 0.03)          # 로봇·카메라 시계 동기 오차
        p("warmup_s", 1.0)                 # 추적이 확인되기 전(min_hits) 빈 판정을 내지 않도록, 첫 영상부터 이 시간 동안 발행 보류
        p("log_dir", "")
        p("match_wall_latency", True)      # 판정을 ROS 시간으로도 실제 걸린 시간만큼 늦게 냄 (vlm_decision_node와 같음)
        p("extra_latency_s", 0.0)
        g = lambda n: self.get_parameter(n).value

        imap = yaml.safe_load(open(os.path.expanduser(g("intersection_map")), encoding="utf-8"))
        cw = imap["crosswalks"][g("crosswalk_id")]
        self.crosswalk = (*cw["x_range"], *cw["y_range"])
        self.roads = [(*r["x_range"], *r["y_range"]) for r in (imap.get("roads") or {}).values()]
        self.clear_x = cw["x_range"][1] + g("robot_extent")[1] + g("clear_margin_m")
        self.cal = vo.load_calibration(os.path.expanduser(g("calibration")))

        self.remote = bool(g("server_url"))
        where = g("server_url") if self.remote else self.load_local_model()

        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.lock = threading.Lock()
        self.image = None
        self.tracker = ip.Tracker()
        self.latest = None               # 마지막 판정 메시지
        self.first_stamp = None
        self.create_subscription(Image, g("image_topic"), self.on_image, qos_profile_sensor_data)
        self.pub = self.create_publisher(String, g("hazard_topic"), 10)
        self.create_timer(1.0 / g("publish_hz"), self.publish)
        self.log_f = None
        if g("log_dir"):
            os.makedirs(g("log_dir"), exist_ok=True)
            self.log_f = open(os.path.join(g("log_dir"), "detections.jsonl"), "a", buffering=1, encoding="utf-8")
        threading.Thread(target=self.worker, daemon=True).start()
        self.get_logger().info(f"검출기 {g('model_id')} ({where}) 준비")

    def load_local_model(self):
        g = lambda n: self.get_parameter(n).value
        import torch
        from transformers import AutoModelForZeroShotObjectDetection, AutoProcessor
        self.torch = torch
        short, long_ = g("input_size")
        self.proc = AutoProcessor.from_pretrained(g("model_id"), size={"shortest_edge": short, "longest_edge": long_})
        self.model = AutoModelForZeroShotObjectDetection.from_pretrained(g("model_id")).to(g("device")).eval()
        self.autocast = bool(g("fp16")) and g("device") == "cuda"
        return f"{g('device')}, {'fp16 autocast' if self.autocast else 'fp32'}"

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_image(self, msg):
        with self.lock:
            self.image = msg

    def robot_pose(self, stamp=None):
        """map에서 로봇 (x, y). stamp(sim s)를 주면 그 시각의 위치 (TF 이력에 없으면 최신 위치)."""
        # 시작 직후 sim 시각이 pose_delay_s보다 작으면 stamp가 음수 (Time이 ValueError로 작업 스레드를 죽임)
        for at in ([] if stamp is None or stamp < 0 else [Time(nanoseconds=int(stamp * 1e9))]) + [Time()]:
            try:
                t = self.tf.lookup_transform("map", "base_footprint", at).transform.translation
                return t.x, t.y
            except Exception:
                continue
        return None

    def robot_box_px(self, pose):
        """로봇 상자(보정 파일 robot_box)를 영상에 투영한 외접 사각형."""
        rb = self.cal["robot_box"]
        wx, wy = vo.map_to_world(self.cal, *pose)
        pts = [(wx + dx, wy + dy, z) for dx in (-rb["length_rear"], rb["length_front"])
               for dy in (-rb["half_width"], rb["half_width"]) for z in (0.0, rb["height"])]
        uv = [q for q in vo.project(self.cal, pts) if q is not None]
        if not uv:
            return None
        us, vs = [q[0] for q in uv], [q[1] for q in uv]
        return min(us), min(vs), max(us), max(vs)

    @staticmethod
    def iou(a, b):
        ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
        iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
        inter = ix * iy
        area = lambda r: (r[2] - r[0]) * (r[3] - r[1])
        return inter / max(1e-6, area(a) + area(b) - inter)

    def infer_local(self, rgb):
        g = lambda n: self.get_parameter(n).value
        torch = self.torch
        inp = self.proc(images=rgb, text=g("prompt"), return_tensors="pt").to(g("device"))
        with torch.no_grad(), torch.autocast("cuda", dtype=torch.float16, enabled=self.autocast):
            out = self.model(**inp)
        out.logits, out.pred_boxes = out.logits.float(), out.pred_boxes.float()
        r = self.proc.post_process_grounded_object_detection(
            out, inp["input_ids"], threshold=g("box_threshold"), text_threshold=g("text_threshold"),
            target_sizes=[rgb.shape[:2]])[0]
        labels = r.get("text_labels", r["labels"])
        return list(zip(r["scores"].tolist(), labels, r["boxes"].tolist()))

    def infer_remote(self, rgb):
        g = lambda n: self.get_parameter(n).value
        jpg = cv2.imencode(".jpg", np.ascontiguousarray(rgb[..., ::-1]),
                           [cv2.IMWRITE_JPEG_QUALITY, int(g("jpeg_quality"))])[1].tobytes()
        req = urllib.request.Request(g("server_url"), data=jpg,
                                     headers={"Content-Type": "image/jpeg", "X-Prompt": g("prompt")})
        with urllib.request.urlopen(req, timeout=g("request_timeout_s")) as r:
            d = json.loads(r.read().decode())
        return [(x["score"], x["label"], x["box"]) for x in d["detections"]]

    def detect(self, rgb):
        g = lambda n: self.get_parameter(n).value
        raw = self.infer_remote(rgb) if self.remote else self.infer_local(rgb)
        dets = []
        H, W = rgb.shape[:2]
        for s, lab, b in raw:
            cls = next((c for c, keys in CLASSES if any(k in str(lab) for k in keys)), None)
            if cls is not None and s >= g("box_threshold") \
                    and (b[2] - b[0]) * (b[3] - b[1]) <= g("max_box_frac") * W * H:
                dets.append({"cls": cls, "label": str(lab), "score": round(s, 3), "box": [round(v, 1) for v in b]})
        return dets

    def hold_latency(self, wall_s, t0_ros):
        """ROS 시간으로 t0_ros + 실제 걸린 시간(+ 추가 지연)까지 기다리고 그 시각을 돌려줌. 시뮬이 멈추면 10 s 뒤 포기."""
        target = t0_ros + (wall_s if self.get_parameter("match_wall_latency").value else 0.0) \
            + self.get_parameter("extra_latency_s").value
        last, still = self.now_s(), time.time()
        while rclpy.ok():
            now = self.now_s()
            if now >= target or now < t0_ros:  # 도달, 또는 시뮬 재시작으로 시계가 되돌아감
                return now
            if now > last:
                last, still = now, time.time()
            elif time.time() - still > 10.0:
                return now
            time.sleep(0.01)
        return self.now_s()

    def worker(self):
        g = lambda n: self.get_parameter(n).value
        last = None
        while rclpy.ok():
            with self.lock:
                msg, self.image = self.image, None
            if msg is None:
                time.sleep(0.02)
                continue
            t0, t0_ros = time.time(), self.now_s()
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            ch = 4 if msg.encoding.endswith("a8") else 3
            img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step // ch, ch)[:, :msg.width, :3]
            rgb = np.ascontiguousarray(img if msg.encoding.startswith("rgb") else img[..., ::-1])
            try:
                dets = self.detect(rgb)
            except Exception as e:  # noqa: BLE001  추론 실패는 판정을 갱신하지 않음 -> 판단 노드는 오래된 정보로 보고 WAIT
                self.get_logger().warn(f"검출 실패: {e!r}", throttle_duration_sec=5.0)
                time.sleep(0.2)
                continue
            # VLM 노드와 같은 규칙: 통신 지연 전까지 도착한 위치 중 영상 시각(시계 오차 포함)에 맞는 것
            pose = self.robot_pose(min(stamp + g("clock_offset_s"), self.now_s() - g("pose_delay_s")))
            rbox = self.robot_box_px(pose) if pose is not None else None
            obs = []
            # 로봇 자신: 투영한 로봇 상자와 가장 많이 겹치는 검출 하나만 (문턱 이상). 2026-11-04 G2/T5: 겹침 문턱만 쓰면
            # 화면에서 로봇 앞뒤를 지나는 차량도 로봇으로 버려져 횡단보도 진입 직전 1-5 s 동안 차량을 놓쳤음
            ious = [self.iou(d["box"], rbox) if rbox is not None else 0.0 for d in dets]
            best = max(range(len(dets)), key=lambda i: ious[i], default=None)
            for i, d in enumerate(dets):
                d["robot"] = bool(i == best and ious[i] >= g("robot_iou_drop"))
                if d["robot"]:
                    continue
                depth = g("vehicle_depth_m") if d["cls"] == "vehicle" else g("cone_depth_m")
                w = ip.detection_to_ground(self.cal, d["box"], depth)
                if w is None:
                    continue
                mx, my = ip.world_to_map(self.cal, *w)
                d["map"] = [round(mx, 3), round(my, 3)]
                if ip._rect_dist(mx, my, self.crosswalk) > g("max_range_m"):
                    d["far"] = True
                    continue
                if d["cls"] == "vehicle" and self.roads and \
                        min(ip._rect_dist(mx, my, r) for r in self.roads) > g("road_margin_m"):
                    d["offroad"] = True
                    continue
                obs.append((d["cls"], mx, my, d["score"]))
            tracks = self.tracker.update(stamp, obs)
            rx = pose[0] if pose is not None else -1e9
            h = ip.assess(tracks, crosswalk=self.crosswalk, robot_x=rx, robot_clear_x=self.clear_x,
                          robot_speed=g("nominal_speed_mps"), eta_horizon_s=g("eta_horizon_s"),
                          robot_width_m=g("robot_width_m"), pass_margin_m=g("pass_margin_m"))
            latency = time.time() - t0
            t_pub = self.hold_latency(latency, t0_ros)
            h.update(source="det", image_stamp_s=round(stamp, 3), latency_s=round(latency, 3),
                     latency_ros_s=round(t_pub - t0_ros, 3))
            if self.first_stamp is None:
                self.first_stamp = stamp
            if stamp - self.first_stamp >= g("warmup_s"):
                with self.lock:
                    self.latest = h
            if self.log_f:
                self.log_f.write(json.dumps({"image_stamp_s": round(stamp, 3), "detections": dets,
                                             "hazard": h}, ensure_ascii=False, default=str) + "\n")
            # 처리 속도 제한 (Isaac과 GPU를 나눠 씀)
            if last is not None:
                wait = 1.0 / g("max_rate_hz") - (time.time() - last)
                if wait > 0:
                    time.sleep(wait)
            last = time.time()

    def publish(self):
        """마지막 판정을 영상 시각과 함께 계속 발행. 판단 노드는 영상 나이로 신선도를 본다."""
        with self.lock:
            h = self.latest
        if h is None:
            return
        self.pub.publish(String(data=json.dumps(dict(h, t=round(self.now_s(), 3)), ensure_ascii=False)))


def main():
    rclpy.init()
    node = InfraDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
