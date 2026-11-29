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

로봇 시점 (view:=robot, R+S 기준선, 2026-11-07): 같은 검출기·추적·위험 규칙을 로봇 전방 카메라(ZED2i 왼쪽)에 적용한다.
위치는 상자 아래 가운데를 로봇 카메라로 지면에 투영해 구한다 (camera_info 내부값, 카메라 위치 camera_offset, 광축 = base +x,
TF map -> base_footprint의 영상 시각 자세). 시뮬에서 ZED 깊이는 렌더 속도 때문에 꺼져 있어 깊이 대신 지면 투영을 쓴다.
로봇 자신은 화면에 없으므로 로봇 상자 제거는 하지 않는다. 출력 토픽 /robot/det/hazard (hazard_topic으로 지정).

    ROS_DOMAIN_ID=42 /usr/bin/python3 infra_detector_node.py --ros-args -p use_sim_time:=true \\
        -p intersection_map:=.../configs/dero_intersection_map.yaml -p calibration:=.../configs/infra_camera_dero.yaml
"""

import json
import math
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
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

import infra_perception as ip
import vlm_overlay as vo

# 검출 문구 -> 클래스 (Grounding DINO는 문구 일부를 이어 붙인 라벨을 내므로 포함 여부로 판정)
CLASSES = [("cone", ("cone",)), ("barrier", ("barrier",)),
           ("vehicle", ("car", "truck", "bus", "van", "ambulance")),
           ("debris", ("box", "debris", "cart"))]   # 어휘 확장 대조군(M2PX)의 정지 물체. 기본 prompt에는 없음


class InfraDetector(Node):
    def __init__(self):
        super().__init__("infra_detector")
        p = self.declare_parameter
        p("view", "infra")               # infra: 교차로 카메라 | robot: 로봇 전방 카메라 (R+S)
        p("image_topic", "/infra/camera/image")
        p("camera_info_topic", "/zed2i/zed_node/rgb/color/rect/camera_info")   # view:=robot
        p("camera_offset", [0.607, 0.06, 0.505])   # view:=robot, 왼쪽 카메라 광학중심의 base_footprint 기준 위치 (ped_signal_detector와 같음)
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
        p("prompt_extra", "")            # 쉼표로 구분한 추가 문구 (공백 없이, 예: box). 어휘 확장 대조군 M2PX
        p("box_threshold", 0.3)
        p("text_threshold", 0.25)
        p("max_range_m", 30.0)           # 횡단보도에서 이보다 먼 지면 투영(신호등·간판 오검출 등)은 버림
        p("max_box_frac", 0.5)           # 영상 면적의 이 비율보다 큰 상자는 버림 (여러 물체를 묶은 상자)
        p("vehicle_depth_m", 2.2)        # 상자 아래 가운데 -> 차량 중심 (infra_perception.detection_to_ground)
        p("cone_depth_m", 0.15)
        p("robot_iou_drop", 0.3)         # 로봇 투영 상자와 이만큼 겹치는 검출은 버림
        p("static_iou_drop", 0.3)        # 2026-11-11: 지도 signal_heads(신호등 헤드)를 영상에 투영한 상자와 이만큼 겹치거나 그 안에
                                         # 절반 이상 들어가는 차량 검출은 버림 (카메라 v2에서 헤드가 횡단보도 위에 보여 truck 오검출). 0이면 안 씀
        p("static_zone_m", 2.5)          # 2026-11-12: 정적 구조물 상자는 그 오검출의 지면 투영이 횡단보도에서 이 거리 안일 때만 적용
        p("bottom_edge_px", 2)           # 2026-11-12: 상자 아래가 화면 아래 끝에 닿은 차량 검출은 버림 (아래 끝이 화면 밖이라 지면 투영이
                                         # 틀림). 카메라 v3에서 기둥 옆 보행자 신호등 헤드가 화면 아래에 잘려 보이며 'truck van'으로
                                         # 잡혀 횡단보도 안 정지 차량(map (5.7, 2.3))이 되어 M2가 영원히 WAIT했음. 0이면 안 씀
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
        # 2026-11-10: 원격 GPU를 VLM 서버와 나눠 쓰는 시험(M3·M4)에서 검출 요청 하나가 3.5~5 s 걸리는 정지가 시험당 1~2회
        # 생겼다 (단독 M2: 중앙값 0.22 s, 최대 0.41 s). 시험 장비의 경합이지 방식의 성질이 아니므로 재현 지연을 이 값으로
        # 자르고 hazard에 latency_clamped로 표시한다 (0이면 안 자름). M2 단독에서는 걸리지 않아 모든 방식에 같은 값
        p("max_latency_s", 1.0)
        # 2026-11-29 (v6): 검출 지연을 sim 기준 고정값으로 재현 (0이면 실제 벽시계 지연). 원격 서버 속도가 캠페인마다 달라
        # (v4 0.47 s, v5 0.60 s, 급등 1.0 s+) 검출 주기가 추적기 문턱을 넘나드는 교란을 막는다. 실제 지연은 latency_s에 그대로 기록
        p("fixed_latency_s", 0.0)
        p("track_v_max_mps", 16.7)         # 추적기 미확정 트랙 연관 문턱 gate + v_max × Δt (60 km/h). 0이면 v4/v5 동작
        g = lambda n: self.get_parameter(n).value

        imap = yaml.safe_load(open(os.path.expanduser(g("intersection_map")), encoding="utf-8"))
        cw = imap["crosswalks"][g("crosswalk_id")]
        self.crosswalk = (*cw["x_range"], *cw["y_range"])
        self.roads = [(*r["x_range"], *r["y_range"]) for r in (imap.get("roads") or {}).values()]
        self.clear_x = cw["x_range"][1] + g("robot_extent")[1] + g("clear_margin_m")
        self.robot_view = g("view") == "robot"
        self.cal = None if self.robot_view else vo.load_calibration(os.path.expanduser(g("calibration")))
        self.K = None
        self.static_px = [] if self.robot_view else self.static_boxes_px(imap.get("signal_heads") or {})
        if self.static_px:
            self.get_logger().info(f"정적 구조물 {len(self.static_px)}개를 영상에서 제외: " +
                                   ", ".join(f"{n} {[round(v) for v in b]}" for n, b in self.static_px))

        self.remote = bool(g("server_url"))
        where = g("server_url") if self.remote else self.load_local_model()

        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.lock = threading.Lock()
        self.image = None
        self.tracker = ip.Tracker(v_max_mps=float(g("track_v_max_mps")))
        self.latest = None               # 마지막 판정 메시지
        self.first_stamp = None
        self.create_subscription(Image, g("image_topic"), self.on_image, qos_profile_sensor_data)
        if self.robot_view:
            self.create_subscription(CameraInfo, g("camera_info_topic"), self.on_camera_info, qos_profile_sensor_data)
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

    def on_camera_info(self, msg):
        self.K = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def robot_tf(self, stamp):
        """map에서 로봇 (x, y, yaw) — 영상 시각 (TF 이력에 없으면 최신)."""
        for at in ([] if stamp is None or stamp < 0 else [Time(nanoseconds=int(stamp * 1e9))]) + [Time()]:
            try:
                tr = self.tf.lookup_transform("map", "base_footprint", at).transform
                q = tr.rotation
                yaw = np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                return tr.translation.x, tr.translation.y, float(yaw)
            except Exception:
                continue
        return None

    def robot_view_to_map(self, box, depth_m, pose3):
        """로봇 카메라 검출 상자 -> 물체 중심 map (x, y). 상자 아래 가운데를 지면(base z=0)에 투영하고, 카메라에서
        멀어지는 수평 방향으로 depth_m만큼 옮김. 지평선 위면 None."""
        if self.K is None or pose3 is None:
            return None
        fx, fy, cx, cy = self.K
        u, v = (box[0] + box[2]) / 2, box[3]
        if v <= cy + 1.0:
            return None
        ox, oy, oz = self.get_parameter("camera_offset").value
        s = oz / ((v - cy) / fy)              # 광축 방향 거리 (지면까지)
        bx, by = ox + s, oy - s * (u - cx) / fx
        n = np.hypot(bx - ox, by - oy) or 1.0
        bx, by = bx + (bx - ox) / n * depth_m, by + (by - oy) / n * depth_m
        x, y, yaw = pose3
        c, sn = np.cos(yaw), np.sin(yaw)
        return float(x + c * bx - sn * by), float(y + sn * bx + c * by)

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

    def static_boxes_px(self, heads):
        """지도 signal_heads(map 중심·반 크기, z 포함)를 영상에 투영한 외접 사각형 목록 [(이름, (u0, v0, u1, v1))]. 화면 밖이면 제외."""
        W, H = self.cal.get("image_size", [640, 360])
        out = []
        for name, hd in heads.items():
            cx, cy, cz = hd["center"]
            hx, hy, hz = hd["half_size"]
            wx, wy = vo.map_to_world(self.cal, cx, cy)
            pts = [(wx + sx * hx, wy + sy * hy, cz + sz * hz) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
            uv = [q for q in vo.project(self.cal, pts) if q is not None]
            if len(uv) < 4:
                continue
            us, vs = [q[0] for q in uv], [q[1] for q in uv]
            box = (max(0.0, min(us)), max(0.0, min(vs)), min(float(W), max(us)), min(float(H), max(vs)))
            if not (box[2] - box[0] > 1 and box[3] - box[1] > 1):
                continue
            # 2026-11-12: 헤드 오검출이 지면 투영(검출기와 같은 규칙)으로 횡단보도 근처에 떨어질 때만 걸러낸다. 멀리 떨어지면
            # 정지 차량으로 취급되어 상충이 아니므로 해롭지 않고, 반대로 거르면 그 상자를 지나는 실제 차량(카메라 v3에서
            # Vehicle_North 상자가 동쪽 접근 차로 마지막 17 m를 덮음)까지 버리게 된다.
            gnd = ip.detection_to_ground(self.cal, box, self.get_parameter("vehicle_depth_m").value)
            dist = None
            if gnd is not None:
                mx, my = ip.world_to_map(self.cal, *gnd)
                dist = ip._rect_dist(mx, my, self.crosswalk)
            if dist is None or dist > self.get_parameter("static_zone_m").value:
                self.get_logger().info(f"정적 구조물 {name} {[round(v) for v in box]}: 지면 투영이 횡단보도에서 "
                                       f"{'뒤' if dist is None else f'{dist:.1f} m'} 떨어져 제외하지 않음")
                continue
            out.append((name, box))
        return out

    def static_hit(self, box, thr):
        """헤드 크기 이하(넓이 <= 0.5배)인 차량 검출은 IoU >= thr 또는 절반 이상 포함이면 그 이름. 그보다 큰 검출은 넓이의
        80% 이상이 구조물 상자 안이고 넓이 <= 1.5배일 때만. 2026-11-12: 2차원 겹침만 보던 예전 규칙이 헤드 뒤를 지나거나
        앞에 멈춘 실제 차량(넓이 1.2~2.7배)을 통째로 버려 G2에서 1.3~2.1 s, L4·G3에서 6~14 s 추적이 끊겼음(캠페인 v2 중단 원인)."""
        area = max(1e-6, (box[2] - box[0]) * (box[3] - box[1]))
        for name, sb in self.static_px:
            ix = max(0.0, min(box[2], sb[2]) - max(box[0], sb[0]))
            iy = max(0.0, min(box[3], sb[3]) - max(box[1], sb[1]))
            ratio = area / max(1e-6, (sb[2] - sb[0]) * (sb[3] - sb[1]))
            inside = ix * iy / area
            if ratio <= 0.5 and (self.iou(box, sb) >= thr or inside >= 0.5):
                return name
            if 0.5 < ratio <= 1.5 and inside >= 0.8:
                return name
        return None

    @staticmethod
    def iou(a, b):
        ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
        iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
        inter = ix * iy
        area = lambda r: (r[2] - r[0]) * (r[3] - r[1])
        return inter / max(1e-6, area(a) + area(b) - inter)

    def prompt(self):
        extra = [w for w in str(self.get_parameter("prompt_extra").value).split(",") if w]
        return self.get_parameter("prompt").value + "".join(f" {w}." for w in extra)

    def infer_local(self, rgb):
        g = lambda n: self.get_parameter(n).value
        torch = self.torch
        inp = self.proc(images=rgb, text=self.prompt(), return_tensors="pt").to(g("device"))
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
                                     headers={"Content-Type": "image/jpeg", "X-Prompt": self.prompt()})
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
            if self.robot_view:  # 로봇 자신의 센서: 통신 지연·시계 오차 없이 영상 시각의 자세
                pose3 = self.robot_tf(stamp)
                pose = pose3[:2] if pose3 is not None else None
                rbox = None
            else:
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
                if d["cls"] == "vehicle" and not self.robot_view and g("bottom_edge_px") > 0 \
                        and d["box"][3] >= msg.height - g("bottom_edge_px"):
                    d["clipped"] = True
                    continue
                if d["cls"] == "vehicle" and self.static_px and g("static_iou_drop") > 0:
                    hit = self.static_hit(d["box"], g("static_iou_drop"))
                    if hit:
                        d["static"] = hit
                        continue
                depth = g("vehicle_depth_m") if d["cls"] == "vehicle" else g("cone_depth_m")
                if self.robot_view:
                    m = self.robot_view_to_map(d["box"], depth, pose3)
                    if m is None:
                        continue
                    mx, my = m
                else:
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
            # 트랙마다 가장 가까운(map 1.5 m 이내) 차량 검출 상자를 붙임 (M4 기하 보조 VLM이 영상에 표시. 판단 노드는 안 씀)
            vdets = [d for d in dets if d["cls"] == "vehicle" and not d.get("robot") and d.get("map")]
            for v in h["vehicles"]:
                best = min(vdets, key=lambda d: math.hypot(d["map"][0] - v["x"], d["map"][1] - v["y"]), default=None)
                if best is not None and math.hypot(best["map"][0] - v["x"], best["map"][1] - v["y"]) <= 1.5:
                    v["box"] = best["box"]
            latency = time.time() - t0
            cap = g("max_latency_s")
            clamped = bool(cap and latency > cap)
            if clamped:
                self.get_logger().warn(f"검출 지연 {latency:.2f} s > 상한 {cap:.1f} s (공유 GPU 경합) -> 상한으로 재현")
            fixed = float(g("fixed_latency_s"))
            if fixed > 0:                 # sim 기준 고정 지연 (벽시계 추론 중 sim이 fixed보다 더 지났으면 overrun으로 표시)
                t_pub = self.hold_latency(fixed, t0_ros)
            else:
                t_pub = self.hold_latency(min(latency, cap) if clamped else latency, t0_ros)
            h.update(source="robot_det" if self.robot_view else "det", image_stamp_s=round(stamp, 3), latency_s=round(latency, 3),
                     latency_ros_s=round(t_pub - t0_ros, 3), latency_clamped=clamped, latency_fixed_s=fixed,
                     latency_overrun=bool(fixed > 0 and t_pub - t0_ros > fixed + 0.05))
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
