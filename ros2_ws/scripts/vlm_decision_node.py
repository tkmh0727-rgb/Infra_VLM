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
기록:  log_dir/requests.jsonl (요청 사본[이미지 제외], 원 응답, 파싱 결과, 시각), log_dir/frames/<n>_<i>.jpg

입력 v2 (input_version:=2, 기본, docs/vlm_model_design.md): 최근 history장(history_dt 간격) 프레임을
격자/여러 장/단일(layout)로, 시각 표시(overlay, calibration 필요), 지금 출발 시 필요 시간, 선택적으로 시간 여유
계산값(time_margin). 출력에 scene(지각), time_ok, consistency(자기모순 GO 사유) 추가.

역할 (role):
  decider   (기본, M4) VLM이 SPaT까지 보고 GO/WAIT 제안. crossing_manager decision_mode:=vlm
  perceiver (M6) VLM은 SPaT 없이 HAZARD/CLEAR/UNKNOWN만 보고 (vlm_context.*_p). 결과를 위험 정보 형식으로
            hazard_topic(/infra/vlm/hazard)에 계속 발행하고, 판단은 crossing_manager가 SPaT 규칙과 결합
            (hazard_source:=vlm). 위험 없음은 서로 다른 영상에 대한 최근 두 응답이 모두 CLEAR이고 두 영상 간격이
            pair_max_span_s 이하일 때만이며, 그때 image_stamp_s는 둘 중 최신 영상 시각 (판단 노드가 이것으로
            신선도를 검사. 오래된 쪽을 쓰면 응답 2회가 신선도 기준 3 s를 거의 다 써서 GO가 나지 않음, 2026-11-04).

지연 맞춤 (match_wall_latency, 기본 켬): 시뮬이 실제보다 느릴 때 결과 발행을 ROS 시간으로도 실제 걸린 시간만큼 늦춤.

    ROS_DOMAIN_ID=42 /usr/bin/python3 vlm_decision_node.py --ros-args -p use_sim_time:=true \\
        -p intersection_map:=.../configs/dero_intersection_map.yaml -p include_spat:=true \\
        -p server_url:=http://<VLM 서버>:8080/v1/chat/completions -p model:=qwen3vl8b \\
        -p calibration:=.../configs/infra_camera_dero.yaml -p "extra_body:='{\"cache_prompt\": false, \"seed\": 0}'" 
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
from rclpy.parameter import Parameter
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
        p("nominal_speed_mps", 0.70)       # Nav2 횡단 평균 속도 실측 (최고 0.8 m/s: 9.8 m를 14.1 s. 이전 0.53, 0.38)
        p("min_period_s", 0.0)             # 요청 사이 최소 간격 (실제 시간). 0이면 응답 오면 바로 다음 요청
        p("request_timeout_s", 120.0)
        p("jpeg_quality", 85)
        p("log_dir", "")
        p("extra_body", "{}")              # 서버별 추가 요청 필드 (JSON). llama.cpp: {"cache_prompt": true, "seed": 0}
        # cache_prompt: 같은 시스템 지시문 앞부분의 KV를 재사용 (2026-11-09 측정: 8B 낱장 4장, 차량 장면 1.83 -> 1.42 s,
        # 빈 장면 1.13 -> 0.83 s, 출력 같음). 끄면 응답 2회가 계약 신선도 3 s를 넘겨 M3가 차량 있는 장면에서 출발 못 함
        # 입력 v2 (docs/vlm_model_design.md): 최근 프레임 + 시각 표시 + 필요 시간 + 지각->판단 스키마
        p("input_version", 2)              # 1: 이전 단일 프레임 형식 (vlm_context v1), 2: 아래 설정
        p("layout", "grid")                # grid (2x2 한 장) | multi (여러 장) | single (현재 1장)
        p("history", 4)                    # 프레임 수 (마지막이 현재)
        p("history_dt", 0.5)               # 프레임 간격 (sim s)
        p("overlay", True)                 # 횡단보도·로봇·경로 표시
        p("robot_fill", 0.0)               # 로봇 상자 칠 불투명도 (0: 테두리만)
        p("log_raw", True)                 # 표시 없는 원본 프레임과 그린 로봇 위치도 기록 (오프라인 재시험)
        p("pose_delay_s", 0.1)             # 로봇 위치가 통신으로 인프라에 닿기까지 지연 (이보다 최근 위치는 못 씀)
        p("clock_offset_s", 0.03)          # 로봇·카메라 시계 동기 오차 (NTP 수준, 고정)
        p("calibration", "")               # configs/infra_camera_*.yaml (overlay에 필요)
        p("time_margin", False)            # SPaT에 "남은 녹색 - 필요 시간 = 여유" 계산값을 함께
        p("safety_margin_s", 5.0)          # 필요 시간 여유 (crossing_manager safety_margin_s와 같게)
        p("clear_margin_m", 0.09)
        p("grid_scale", 0.75)
        p("frame_scale", 1.0)              # multi/single 낱장 축소 (8B 낱장 4장 0.75: 응답 p95 1.73 -> 1.54 s, dev 정확도 같음)
        p("role", "decider")              # decider (M4) | perceiver (M6)
        p("hazard_topic", "/infra/vlm/hazard")
        p("perceiver_prompt", vc.PROMPT_VERSION_P)  # perceiver 지시문 버전 (3: M6, 4: M6b 바퀴 접점 규칙)
        # perceiver: CLEAR 2회의 영상 간격 상한. 발행하는 영상 시각은 최신 쪽(신선도는 판단 노드가 3 s로 봄).
        # 2026-11-04: 오래된 쪽 시각을 내면 8B 응답 1.5 s x 2 = 3 s라 영상 나이 기준에 늘 걸려 GO가 거의 안 나옴
        p("pair_max_span_s", 2.5)
        # E2 계약 제거 (확인 1회): 1이면 최신 응답 하나가 CLEAR면 위험 없음 (confirmed_frames 1). 판단 노드 permit_confirm:=1과 함께
        p("clear_confirm", 2)
        # perceiver: 각 응답은 그 응답(발행) 시점에 근거 영상이 이 나이 이내였을 때만 허가로 센다 (판단 노드가 검출기
        # 허가를 틱마다 3 s로 보는 것과 같은 기준). 2026-11-09: 판단 노드가 묶인 두 영상 중 오래된 쪽을 3 s로 봤더니
        # 응답 간격이 더해져 M3가 25회 모두 출발 못 함 -> 판단 노드는 최신 영상만 보고, 각 영상의 신선도는 여기서 본다
        p("max_image_age_s", 4.0)   # 판단 노드 hazard_max_image_age_s와 같게 (2026-11-09 3 -> 4 s)
        # 시뮬이 실제보다 느리면(Isaac 약 0.25배) 응답이 ROS 시간으로 실제의 1/4만 걸린 것처럼 보임 (2026-11-05:
        # 실제 1.3 s, ROS 0.33 s). 발행을 ROS 시간으로도 실제 걸린 시간만큼 늦춤. 실제 배치는 ROS 시간 = 실제 시간이라 효과 없음
        p("match_wall_latency", True)
        p("extra_latency_s", 0.0)          # 추가 지연 (ROS 시간, 지연 영향 제거 실험용)
        # M4 기하 보조 (perceiver_prompt 6, 2026-11-09): 검출기 위험 메시지(det_topic)의 트랙(위치·속도·상자)을 받아 프레임마다
        # 가장 가까운(det_tol_s 이내) 메시지의 상자를 MAGENTA V1…로 그리고, 현재 프레임 트랙의 기하 설명을 글로 준다
        # (vlm_context.geometry_line). VLM은 행동 가설·위험만 답한다. 비우면 사용 안 함
        p("det_topic", "")
        p("det_tol_s", 0.35)
        p("det_now_lag_s", 1.0)      # 현재 프레임에 붙일 최근 검출 판정의 최대 나이 (nearest_det 참고)
        # 거부권(M4) HAZARD는 서로 다른 영상의 HAZARD 응답이 이 횟수 연속일 때만 낸다 (허가 2회 계약과 대칭). 1이면 즉시(M3)
        p("hazard_confirm", 1)
        g = lambda n: self.get_parameter(n).value

        with open(os.path.expanduser(g("intersection_map")), encoding="utf-8") as f:
            imap = yaml.safe_load(f)
        self.intersection, cw = vc.intersection_context(imap, g("crosswalk_id"))
        self.signal_group = cw["signal"]
        self.crosswalk_x = cw["x_range"]
        self.crosswalk_rect = (*cw["x_range"], *cw["y_range"])   # map (x0, x1, y0, y1), P6 기하 설명용
        self.dets = []             # (영상 시각, 검출기 위험 메시지 dict) 최근 몇 초 (det_topic)

        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.lock = threading.Lock()
        self.image = None          # (msg, 수신 ROS 시각)
        self.frames = []           # v2: (영상 시각, msg) 최근 몇 초
        self.spat = None           # (signal dict, 신호 시간 t, 수신 ROS 시각)
        self.robot_state = "UNKNOWN"
        self.speed = 0.0
        self.last_pose = None      # (x, t)
        self.create_subscription(Image, g("image_topic"), self.on_image, qos_profile_sensor_data)
        self.create_subscription(String, g("spat_topic"), self.on_spat, 10)
        self.create_subscription(String, "/crossing_manager/status",
                                 lambda m: setattr(self, "robot_state", m.data.split(" ")[0] or "UNKNOWN"), 10)
        if g("det_topic"):
            self.create_subscription(String, g("det_topic"), self.on_det, 10)
        self.pub = self.create_publisher(String, g("decision_topic"), 10)
        self.create_timer(0.2, self.update_speed)

        self.cal = None
        if g("input_version") == 2 and g("overlay"):
            import vlm_overlay as vo
            self.vo = vo
            self.cal = vo.load_calibration(os.path.expanduser(g("calibration")))
        self.clear_x = self.crosswalk_x[1] + g("robot_extent")[1] + g("clear_margin_m")
        self.log_dir = g("log_dir")
        if self.log_dir:
            os.makedirs(os.path.join(self.log_dir, "frames"), exist_ok=True)
            self.log_f = open(os.path.join(self.log_dir, "requests.jsonl"), "a", buffering=1, encoding="utf-8")
        self.n = 0
        self.perceiver = g("role") == "perceiver"
        self.results = []          # perceiver: 최근 응답 (hazard, 영상 시각, seq, 사유)
        if self.perceiver:
            self.set_parameters([Parameter("include_spat", value=False)])
            self.hazard_pub = self.create_publisher(String, g("hazard_topic"), 10)
            self.create_timer(0.1, self.publish_hazard)
        threading.Thread(target=self.worker, daemon=True).start()
        self.get_logger().info(f"VLM {g('model')} @ {g('server_url')}, include_spat={g('include_spat')}, "
                               f"signal={self.signal_group}")

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_image(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        keep = self.get_parameter("history").value * self.get_parameter("history_dt").value + 1.0
        with self.lock:
            self.image = (msg, self.now_s())
            self.frames.append((stamp, msg))
            self.frames = [f for f in self.frames if f[0] >= stamp - keep]

    def on_det(self, msg):
        d = json.loads(msg.data)
        st = d.get("image_stamp_s")
        if st is None:
            return
        with self.lock:
            if self.dets and self.dets[-1][0] == st:   # 같은 판정이 publish_hz로 반복 발행됨
                return
            self.dets.append((st, d))
            self.dets = [x for x in self.dets if x[0] >= st - 6.0]

    def nearest_det(self, stamp, newest=False):
        """영상 시각에 가장 가까운(det_tol_s 이내) 검출기 메시지 또는 None.
        newest: 현재 프레임. 검출기 결과는 지연(0.3-0.6 s) 뒤에 오므로 현재 프레임과 같은 시각의 판정은 아직 없다 ->
        요청 시점에 있는 가장 최근 판정을 det_now_lag_s까지 거슬러 쓴다 (2026-11-10: 0.35 s 허용만으로는 응답의 절반에서
        '추적 차량 없음'으로 보내 VLM이 '추적 안 된 차량'으로 UNKNOWN/HAZARD를 냈음). 실제 로봇도 같은 입력."""
        with self.lock:
            dets = list(self.dets)
        if not dets:
            return None
        tol = self.get_parameter("det_tol_s").value
        past = [x for x in dets if x[0] <= stamp + tol]
        if newest and past:
            best = max(past, key=lambda x: x[0])
            return best[1] if stamp - best[0] <= max(tol, self.get_parameter("det_now_lag_s").value) else None
        best = min(dets, key=lambda x: abs(x[0] - stamp))
        return best[1] if abs(best[0] - stamp) <= tol else None

    def on_spat(self, msg):
        d = json.loads(msg.data)
        sig = d.get("signals", {}).get(self.signal_group)
        if sig is not None:
            with self.lock:
                self.spat = (sig, d.get("t"), self.now_s())

    def robot_pose(self, stamp=None):
        """map에서 로봇 (x, y, yaw). stamp(sim s)를 주면 그 시각의 위치 (TF 이력에 없으면 None)."""
        try:
            at = Time() if stamp is None else Time(nanoseconds=int(stamp * 1e9))
            tf = self.tf.lookup_transform("map", "base_footprint", at).transform
            q = tf.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            return tf.translation.x, tf.translation.y, yaw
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
        if g("input_version") != 2:
            ctx = vc.build_context(robot=robot, image_meta=image_meta, intersection=self.intersection,
                                   spat=spat_ctx, include_spat=bool(g("include_spat")))
            return ctx, jpg.tobytes()

        # v2: 최근 프레임(오래된 것 -> 현재), 시각 표시, 필요 시간
        with self.lock:
            frames = list(self.frames)
        n, dt = g("history"), g("history_dt")
        if g("layout") == "single":
            n = 1
        picked, labels, raw, recs = [], [], [], []
        for k in range(n):
            target = img_stamp - (n - 1 - k) * dt
            st, m = min(frames, key=lambda f: abs(f[0] - target))
            if abs(st - target) > dt / 2 + 0.05:
                return None  # 아직 프레임 이력이 모자람
            ch_k = 4 if m.encoding.endswith("a8") else 3
            rgb_k = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step // ch_k, ch_k)[:, :m.width, :3]
            img = np.ascontiguousarray(rgb_k[..., ::-1] if m.encoding.startswith("rgb") else rgb_k)
            raw.append([img, round(st, 3), None])
            if self.cal is not None:
                # 지난 프레임에는 그 프레임 시각의 로봇 위치·방향으로 상자를 그림. 현재 위치로 그리면 움직이는 로봇이
                # 상자 밖으로 나와 VLM이 차량으로 봄 (2026-11-05 폐루프 T1, 진입 직전 HAZARD -> 횡단 취소)
                # 실제처럼: 통신 지연(pose_delay_s) 전까지 도착한 위치 중 프레임 시각(시계 오차 포함)에 맞는 것
                t_pose = min(st + g("clock_offset_s"), self.now_s() - g("pose_delay_s"))
                fp = self.robot_pose(t_pose) or pose
                raw[-1][2] = [round(v, 4) for v in fp]
                img = self.vo.draw(img, self.cal, robot_map=(fp[0], fp[1]), robot_yaw_map=fp[2],
                                   robot_fill=g("robot_fill"))
            picked.append(img)
            labels.append("t (now)" if k == n - 1 else f"t-{(n - 1 - k) * dt:.1f}s")
            recs.append(self.nearest_det(st, newest=(k == n - 1)) if g("det_topic") else None)
        geometry_lines = None
        if g("det_topic"):
            # 트랙 라벨은 요청 안에서 일정 (현재 프레임부터 거슬러 처음 나오는 순서로 V1, V2…)
            tlabels = {}
            for rec in reversed(recs):
                for v in (rec or {}).get("vehicles") or []:
                    tlabels.setdefault(v["id"], f"V{len(tlabels) + 1}")
            import vlm_overlay as vo
            for img, rec in zip(picked, recs):
                if rec:
                    vo.draw_tracks(img, rec.get("vehicles") or [], tlabels)
            now_rec = recs[-1]
            old_rec = next((r for r in recs if r), None)
            now_vs = (now_rec or {}).get("vehicles") or []
            old_vs = {v["id"]: v for v in ((old_rec or {}).get("vehicles") or [])} if old_rec is not now_rec else {}
            geometry_lines = [vc.geometry_line(tlabels[v["id"]], v, old_vs.get(v["id"]), self.crosswalk_rect,
                                               dt_s=(n - 1) * dt) for v in now_vs]
        q = [cv2.IMWRITE_JPEG_QUALITY, int(g("jpeg_quality"))]
        if g("layout") == "grid" and n > 1:
            import vlm_overlay as vo
            gimg = vo.grid(picked, labels)
            sc = g("grid_scale")
            gimg = cv2.resize(gimg, (int(gimg.shape[1] * sc), int(gimg.shape[0] * sc)), interpolation=cv2.INTER_AREA)
            jpgs = [cv2.imencode(".jpg", gimg, q)[1].tobytes()]
        else:
            fs = g("frame_scale")
            if fs != 1.0:
                picked = [cv2.resize(im, (int(im.shape[1] * fs), int(im.shape[0] * fs)), interpolation=cv2.INTER_AREA)
                          for im in picked]
            jpgs = [cv2.imencode(".jpg", im, q)[1].tobytes() for im in picked]
        need = max(0.0, self.clear_x - pose[0]) / g("nominal_speed_mps") + g("safety_margin_s")
        robot["required_time_s"] = round(need, 2)
        robot["safety_margin_s"] = g("safety_margin_s")
        if spat_ctx is not None:
            spat_ctx["flashing"] = bool(spat[0].get("flashing", False))
        image_meta["history"] = labels
        ctx = vc.build_context(robot=robot, image_meta=image_meta, intersection=self.intersection,
                               spat=spat_ctx, include_spat=bool(g("include_spat")))
        ctx["_frame_labels"] = labels
        ctx["_geometry_lines"] = geometry_lines
        ctx["_det_stamps"] = [None if r is None else r.get("image_stamp_s") for r in recs]
        self.last_raw = raw  # 기록용 (표시 없는 원본 + 그린 로봇 위치): 시각 표시를 바꿔 오프라인 재시험
        return ctx, jpgs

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
        v2 = g("input_version") == 2
        labels = ctx.pop("_frame_labels", None)
        geo, det_stamps = ctx.pop("_geometry_lines", None), ctx.pop("_det_stamps", None)
        if self.perceiver:
            req = vc.build_request_p(ctx, jpg, model=g("model"), layout=g("layout"), frame_labels=labels,
                                     version=g("perceiver_prompt"), geometry_lines=geo)
        elif v2:  # snapshot이 layout에 맞춰 jpg 목록을 만듦 (grid: 격자 1장, multi: n장, single: 1장)
            req = vc.build_request_v2(ctx, jpg, model=g("model"), layout=g("layout"), frame_labels=labels,
                                      time_margin=bool(g("time_margin")))
        else:
            req = vc.build_request(ctx, jpg, model=g("model"))
        req = dict(req, **json.loads(g("extra_body")))
        t_req_wall, t_req_ros = time.time(), self.now_s()
        raw, err = None, None
        try:
            http = urllib.request.Request(g("server_url"), data=json.dumps(req).encode(),
                                          headers={"Content-Type": "application/json"})
            with urllib.request.urlopen(http, timeout=g("request_timeout_s")) as r:
                raw = json.loads(r.read().decode())
            text = raw["choices"][0]["message"]["content"]
            # 최대 토큰에서 잘린 응답은 무효 (실행 계약: 정상 종료된 완전한 JSON만 사용, M4·M6 공통)
            finished = raw["choices"][0].get("finish_reason") in (None, "stop")
            if self.perceiver:
                parsed = vc.parse_response_p(text) if finished \
                    else {"hazard": "INVALID", "parse_error": "잘린 응답"}
            elif finished:
                parsed = vc.parse_response_v2(text) if v2 else vc.parse_response(text)
            else:
                parsed = {"decision": "INVALID", "scene_description": "", "reasoning": "", "risk_factors": [],
                          "confidence": None, "parse_error": f"잘린 응답 (finish_reason "
                                                             f"{raw['choices'][0].get('finish_reason')})"}
        except Exception as e:
            err = repr(e)
            parsed = {"decision": "ERROR", "hazard": "ERROR", "scene_description": "", "reasoning": "", "risk_factors": [],
                      "confidence": None, "parse_error": err}
        t_res_wall, t_res_ros = time.time(), self.now_s()
        t_pub_ros = self.hold_latency(t_res_wall - t_req_wall, t_req_ros)
        if self.perceiver:
            parsed["consistency"] = vc.consistency_check_p(parsed)
            parsed["prompt_version"] = g("perceiver_prompt")
            parsed["decision"] = parsed["hazard"]  # 로그 줄 공통 표시용
        elif v2:  # 자기모순 GO 검사 결과도 함께 (crossing_manager가 최종 판단에 반영)
            parsed["consistency"] = vc.consistency_check_v2(parsed)
            parsed["prompt_version"] = vc.PROMPT_VERSION_V2
        out = dict(parsed, include_spat=bool(g("include_spat")), model=g("model"), seq=self.n,
                   timing={"image_stamp_s": ctx["image"]["stamp_s"],
                           "spat_stamp_s": ctx["spat"].get("stamp_s"),
                           "request_s": round(t_req_ros, 3), "response_s": round(t_res_ros, 3),
                           "latency_wall_s": round(t_res_wall - t_req_wall, 3),
                           "latency_ros_s": round(t_res_ros - t_req_ros, 3),
                           "publish_s": round(t_pub_ros, 3),     # 지연 맞춤 뒤 발행 시각 (ROS)
                           "image_age_at_response_s": round(t_pub_ros - ctx["image"]["stamp_s"], 3)},
                   context=ctx)
        if geo is not None:   # P6: VLM에 준 검출기 기하 설명과 프레임별로 쓴 검출 메시지의 영상 시각
            out["geometry_lines"], out["det_stamps"] = geo, det_stamps
        self.pub.publish(String(data=json.dumps(out, ensure_ascii=False)))
        if self.perceiver:
            # 자기모순: CLEAR인데 위험 근거 -> HAZARD (안전 우선), HAZARD인데 근거 없음(P6) -> UNKNOWN (거부권 없음)
            hz = parsed["hazard"]
            if parsed.get("consistency"):
                hz = "HAZARD" if hz == "CLEAR" else ("UNKNOWN" if hz == "HAZARD" else hz)
            why = parsed.get("consistency") or str(parsed.get("reasoning") or parsed.get("parse_error") or "")[:80]
            with self.lock:
                self.results = (self.results + [(hz, ctx["image"]["stamp_s"], self.n, why,
                                                 t_pub_ros - ctx["image"]["stamp_s"])])[-2:]
        self.get_logger().info(f"#{self.n} {out['decision']} (wall {out['timing']['latency_wall_s']} s, "
                               f"ros {out['timing']['latency_ros_s']} s) {str(out.get('reasoning'))[:100]}")
        if self.log_dir:
            for i, j in enumerate(jpg if isinstance(jpg, list) else [jpg]):
                cv2.imwrite(os.path.join(self.log_dir, "frames", f"{self.n:05d}_{i}.jpg"),
                            cv2.imdecode(np.frombuffer(j, np.uint8), cv2.IMREAD_COLOR))
            overlay_poses = None
            if g("log_raw") and getattr(self, "last_raw", None):
                for i, (im, _, _) in enumerate(self.last_raw):
                    cv2.imwrite(os.path.join(self.log_dir, "frames", f"{self.n:05d}_{i}_raw.jpg"), im)
                overlay_poses = [{"stamp_s": st, "pose_map": fp} for _, st, fp in self.last_raw]
            self.log_f.write(json.dumps({"seq": self.n, "request": vc.redact_image(req), "response_raw": raw,
                                         "error": err, "result": out, "overlay_poses": overlay_poses},
                                        ensure_ascii=False) + "\n")
        self.n += 1


    def publish_hazard(self):
        """perceiver: 최근 응답을 판단 노드의 위험 정보 형식으로. 응답이 없으면 발행하지 않음 (판단 노드 READY 대기)."""
        with self.lock:
            res = list(self.results)
        if not res:
            return
        hz, stamp, seq, why, age = res[-1]
        if hz == "HAZARD" and self.get_parameter("hazard_confirm").value >= 2 \
                and not (len(res) == 2 and res[0][0] == "HAZARD" and res[0][1] != stamp):
            hz, why = "UNKNOWN", f"VLM HAZARD 1회 (seq {seq}), 서로 다른 영상의 HAZARD 2회 필요: {why}"
        span = abs(res[-1][1] - res[0][1]) if len(res) == 2 else None
        max_age = self.get_parameter("max_image_age_s").value
        stale = [r for r in res if r[4] > max_age]   # 응답 시점에 이미 오래된 영상은 허가로 세지 않음
        if self.get_parameter("clear_confirm").value <= 1:   # E2: 확인 1회
            res = res[-1:]
            stale = [r for r in res if r[4] > max_age]
            span = None
            clear = hz == "CLEAR" and not stale
        else:
            clear = len(res) == 2 and all(r[0] == "CLEAR" for r in res) and span > 0 \
                and span <= self.get_parameter("pair_max_span_s").value and not stale
        if clear:
            stamp = max(r[1] for r in res)
            reason = None
        elif hz == "CLEAR" and stale:
            reason = f"VLM 응답 때 영상 나이 {max(r[4] for r in stale):.1f}s > {max_age}s (seq {stale[-1][2]})"
        elif hz == "CLEAR" and span is not None and span > self.get_parameter("pair_max_span_s").value:
            reason = f"VLM CLEAR 2회 영상 간격 {span:.1f}s > {self.get_parameter('pair_max_span_s').value}s"
        elif hz == "CLEAR":
            reason = f"VLM CLEAR 1회 (seq {seq}), 서로 다른 영상의 CLEAR 2회 필요"
        else:
            reason = f"VLM {hz} (seq {seq}): {why}"
        # confirmed_frames: 이 위험 없음이 서로 다른 영상 CLEAR 몇 회를 묶은 것인지 (판단 노드의 허가 2회 계약)
        self.hazard_pub.publish(String(data=json.dumps({
            "t": round(self.now_s(), 3), "source": "vlm", "vehicles": [], "crosswalk_conflict": not clear,
            "reason": reason, "image_stamp_s": stamp, "vlm_hazard": hz, "seq": seq,
            "confirmed_frames": len(res) if clear else 0,
            # 허가에 쓰인 응답들의 영상 시각·seq·응답 때 영상 나이 (판단 노드 신선도는 최신 시각만 봄, 각 영상은 여기서)
            "image_stamps": [round(r[1], 3) for r in res], "seqs": [r[2] for r in res],
            "image_ages_at_response": [round(r[4], 3) for r in res]}, ensure_ascii=False)))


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
