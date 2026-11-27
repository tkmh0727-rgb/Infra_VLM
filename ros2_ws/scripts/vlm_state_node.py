#!/usr/bin/env python3
"""
VLM 장면 상태 채널 (U 셀, 2026-11-14). 교차로 카메라의 고해상도 저속 영상(/infra/camera/image_hd, 1080p)을 period_s마다 한 장씩
VLM에 보내 "횡단보도가 지금 로봇에게 열려 있는가"를 묻고, 결과를 거부권 메시지 형식으로 낸다.
  상태: open | closed | controlled_stop | controlled_go  (지시문은 scenarios/u_state_probe.py PROMPT_V1과 같은 것, 결과 전에 고정)
  closed / controlled_stop -> vlm_hazard "HAZARD" (crossing_manager가 veto_topic으로 받아 WAIT만 추가), 그 외 "CLEAR"
설계 의도: 차량처럼 빠르게 변하는 기하는 검출기+SPaT가 맡고, 천천히 변하는 장면의 뜻(표지·통제)은 이 느린 채널이 맡는다.
그래서 신선도 한도(crossing_manager veto_max_image_age_s)를 10 s 이상으로 두어 VLM 지연 1~3 s가 판단을 막지 않게 한다.
메시지: {"vlm_hazard", "state", "reason", "evidence", "text_read", "confidence", "image_stamp_s", "request_s", "response_s",
         "latency_s", "seq"}. 요청·응답은 log_dir/requests.jsonl, 영상은 log_dir/frames/<seq>.jpg.
실제 로봇에서도 같은 입력(교차로 카메라 고해상도 프레임)으로 동작한다.
    ros2 run ... vlm_state_node.py --ros-args -p server_url:=http://<VLM>:8080/v1/chat/completions -p model:=qwen3vl8b \\
        -p image_topic:=/infra/camera/image_hd -p period_s:=3.0 -p log_dir:=<dir>
"""
import base64
import json
import os
import sys
import threading
import time
import urllib.request

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "scenarios"))
from u_state_probe import PROMPTS, STATE_TO_DECISION, ACTION_TO_DECISION   # noqa: E402  (지시문은 탐침과 한 곳에서 관리)

HAZARD_STATES = {"closed", "controlled_stop"}
# M5 v2 (2026-11-15): 열린 지시문(open_v*)은 상태 대신 행동(action)을 답한다. do_not_cross만 HAZARD, proceed/caution은 CLEAR,
# cannot_tell·파싱 실패는 UNKNOWN (거부권 없음: 표지 없는 셀에서 멈추지 않도록 열림 기본).
HAZARD_ACTIONS = {"do_not_cross"}


class VlmStateNode(Node):
    def __init__(self):
        super().__init__("vlm_state")
        p = self.declare_parameter
        p("image_topic", "/infra/camera/image_hd")
        p("hazard_topic", "/infra/vlm/state")
        p("server_url", "http://127.0.0.1:8080/v1/chat/completions")
        p("model", "qwen3vl8b")
        p("period_s", 3.0)                 # 요청 간격 (응답이 더 오래 걸리면 응답 직후 다음 요청)
        p("jpeg_quality", 90)
        p("max_tokens", 300)
        p("timeout_s", 60.0)
        p("log_dir", "")
        p("prompt_version", "v1")
        p("roi", "")                       # "x0,y0,x1,y1" 픽셀: 횡단보도 입구 ROI만 원해상도로 보냄 (빈 값 = 전체 프레임)
        p("upscale", 1)                    # ROI를 n배 확대해 보냄 (M5 v2: 2, dev 탐침 38/40 -> 40/40)
        p("clear_confirm", 1)              # HAZARD를 풀려면 비차단 응답이 이만큼 연속 (M5 v2: 3; U1b rep7의 오독 2장 해제 방지)
        g = lambda n: self.get_parameter(n).value
        self.latest = None                 # (bgr, stamp_s)
        self.lock = threading.Lock()
        self.seq = 0
        self.blocked = False               # 마지막으로 낸 거부권이 HAZARD였는지 (해제 이력용)
        self.clear_streak = 0
        self.log_dir = g("log_dir")
        if self.log_dir:
            os.makedirs(os.path.join(self.log_dir, "frames"), exist_ok=True)
            self.log_f = open(os.path.join(self.log_dir, "requests.jsonl"), "a", encoding="utf-8")
        else:
            self.log_f = None
        self.create_subscription(Image, g("image_topic"), self.on_image, qos_profile_sensor_data)
        self.pub = self.create_publisher(String, g("hazard_topic"), 10)
        self.worker = threading.Thread(target=self.loop, daemon=True)
        self.worker.start()
        self.get_logger().info(f"VLM 상태 채널: {g('image_topic')} -> {g('hazard_topic')}, {g('model')} @ {g('server_url')}, "
                               f"주기 {g('period_s')} s, 지시문 {g('prompt_version')}")

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_image(self, msg):
        if msg.encoding in ("rgb8", "bgr8"):
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            bgr = arr[:, :, ::-1] if msg.encoding == "rgb8" else arr
        elif msg.encoding == "rgba8":
            bgr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 4)[:, :, 2::-1]
        else:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        with self.lock:
            self.latest = (np.ascontiguousarray(bgr), stamp)

    def ask(self, bgr):
        g = lambda n: self.get_parameter(n).value
        roi = [int(v) for v in str(g("roi")).split(",") if v.strip()]
        if len(roi) == 4:
            bgr = bgr[roi[1]:roi[3], roi[0]:roi[2]]
        up = int(g("upscale"))
        if up > 1:
            bgr = cv2.resize(bgr, (bgr.shape[1] * up, bgr.shape[0] * up), interpolation=cv2.INTER_LANCZOS4)
        ok, buf = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, int(g("jpeg_quality"))])
        b64 = base64.b64encode(buf.tobytes()).decode()
        body = {"model": g("model"), "temperature": 0.0, "max_tokens": int(g("max_tokens")),
                "messages": [{"role": "user", "content": [
                    {"type": "text", "text": PROMPTS[str(g("prompt_version"))]},
                    {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64}"}}]}]}
        req = urllib.request.Request(g("server_url"), data=json.dumps(body).encode(),
                                     headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=float(g("timeout_s"))) as r:
            resp = json.load(r)
        txt = resp["choices"][0]["message"]["content"].strip()
        raw = txt
        if txt.startswith("```"):
            txt = txt.strip("`")
            txt = txt[txt.find("{"):txt.rfind("}") + 1]
        try:
            return json.loads(txt), raw, buf.tobytes()
        except json.JSONDecodeError:
            return {"parse_error": txt[:300]}, raw, buf.tobytes()

    def loop(self):
        period = float(self.get_parameter("period_s").value)
        while rclpy.ok():
            with self.lock:
                cur = self.latest
            if cur is None:
                time.sleep(0.2)
                continue
            bgr, stamp = cur
            t_req = self.now_s()
            w0 = time.time()
            try:
                res, raw, jpg = self.ask(bgr)
                err = None
            except Exception as e:                      # noqa: BLE001 (서버 오류는 보고만 하고 계속)
                res, raw, jpg, err = {"error": str(e)[:200]}, "", None, str(e)[:200]
            t_resp = self.now_s()
            pv = str(self.get_parameter("prompt_version").value)
            if pv.startswith("open"):
                state = res.get("action") if isinstance(res, dict) else None
                raw_hz = "HAZARD" if state in HAZARD_ACTIONS else ("CLEAR" if state in ACTION_TO_DECISION else "UNKNOWN")
                decision = ACTION_TO_DECISION.get(state)
                evidence = res.get("description", res.get("parse_error", err or ""))
                if res.get("reason"):
                    evidence = f"{evidence} / {res['reason']}"
            else:
                state = res.get("state") if isinstance(res, dict) else None
                raw_hz = "HAZARD" if state in HAZARD_STATES else ("CLEAR" if state in STATE_TO_DECISION else "UNKNOWN")
                decision = STATE_TO_DECISION.get(state)
                evidence = res.get("evidence", res.get("parse_error", err or ""))
            # 해제 이력 (clear_confirm): HAZARD를 낸 뒤에는 비차단 응답이 연속 clear_confirm회여야 CLEAR로 돌아감
            need = int(self.get_parameter("clear_confirm").value)
            hz = raw_hz
            if raw_hz == "HAZARD":
                self.blocked, self.clear_streak = True, 0
            elif self.blocked:
                self.clear_streak += 1
                if self.clear_streak >= need:
                    self.blocked = False
                else:
                    hz = "HAZARD"
            out = {"vlm_hazard": hz, "raw_hazard": raw_hz, "state": state, "decision": decision,
                   "crosswalk_available": hz != "HAZARD",
                   "reason": (f"장면 상태 {state}: {str(evidence)[:120]}" if hz == raw_hz
                              else f"해제 확인 중 {self.clear_streak}/{need} (마지막 {state}): {str(evidence)[:90]}"),
                   "evidence": evidence, "text_read": res.get("text_read"),
                   "confidence": res.get("confidence"), "image_stamp_s": stamp, "request_s": t_req,
                   "response_s": t_resp, "latency_s": round(time.time() - w0, 3), "seq": self.seq,
                   "prompt": pv}
            self.pub.publish(String(data=json.dumps(out, ensure_ascii=False)))
            self.get_logger().info(f"[{self.seq}] {hz} state={state} 영상 나이 {t_resp - stamp:.1f}s 지연 {out['latency_s']}s "
                                   f"{str(out['text_read'])[:30]!r}")
            if self.log_f:
                if jpg is not None:
                    with open(os.path.join(self.log_dir, "frames", f"{self.seq:05d}.jpg"), "wb") as f:
                        f.write(jpg)
                self.log_f.write(json.dumps({**out, "response_raw": raw}, ensure_ascii=False) + "\n")
                self.log_f.flush()
            self.seq += 1
            rest = period - (time.time() - w0)
            if rest > 0:
                time.sleep(rest)


def main():
    rclpy.init()
    node = VlmStateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
