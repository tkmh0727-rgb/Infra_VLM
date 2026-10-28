#!/usr/bin/env python3
"""
Delivery Robot 전방 카메라(ZED2i left)로 보행자 신호 상태를 인식하는 노드.

- 입력:  /zed2i/zed_node/rgb/color/rect/image (sensor_msgs/Image, rgb8)
- 출력:  /crossing_signal/state       (std_msgs/String: RED | GREEN | UNKNOWN, 디바운스 후)
         /crossing_signal/raw         (std_msgs/String: 프레임 단위 판정 + 픽셀 수, 디버그용)
         /crossing_signal/debug_image (sensor_msgs/Image: 탐색창/검출 박스 표시)

탐색창: roi_mode=projected(기본)이면 TF(map->base_footprint)로 로봇 위치를 받아 신호등
헤드 박스(signal_center/signal_half_size, map 좌표)의 8개 꼭짓점을 카메라 영상에 투영하고,
그 외접 사각형을 roi_scale배 + roi_margin_px만큼 키워 탐색창으로 쓴다. 그래서 로봇이
움직여도 탐색창이 신호등을 따라간다. 신호등이 화면 밖/카메라 뒤면 OUT_OF_VIEW로 보고
UNKNOWN으로 판정한다. TF나 camera_info가 없으면 고정 search_roi로 대체한다.

방법: 탐색창 안에서 HSV로 '켜진' 빨강/초록 픽셀을 뽑고, 보행자 신호의
사람 모양 크기의 블롭 중 가장 큰 것을 색별로 비교한다. 꺼진 초록 패널은 어두운 초록이
남아 있어서 V(밝기) 임계값으로 켜짐/꺼짐을 구분하고, 꺼진 빨강 패널 텍스처에도 밝은
빨간 조각(~40px)이 남으므로 이긴 색이 진 색보다 dominance_ratio배 이상 클 때만 판정한다.
(2026-10-15 실측, 1280x720: 켜진 빨강 ~170px, 켜진 초록 ~90px, 꺼진 빨강 잔광 ~38px)
기본 search_roi는 동쪽 대기 지점(7.07, 6.07, yaw 180)에서 본 Pedestrian_South 기준이다.
기본 signal_center는 Isaac world (-3.44, 4.157) 헤드 중심을 map으로 옮긴 값이다
(로봇 시작 world (5.996, 6.065, yaw 180) = map (0.73, 0, -0.02)).

실행 (ROS_DOMAIN_ID=42):
    /usr/bin/python3 ped_signal_detector.py
    /usr/bin/python3 ped_signal_detector.py --ros-args -p search_roi:="[440,180,640,340]"
"""

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


def quat_to_rot(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class PedSignalDetector(Node):
    def __init__(self):
        super().__init__("ped_signal_detector")
        self.declare_parameter("image_topic", "/zed2i/zed_node/rgb/color/rect/image")
        self.declare_parameter("search_roi", [440, 180, 640, 340])  # x0, y0, x1, y1
        self.declare_parameter("roi_mode", "projected")  # projected | fixed
        self.declare_parameter("camera_info_topic", "/zed2i/zed_node/rgb/color/rect/camera_info")
        self.declare_parameter("signal_frame", "map")
        self.declare_parameter("signal_center", [10.17, 1.91, 1.96])
        self.declare_parameter("signal_half_size", [0.12, 0.24, 0.49])
        self.declare_parameter("base_frame", "base_footprint")
        # 왼쪽 카메라 광학중심의 base_footprint 기준 위치 (USD 실측). 광축은 base +x와 평행.
        self.declare_parameter("camera_offset", [0.607, 0.06, 0.505])
        self.declare_parameter("roi_scale", 1.6)
        self.declare_parameter("roi_margin_px", 20)
        # 의미 지도(configs/dero_intersection_map.yaml)를 주면 신호등 위치/크기를 거기서 읽는다
        self.declare_parameter("intersection_map", "")
        self.declare_parameter("crosswalk_id", "CW_N")
        self.load_intersection_map()
        self.declare_parameter("min_saturation", 90)
        self.declare_parameter("min_value", 160)       # 꺼진 초록 패널(V<100) 제외용
        self.declare_parameter("min_blob_area", 25)    # px
        self.declare_parameter("min_aspect", 0.8)      # 블롭 높이/너비; 걷는 초록 사람은 ~1.0
        self.declare_parameter("dominance_ratio", 1.5)
        self.declare_parameter("debounce_frames", 3)   # 같은 판정이 연속 N프레임이면 확정
        self.declare_parameter("publish_debug_image", True)

        topic = self.get_parameter("image_topic").value
        self.sub = self.create_subscription(Image, topic, self.on_image, qos_profile_sensor_data)
        self.pub_state = self.create_publisher(String, "/crossing_signal/state", 10)
        self.pub_raw = self.create_publisher(String, "/crossing_signal/raw", 10)
        self.pub_dbg = self.create_publisher(Image, "/crossing_signal/debug_image", 1)
        self.create_subscription(CameraInfo, self.get_parameter("camera_info_topic").value,
                                 self.on_camera_info, qos_profile_sensor_data)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.K = None

        self.state = "UNKNOWN"
        self.candidate = None
        self.candidate_count = 0
        self.get_logger().info(f"subscribing {topic}")

    def load_intersection_map(self):
        path = self.get_parameter("intersection_map").value
        if not path:
            return
        import os
        import yaml
        from rclpy.parameter import Parameter
        with open(os.path.expanduser(path), encoding="utf-8") as f:
            m = yaml.safe_load(f)
        head = m["signal_heads"][m["crosswalks"][self.get_parameter("crosswalk_id").value]["signal"]]
        self.set_parameters([
            Parameter("signal_frame", value=m.get("frame", "map")),
            Parameter("signal_center", value=[float(v) for v in head["center"]]),
            Parameter("signal_half_size", value=[float(v) for v in head["half_size"]]),
        ])
        self.get_logger().info(f"의미 지도 {path}: 신호등 {head['center']}")

    def on_camera_info(self, msg):
        self.K = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def projected_roi(self, width, height):
        """신호등 헤드 박스를 영상에 투영한 탐색창. 투영 불가면 None, 화면 밖이면 'out'."""
        if self.K is None:
            return None
        try:
            tf = self.tf_buffer.lookup_transform(
                self.get_parameter("base_frame").value,
                self.get_parameter("signal_frame").value, Time())
        except Exception:
            return None
        R = quat_to_rot(tf.transform.rotation)
        t = np.array([tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z])
        c = np.array(self.get_parameter("signal_center").value)
        h = np.array(self.get_parameter("signal_half_size").value)
        corners = np.array([c + h * np.array([sx, sy, sz])
                            for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
        p = corners @ R.T + t - np.array(self.get_parameter("camera_offset").value)  # base, 카메라 원점
        depth = p[:, 0]  # base +x = 광축
        if np.any(depth < 0.3):
            return "out"
        fx, fy, cx, cy = self.K
        u = cx - fx * p[:, 1] / depth
        v = cy - fy * p[:, 2] / depth
        uc, vc = (u.min() + u.max()) / 2, (v.min() + v.max()) / 2
        scale = self.get_parameter("roi_scale").value
        margin = self.get_parameter("roi_margin_px").value
        hw = (u.max() - u.min()) / 2 * scale + margin
        hh = (v.max() - v.min()) / 2 * scale + margin
        x0, x1 = int(max(0, uc - hw)), int(min(width, uc + hw))
        y0, y1 = int(max(0, vc - hh)), int(min(height, vc + hh))
        if x1 - x0 < 4 or y1 - y0 < 4:
            return "out"
        return (x0, y0, x1, y1)

    def find_blob(self, mask):
        """세로로 긴 가장 큰 블롭의 (area, x, y, w, h). 없으면 None."""
        n, _, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
        min_area = self.get_parameter("min_blob_area").value
        min_aspect = self.get_parameter("min_aspect").value
        best = None
        for i in range(1, n):
            x, y, w, h, area = stats[i]
            if area < min_area or h < min_aspect * w:
                continue
            if best is None or area > best[0]:
                best = (int(area), int(x), int(y), int(w), int(h))
        return best

    def classify(self, rgb, box):
        x0, y0, x1, y1 = box
        roi = rgb[y0:y1, x0:x1]
        hsv = cv2.cvtColor(roi, cv2.COLOR_RGB2HSV)
        hch, sch, vch = hsv[..., 0], hsv[..., 1], hsv[..., 2]
        lit = (sch >= self.get_parameter("min_saturation").value) & \
              (vch >= self.get_parameter("min_value").value)
        red = lit & ((hch <= 10) | (hch >= 170))
        green = lit & (hch >= 40) & (hch <= 95)

        red_blob = self.find_blob(red)
        green_blob = self.find_blob(green)
        red_area = red_blob[0] if red_blob else 0
        green_area = green_blob[0] if green_blob else 0

        ratio = self.get_parameter("dominance_ratio").value
        if red_area == 0 and green_area == 0:
            label, blob, color = "UNKNOWN", None, None
        elif red_area >= ratio * green_area:
            label, blob, color = "RED", red_blob, (255, 0, 0)
        elif green_area >= ratio * red_area:
            label, blob, color = "GREEN", green_blob, (0, 255, 0)
        else:
            label, blob, color = "UNKNOWN", None, None
        return label, red_area, green_area, blob, color, (x0, y0, x1, y1)

    def debounce(self, label):
        if label == self.candidate:
            self.candidate_count += 1
        else:
            self.candidate, self.candidate_count = label, 1
        if self.candidate != self.state and \
                self.candidate_count >= self.get_parameter("debounce_frames").value:
            self.get_logger().info(f"signal {self.state} -> {self.candidate}")
            self.state = self.candidate

    def on_image(self, msg):
        if msg.encoding not in ("rgb8", "rgba8", "bgr8", "bgra8"):
            self.get_logger().warn(f"unsupported encoding {msg.encoding}", once=True)
            return
        ch = 4 if msg.encoding.endswith("a8") else 3
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step // ch, ch)[:, :msg.width, :3]
        if msg.encoding.startswith("bgr"):
            img = img[..., ::-1]
        img = np.ascontiguousarray(img)

        roi_src = "fixed"
        box = tuple(self.get_parameter("search_roi").value)
        if self.get_parameter("roi_mode").value == "projected":
            proj = self.projected_roi(img.shape[1], img.shape[0])
            if proj == "out":
                roi_src, box = "out_of_view", None
            elif proj is not None:
                roi_src, box = "projected", proj
            else:
                roi_src = "fixed(no_tf)"

        if box is None:
            label, red_area, green_area, blob, color = "UNKNOWN", 0, 0, None, None
            x0 = y0 = x1 = y1 = None
        else:
            label, red_area, green_area, blob, color, (x0, y0, x1, y1) = self.classify(img, box)
        self.debounce(label)

        self.pub_state.publish(String(data=self.state))
        self.pub_raw.publish(String(
            data=f"{label} red_px={red_area} green_px={green_area} roi={roi_src}"))

        if self.get_parameter("publish_debug_image").value and self.pub_dbg.get_subscription_count() > 0:
            dbg = img.copy()
            if x0 is not None:
                cv2.rectangle(dbg, (x0, y0), (x1, y1), (0, 255, 255), 1)
            if blob is not None:
                _, bx, by, bw, bh = blob
                cv2.rectangle(dbg, (x0 + bx - 2, y0 + by - 2), (x0 + bx + bw + 2, y0 + by + bh + 2), color, 2)
            cv2.putText(dbg, f"{self.state} ({label}) roi={roi_src}", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 0), 2)
            out = Image()
            out.header = msg.header
            out.height, out.width = dbg.shape[:2]
            out.encoding = "rgb8"
            out.step = out.width * 3
            out.data = dbg.tobytes()
            self.pub_dbg.publish(out)


def main():
    rclpy.init()
    node = PedSignalDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
