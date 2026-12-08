#!/usr/bin/env python3
"""
ROS 이미지 토픽을 mp4로 저장 (run_trial.py --record가 띄움). 받은 프레임을 그대로 이어 붙이므로
시뮬레이션이 느려도 영상은 프레임 순서대로 저장된다 (재생 속도 = fps 인자).

    /usr/bin/python3 image_recorder.py <topic> <out.mp4> [fps]
"""

import sys

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class ImageRecorder(Node):
    def __init__(self, topic, path, fps):
        super().__init__("image_recorder")
        self.path, self.fps, self.writer, self.n = path, fps, None, 0
        self.create_subscription(Image, topic, self.on_image, qos_profile_sensor_data)

    def on_image(self, msg):
        ch = 4 if msg.encoding.endswith("a8") else 3
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step // ch, ch)[:, :msg.width, :3]
        if msg.encoding.startswith("rgb"):
            img = img[..., ::-1]
        if self.writer is None:
            self.writer = cv2.VideoWriter(self.path, cv2.VideoWriter_fourcc(*"mp4v"), self.fps,
                                          (msg.width, msg.height))
        self.writer.write(np.ascontiguousarray(img))
        self.n += 1


def main():
    rclpy.init()
    node = ImageRecorder(sys.argv[1], sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 else 5.0)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    if node.writer is not None:
        node.writer.release()
    print(f"[image_recorder] {node.n} frames -> {node.path}", flush=True)
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
