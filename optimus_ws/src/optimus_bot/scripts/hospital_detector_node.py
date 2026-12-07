#!/usr/bin/env python3
# Copyright 2026 dk
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Hospital equipment detection (YOLOv8) on the robot camera.

    /camera/image_raw  ->  /camera/hospital_debug       (annotated image)
                       ->  /camera/hospital_detections  (std_msgs/String, JSON)

The model only runs while one of the outputs has a subscriber. It needs
ultralytics, so camera.launch.py runs this node with the Python of the
training project's venv (config/camera.yaml, hospital_detector).
"""

from collections import Counter
import json
import time

from camera_stream_node import image_to_bgr
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String


class HospitalDetector(Node):

    def __init__(self):
        super().__init__('hospital_detector')
        weights = str(self.declare_parameter('weights', '').value)
        self.confidence = float(self.declare_parameter('confidence', 0.35).value)
        self.imgsz = int(self.declare_parameter('imgsz', 640).value)
        rate = float(self.declare_parameter('max_rate_hz', 5.0).value)
        self.period = 1.0 / max(0.1, rate)
        self.rotate_180 = bool(self.declare_parameter('rotate_180', False).value)
        self.last_run = 0.0

        from ultralytics import YOLO  # slow import; only needed by the node
        self.model = YOLO(weights, task='detect')

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.image_pub = self.create_publisher(Image, 'camera/hospital_debug', qos)
        self.list_pub = self.create_publisher(String, 'camera/hospital_detections', qos)
        self.create_subscription(Image, 'camera/image_raw', self._on_image, qos)
        self.get_logger().info(
            f'Loaded {weights}; classes: {", ".join(self.model.names.values())}')

    def _on_image(self, msg):
        if not (self.image_pub.get_subscription_count()
                or self.list_pub.get_subscription_count()):
            return
        now = time.monotonic()
        if now - self.last_run < self.period:
            return
        self.last_run = now

        try:
            frame = image_to_bgr(msg)
        except ValueError as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=30.0)
            return
        if self.rotate_180:
            frame = cv2.rotate(frame, cv2.ROTATE_180)
        result = self.model.predict(
            frame, conf=self.confidence, imgsz=self.imgsz, verbose=False)[0]

        detections = [
            {'label': self.model.names[int(cls)], 'confidence': round(float(conf), 3),
             'box': [round(float(v)) for v in box]}
            for box, conf, cls in zip(result.boxes.xyxy.tolist(),
                                      result.boxes.conf.tolist(),
                                      result.boxes.cls.tolist())
        ]
        self.list_pub.publish(String(data=json.dumps({
            'counts': Counter(d['label'] for d in detections),
            'detections': detections,
        })))

        annotated = result.plot()
        out = Image()
        out.header = msg.header
        out.height, out.width = annotated.shape[:2]
        out.encoding = 'bgr8'
        out.step = out.width * 3
        out.data = annotated.tobytes()
        self.image_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = HospitalDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
