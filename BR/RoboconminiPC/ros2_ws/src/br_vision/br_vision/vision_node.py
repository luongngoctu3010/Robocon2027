"""Synchronized ROS 2 RGB-D frontend to the existing BR block detector."""
import importlib
import json
import os
import sys

import cv2
import message_filters
import numpy as np
import rclpy
from cv_bridge import CvBridge
from br_interfaces.msg import BlockDetection, BlockDetectionArray
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .records import detection_to_message, detections_record, missing_required_classes


class BrVisionNode(Node):
    def __init__(self):
        super().__init__("br_vision")
        self.declare_parameter("color_topic", "/camera/color/image_raw")
        self.declare_parameter("depth_topic", "/camera/depth/image_raw")
        self.declare_parameter("detector_module_path", os.environ.get("BR_VISION_DIR", ""))
        self.declare_parameter("detector_config", os.environ.get("BR_VISION_CONFIG", ""))
        self.declare_parameter("sync_slop_sec", 0.08)
        self.declare_parameter("depth_scale_16u_to_m", 0.001)
        module_path = str(self.get_parameter("detector_module_path").value)
        config_path = str(self.get_parameter("detector_config").value)
        if not module_path or not config_path:
            raise RuntimeError(
                "BR vision paths are unset; start with python3 Robocon.py or set "
                "BR_VISION_DIR and BR_VISION_CONFIG before ROS bringup")
        if module_path not in sys.path:
            sys.path.insert(0, module_path)
        detector_module = importlib.import_module("block_detector")
        self.detector = detector_module.BlockDetector(config_path)
        self.geometry_calibrated = self.detector.geometry_calibrated
        self.missing_classes = missing_required_classes(
            self.detector.cfg.get("required_classes", []), self.detector.names)
        if self.missing_classes:
            message = "YOLO checkpoint is missing required block classes: %s" % ", ".join(self.missing_classes)
            self.get_logger().fatal(message)
            raise RuntimeError(message)
        self.bridge = CvBridge()
        self.publisher = self.create_publisher(BlockDetectionArray, "/br/vision/detections", 10)
        self.json_publisher = self.create_publisher(String, "/br/vision/detections_json", 10)
        color = message_filters.Subscriber(self, Image, str(self.get_parameter("color_topic").value))
        depth = message_filters.Subscriber(self, Image, str(self.get_parameter("depth_topic").value))
        slop = float(self.get_parameter("sync_slop_sec").value)
        self.sync = message_filters.ApproximateTimeSynchronizer([color, depth], 10, slop)
        self.sync.registerCallback(self.on_images)
        if self.geometry_calibrated:
            self.get_logger().warning("Publishing metric pose: config marks RGB-D geometry calibrated")
        else:
            self.get_logger().warning(
                "RGB-D geometry is uncalibrated; publishing class/2D boxes only, metric pose is invalid")
        self.get_logger().info("RGB-D detector ready; publishing /br/vision/detections")

    def on_images(self, color_msg, depth_msg):
        try:
            color = self.bridge.imgmsg_to_cv2(color_msg, desired_encoding="bgr8")
            depth_raw = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough")
            if depth_raw.ndim != 2:
                raise ValueError("depth image must be single-channel")
            if depth_raw.dtype == np.uint16:
                scale = float(self.get_parameter("depth_scale_16u_to_m").value)
                depth_m = depth_raw.astype(np.float32) * scale
            elif depth_raw.dtype in (np.float32, np.float64):
                depth_m = depth_raw.astype(np.float32, copy=False)
            else:
                raise ValueError("unsupported depth encoding: %s" % depth_msg.encoding)
            if depth_m.shape != color.shape[:2]:
                depth_m = cv2.resize(depth_m, (color.shape[1], color.shape[0]), interpolation=cv2.INTER_NEAREST)
            detections = self.detector.detect(color, depth_m)
            stamp = color_msg.header.stamp
            record = detections_record(detections, stamp.sec, stamp.nanosec,
                                       color_msg.header.frame_id, self.geometry_calibrated)
            typed = BlockDetectionArray()
            typed.header = color_msg.header
            typed.geometry_calibrated = self.geometry_calibrated
            typed.detections = [detection_to_message(item) for item in record["detections"]]
            self.publisher.publish(typed)
            message = String()
            message.data = json.dumps(record, separators=(",", ":"), allow_nan=False)
            self.json_publisher.publish(message)
        except Exception as exc:
            self.get_logger().error("RGB-D frame rejected: %s" % exc)


def main(args=None):
    rclpy.init(args=args)
    node = BrVisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
