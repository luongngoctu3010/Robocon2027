"""Validate and forward LaserScan without altering sensor values."""
import math
import time

import rclpy
from br_interfaces.msg import LidarHealth
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from .scan_validation import validate_scan


class BrLidarNode(Node):
    def __init__(self):
        super().__init__("br_lidar")
        self.declare_parameter("input_topic", "/scan")
        self.declare_parameter("output_topic", "/br/lidar/scan")
        self.declare_parameter("health_topic", "/br/lidar/health")
        self.declare_parameter("min_valid_fraction", 0.2)
        self.declare_parameter("stale_after_sec", 0.5)
        self.min_fraction = float(self.get_parameter("min_valid_fraction").value)
        self.stale_after = float(self.get_parameter("stale_after_sec").value)
        if not 0.0 < self.min_fraction <= 1.0 or self.stale_after <= 0.0:
            raise ValueError("min_valid_fraction must be (0,1] and stale_after_sec must be >0")
        self.started_at = time.monotonic()
        self.last_receive = None
        self.last_rate = 0.0
        self.stale_sent = False
        self.scan_pub = self.create_publisher(
            LaserScan, str(self.get_parameter("output_topic").value), qos_profile_sensor_data)
        self.health_pub = self.create_publisher(
            LidarHealth, str(self.get_parameter("health_topic").value), 10)
        self.scan_sub = self.create_subscription(
            LaserScan, str(self.get_parameter("input_topic").value), self.on_scan,
            qos_profile_sensor_data)
        self.timer = self.create_timer(min(0.25, self.stale_after / 2.0), self.check_stale)

    def on_scan(self, scan):
        now = time.monotonic()
        if self.last_receive is not None and now > self.last_receive:
            self.last_rate = 1.0 / (now - self.last_receive)
        self.last_receive = now
        self.stale_sent = False
        result = validate_scan(scan, self.min_fraction)
        health = LidarHealth()
        health.header = scan.header
        health.scan_valid = result["valid"]
        health.sample_count = result["sample_count"]
        health.scan_rate_hz = self.last_rate
        health.valid_fraction = result["valid_fraction"]
        health.angle_metadata_valid = result["angle_metadata_valid"]
        health.range_metadata_valid = result["range_metadata_valid"]
        health.status = result["status"]
        self.health_pub.publish(health)
        if result["valid"]:
            self.scan_pub.publish(scan)

    def check_stale(self):
        if self.stale_sent:
            return
        reference = self.last_receive if self.last_receive is not None else self.started_at
        age = time.monotonic() - reference
        if age <= self.stale_after:
            return
        health = LidarHealth()
        health.header.stamp = self.get_clock().now().to_msg()
        health.scan_valid = False
        health.scan_rate_hz = 0.0
        health.status = "STALE_SCAN"
        self.health_pub.publish(health)
        self.stale_sent = True
        self.get_logger().error("LiDAR scan stale (%.3f s); valid scans suppressed" % age)


def main(args=None):
    rclpy.init(args=args)
    node = BrLidarNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
