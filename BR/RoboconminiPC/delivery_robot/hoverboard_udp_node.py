#!/usr/bin/env python3

import socket
import struct

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


# ==========================================
# CONFIGURATION
# ==========================================

STM32_IP = "192.168.10.1"
UDP_PORT = 5005

START_FRAME = 0xABCD

# Gioi han UDP cua firmware STM32
MAX_LINEAR_MM_S = 600
MAX_ANGULAR_MRAD_S = 1500

# Gioi han van toc ROS2
MAX_LINEAR = 0.6
MAX_ANGULAR = 1.5

# Doi dau neu chieu chay thuc te bi nguoc
SPEED_SIGN = 1
STEER_SIGN = 1


# ==========================================
# UTILITY
# ==========================================

def clamp(value, minimum, maximum):
    return max(minimum, min(maximum, value))


def create_hoverboard_packet(angular_mrad_s, linear_mm_s):

    angular_mrad_s = int(clamp(
        angular_mrad_s,
        -MAX_ANGULAR_MRAD_S,
        MAX_ANGULAR_MRAD_S
    ))

    linear_mm_s = int(clamp(
        linear_mm_s,
        -MAX_LINEAR_MM_S,
        MAX_LINEAR_MM_S
    ))

    checksum = (START_FRAME + angular_mrad_s + linear_mm_s) & 0xFFFF

    return struct.pack(
        "<HhhH",
        START_FRAME,
        angular_mrad_s,
        linear_mm_s,
        checksum
    )


# ==========================================
# ROS2 NODE
# ==========================================

class HoverboardUDPNode(Node):

    def __init__(self):

        super().__init__("hoverboard_udp_node")

        self.sock = socket.socket(
            socket.AF_INET,
            socket.SOCK_DGRAM
        )

        self.destination = (
            STM32_IP,
            UDP_PORT
        )

        self.speed_command = 0
        self.steer_command = 0

        self.last_cmd_time = self.get_clock().now()

        self.subscription = self.create_subscription(
            Twist,
            "/cmd_vel",
            self.cmd_vel_callback,
            10
        )

        # Gui lenh 50 Hz
        self.timer = self.create_timer(
            0.02,
            self.send_udp
        )

        self.get_logger().info(
            "===================================="
        )
        self.get_logger().info(
            "STM32F767 UDP MOTION CONTROLLER"
        )
        self.get_logger().info(
            f"STM32 IP: {STM32_IP}"
        )
        self.get_logger().info(
            f"UDP PORT: {UDP_PORT}"
        )
        self.get_logger().info(
            "USART1 -> FRONT HOVERBOARD"
        )
        self.get_logger().info(
            "===================================="
        )

    # ======================================
    # RECEIVE CMD_VEL
    # ======================================

    def cmd_vel_callback(self, msg):

        linear = float(msg.linear.x)
        angular = float(msg.angular.z)

        linear = clamp(
            linear,
            -MAX_LINEAR,
            MAX_LINEAR
        )

        angular = clamp(
            angular,
            -MAX_ANGULAR,
            MAX_ANGULAR
        )

        self.speed_command = int(
            SPEED_SIGN * linear * 1000.0
        )

        self.steer_command = int(
            STEER_SIGN * angular * 1000.0
        )

        self.last_cmd_time = self.get_clock().now()

    # ======================================
    # SEND UDP
    # ======================================

    def send_udp(self):

        elapsed = (
            self.get_clock().now()
            - self.last_cmd_time
        ).nanoseconds / 1e9

        # Khong co cmd_vel trong 300 ms -> STOP
        if elapsed > 0.3:

            speed = 0
            steer = 0

        else:

            speed = self.speed_command
            steer = self.steer_command

        packet = create_hoverboard_packet(
            steer,
            speed
        )

        try:

            self.sock.sendto(
                packet,
                self.destination
            )

        except OSError as error:

            self.get_logger().error(
                f"UDP ERROR: {error}"
            )

    # ======================================
    # SHUTDOWN
    # ======================================

    def destroy_node(self):

        stop_packet = create_hoverboard_packet(
            0,
            0
        )

        try:

            for _ in range(5):

                self.sock.sendto(
                    stop_packet,
                    self.destination
                )

        except OSError:
            pass

        self.sock.close()

        super().destroy_node()


# ==========================================
# MAIN
# ==========================================

def main(args=None):

    rclpy.init(args=args)

    node = HoverboardUDPNode()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
