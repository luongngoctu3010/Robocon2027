#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from rclpy.action import ActionClient

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose


class NavigationGoal(Node):

    def __init__(self):

        super().__init__('navigation_goal')

        # Tao Action Client ket noi voi Nav2
        self.nav_client = ActionClient(
            self,
            NavigateToPose,
            'navigate_to_pose'
        )

        self.get_logger().info(
            'Chuong trinh nhap toa do Navigation da khoi dong'
        )

    def send_goal(self, x, y, yaw):

        # Cho Nav2 san sang
        self.get_logger().info(
            'Dang cho Nav2 san sang...'
        )

        if not self.nav_client.wait_for_server(timeout_sec=10.0):

            self.get_logger().error(
                'Khong tim thay NavigateToPose Action Server!'
            )

            return

        # Tao muc tieu Navigation
        goal = NavigateToPose.Goal()

        # Thiet lap PoseStamped
        goal.pose = PoseStamped()

        goal.pose.header.frame_id = 'map'

        goal.pose.header.stamp = self.get_clock().now().to_msg()

        # Toa do dich
        goal.pose.pose.position.x = float(x)

        goal.pose.pose.position.y = float(y)

        goal.pose.pose.position.z = 0.0

        # Chuyen yaw tu do sang radian
        yaw_rad = math.radians(yaw)

        # Quaternion tu yaw
        goal.pose.pose.orientation.x = 0.0

        goal.pose.pose.orientation.y = 0.0

        goal.pose.pose.orientation.z = math.sin(yaw_rad / 2.0)

        goal.pose.pose.orientation.w = math.cos(yaw_rad / 2.0)

        # Gui muc tieu den Nav2
        self.get_logger().info(
            f'Gui muc tieu: x={x}, y={y}, yaw={yaw}'
        )

        future = self.nav_client.send_goal_async(goal)

        rclpy.spin_until_future_complete(
            self,
            future
        )

        goal_handle = future.result()

        if goal_handle is None or not goal_handle.accepted:

            self.get_logger().error(
                'Nav2 tu choi muc tieu!'
            )

            return

        self.get_logger().info(
            'Nav2 da chap nhan muc tieu!'
        )

        # Cho robot di den dich
        result_future = goal_handle.get_result_async()

        rclpy.spin_until_future_complete(
            self,
            result_future
        )

        result = result_future.result()

        if result is None:

            self.get_logger().error(
                'Khong nhan duoc ket qua Navigation!'
            )

            return

        if result.status == 4:

            self.get_logger().info(
                'ROBOT DA DEN DICH!'
            )

        else:

            self.get_logger().warn(
                f'Navigation ket thuc voi status={result.status}'
            )


def main():

    rclpy.init()

    node = NavigationGoal()

    try:

        while rclpy.ok():

            print('\n========== ROBOT BR NAVIGATION ==========')

            print('Nhap toa do dich:')

            x = float(input('Nhap x (m): '))

            y = float(input('Nhap y (m): '))

            yaw = float(input('Nhap yaw (do): '))

            node.send_goal(x, y, yaw)

            choice = input(
                '\nBan co muon nhap diem dich moi? (y/n): '
            )

            if choice.lower() != 'y':

                break

    except KeyboardInterrupt:

        print('\nDung chuong trinh!')

    except ValueError:

        print('\nLoi: Vui long nhap toa do dang so!')

    finally:

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':

    main()
