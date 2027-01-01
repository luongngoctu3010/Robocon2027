from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("input_topic", default_value="/scan"),
        DeclareLaunchArgument("output_topic", default_value="/br/lidar/scan"),
        Node(package="br_lidar", executable="lidar_monitor", name="br_lidar",
             output="screen", parameters=[{
                 "input_topic": LaunchConfiguration("input_topic"),
                 "output_topic": LaunchConfiguration("output_topic"),
             }]),
    ])
