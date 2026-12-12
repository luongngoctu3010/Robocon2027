"""Start BR core nodes; hardware-dependent sources are opt-in arguments."""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument("enable_udp_bridge", default_value="true",
                              description="Start safe-by-default STM32 bridge (sends STOP unless /br/enable is true)"),
        DeclareLaunchArgument("enable_task_manager", default_value="true"),
        DeclareLaunchArgument("enable_camera", default_value="false",
                              description="Start Astra RGB-D source; requires working V4L2 color device and OpenNI2 depth"),
        DeclareLaunchArgument("enable_vision", default_value="false",
                              description="Start YOLO/depth node using camera or externally supplied image topics"),
        DeclareLaunchArgument("enable_lidar_monitor", default_value="false",
                              description="Start LaserScan validation; a LiDAR driver must publish the input topic separately"),
        DeclareLaunchArgument("enable_slam", default_value="false",
                              description="Start SLAM Toolbox; requires valid odometry and base-to-laser TF"),
        DeclareLaunchArgument("enable_localization", default_value="false",
                              description="Start EKF; requires calibrated wheel odometry and IMU topics"),
        DeclareLaunchArgument("enable_navigation", default_value="false",
                              description="Start Nav2 and mission waypoint client; requires commissioned Nav2 params and measured waypoints"),
        DeclareLaunchArgument("nav2_params_file",
                              default_value=PathJoinSubstitution([
                                  FindPackageShare("br_navigation"), "config", "nav2_params.yaml"]),
                              description="BR Nav2 SmacPlanner2D A* parameters with commissioning gates"),
        DeclareLaunchArgument("waypoints_file",
                              default_value=PathJoinSubstitution([
                                  FindPackageShare("br_navigation"), "config", "waypoints.yaml"]),
                              description="Surveyed map-frame poses for the BR field route"),
        DeclareLaunchArgument("enable_robot_description", default_value="false",
                              description="Start robot_state_publisher only with a measured team URDF/Xacro"),
        DeclareLaunchArgument("robot_description_file", default_value="",
                              description="Path to commissioned BR URDF/Xacro; required when description publishing is enabled"),
        DeclareLaunchArgument("stm32_ip", default_value="192.168.10.1"),
        DeclareLaunchArgument("post_mustika_spot_count", default_value="0",
                              description="Number of contiguous surveyed extra Building Spot waypoints after Mustika"),
        DeclareLaunchArgument("color_source", default_value="0"),
        DeclareLaunchArgument("vision_module_path", default_value=os.environ.get("BR_VISION_DIR", "")),
        DeclareLaunchArgument("detector_config", default_value=os.environ.get("BR_VISION_CONFIG", "")),
        DeclareLaunchArgument("openni_path", default_value=os.environ.get("BR_OPENNI2_PATH", "")),
        DeclareLaunchArgument("depth_dump", default_value=os.environ.get("BR_DEPTH_DUMP", "")),
        DeclareLaunchArgument("scan_input_topic", default_value="/scan"),
    ]
    nodes = [
        Node(package="br_udp_bridge", executable="udp_bridge", name="br_udp_bridge",
             output="screen", condition=IfCondition(LaunchConfiguration("enable_udp_bridge")),
             parameters=[{"stm32_ip": LaunchConfiguration("stm32_ip")}]),
        Node(package="br_task_manager", executable="task_manager", name="br_task_manager",
             output="screen", condition=IfCondition(LaunchConfiguration("enable_task_manager")),
             parameters=[{"post_mustika_spot_count": LaunchConfiguration("post_mustika_spot_count")}]),
        Node(package="br_camera", executable="camera", name="br_camera", output="screen",
             condition=IfCondition(LaunchConfiguration("enable_camera")),
             parameters=[{"color_source": LaunchConfiguration("color_source"),
                          "openni_path": LaunchConfiguration("openni_path"),
                          "depth_dump": LaunchConfiguration("depth_dump")}]),
        Node(package="br_vision", executable="vision", name="br_vision", output="screen",
             condition=IfCondition(LaunchConfiguration("enable_vision")),
             parameters=[{"detector_module_path": LaunchConfiguration("vision_module_path"),
                          "detector_config": LaunchConfiguration("detector_config")}]),
        Node(package="br_lidar", executable="lidar_monitor", name="br_lidar", output="screen",
             condition=IfCondition(LaunchConfiguration("enable_lidar_monitor")),
             parameters=[{"input_topic": LaunchConfiguration("scan_input_topic")}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare("br_slam"), "launch", "slam.launch.py"])),
            condition=IfCondition(LaunchConfiguration("enable_slam"))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare("br_localization"), "launch", "localization.launch.py"])),
            condition=IfCondition(LaunchConfiguration("enable_localization"))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare("br_navigation"), "launch", "navigation.launch.py"])),
            launch_arguments={
                "nav2_params_file": LaunchConfiguration("nav2_params_file"),
                "waypoints_file": LaunchConfiguration("waypoints_file"),
            }.items(),
            condition=IfCondition(LaunchConfiguration("enable_navigation"))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare("br_description"), "launch", "robot_state_publisher.launch.py"])),
            launch_arguments={"description_file": LaunchConfiguration("robot_description_file")}.items(),
            condition=IfCondition(LaunchConfiguration("enable_robot_description"))),
    ]
    return LaunchDescription(args + nodes)
