"""Launch the ROS 2 Lyrical SLAM Toolbox online asynchronous mapper."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    params_default = os.path.join(
        get_package_share_directory("br_slam"), "config", "mapper_params_online_async.yaml")
    upstream_launch = os.path.join(
        get_package_share_directory("slam_toolbox"), "launch", "online_async_launch.py")
    arguments = [
        DeclareLaunchArgument("slam_params_file", default_value=params_default,
                              description="BR SLAM YAML; override for the measured frame tree."),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("use_lifecycle_manager", default_value="false"),
    ]
    mapper = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(upstream_launch),
        launch_arguments={
            "slam_params_file": LaunchConfiguration("slam_params_file"),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "autostart": LaunchConfiguration("autostart"),
            "use_lifecycle_manager": LaunchConfiguration("use_lifecycle_manager"),
        }.items(),
    )
    return LaunchDescription(arguments + [mapper])
