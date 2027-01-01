"""Launch the robot_localization planar EKF for configured BR sensor topics."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile


def generate_launch_description():
    params_default = os.path.join(
        get_package_share_directory("br_localization"),
        "config",
        "ekf.yaml",
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file",
            default_value=params_default,
            description="BR EKF config; input topics and covariances require commissioning.",
        ),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="br_ekf_filter",
            output="screen",
            parameters=[ParameterFile(LaunchConfiguration("params_file"), allow_substs=True),
                       {"use_sim_time": LaunchConfiguration("use_sim_time")}],
        ),
    ])
