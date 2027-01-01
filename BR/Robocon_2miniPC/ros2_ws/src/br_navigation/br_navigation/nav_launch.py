import os
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile


def validate_nav2_profile(context):
    params_path = Path(LaunchConfiguration("nav2_params_file").perform(context))
    if not params_path.is_file():
        raise RuntimeError("Nav2 parameter file does not exist: %s" % params_path)
    try:
        document = yaml.safe_load(params_path.read_text(encoding="utf-8")) or {}
    except (OSError, yaml.YAMLError) as exc:
        raise RuntimeError("Cannot read Nav2 parameter file: %s" % exc) from exc

    planner = (document.get("planner_server", {}).get("ros__parameters", {})
               .get("GridBased", {}).get("plugin"))
    if planner != "nav2_smac_planner::SmacPlanner2D":
        raise RuntimeError("BR requires Nav2 SmacPlanner2D (cost-aware 2D A*)")

    safety = document.get("br_navigation_safety", {}).get("ros__parameters", {})
    required = ("robot_footprint_confirmed", "localization_and_tf_confirmed",
                "lidar_scan_confirmed", "velocity_bridge_and_estop_confirmed")
    missing = [name for name in required if safety.get(name) is not True]
    if missing:
        raise RuntimeError("Nav2 is not commissioned; confirm measured safety inputs first: " +
                           ", ".join(missing))
    return []

def generate_launch_description():
    upstream = os.path.join(get_package_share_directory("nav2_bringup"),
                            "launch", "navigation_launch.py")
    waypoint_defaults = os.path.join(get_package_share_directory("br_navigation"),
                                     "config", "waypoints.yaml")
    args = [
        DeclareLaunchArgument("nav2_params_file",
                              description="Required commissioned Nav2 params incl. measured robot footprint and sensor topics."),
        DeclareLaunchArgument("waypoints_file", default_value=waypoint_defaults,
                              description="Measured map-frame poses for BR transfer, towers, and central pillar."),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("autostart", default_value="true"),
    ]
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(upstream),
        launch_arguments={
            "params_file": LaunchConfiguration("nav2_params_file"),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "autostart": LaunchConfiguration("autostart"),
            "use_composition": "False",
        }.items(),
    )
    waypoint_node = Node(
        package="br_navigation", executable="waypoint_navigator",
        name="br_waypoint_navigator", output="screen",
        parameters=[ParameterFile(LaunchConfiguration("waypoints_file"),
                                  allow_substs=True),
                    {"use_sim_time": LaunchConfiguration("use_sim_time")}],
    )
    return LaunchDescription(args + [OpaqueFunction(function=validate_nav2_profile), nav2, waypoint_node])
