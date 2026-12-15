#!/usr/bin/env bash
set -eo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
source /opt/ros/lyrical/setup.bash
set -u
export GZ_PARTITION="${GZ_PARTITION:-br_robocon_rl}"
export GZ_IP="${GZ_IP:-127.0.0.1}"
export GZ_SIM_RESOURCE_PATH="$PROJECT_ROOT/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
gz sim -s -r "$PROJECT_ROOT/worlds/rl_navigation.sdf" &
SIM_PID=$!
BRIDGE_PID=""
cleanup() {
  if [[ -n "$BRIDGE_PID" ]]; then kill "$BRIDGE_PID" 2>/dev/null || true; fi
  kill "$SIM_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM
ros2 run ros_gz_bridge parameter_bridge \
  '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' \
  '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry' \
  '/world/competition_arena/set_pose@ros_gz_interfaces/srv/SetEntityPose' \
  '/model/BR/joint/left_front_joint/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double' \
  '/model/BR/joint/right_front_joint/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double' \
  '/model/BR/joint/left_rear_joint/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double' \
  '/model/BR/joint/right_rear_joint/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double' &
BRIDGE_PID=$!
wait "$SIM_PID"
