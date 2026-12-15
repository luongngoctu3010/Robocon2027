"""Gymnasium navigation environment backed by the BR Gazebo SDF world."""
from __future__ import annotations

import math
import time
from typing import Any

import gymnasium as gym
import numpy as np
from gymnasium import spaces
import rclpy
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64


class BrGazeboNavigationEnv(gym.Env[np.ndarray, np.ndarray]):
    """Train 2D goal navigation using simulated LiDAR, odometry and wheel joints."""

    metadata = {"render_modes": []}
    SECTORS = 36
    WHEEL_RADIUS_M = 0.08
    HALF_TRACK_M = 0.33
    MAX_LINEAR_M_S = 0.35
    MAX_ANGULAR_RAD_S = 1.0
    CONTROL_PERIOD_S = 0.20
    MAX_STEPS = 200
    GOAL_TOLERANCE_M = 0.40
    COLLISION_RANGE_M = 0.30
    MAX_LIDAR_RANGE_M = 8.0

    def __init__(self, *, seed: int | None = None) -> None:
        super().__init__()
        self.action_space = spaces.Box(-1.0, 1.0, shape=(2,), dtype=np.float32)
        self.observation_space = spaces.Box(0.0, 1.0, shape=(self.SECTORS + 3,),
                                            dtype=np.float32)
        self.rng = np.random.default_rng(seed)
        self._owns_ros = not rclpy.ok()
        if self._owns_ros:
            rclpy.init(args=None)
        self.node: Node = rclpy.create_node("br_rl_navigation_env")
        self._scan: LaserScan | None = None
        self._odom: Odometry | None = None
        self._scan_received_at = 0.0
        self._scan_seq = 0
        self._odom_seq = 0
        self._step_count = 0
        self._goal = np.zeros(2, dtype=np.float32)
        self._previous_distance = 0.0
        self._last_action = np.zeros(2, dtype=np.float32)
        self._closed = False

        self._scan_sub = self.node.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self._odom_sub = self.node.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self._cmd_publishers = {
            side: [self.node.create_publisher(
                Float64, f"/model/BR/joint/{position}_{side}_joint/cmd_vel", 10)
                for position in ("front", "rear")]
            for side in ("left", "right")
        }
        self._pose_client = self.node.create_client(
            SetEntityPose, "/world/competition_arena/set_pose")
        if not self._pose_client.wait_for_service(timeout_sec=8.0):
            self.close()
            raise RuntimeError("Gazebo set_pose service missing; start run_rl_sim.sh first")
        self._wait_for_sensors(timeout_s=10.0)

    def _on_scan(self, msg: LaserScan) -> None:
        self._scan = msg
        self._scan_received_at = time.monotonic()
        self._scan_seq += 1

    def _on_odom(self, msg: Odometry) -> None:
        self._odom = msg
        self._odom_seq += 1

    def _spin_for(self, duration_s: float) -> None:
        deadline = time.monotonic() + duration_s
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=min(0.01, deadline - time.monotonic()))

    def _wait_for_sensors(self, timeout_s: float) -> None:
        deadline = time.monotonic() + timeout_s
        while (self._scan is None or self._odom is None) and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        if self._scan is None or self._odom is None:
            raise RuntimeError("Gazebo has not published /scan and /odom")

    def _publish_wheels(self, linear_m_s: float, angular_rad_s: float) -> None:
        left_m_s = linear_m_s - angular_rad_s * self.HALF_TRACK_M
        right_m_s = linear_m_s + angular_rad_s * self.HALF_TRACK_M
        # The model's wheel joint axes are opposite chassis-forward convention.
        for side, speed in (("left", left_m_s), ("right", right_m_s)):
            msg = Float64()
            msg.data = -speed / self.WHEEL_RADIUS_M
            for publisher in self._cmd_publishers[side]:
                publisher.publish(msg)

    def _stop(self) -> None:
        self._publish_wheels(0.0, 0.0)

    def _pose(self) -> tuple[float, float, float]:
        assert self._odom is not None
        position = self._odom.pose.pose.position
        q = self._odom.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return float(position.x), float(position.y), yaw

    def _lidar_sectors(self) -> tuple[np.ndarray, float]:
        if self._scan is None:
            raise RuntimeError("missing LiDAR sample")
        ranges = np.asarray(self._scan.ranges, dtype=np.float32)
        ranges = np.where(np.isfinite(ranges), ranges, self.MAX_LIDAR_RANGE_M)
        ranges = np.clip(ranges, self._scan.range_min, min(
            self._scan.range_max, self.MAX_LIDAR_RANGE_M))
        sectors = [float(np.min(part)) for part in np.array_split(ranges, self.SECTORS)
                   if len(part)]
        normalized = np.asarray(sectors, dtype=np.float32) / self.MAX_LIDAR_RANGE_M
        return normalized, float(np.min(ranges))

    def _observation(self) -> tuple[np.ndarray, float, float]:
        x, y, yaw = self._pose()
        dx, dy = float(self._goal[0]) - x, float(self._goal[1]) - y
        distance = math.hypot(dx, dy)
        bearing = math.atan2(dy, dx) - yaw
        lidar, nearest = self._lidar_sectors()
        goal_state = np.asarray([
            min(distance / 15.0, 1.0),
            (math.sin(bearing) + 1.0) * 0.5,
            (math.cos(bearing) + 1.0) * 0.5,
        ], dtype=np.float32)
        return np.concatenate((lidar, goal_state)), distance, nearest

    def _sample_goal(self) -> np.ndarray:
        # Exclude the fixed floor-block clusters and the central platform.
        occupied = [(-3.7, -3.7), (-3.3, -3.7), (-3.7, -3.3), (-3.3, -3.3),
                    (3.7, 3.7), (3.3, 3.7), (3.7, 3.3), (3.3, 3.3)]
        for _ in range(100):
            candidate = self.rng.uniform(-4.7, 4.7, size=2)
            if all(np.linalg.norm(candidate - np.asarray(obstacle)) > 0.75
                   for obstacle in occupied) and np.linalg.norm(candidate) > 0.8:
                return candidate.astype(np.float32)
        return np.asarray([0.0, -4.0], dtype=np.float32)

    def _set_pose(self, x: float, y: float, yaw: float) -> None:
        request = SetEntityPose.Request()
        request.entity = Entity(name="BR", type=Entity.MODEL)
        request.pose = Pose()
        request.pose.position.x = x
        request.pose.position.y = y
        request.pose.position.z = 0.0
        request.pose.orientation.z = math.sin(yaw * 0.5)
        request.pose.orientation.w = math.cos(yaw * 0.5)
        future = self._pose_client.call_async(request)
        deadline = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)
        if not future.done() or not future.result() or not future.result().success:
            raise RuntimeError("Gazebo could not reset robot pose")

    def reset(self, *, seed: int | None = None,
              options: dict[str, Any] | None = None) -> tuple[np.ndarray, dict[str, Any]]:
        super().reset(seed=seed)
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        self._stop()
        start_x = float(self.rng.uniform(-4.8, -4.15))
        start_y = float(self.rng.uniform(-4.8, -4.15))
        self._goal = self._sample_goal()
        self._set_pose(start_x, start_y, float(self.rng.uniform(-math.pi, math.pi)))
        self._spin_for(0.10)
        self._step_count = 0
        self._last_action[:] = 0.0
        observation, self._previous_distance, _ = self._observation()
        return observation, {"goal_xy": self._goal.copy(), "start_xy": (start_x, start_y)}

    def step(self, action: np.ndarray) -> tuple[np.ndarray, float, bool, bool, dict[str, Any]]:
        action = np.clip(np.asarray(action, dtype=np.float32), -1.0, 1.0)
        linear = float(action[0]) * self.MAX_LINEAR_M_S
        angular = float(action[1]) * self.MAX_ANGULAR_RAD_S
        self._publish_wheels(linear, angular)
        scan_seq, odom_seq = self._scan_seq, self._odom_seq
        self._spin_for(self.CONTROL_PERIOD_S)
        self._step_count += 1
        observation, distance, nearest = self._observation()
        progress = self._previous_distance - distance
        reward = 3.0 * progress - 0.03 - 0.01 * float(np.square(action - self._last_action).sum())
        self._previous_distance = distance
        self._last_action = action.copy()
        success = distance <= self.GOAL_TOLERANCE_M
        collision = nearest <= self.COLLISION_RANGE_M
        sensor_timeout = (self._scan_seq == scan_seq or self._odom_seq == odom_seq or
                          time.monotonic() - self._scan_received_at > 0.5)
        if success:
            reward += 50.0
        if collision:
            reward -= 30.0
        if sensor_timeout:
            reward -= 10.0
        terminated = success or collision
        truncated = sensor_timeout or self._step_count >= self.MAX_STEPS
        if terminated or truncated:
            self._stop()
        return observation, float(reward), terminated, truncated, {
            "distance_m": distance, "nearest_obstacle_m": nearest,
            "success": success, "collision": collision,
            "sensor_timeout": sensor_timeout, "step": self._step_count,
        }

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        if hasattr(self, "node"):
            self._stop()
            self.node.destroy_node()
        if self._owns_ros and rclpy.ok():
            rclpy.shutdown()
