"""Translate BR mission navigation actions into Nav2 NavigateToPose goals."""
import json
import math
import re

import rclpy
from action_msgs.msg import GoalStatus
from br_interfaces.msg import MissionAction, MissionEvent
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter

from .waypoint_contract import parse_waypoint, resolve_waypoint_action


class WaypointNavigator(Node):
    def __init__(self):
        super().__init__("br_waypoint_navigator")
        self.declare_parameter("map_frame", "map")
        # Explicitly type empty defaults; otherwise ROS cannot infer that [] is
        # a DOUBLE_ARRAY and later rejects valid [x, y, yaw] parameter values.
        for name in ("ramp_entry", "transfer", "tower1", "tower2",
                      "central_pillar", "l1_earth_staging", "l2_earth_staging",
                      "stairs_l1", "stairs_l2", *("extra_tower_spot_%d" % i for i in range(16))):
            self.declare_parameter("waypoint_" + name, Parameter.Type.DOUBLE_ARRAY)
        self.goal_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.event_pub = self.create_publisher(MissionEvent, "/br/task/event", 10)
        self.action_sub = self.create_subscription(
            MissionAction, "/br/task/action", self.on_mission_action, 10)
        self.goal_handle = None
        self.goal_epoch = 0
        self.active_action = ""

    def on_mission_action(self, action):
        if action.name.startswith("stop_"):
            self.cancel_active_goal()
            return

        route = resolve_waypoint_action(action.name)
        if route is None:
            return
        waypoint_key, success_event = route
        if action.name == self.active_action and self.goal_handle is not None:
            return

        waypoint = parse_waypoint(
            self.get_parameter("waypoint_" + waypoint_key).value)
        if waypoint is None:
            self.publish_failure(action.name, "waypoint is absent or not finite [x,y,yaw]")
            return
        if not self.goal_client.wait_for_server(timeout_sec=0.0):
            self.publish_failure(action.name, "Nav2 navigate_to_pose server is unavailable")
            return

        self.cancel_active_goal()
        self.goal_epoch += 1
        epoch = self.goal_epoch
        self.active_action = action.name
        goal = NavigateToPose.Goal()
        goal.pose = self.make_pose(waypoint)
        future = self.goal_client.send_goal_async(goal)
        future.add_done_callback(
            lambda result_future: self.on_goal_response(result_future, epoch,
                                                        action.name, success_event))

    def make_pose(self, waypoint):
        x, y, yaw = waypoint
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = str(self.get_parameter("map_frame").value)
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def on_goal_response(self, future, epoch, action_name, success_event):
        try:
            handle = future.result()
        except Exception as exc:  # ROS action transport failure
            if epoch != self.goal_epoch:
                return
            self.publish_failure(action_name, "goal request failed: " + str(exc))
            return
        if epoch != self.goal_epoch:
            # A stop or replacement goal may arrive while Nav2 is still
            # deciding whether to accept this request. Cancel late acceptance.
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.publish_failure(action_name, "Nav2 rejected goal")
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(
            lambda result_future: self.on_goal_result(result_future, epoch,
                                                      action_name, success_event))

    def on_goal_result(self, future, epoch, action_name, success_event):
        if epoch != self.goal_epoch:
            return
        self.goal_handle = None
        self.active_action = ""
        try:
            result = future.result()
        except Exception as exc:  # ROS action transport failure
            self.publish_failure(action_name, "goal result failed: " + str(exc))
            return
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            self.publish_failure(action_name, "Nav2 goal ended with status %d" % result.status)
            return
        if success_event is not None:
            payload = {"action": action_name}
            match = re.fullmatch(r"navigate_extra_tower_spot_(\d+)", action_name)
            if match:
                payload["spot_index"] = int(match.group(1))
            self.publish_event(success_event, payload)

    def cancel_active_goal(self):
        self.goal_epoch += 1
        self.active_action = ""
        handle, self.goal_handle = self.goal_handle, None
        if handle is not None:
            handle.cancel_goal_async()

    def publish_failure(self, action_name, reason):
        self.get_logger().error("Navigation action %s failed: %s" % (action_name, reason))
        self.publish_event("NAVIGATION_FAILED", {"action": action_name, "reason": reason})

    def publish_event(self, name, payload):
        message = MissionEvent()
        message.name = name
        message.payload_json = json.dumps(payload, separators=(",", ":"))
        self.event_pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = WaypointNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cancel_active_goal()
        node.destroy_node()
        rclpy.shutdown()
