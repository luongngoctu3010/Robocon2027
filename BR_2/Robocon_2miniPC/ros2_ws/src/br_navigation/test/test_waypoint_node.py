import threading
import time
import unittest

import rclpy
from br_interfaces.msg import MissionAction, MissionEvent
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter

from br_navigation.waypoint_navigator import WaypointNavigator


class FakeNav2Server(Node):
    def __init__(self, delay_goal_response=False):
        super().__init__("br_navigation_fake_nav2")
        self.received_pose = None
        self.delay_goal_response = delay_goal_response
        self.goal_received = threading.Event()
        self.allow_goal_response = threading.Event()
        self.cancel_received = threading.Event()
        self.goal_finished = threading.Event()
        self.server = ActionServer(
            self, NavigateToPose, "navigate_to_pose", execute_callback=self.execute,
            goal_callback=self.on_goal, cancel_callback=self.on_cancel)

    def on_goal(self, _request):
        self.goal_received.set()
        if self.delay_goal_response:
            self.allow_goal_response.wait(timeout=3.0)
        return GoalResponse.ACCEPT

    def on_cancel(self, _goal_handle):
        self.cancel_received.set()
        return CancelResponse.ACCEPT

    def execute(self, goal_handle):
        self.received_pose = goal_handle.request.pose
        if not self.delay_goal_response:
            goal_handle.succeed()
            self.goal_finished.set()
            return NavigateToPose.Result()
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.goal_finished.set()
                return NavigateToPose.Result()
            time.sleep(0.01)
        goal_handle.succeed()
        self.goal_finished.set()
        return NavigateToPose.Result()


class WaypointNavigatorIntegrationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        if rclpy.ok():
            rclpy.shutdown()

    @staticmethod
    def make_navigator():
        navigator = WaypointNavigator()
        navigator.set_parameters([
            Parameter("waypoint_transfer", Parameter.Type.DOUBLE_ARRAY,
                      [1.25, -0.5, 0.7])
        ])
        return navigator

    def test_typed_mission_action_reaches_nav2_and_emits_arrival_event(self):
        navigator = self.make_navigator()
        fake_nav2 = FakeNav2Server()
        probe = Node("br_navigation_test_probe")
        action_pub = probe.create_publisher(MissionAction, "/br/task/action", 10)
        events = []
        probe.create_subscription(MissionEvent, "/br/task/event", events.append, 10)
        executor = MultiThreadedExecutor(num_threads=3)
        for node in (navigator, fake_nav2, probe):
            executor.add_node(node)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()

        try:
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline and probe.count_subscribers("/br/task/action") == 0:
                time.sleep(0.02)
            self.assertGreater(probe.count_subscribers("/br/task/action"), 0)
            self.assertTrue(navigator.goal_client.wait_for_server(timeout_sec=3.0))

            action = MissionAction()
            action.name = "navigate_transfer"
            action.payload_json = '{"action":"navigate_transfer"}'
            action_pub.publish(action)

            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline and not events:
                time.sleep(0.02)
            self.assertTrue(events, "navigation result did not publish a mission event")
            self.assertEqual(events[0].name, "ARRIVED_TRANSFER")
            self.assertIsNotNone(fake_nav2.received_pose)
            self.assertEqual(fake_nav2.received_pose.header.frame_id, "map")
            self.assertAlmostEqual(fake_nav2.received_pose.pose.position.x, 1.25)
            self.assertAlmostEqual(fake_nav2.received_pose.pose.position.y, -0.5)
        finally:
            executor.shutdown()
            thread.join(timeout=1.0)
            navigator.destroy_node()
            fake_nav2.destroy_node()
            probe.destroy_node()

    def test_stop_cancels_goal_accepted_after_stop_race(self):
        navigator = self.make_navigator()
        fake_nav2 = FakeNav2Server(delay_goal_response=True)
        probe = Node("br_navigation_stop_race_probe")
        action_pub = probe.create_publisher(MissionAction, "/br/task/action", 10)
        events = []
        probe.create_subscription(MissionEvent, "/br/task/event", events.append, 10)
        executor = MultiThreadedExecutor(num_threads=4)
        for node in (navigator, fake_nav2, probe):
            executor.add_node(node)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()

        try:
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline and probe.count_subscribers("/br/task/action") == 0:
                time.sleep(0.02)
            self.assertGreater(probe.count_subscribers("/br/task/action"), 0)
            self.assertTrue(navigator.goal_client.wait_for_server(timeout_sec=3.0))

            navigate = MissionAction()
            navigate.name = "navigate_transfer"
            action_pub.publish(navigate)
            self.assertTrue(fake_nav2.goal_received.wait(timeout=3.0))

            stop = MissionAction()
            stop.name = "stop_all_and_latch"
            action_pub.publish(stop)
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline and navigator.active_action:
                time.sleep(0.01)
            self.assertEqual(navigator.active_action, "")

            fake_nav2.allow_goal_response.set()
            self.assertTrue(fake_nav2.cancel_received.wait(timeout=3.0))
            self.assertTrue(fake_nav2.goal_finished.wait(timeout=3.0))
            time.sleep(0.1)
            self.assertFalse(any(event.name == "ARRIVED_TRANSFER" for event in events))
        finally:
            fake_nav2.allow_goal_response.set()
            executor.shutdown()
            thread.join(timeout=1.0)
            navigator.destroy_node()
            fake_nav2.destroy_node()
            probe.destroy_node()


if __name__ == "__main__":
    unittest.main()
