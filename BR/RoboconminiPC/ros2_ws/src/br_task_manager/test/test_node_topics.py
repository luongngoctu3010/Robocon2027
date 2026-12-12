import json
import threading
import time
import unittest

import rclpy
from br_interfaces.msg import MissionAction, MissionEvent, MissionState, RobotFault
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from br_task_manager.task_manager_node import TaskManagerNode


class TaskManagerTopicsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        if rclpy.ok():
            rclpy.shutdown()

    def test_typed_events_drive_typed_actions_and_state(self):
        manager = TaskManagerNode()
        probe = Node("br_task_manager_test_probe")
        event_pub = probe.create_publisher(MissionEvent, "/br/task/event", 10)
        fault_pub = probe.create_publisher(RobotFault, "/br/stm32/fault_typed", 10)
        actions, states = [], []
        probe.create_subscription(MissionAction, "/br/task/action", actions.append, 10)
        probe.create_subscription(MissionState, "/br/task/state", states.append, 10)
        executor = MultiThreadedExecutor()
        executor.add_node(manager)
        executor.add_node(probe)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()

        def send_until(name, action_name):
            event = MissionEvent()
            event.name = name
            event.payload_json = "{}"
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                event_pub.publish(event)
                time.sleep(0.05)
                if any(item.name == action_name for item in actions):
                    return
            self.fail("no typed mission action %s after event %s" % (action_name, name))

        try:
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline and probe.count_subscribers("/br/task/event") == 0:
                time.sleep(0.02)
            send_until("SELF_CHECK_OK", "wait_for_physical_start_switch")
            send_until("START_SIGNAL", "initialize_mission")
            send_until("INITIALIZED", "navigate_ramp_entry")
            self.assertTrue(any(state.state == "NAVIGATE_RAMP_ENTRY" for state in states))
            send_until("ARRIVED_RAMP_ENTRY", "navigate_transfer_up_ramp")
            self.assertTrue(any(state.state == "NAVIGATE_TRANSFER" for state in states))
            action = next(item for item in actions if item.name == "navigate_transfer_up_ramp")
            self.assertEqual(json.loads(action.payload_json)["action"], "navigate_transfer_up_ramp")

            fault = RobotFault()
            fault.fault_code = 7
            fault.source_id = 2
            fault.related_sequence = 91
            fault.firmware_tick_ms = 1234
            fault.detail = "test overcurrent signal"
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                fault_pub.publish(fault)
                time.sleep(0.05)
                if any(state.state == "EMERGENCY_STOP" for state in states):
                    break
            self.assertTrue(any(state.state == "EMERGENCY_STOP" for state in states))
            stop_action = next(item for item in actions if item.name == "stop_all_and_latch")
            stop_payload = json.loads(stop_action.payload_json)
            self.assertEqual(stop_payload["detail"], "test overcurrent signal")
        finally:
            executor.shutdown()
            thread.join(1.0)
            manager.destroy_node()
            probe.destroy_node()


if __name__ == "__main__":
    unittest.main()
