"""Thin ROS 2 adapter for the deterministic, event-driven mission machine."""
import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from br_interfaces.msg import MissionAction, MissionEvent, MissionState, RobotFault

from .mission import DEFAULT_TIMEOUTS, MissionMachine


class TaskManagerNode(Node):
    def __init__(self):
        super().__init__("br_task_manager")
        timeouts = {}
        for state, default in DEFAULT_TIMEOUTS.items():
            key = "timeout_" + state.value.lower()
            self.declare_parameter(key, float(default))
            timeouts[state] = float(self.get_parameter(key).value)
        self.declare_parameter("post_mustika_spot_count", 0)
        spot_count = int(self.get_parameter("post_mustika_spot_count").value)
        self.machine = MissionMachine(timeouts=timeouts, post_mustika_spot_count=spot_count)
        self.event_sub = self.create_subscription(MissionEvent, "/br/task/event", self.on_typed_event, 20)
        self.json_event_sub = self.create_subscription(String, "/br/task/event_json", self.on_json_event, 20)
        self.typed_fault_sub = self.create_subscription(RobotFault, "/br/stm32/fault_typed", self.on_stm32_fault, 20)
        self.fault_sub = self.create_subscription(String, "/br/stm32/fault", self.on_stm32_fault_json, 20)
        self.state_pub = self.create_publisher(MissionState, "/br/task/state", 10)
        self.json_state_pub = self.create_publisher(String, "/br/task/state_json", 10)
        self.action_pub = self.create_publisher(MissionAction, "/br/task/action", 10)
        self.json_action_pub = self.create_publisher(String, "/br/task/action_json", 10)
        self.timer = self.create_timer(0.05, self.on_tick)
        self._emit(self.machine.tick(self._now()))
        self._publish_state()

    def _now(self):
        return self.get_clock().now().nanoseconds / 1_000_000_000.0

    def _emit(self, actions):
        for action in actions:
            typed = MissionAction()
            typed.name = str(action.get("action", ""))
            typed.payload_json = json.dumps(action, separators=(",", ":"))
            self.action_pub.publish(typed)
            legacy = String()
            legacy.data = typed.payload_json
            self.json_action_pub.publish(legacy)
            self._publish_state()

    def _publish_state(self):
        machine = self.machine
        state = MissionState()
        state.header.stamp = self.get_clock().now().to_msg()
        state.state = machine.state.value
        state.transfer_round = machine.transfer_round
        state.earth_carried = machine.earth_carried
        state.sky_carried = machine.sky_carried
        state.mustika_carried = machine.mustika_carried
        state.earth_staged_l1 = machine.earth_staged_l1
        state.earth_staged_l2 = machine.earth_staged_l2
        state.sanctuary_achieved = machine.sanctuary_achieved
        state.tower1_earth_complete = machine.tower1_earth_complete
        state.tower1_complete = machine.tower1_complete
        state.tower2_base_complete = machine.tower2_base_complete
        state.tower2_middle_complete = machine.tower2_middle_complete
        state.tower2_complete = machine.tower2_complete
        state.last_error = machine.last_error
        self.state_pub.publish(state)
        legacy = String()
        legacy.data = json.dumps({
            "state": machine.state.value, "round": machine.transfer_round,
            "earth_carried": machine.earth_carried, "sky_carried": machine.sky_carried,
            "mustika_carried": machine.mustika_carried,
            "earth_staged_l1": machine.earth_staged_l1,
            "earth_staged_l2": machine.earth_staged_l2,
            "sanctuary_achieved": machine.sanctuary_achieved,
            "tower1_earth_complete": machine.tower1_earth_complete,
            "tower1_complete": machine.tower1_complete,
            "tower2_base_complete": machine.tower2_base_complete,
            "tower2_middle_complete": machine.tower2_middle_complete,
            "tower2_complete": machine.tower2_complete,
            "last_error": machine.last_error,
        }, separators=(",", ":"))
        self.json_state_pub.publish(legacy)

    def on_typed_event(self, message):
        try:
            payload = json.loads(message.payload_json) if message.payload_json else {}
            if not isinstance(payload, dict):
                raise ValueError("event payload_json must be an object")
            payload["name"] = message.name
            self._emit(self.machine.handle(payload, self._now()))
        except (json.JSONDecodeError, ValueError) as exc:
            self.get_logger().error("Rejected task event: %s" % exc)

    def on_json_event(self, message):
        try:
            event = json.loads(message.data)
            if not isinstance(event, dict):
                raise ValueError("event JSON must be an object")
            self._emit(self.machine.handle(event, self._now()))
        except (json.JSONDecodeError, ValueError) as exc:
            self.get_logger().error("Rejected task event JSON: %s" % exc)

    def on_stm32_fault(self, message):
        event = {
            "name": "EMERGENCY_STOP",
            "source": "stm32",
            "fault_code": int(message.fault_code),
            "source_id": int(message.source_id),
            "related_sequence": int(message.related_sequence),
            "firmware_tick_ms": int(message.firmware_tick_ms),
            "detail": message.detail,
        }
        self.get_logger().error("STM32 fault %d from source %d: %s" % (
            event["fault_code"], event["source_id"], event["detail"]))
        self._emit(self.machine.handle(event, self._now()))

    def on_stm32_fault_json(self, message):
        try:
            payload = json.loads(message.data)
            if not isinstance(payload, dict):
                raise ValueError("STM32 fault JSON must be an object")
            event = {"name": "EMERGENCY_STOP", "source": "stm32_or_bridge", **payload}
            self.get_logger().error("STM32/bridge fault: %s" % message.data)
            self._emit(self.machine.handle(event, self._now()))
        except (json.JSONDecodeError, ValueError) as exc:
            self.get_logger().error("Rejected STM32 fault: %s" % exc)

    def on_tick(self):
        self._emit(self.machine.tick(self._now()))


def main(args=None):
    rclpy.init(args=args)
    node = TaskManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
