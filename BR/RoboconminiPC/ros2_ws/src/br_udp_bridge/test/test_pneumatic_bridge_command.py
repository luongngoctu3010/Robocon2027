import time
import unittest

from br_interfaces.msg import MissionAction, MissionState, PneumaticCommand
from br_udp_bridge.protocol_v1 import AckWindow, CommandId, decode
from br_udp_bridge.udp_bridge_node import UdpBridgeNode


class FakeSocket:
    def __init__(self):
        self.sent = []

    def sendto(self, data, address):
        self.sent.append((data, address))


class FakeLogger:
    def warning(self, _message):
        pass

    def error(self, _message):
        pass


class FakeBridge:
    on_pneumatic_command = UdpBridgeNode.on_pneumatic_command
    on_enable = UdpBridgeNode.on_enable
    on_mission_action = UdpBridgeNode.on_mission_action
    on_mission_state = UdpBridgeNode.on_mission_state
    _maybe_clear_mission_stop = UdpBridgeNode._maybe_clear_mission_stop
    on_timer = UdpBridgeNode.on_timer

    def __init__(self, *, enabled=True, fresh_ack=True):
        self.enabled = enabled
        self.ack_seen = fresh_ack
        self.link_fault_latched = False
        self.last_successful_ack_time = time.monotonic() if fresh_ack else 0.0
        self.ack_timeout = 0.1
        self.sequence = 0xFFFF
        self.pending_acks = AckWindow(capacity=4)
        self.tx = FakeSocket()
        self.stm32 = ("127.0.0.1", 5005)
        self.records = []
        self.faults = []
        self.mission_stop_latched = False
        self.mission_stop_error_seen = False
        self.mission_resume_state = None
        self.mission_recovery_confirmed = False
        self.mission_disable_seen = False
        self.last_command_time = 1.0
        self.latest_twist = (300, 0, 0)
        self.logger = FakeLogger()
        self.period = 0.02
        self.command_timeout = 0.3
        self.drained = 0

    def get_logger(self):
        return self.logger

    def _publish_record(self, record):
        self.records.append(record)

    def _latch_link_fault(self, code, detail):
        self.faults.append((code, detail))

    def _drain(self):
        self.drained += 1


class PneumaticBridgeCommandTest(unittest.TestCase):
    def test_idle_and_stale_motion_send_zero_velocity_without_filling_ack_window(self):
        bridge = FakeBridge()
        bridge.last_command_time = 0.0

        UdpBridgeNode.on_timer(bridge)

        packet = decode(bridge.tx.sent[-1][0])
        self.assertEqual(packet.command_id, CommandId.MOTION)
        self.assertEqual(packet.payload, b"\0" * 12)
        self.assertEqual(bridge.pending_acks.pending, {})

    def test_latched_task_stop_still_sends_emergency_stop_command(self):
        bridge = FakeBridge()
        bridge.mission_stop_latched = True

        UdpBridgeNode.on_timer(bridge)

        packet = decode(bridge.tx.sent[-1][0])
        self.assertEqual(packet.command_id, CommandId.STOP)

    def test_armed_bridge_sends_generic_channel_and_tracks_ack_sequence(self):
        bridge = FakeBridge()
        command = PneumaticCommand()
        command.mechanism_id = 4
        command.action = 1
        command.timeout_ms = 750

        UdpBridgeNode.on_pneumatic_command(bridge, command)

        self.assertEqual(len(bridge.tx.sent), 1)
        packet = decode(bridge.tx.sent[0][0])
        self.assertEqual(packet.command_id, CommandId.ACTUATOR)
        self.assertEqual(packet.sequence, 0xFFFF)
        self.assertEqual((packet.payload[0], packet.payload[1]), (4, 1))
        self.assertEqual(int.from_bytes(packet.payload[2:4], "little"), 750)
        self.assertIn(0xFFFF, bridge.pending_acks.pending)
        self.assertEqual(bridge.sequence, 0)
        self.assertEqual(bridge.records[0]["type"], "COMMAND_SENT")
        self.assertEqual(bridge.records[0]["physical_mapping"], "uncommissioned")

    def test_task_stop_latches_until_reconciled_recovery_and_explicit_rearm(self):
        bridge = FakeBridge()
        stop = MissionAction()
        stop.name = "stop_all_and_latch"
        UdpBridgeNode.on_mission_action(bridge, stop)

        self.assertFalse(bridge.enabled)
        self.assertEqual(bridge.latest_twist, (0, 0, 0))
        self.assertTrue(bridge.mission_stop_latched)
        enable = type("BoolValue", (), {"data": True})()
        UdpBridgeNode.on_enable(bridge, enable)
        self.assertFalse(bridge.enabled)

        error_state = MissionState()
        error_state.state = "ERROR"
        UdpBridgeNode.on_mission_state(bridge, error_state)
        disable = type("BoolValue", (), {"data": False})()
        UdpBridgeNode.on_enable(bridge, disable)
        self.assertTrue(bridge.mission_stop_latched)

        resume = MissionAction()
        resume.name = "resume_reconciled_phase"
        resume.payload_json = '{"state":"NAVIGATE_TRANSFER"}'
        UdpBridgeNode.on_mission_action(bridge, resume)
        recovered_state = MissionState()
        recovered_state.state = "NAVIGATE_TRANSFER"
        UdpBridgeNode.on_mission_state(bridge, recovered_state)
        self.assertFalse(bridge.mission_stop_latched)
        self.assertFalse(bridge.enabled)

        UdpBridgeNode.on_enable(bridge, enable)
        self.assertTrue(bridge.enabled)

    def test_startup_self_check_stops_without_latching_mission_fault(self):
        bridge = FakeBridge()
        stop = MissionAction()
        stop.name = "stop_and_self_check"
        UdpBridgeNode.on_mission_action(bridge, stop)

        self.assertFalse(bridge.enabled)
        self.assertEqual(bridge.latest_twist, (0, 0, 0))
        self.assertEqual(bridge.last_command_time, 0.0)
        self.assertFalse(bridge.mission_stop_latched)

        enable = type("BoolValue", (), {"data": True})()
        UdpBridgeNode.on_enable(bridge, enable)
        self.assertTrue(bridge.enabled)

    def test_disarmed_or_stale_ack_bridge_rejects_without_sending(self):
        command = PneumaticCommand()
        command.mechanism_id = 1
        command.action = 2
        command.timeout_ms = 500
        for bridge in (FakeBridge(enabled=False), FakeBridge(fresh_ack=False)):
            with self.subTest(enabled=bridge.enabled, ack_seen=bridge.ack_seen):
                UdpBridgeNode.on_pneumatic_command(bridge, command)
                self.assertEqual(bridge.tx.sent, [])
                self.assertEqual(bridge.records[0]["type"], "ACTUATOR_REJECTED")
                self.assertEqual(bridge.pending_acks.pending, {})


if __name__ == "__main__":
    unittest.main()
