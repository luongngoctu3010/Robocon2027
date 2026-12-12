"""ROS 2 to STM32 UDP bridge. Motion stays stopped until explicitly enabled."""
import json
import socket
import struct
import time

import rclpy
from geometry_msgs.msg import Twist
from br_interfaces.msg import (MissionAction, MissionState, PneumaticCommand,
                               RobotFault, RobotTelemetry)
from .ros_messages import fault_to_message, telemetry_to_message
from rclpy.node import Node
from std_msgs.msg import Bool, String, UInt8

from .protocol_v1 import (AckWindow, CommandId, MessageType, Packet, PacketError,
                          decode, decode_telemetry_v1, encode, encode_pneumatic_command,
                          encode_servo_command)


class UdpBridgeNode(Node):
    def __init__(self, *, parameter_overrides=None):
        super().__init__("br_udp_bridge", parameter_overrides=parameter_overrides)
        self.declare_parameter("stm32_ip", "192.168.10.1")
        self.declare_parameter("command_port", 5005)
        self.declare_parameter("telemetry_port", 5001)
        self.declare_parameter("status_port", 5002)
        self.declare_parameter("local_ip", "0.0.0.0")
        self.declare_parameter("send_rate_hz", 50.0)
        self.declare_parameter("command_timeout_sec", 0.3)
        self.declare_parameter("ack_timeout_sec", 0.1)
        self.declare_parameter("link_timeout_sec", 0.35)
        self.declare_parameter("startup_wait_timeout_sec", 10.0)
        self.stm32 = (str(self.get_parameter("stm32_ip").value),
                      int(self.get_parameter("command_port").value))
        self.period = 1.0 / float(self.get_parameter("send_rate_hz").value)
        self.command_timeout = float(self.get_parameter("command_timeout_sec").value)
        self.ack_timeout = float(self.get_parameter("ack_timeout_sec").value)
        self.link_timeout = float(self.get_parameter("link_timeout_sec").value)
        self.startup_wait_timeout = float(
            self.get_parameter("startup_wait_timeout_sec").value)
        if (self.period <= 0 or self.command_timeout <= 0 or self.ack_timeout <= 0 or
                self.link_timeout <= self.period or self.startup_wait_timeout <= 0):
            raise ValueError("send_rate_hz and timeout parameters must be positive")

        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx = []
        local_ip = str(self.get_parameter("local_ip").value)
        for port in (int(self.get_parameter("telemetry_port").value),
                     int(self.get_parameter("status_port").value)):
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setblocking(False)
            sock.bind((local_ip, port))
            self.rx.append((port, sock))

        self.enabled = False
        self.latest_twist = (0, 0, 0)
        self.last_command_time = 0.0
        self.sequence = 0
        self.sequence_synced = False
        self.pending_acks = AckWindow(capacity=4)
        self.ack_seen = False
        self.last_ack_time = 0.0
        self.link_start_time = time.monotonic()
        self.startup_wait_warned = False
        self.last_successful_ack_time = 0.0
        self.link_fault_latched = False
        self.disable_seen_after_fault = False
        self.mission_stop_latched = False
        self.mission_stop_error_seen = False
        self.mission_resume_state = None
        self.mission_recovery_confirmed = False
        self.mission_disable_seen = False
        self.twist_sub = self.create_subscription(Twist, "/cmd_vel", self.on_twist, 10)
        self.enable_sub = self.create_subscription(Bool, "/br/enable", self.on_enable, 10)
        self.pneumatic_sub = self.create_subscription(
            PneumaticCommand, "/br/actuator/pneumatic", self.on_pneumatic_command, 10)
        self.sky_servo_sub = self.create_subscription(
            UInt8, "/br/servo/sky/angle", self.on_sky_servo_command, 10)
        self.mission_action_sub = self.create_subscription(
            MissionAction, "/br/task/action", self.on_mission_action, 10)
        self.mission_state_sub = self.create_subscription(
            MissionState, "/br/task/state", self.on_mission_state, 10)
        self.status_pub = self.create_publisher(String, "/br/stm32/packet", 20)
        self.fault_pub = self.create_publisher(String, "/br/stm32/fault", 10)
        self.telemetry_pub = self.create_publisher(RobotTelemetry, "/br/stm32/telemetry", 10)
        self.typed_fault_pub = self.create_publisher(RobotFault, "/br/stm32/fault_typed", 10)
        self.timer = self.create_timer(self.period, self.on_timer)
        self.get_logger().warning("Bridge online; motors disabled until /br/enable=true")

    def on_twist(self, msg):
        # ROS +angular.z is CCW/left; legacy STM32 UART +steer is right.
        # Convert ROS yaw into the STM32 protocol's positive-right convention.
        vx = round(msg.linear.x * 1000.0)
        vy = round(msg.linear.y * 1000.0)
        wz = -round(msg.angular.z * 1000.0)
        self.latest_twist = (vx, vy, wz)
        self.last_command_time = time.monotonic()

    def on_enable(self, msg):
        requested = bool(msg.data)
        if not requested:
            self.enabled = False
            self.latest_twist = (0, 0, 0)
            self.last_command_time = 0.0
            if self.link_fault_latched:
                self.disable_seen_after_fault = True
            if self.mission_stop_latched:
                self.mission_disable_seen = True
                self._maybe_clear_mission_stop()
        elif self.mission_stop_latched:
            self.enabled = False
            self.get_logger().error(
                "Cannot re-enable motion: Task Manager stop is latched until reconciled recovery")
        elif self.link_fault_latched:
            now = time.monotonic()
            ack_fresh = (self.last_successful_ack_time > 0 and
                         now - self.last_successful_ack_time < self.ack_timeout)
            if self.disable_seen_after_fault and ack_fresh and self.sequence_synced:
                self.link_fault_latched = False
                self.disable_seen_after_fault = False
                self.ack_seen = True
                self.pending_acks.clear()
                self.enabled = True
            else:
                self.enabled = False
                self.get_logger().error("Cannot re-enable motion: toggle /br/enable false and restore fresh STM32 ACKs first")
        elif not self.ack_seen or not self.sequence_synced:
            self.enabled = False
            self.get_logger().warning(
                "Cannot enable motion until STM32 ACK and command sequence sync are ready")
        else:
            self.enabled = True
        self.get_logger().warning("Motion enable %s" % ("ON" if self.enabled else "OFF"))

    def on_mission_action(self, msg):
        if msg.name == "stop_and_self_check":
            # Startup self-check requests a stop, but it is not a fault latch.
            # The bridge remains disarmed until an explicit /br/enable command.
            self.enabled = False
            self.latest_twist = (0, 0, 0)
            self.last_command_time = 0.0
            self.get_logger().warning("Startup self-check: motion stopped; bridge remains disarmed")
            return

        if msg.name.startswith("stop_"):
            self.mission_stop_latched = True
            self.mission_stop_error_seen = False
            self.mission_resume_state = None
            self.mission_recovery_confirmed = False
            self.mission_disable_seen = False
            self.enabled = False
            self.latest_twist = (0, 0, 0)
            self.last_command_time = 0.0
            self.get_logger().error("Mission action %s: motion stopped and latched" % msg.name)
            return

        if msg.name == "resume_reconciled_phase" and self.mission_stop_latched and self.mission_stop_error_seen:
            try:
                payload = json.loads(msg.payload_json) if msg.payload_json else {}
            except json.JSONDecodeError:
                self.get_logger().error("Rejected malformed mission recovery action JSON")
                return
            target = payload.get("state") if isinstance(payload, dict) else None
            if isinstance(target, str) and target not in {
                    "BOOT", "ERROR", "EMERGENCY_STOP", "MATCH_ENDED", "MISSION_COMPLETE"}:
                self.mission_resume_state = target

    def on_mission_state(self, msg):
        if not self.mission_stop_latched:
            return
        if msg.state == "ERROR":
            self.mission_stop_error_seen = True
            return
        if (self.mission_stop_error_seen and self.mission_resume_state is not None and
                msg.state == self.mission_resume_state):
            self.mission_recovery_confirmed = True
            self._maybe_clear_mission_stop()

    def _maybe_clear_mission_stop(self):
        if (self.mission_stop_latched and self.mission_stop_error_seen and
                self.mission_recovery_confirmed and self.mission_disable_seen):
            self.mission_stop_latched = False
            self.get_logger().warning(
                "Task Manager recovery reconciled; bridge remains disarmed until /br/enable=true")

    def _publish_record(self, record):
        message = String()
        message.data = json.dumps(record, separators=(",", ":"))
        self.status_pub.publish(message)

    def _sync_sequence_from_telemetry(self, values):
        accepted = values.get("accepted_command_seq")
        if accepted is not None and not self.sequence_synced:
            self.sequence = (int(accepted) + 1) & 0xFFFF
            self.sequence_synced = True
            self.get_logger().info("Synchronized command sequence from STM32 telemetry")

    def on_pneumatic_command(self, msg):
        now = time.monotonic()
        if (not self.enabled or not self.ack_seen or self.link_fault_latched or
                now - self.last_successful_ack_time >= self.ack_timeout):
            self._publish_record({
                "type": "ACTUATOR_REJECTED", "reason": "bridge_disarmed_or_ack_stale",
                "mechanism_id": int(msg.mechanism_id), "action": int(msg.action),
            })
            return

        sequence = self.sequence
        self.sequence = (self.sequence + 1) & 0xFFFF
        try:
            data = encode_pneumatic_command(
                sequence, int(msg.mechanism_id), int(msg.action), int(msg.timeout_ms))
        except PacketError as exc:
            self._publish_record({"type": "ACTUATOR_REJECTED", "reason": str(exc),
                                  "mechanism_id": int(msg.mechanism_id),
                                  "action": int(msg.action)})
            return

        if not self.pending_acks.add(sequence, now):
            self._latch_link_fault("ACK_WINDOW_FULL", "could not track pneumatic command")
            return
        try:
            self.tx.sendto(data, self.stm32)
        except OSError as exc:
            self.pending_acks.acknowledge(sequence)
            self._latch_link_fault("UDP_SEND", str(exc))
            return
        self._publish_record({"type": "COMMAND_SENT", "command_id": int(CommandId.ACTUATOR),
                              "sequence": sequence,
                              "mechanism_id": int(msg.mechanism_id),
                              "action": int(msg.action), "timeout_ms": int(msg.timeout_ms),
                              "physical_mapping": "uncommissioned"})

    def on_sky_servo_command(self, msg):
        now = time.monotonic()
        if (not self.enabled or not self.ack_seen or self.link_fault_latched or
                now - self.last_successful_ack_time >= self.ack_timeout):
            self._publish_record({"type": "SERVO_REJECTED", "servo": "sky",
                                  "reason": "bridge_disarmed_or_ack_stale"})
            return

        sequence = self.sequence
        self.sequence = (self.sequence + 1) & 0xFFFF
        try:
            data = encode_servo_command(sequence, int(msg.data), sky=True)
        except (PacketError, ValueError) as exc:
            self._publish_record({"type": "SERVO_REJECTED", "servo": "sky",
                                  "reason": str(exc)})
            return
        if not self.pending_acks.add(sequence, now):
            self._latch_link_fault("ACK_WINDOW_FULL", "could not track Sky servo command")
            return
        try:
            self.tx.sendto(data, self.stm32)
        except OSError as exc:
            self.pending_acks.acknowledge(sequence)
            self._latch_link_fault("UDP_SEND", str(exc))
            return
        self._publish_record({"type": "COMMAND_SENT", "command_id": int(CommandId.SERVO_SKY),
                              "sequence": sequence, "servo": "sky",
                              "angle_deg": int(msg.data)})

    def _latch_link_fault(self, code, detail):
        if not self.link_fault_latched:
            self.get_logger().error("STM32 link fault %s: %s; motion disabled" % (code, detail))
            message = String()
            message.data = json.dumps({"source": "udp_bridge", "fault": code,
                                       "detail": detail}, separators=(",", ":"))
            self.fault_pub.publish(message)
            self.pending_acks.clear()
            self.last_successful_ack_time = 0.0
        self.link_fault_latched = True
        self.enabled = False
        self.ack_seen = False
        self.latest_twist = (0, 0, 0)

    def on_timer(self):
        self._drain()
        now = time.monotonic()
        ack_stream_stale = (self.last_ack_time > 0.0 and
                            now - self.last_ack_time >= self.link_timeout)
        if (not self.ack_seen and not self.startup_wait_warned and
                now - self.link_start_time >= self.startup_wait_timeout):
            self.startup_wait_warned = True
            self.get_logger().warning(
                "Still waiting for first STM32 ACK; bridge remains disarmed")
        if (not self.link_fault_latched and self.ack_seen and ack_stream_stale):
            self._latch_link_fault(
                "ACK_HEARTBEAT_TIMEOUT",
                "no STM32 ACK for %.0f ms" % (self.link_timeout * 1000.0))
        expired = self.pending_acks.expired(now, self.ack_timeout)
        if expired:
            self._latch_link_fault("ACK_TIMEOUT", "no ACK for command sequences %s" % expired)
        if len(self.pending_acks.pending) >= self.pending_acks.capacity:
            self.pending_acks.clear()
            self._latch_link_fault("ACK_WINDOW_FULL", "four commands are awaiting ACK")
        motion_valid = (self.enabled and self.ack_seen and not self.link_fault_latched and
                        self.sequence_synced and
                        self.last_command_time > 0 and
                        now - self.last_command_time <= self.command_timeout)
        # A zero-velocity state holds the wheels without invoking the firmware's
        # emergency STOP. Reserve STOP for an explicit latched mission/link fault.
        hard_stop = (self.link_fault_latched or self.mission_stop_latched or
                     not self.sequence_synced)
        command_id = CommandId.STOP if hard_stop else CommandId.MOTION
        payload = b"" if hard_stop else struct.pack("<iii", 0, 0, 0)
        if motion_valid and not hard_stop:
            # The verified wheel layout does not support lateral commands yet.
            vx, vy, wz = self.latest_twist
            if vy != 0:
                self.get_logger().warning("Rejecting lateral /cmd_vel until drivetrain is confirmed")
                vx, wz = 0, 0
            else:
                vx = max(-600, min(600, vx))
                wz = max(-1500, min(1500, wz))
            payload = struct.pack("<iii", vx, 0, wz)
        packet_sequence = 0 if not self.sequence_synced else self.sequence
        packet = Packet(MessageType.COMMAND, packet_sequence, command_id, payload)
        if self.sequence_synced:
            self.sequence = (self.sequence + 1) & 0xFFFF
        try:
            self.tx.sendto(encode(packet), self.stm32)
            # MOTION is a latest-value stream at 50 Hz; tracking every ACK
            # would fill the small one-shot command window during packet loss.
        except (OSError, PacketError) as exc:
            self._latch_link_fault("UDP_SEND", str(exc))

    def _drain(self):
        for port, sock in self.rx:
            while True:
                try:
                    data, peer = sock.recvfrom(512)
                except BlockingIOError:
                    break
                except OSError as exc:
                    self.get_logger().error("UDP/%d receive failed: %s" % (port, exc))
                    break
                # Only trust telemetry, ACK and fault envelopes from the configured
                # STM32 host. UDP source ports may vary across firmware stacks.
                if peer[0] != self.stm32[0]:
                    continue
                try:
                    packet = decode(data)
                    record = {"port": port, "peer": "%s:%d" % peer,
                              "type": packet.message_type.name,
                              "sequence": packet.sequence,
                              "command_id": packet.command_id,
                              "payload_hex": packet.payload.hex()}
                    if packet.message_type == MessageType.TELEMETRY:
                        values = decode_telemetry_v1(packet.payload)
                        self._sync_sequence_from_telemetry(values)
                        record.update(values)
                        telemetry = telemetry_to_message(values, self.get_clock().now().to_msg())
                        self.telemetry_pub.publish(telemetry)
                    if packet.message_type == MessageType.ACK:
                        acknowledged, result_code, firmware_tick = struct.unpack("<HHI", packet.payload)
                        record.update({"acknowledged_sequence": acknowledged,
                                       "result_code": result_code,
                                       "firmware_tick_ms": firmware_tick})
                        matched = self.pending_acks.acknowledge(acknowledged)
                        if not matched:
                            self.get_logger().warning("ACK references unknown sequence %d" % acknowledged)
                        if result_code == 0:
                            # Periodic MOTION ACKs are intentionally not stored
                            # in the one-shot ACK window, but still prove link health.
                            self.ack_seen = True
                            self.last_ack_time = time.monotonic()
                            self.last_successful_ack_time = self.last_ack_time
                        elif matched or packet.command_id == CommandId.MOTION:
                            self.last_ack_time = time.monotonic()
                            self._latch_link_fault("COMMAND_REJECTED", "STM32 result_code=%d for sequence=%d" % (result_code, acknowledged))
                    elif packet.message_type == MessageType.FAULT:
                        fault_code, source_id, related_sequence, firmware_tick = struct.unpack("<HHHI", packet.payload)
                        record.update({"fault_code": fault_code, "source_id": source_id,
                                       "related_sequence": related_sequence,
                                       "firmware_tick_ms": firmware_tick})
                        self._latch_link_fault("STM32_FAULT_%d" % fault_code,
                                               "source=%d related_sequence=%d" % (source_id, related_sequence))
                        typed_fault = fault_to_message(
                            fault_code, source_id, related_sequence, firmware_tick,
                            self.get_clock().now().to_msg())
                        self.typed_fault_pub.publish(typed_fault)
                    self._publish_record(record)
                    if packet.message_type == MessageType.FAULT:
                        message = String()
                        message.data = json.dumps(record, separators=(",", ":"))
                        self.fault_pub.publish(message)
                except PacketError as exc:
                    # The current firmware still emits its pre-v1 encoder datagram
                    # and text status during migration; expose those as legacy data.
                    if (port == int(self.get_parameter("telemetry_port").value) and
                            len(data) == 28 and data[:2] == b"RB" and
                            data[2] == 1 and data[3] == 28):
                        seq, tick = struct.unpack_from("<II", data, 4)
                        counts = struct.unpack_from("<iiii", data, 12)
                        legacy = {"port": port, "peer": "%s:%d" % peer,
                                  "type": "LEGACY_ENCODER", "sequence": seq,
                                  "firmware_tick_ms": tick, "counts": counts}
                        message = String()
                        message.data = json.dumps(legacy, separators=(",", ":"))
                        self.status_pub.publish(message)
                    elif port == int(self.get_parameter("status_port").value) and not data.startswith(b"BR"):
                        legacy = {"port": port, "peer": "%s:%d" % peer,
                                  "type": "LEGACY_STATUS",
                                  "text": data.decode("utf-8", errors="replace")}
                        message = String()
                        message.data = json.dumps(legacy, separators=(",", ":"))
                        self.status_pub.publish(message)
                    else:
                        self.get_logger().warning("Rejected malformed UDP/%d packet: %s" % (port, exc))

    def destroy_node(self):
        try:
            stop = encode(Packet(MessageType.COMMAND, self.sequence, CommandId.STOP))
            self.tx.sendto(stop, self.stm32)
        except OSError:
            pass
        self.tx.close()
        for _, sock in self.rx:
            sock.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = UdpBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
