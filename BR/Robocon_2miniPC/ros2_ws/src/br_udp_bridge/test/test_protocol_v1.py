import struct
import unittest

from br_udp_bridge.protocol_v1 import (
    AckWindow, CommandId, MessageType, Packet, PacketError, decode, decode_telemetry_v1, encode, encode_pneumatic_command,
)


class ProtocolV1Test(unittest.TestCase):
    def test_stop_packet_matches_c_golden_vector(self):
        packet = Packet(MessageType.COMMAND, 0x1234, CommandId.STOP)
        self.assertEqual(
            encode(packet),
            bytes.fromhex("42 52 01 01 34 12 01 00 00 00 00 00 e7 31"),
        )

    def test_round_trip_motion_with_signed_fields(self):
        payload = struct.pack("<iii", -600, 0, 1500)
        packet = Packet(MessageType.COMMAND, 7, CommandId.MOTION, payload)
        self.assertEqual(decode(encode(packet)), packet)

    def test_rejects_lateral_motion_before_wheel_geometry_is_confirmed(self):
        payload = struct.pack("<iii", 0, 1, 0)
        with self.assertRaises(PacketError):
            encode(Packet(MessageType.COMMAND, 1, CommandId.MOTION, payload))

    def test_rejects_bad_crc_and_wrong_datagram_length(self):
        encoded = bytearray(encode(Packet(MessageType.COMMAND, 1, CommandId.STOP)))
        encoded[-1] ^= 1
        with self.assertRaises(PacketError):
            decode(bytes(encoded))
        with self.assertRaises(PacketError):
            decode(bytes(encoded[:-1]))

    def test_rejects_reserved_flags(self):
        encoded = bytearray(encode(Packet(MessageType.COMMAND, 2, CommandId.STOP)))
        encoded[10] = 1
        with self.assertRaises(PacketError):
            decode(bytes(encoded))

    def test_telemetry_v1_c_golden_vector_and_validity(self):
        payload = bytearray(49)
        struct.pack_into("<IIHHH", payload, 0, 0x01020304, 9, 1, 1, 0x42)
        struct.pack_into("<iiii", payload, 26, -2, 3, 4, 5)
        packet = Packet(MessageType.TELEMETRY, 1, 0, bytes(payload))
        self.assertEqual(encode(packet), bytes.fromhex(
            "42 52 01 02 01 00 00 00 31 00 00 00 04 03 02 01 09 00 00 00 "
            "01 00 01 00 42 00 00 00 00 00 00 00 00 00 00 00 00 00 fe ff "
            "ff ff 03 00 00 00 04 00 00 00 05 00 00 00 00 00 00 00 00 00 "
            "00 e9 cb"))
        decoded = decode_telemetry_v1(decode(encode(packet)).payload)
        self.assertEqual(decoded["accepted_command_seq"], 9)
        self.assertEqual(decoded["encoder_counts"], (-2, 3, 4, 5))
        self.assertIsNone(decoded["range_mm"])
        self.assertIsNone(decoded["body_velocity"])

    def test_telemetry_v1_rejects_bad_size_flags_and_masks(self):
        with self.assertRaises(PacketError):
            encode(Packet(MessageType.TELEMETRY, 1, 0, b"short"))
        payload = bytearray(49)
        struct.pack_into("<HHH", payload, 8, 0, 0, 0x100)
        with self.assertRaises(PacketError):
            decode_telemetry_v1(bytes(payload))
        struct.pack_into("<HHH", payload, 8, 0, 0, 0)
        struct.pack_into("<H", payload, 46, 0x8000)
        with self.assertRaises(PacketError):
            decode_telemetry_v1(bytes(payload))

    def test_telemetry_v1_decodes_object_presence_mask(self):
        payload = bytearray(49)
        struct.pack_into("<HHH", payload, 8, 0, 0, 0x80)
        struct.pack_into("<H", payload, 46, 0x5000)
        decoded = decode_telemetry_v1(bytes(payload))
        self.assertEqual(decoded["object_presence_mask"], 5)
        self.assertIsNone(decoded["cylinder_limit_mask"])

    def test_ack_fault_golden_vectors_match_firmware_layout(self):
        ack = Packet(MessageType.ACK, 1, CommandId.MOTION,
                     struct.pack("<HHI", 0x1234, 0, 0x01020304))
        fault = Packet(MessageType.FAULT, 2, 1,
                       struct.pack("<HHHI", 1, 1, 0x1235, 0x01020304))
        self.assertEqual(encode(ack), bytes.fromhex(
            "42 52 01 03 01 00 02 00 08 00 00 00 34 12 00 00 04 03 02 01 17 02"))
        self.assertEqual(encode(fault), bytes.fromhex(
            "42 52 01 04 02 00 01 00 0a 00 00 00 01 00 01 00 35 12 04 03 02 01 6a 66"))

    def test_ack_and_fault_payload_lengths_are_enforced(self):
        with self.assertRaises(PacketError):
            encode(Packet(MessageType.ACK, 1, CommandId.MOTION, b"bad"))
        with self.assertRaises(PacketError):
            encode(Packet(MessageType.FAULT, 1, 1, b"bad"))
        ack_payload = struct.pack("<HHI", 0x1234, 0, 0x01020304)
        ack_bytes = encode(Packet(MessageType.ACK, 1, CommandId.MOTION, ack_payload))
        self.assertEqual(ack_bytes, bytes.fromhex(
            "42 52 01 03 01 00 02 00 08 00 00 00 34 12 00 00 04 03 02 01 17 02"))
        self.assertEqual(decode(ack_bytes).payload, ack_payload)

    def test_ack_window_bounds_tracks_timeout_duplicate_and_wrap(self):
        window = AckWindow(capacity=2)
        self.assertTrue(window.add(0xFFFF, 1.0))
        self.assertFalse(window.add(0xFFFF, 1.01))
        self.assertTrue(window.add(0, 1.02))
        self.assertFalse(window.add(1, 1.03))
        self.assertEqual(window.expired(1.09, 0.1), [])
        self.assertEqual(window.expired(1.13, 0.1), [0xFFFF, 0])
        self.assertTrue(window.add(1, 2.0))
        self.assertTrue(window.acknowledge(1))
        self.assertFalse(window.acknowledge(1))

    def test_rejects_invalid_actuator_operation(self):
        payload = struct.pack("<BBH", 1, 3, 500)
        with self.assertRaises(PacketError):
            encode(Packet(MessageType.COMMAND, 3, CommandId.ACTUATOR, payload))

    def test_pneumatic_command_has_explicit_channel_action_and_timeout(self):
        data = encode_pneumatic_command(0x1234, 6, 2, 500)
        packet = decode(data)
        self.assertEqual(packet.command_id, CommandId.ACTUATOR)
        self.assertEqual(packet.sequence, 0x1234)
        self.assertEqual(struct.unpack("<BBH", packet.payload), (6, 2, 500))

    def test_pneumatic_command_rejects_unmapped_or_invalid_values(self):
        for values in ((1, 0, 1, 100), (1, 7, 1, 100), (1, 1, 0, 100),
                       (1, 1, 3, 100), (1, 1, 1, 0), (1, 1, 1, 65536),
                       (True, 1, 1, 100)):
            with self.subTest(values=values), self.assertRaises(PacketError):
                encode_pneumatic_command(*values)


if __name__ == "__main__":
    unittest.main()
