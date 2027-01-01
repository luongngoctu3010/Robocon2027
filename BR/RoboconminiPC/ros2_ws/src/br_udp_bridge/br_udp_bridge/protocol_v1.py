"""Portable BR UDP v1 packet codec shared with the STM32 protocol module."""
from dataclasses import dataclass
from enum import IntEnum
import struct

MAGIC = b"BR"
VERSION = 1
HEADER = struct.Struct("<2sBBHHHH")
CRC = struct.Struct("<H")
MAX_PACKET = 128
MAX_PAYLOAD = MAX_PACKET - HEADER.size - CRC.size
LINEAR_LIMIT_MM_S = 600
ANGULAR_LIMIT_MRAD_S = 1500
TELEMETRY_V1_SIZE = 49
TELEMETRY_VALID = {"body_velocity": 1 << 0, "encoders": 1 << 1,
                   "range": 1 << 2, "imu_yaw": 1 << 3,
                   "cylinder_limits": 1 << 4, "stepper_limits": 1 << 5,
                   "accepted_sequence": 1 << 6,
                   "object_presence": 1 << 7}


class MessageType(IntEnum):
    COMMAND = 1
    TELEMETRY = 2
    ACK = 3
    FAULT = 4


class CommandId(IntEnum):
    STOP = 1
    MOTION = 2
    SERVO_CAMERA = 3
    SERVO_SKY = 4
    STEPPER_CLIMB = 5
    ACTUATOR = 6
    TASK_CONTROL = 7
    TEST_MODE = 8


@dataclass(frozen=True)
class Packet:
    message_type: MessageType
    sequence: int
    command_id: int
    payload: bytes = b""
    flags: int = 0


class PacketError(ValueError):
    """The packet is malformed, unsupported, or carries an invalid value."""


class AckWindow:
    """Bounded set of command sequences waiting for STM32 ACKs."""

    def __init__(self, capacity: int = 4):
        if capacity <= 0:
            raise ValueError("ACK window capacity must be positive")
        self.capacity = capacity
        self.pending: dict[int, float] = {}

    def add(self, sequence: int, sent_at: float) -> bool:
        if not 0 <= sequence <= 0xFFFF or sequence in self.pending:
            return False
        if len(self.pending) >= self.capacity:
            return False
        self.pending[sequence] = sent_at
        return True

    def acknowledge(self, sequence: int) -> bool:
        if sequence not in self.pending:
            return False
        del self.pending[sequence]
        return True

    def expired(self, now: float, timeout: float) -> list[int]:
        expired = [sequence for sequence, sent_at in self.pending.items()
                   if now - sent_at >= timeout]
        for sequence in expired:
            del self.pending[sequence]
        return expired

    def clear(self) -> None:
        self.pending.clear()


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def validate_command(command_id: int, payload: bytes) -> None:
    try:
        command = CommandId(command_id)
    except ValueError as exc:
        raise PacketError("unknown command id") from exc

    if command in (CommandId.STOP, CommandId.STEPPER_CLIMB):
        valid = len(payload) == 0
    elif command == CommandId.MOTION:
        valid = len(payload) == 12
        if valid:
            vx, vy, wz = struct.unpack("<iii", payload)
            valid = abs(vx) <= LINEAR_LIMIT_MM_S and vy == 0 and abs(wz) <= ANGULAR_LIMIT_MRAD_S
    elif command in (CommandId.SERVO_CAMERA, CommandId.SERVO_SKY):
        valid = len(payload) == 2 and struct.unpack("<H", payload)[0] <= 18000
    elif command == CommandId.ACTUATOR:
        valid = len(payload) == 4
        if valid:
            mechanism, action, timeout_ms = struct.unpack("<BBH", payload)
            valid = 1 <= mechanism <= 6 and action in (1, 2) and timeout_ms > 0
    elif command == CommandId.TASK_CONTROL:
        valid = len(payload) == 2 and payload[0] in (1, 2, 3, 4)
    elif command == CommandId.TEST_MODE:
        valid = len(payload) == 1 and payload[0] in (0, 1)
    else:
        valid = False

    if not valid:
        raise PacketError("invalid payload for command")


def encode_servo_command(sequence: int, angle_deg: int, *, sky: bool = False) -> bytes:
    """Encode a camera- or Sky-orientation MG995 angle (whole degrees)."""
    if type(sequence) is not int or not 0 <= sequence <= 0xFFFF:
        raise PacketError("sequence out of range")
    if type(angle_deg) is not int or not 0 <= angle_deg <= 180:
        raise PacketError("servo angle must be an integer in 0..180 degrees")
    command = CommandId.SERVO_SKY if sky else CommandId.SERVO_CAMERA
    return encode(Packet(MessageType.COMMAND, sequence, command,
                         struct.pack("<H", angle_deg * 100)))


def encode_pneumatic_command(sequence: int, mechanism_id: int,
                             action: int, timeout_ms: int) -> bytes:
    """Encode one explicit logical channel command; it assigns no hardware map."""
    values = (sequence, mechanism_id, action, timeout_ms)
    if any(type(value) is not int for value in values):
        raise PacketError("pneumatic command fields must be integers")
    if not 0 <= sequence <= 0xFFFF:
        raise PacketError("sequence out of range")
    if not 1 <= mechanism_id <= 6:
        raise PacketError("mechanism_id must select a logical channel in 1..6")
    if action not in (1, 2):
        raise PacketError("pneumatic action must be 1=extend or 2=retract")
    if not 1 <= timeout_ms <= 0xFFFF:
        raise PacketError("timeout_ms must be in 1..65535")
    payload = struct.pack("<BBH", mechanism_id, action, timeout_ms)
    return encode(Packet(MessageType.COMMAND, sequence, CommandId.ACTUATOR, payload))


def encode(packet: Packet) -> bytes:
    if not 0 <= packet.sequence <= 0xFFFF:
        raise PacketError("sequence out of range")
    if not 0 <= packet.command_id <= 0xFFFF:
        raise PacketError("command id out of range")
    if packet.flags != 0:
        raise PacketError("reserved flags must be zero")
    if len(packet.payload) > MAX_PAYLOAD:
        raise PacketError("payload too large")
    try:
        message_type = MessageType(packet.message_type)
    except ValueError as exc:
        raise PacketError("unknown message type") from exc
    if message_type == MessageType.COMMAND:
        validate_command(packet.command_id, packet.payload)
    elif message_type == MessageType.TELEMETRY and len(packet.payload) != TELEMETRY_V1_SIZE:
        raise PacketError("telemetry v1 payload must be 49 bytes")
    elif message_type == MessageType.ACK and len(packet.payload) != 8:
        raise PacketError("ACK payload must be 8 bytes")
    elif message_type == MessageType.FAULT and len(packet.payload) != 10:
        raise PacketError("FAULT payload must be 10 bytes")

    header = HEADER.pack(
        MAGIC, VERSION, int(message_type), packet.sequence,
        packet.command_id, len(packet.payload), packet.flags,
    )
    body = header + packet.payload
    return body + CRC.pack(crc16_ccitt_false(body))


def decode(data: bytes) -> Packet:
    if not HEADER.size + CRC.size <= len(data) <= MAX_PACKET:
        raise PacketError("invalid datagram length")
    magic, version, message_type, sequence, command_id, payload_length, flags = HEADER.unpack_from(data)
    if magic != MAGIC:
        raise PacketError("bad magic")
    if version != VERSION:
        raise PacketError("unsupported version")
    try:
        message_type = MessageType(message_type)
    except ValueError as exc:
        raise PacketError("unknown message type") from exc
    if flags != 0:
        raise PacketError("reserved flags must be zero")
    if len(data) != HEADER.size + payload_length + CRC.size:
        raise PacketError("payload length mismatch")
    expected_crc = CRC.unpack_from(data, len(data) - CRC.size)[0]
    if crc16_ccitt_false(data[:-CRC.size]) != expected_crc:
        raise PacketError("CRC mismatch")
    payload = data[HEADER.size:-CRC.size]
    if message_type == MessageType.COMMAND:
        validate_command(command_id, payload)
    elif message_type == MessageType.TELEMETRY and len(payload) != TELEMETRY_V1_SIZE:
        raise PacketError("telemetry v1 payload must be 49 bytes")
    elif message_type == MessageType.ACK and len(payload) != 8:
        raise PacketError("ACK payload must be 8 bytes")
    elif message_type == MessageType.FAULT and len(payload) != 10:
        raise PacketError("FAULT payload must be 10 bytes")
    return Packet(message_type, sequence, command_id, payload, flags)


def decode_telemetry_v1(payload: bytes) -> dict:
    """Decode the fixed v1 snapshot; unavailable measurements become None."""
    if len(payload) != TELEMETRY_V1_SIZE:
        raise PacketError("telemetry v1 payload must be 49 bytes")
    uptime, accepted, state, safety, valid = struct.unpack_from("<IIHHH", payload)
    if state > 3 or valid & ~0xFF or safety & ~0x1F:
        raise PacketError("reserved telemetry state/flags are set")
    body = struct.unpack_from("<iii", payload, 14)
    encoders = struct.unpack_from("<iiii", payload, 26)
    range_mm, yaw = struct.unpack_from("<HH", payload, 42)
    packed_limit_mask = struct.unpack_from("<H", payload, 46)[0]
    cylinder_mask = packed_limit_mask & 0x0FFF
    object_mask = (packed_limit_mask >> 12) & 0x07
    stepper_mask = payload[48]
    if packed_limit_mask & 0x8000 or stepper_mask & 0xF0:
        raise PacketError("telemetry limit mask out of range")
    return {
        "uptime_ms": uptime,
        "accepted_command_seq": accepted if valid & TELEMETRY_VALID["accepted_sequence"] else None,
        "robot_state": state, "safety_flags": safety, "validity_flags": valid,
        "body_velocity": body if valid & TELEMETRY_VALID["body_velocity"] else None,
        "encoder_counts": encoders if valid & TELEMETRY_VALID["encoders"] else None,
        "range_mm": range_mm if valid & TELEMETRY_VALID["range"] else None,
        "imu_yaw_centideg": yaw if valid & TELEMETRY_VALID["imu_yaw"] else None,
        "cylinder_limit_mask": cylinder_mask if valid & TELEMETRY_VALID["cylinder_limits"] else None,
        "stepper_limit_mask": stepper_mask if valid & TELEMETRY_VALID["stepper_limits"] else None,
        "object_presence_mask": object_mask if valid & TELEMETRY_VALID["object_presence"] else None,
    }
