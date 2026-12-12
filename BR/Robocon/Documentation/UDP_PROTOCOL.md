# BR MiniPC ↔ STM32 UDP protocol — target specification

**Status: partial implementation.** C/Python framing, CRC, command validation,
sequence handling, duplicate ACK cache, ACK/FAULT envelope, fixed 49-byte
telemetry transmit path and MiniPC telemetry decoding are implemented. STM32
accepts v1 STOP, MOTION, camera servo (whole-degree resolution) and stair climb
while retaining legacy commands. The legacy text actions `GAP_EARTH`,
`GAP_SKY`, `GAP_MUSTIKA`, `THA_EARTH`, `THA_SKY`, and `THA_MUSTIKA` now start
limit-confirmed two-cylinder sequences when the compile-time commissioning
gate is enabled. The default build leaves that gate off and rejects them.
The version 1 generic `ACTUATOR` payload remains unsupported and must not be
used as a pneumatic command yet. Do not treat a successful build as a
hardware/network test.

## Network endpoints

| Direction | UDP endpoint | Purpose |
| --- | --- | --- |
| MiniPC → STM32 | `192.168.10.1:5005` | All typed commands: motion, stop, servo, stepper, pneumatic, test |
| STM32 → MiniPC | MiniPC `192.168.10.2:5001` | Periodic telemetry/sensor snapshots and heartbeat |
| STM32 → MiniPC | MiniPC `192.168.10.2:5002` | Command ACK, actuator completion, and FAULT events |

The current firmware accepts command and legacy-servo datagrams only from the
configured MiniPC address `192.168.10.2`; packets from other source IPs are
dropped before peer registration, queuing, or output changes. Keep the static
STM32 IP `192.168.10.1/24` and verify that the MiniPC interface uses
`192.168.10.2` before connecting. This address check is a source filter, not
cryptographic authentication; keep the robot link isolated from untrusted
networks.
Servo packets move into the typed 5005 command stream in the target protocol;
port 5006 remains legacy-only during migration.

## Datagram envelope (little-endian)

Every packet has a 12-byte header, `payload_length` payload bytes, and a 2-byte
CRC trailer. Maximum datagram size is 128 bytes.

| Offset | Width | Field |
| ---: | ---: | --- |
| 0 | 2 | Magic ASCII `BR` (`0x42 0x52`) |
| 2 | 1 | Protocol version, initially `1` |
| 3 | 1 | Message type: COMMAND=1, TELEMETRY=2, ACK=3, FAULT=4 |
| 4 | 2 | Sequence number; increments per sender and wraps modulo 65536 |
| 6 | 2 | Command/event ID |
| 8 | 2 | Payload length in bytes |
| 10 | 2 | Flags; must be zero in version 1 |
| 12 | N | Payload |
| 12+N | 2 | CRC-16/CCITT-FALSE over header and payload (poly 0x1021, init 0xFFFF, refin/refout false, xorout 0) |

Reject wrong magic/version/type, unknown command, nonzero reserved flags,
length mismatch, oversize datagram, invalid enum/range, CRC mismatch, or stale
sequence. STM32 caches the last four executed command ACK results; recent
duplicates are acknowledged without re-execution. Older stale sequences receive
BAD_STATE. A forward sequence gap is accepted as UDP packet loss; the current
command becomes the new sequence watermark. STOP is executed even when its
sequence is duplicate or stale, and never moves the watermark backwards.

## Version 1 command payloads

| Command ID | Name | Payload |
| ---: | --- | --- |
| 1 | STOP | Empty; immediately command zero wheel speed and cancel motion output |
| 2 | MOTION | Three signed int32 values: `vx_mm_s`, `vy_mm_s`, `wz_mrad_s` |
| 3 | SERVO_CAMERA | uint16 angle in centidegrees; current driver accepts integral degrees only |
| 4 | SERVO_SKY | uint16 angle in centidegrees; unavailable until hardware allocation is confirmed |
| 5 | STEPPER_CLIMB | Empty |
| 6 | ACTUATOR | Target payload: uint8 mechanism ID, uint8 action (extend/retract), uint16 timeout_ms. Framing validator accepts this shape; current STM32 still returns `UNSUPPORTED`. Use legacy text action commands only after the commissioning gate and hardware checks. |
| 7 | TASK_CONTROL | uint8 operation (start/pause/resume/cancel), uint8 strategy ID |
| 8 | TEST_MODE | uint8 enable; rejected unless physical outputs are explicitly interlocked for test |

The MiniPC ROS bridge forwards `PneumaticCommand` on `/br/actuator/pneumatic`
using `mechanism_id` 1..6, `action` 1=extend / 2=retract, and `timeout_ms`.
This version 1 route is still unsupported by STM32. The legacy text actions
run the full pickup/drop sequence and emit `ACT_BUSY:<action>` followed by
`ACT_DONE:<action>` only after endpoint confirmation, or `ACT_FAULT:*` on a
latched stroke/switch fault. `PNEUMATIC_IO_COMMISSIONED` defaults to 0, so
commands return `ACT_REJECTED:NOT_COMMISSIONED` until the physical driver and
switch polarity are checked. An ACK never indicates that a cylinder moved or
reached a limit.

The MiniPC uses ROS `Twist` units m/s and rad/s, converted to millimeters/s and
milliradians/s before packing. `vy` remains rejected until wheel layout proves
lateral motion is supported. Do not choose Mecanum equations before geometry
and motor order are measured.

## ACK, telemetry, and FAULT

ACK payload: `uint16 acknowledged_sequence`, `uint16 result_code`, `uint32
firmware_tick_ms`. Result codes include OK, BUSY, BAD_VALUE, BAD_STATE,
UNSUPPORTED, SAFETY_STOP, and INTERNAL_ERROR. A successful ACK means accepted
or dispatched as specified by the result; physical actuator completion is a
separate event. When a direct actuator request is queued behind an active
stroke, ACK OK and `ACT_QUEUED` report queue acceptance only. `ACT_DONE:*` or
`ACT_FAULT:*` reports the later physical outcome.

FAULT payload: `uint16 fault_code`, `uint16 source_id`, `uint16 related_sequence`,
`uint32 firmware_tick_ms`. Faults include command watchdog, queue overflow,
UART transmit failure, invalid limit combination, actuator timeout, sensor
staleness, and emergency stop. The fault channel is latched until an explicit
safe clear command and valid hardware conditions.

TELEMETRY payload version 1 is 49 bytes, little-endian: uint32 uptime_ms,
uint32 accepted_command_seq, uint16 robot_state, uint16 safety_flags,
uint16 validity_flags, 3x int32 body velocity in mm/s and mrad/s, 4x int32
encoder counts, uint16 range_mm, uint16 IMU yaw centidegrees, uint16 12-bit
cylinder limit mask, uint8 4-bit stepper limit mask. `validity_flags` bits 0–6
mean body velocity, encoder counts, range, IMU yaw, cylinder limits, stepper
limits and accepted v1 sequence are valid. Values whose validity bit is clear
must be zero and must not be treated as measurements. State IDs: 0=IDLE,
1=MOTION, 2=STEPPER, 3=FAULT_INDICATOR. Safety bits: 0=MOTION_ACTIVE,
1=MOTION_WATCHDOG_STOPPED, 2=STEPPER_ACTIVE, 3=FAULT_LED_ACTIVE,
4=SAFETY_INTERLOCK_LATCHED.

Current firmware marks encoder counters and the four configured stepper limit
inputs valid. Range becomes valid only after HC-SR04 is enabled by the existing
stepper flow and a valid sample is at most 200 ms old. Body velocity, IMU yaw,
cylinder limit mask, and accepted-command sequence before the first v1 command
are invalid and serialized as zero. Stepper input polarity/wiring and range
calibration have not been physically verified; validity describes firmware
observations, not bench-confirmed calibration.

## Timing and safety

- MiniPC sends a heartbeat command at least every 100 ms while the robot is
  enabled. STM32 stops both Hoverboards after 300 ms without valid motion or
  heartbeat; stop must not depend on ROS process cleanup.
- Typed commands receive an ACK while the link is healthy. The duplicate ACK
  cache holds the last four command results; newer sequence values are accepted
  across UDP packet loss, while stale values are rejected. STOP always executes
  regardless of a sequence gap.
- The legacy pneumatic sequence has a compile-time stroke timeout,
  paired-coil interlock and limit completion, but it is gated off by default.
  The v1 payload timeout is still syntax-only; v1 ACTUATOR commands are
  unsupported. Actuator status/fault strings travel on UDP 5002, not as the v1
  binary FAULT envelope.
- Stop/emergency stop has priority over queued motion and actuator starts.
- Link timeout, malformed packets, and CRC failure never trigger an output.
- Initial output state is all motors stopped, valves de-energized, and servo
  commands held at configured safe angles.
- The MiniPC bridge permits nonzero motion only after a successful STM32 ACK.
  ACK timeout, nonzero result, or FAULT latches the motion gate off until the
  operator toggles enable off and restores a fresh successful ACK.

## Migration and tests

The framing, STOP/ACK/FAULT and telemetry golden vectors are shared by C and
Python. Run the pneumatic state-machine test with
`./Tests/run_actuator_fsm_test.sh` and the protocol test with
`./Tests/run_protocol_v1_test.sh`;
MiniPC protocol and ROS conversion tests live in `ros2_ws/src/br_udp_bridge`.
The firmware host test covers framing/CRC, sequence logic, input validation,
ACK encoding, and telemetry invalid-field handling, but not LwIP receive
callbacks or the source-IP filter at runtime.
Legacy encoder telemetry is sent alongside v1 during migration. A loopback
STM32 simulator and bench network/hardware test are still required. Legacy
parsing remains enabled for rollback; remove it only after a successful
integration run.
