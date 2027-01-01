# MiniPC ↔ STM32F767 protocol

## MiniPC to STM32F767

Send an 8-byte UDP datagram to `192.168.10.1:5005` (the static address in
`Robocon.ioc`). Multi-byte values are little-endian and signed fields use
two's complement.

| Offset | Type | Meaning |
| ---: | --- | --- |
| 0 | `uint16` | Start marker `0xABCD` |
| 2 | `int16` | Angular velocity in milliradians/second; positive turns right (clockwise), negative turns left (counter-clockwise) |
| 4 | `int16` | Linear velocity in millimeters/second |
| 6 | `uint16` | Additive checksum: `(start + angular + linear) & 0xFFFF` |

The firmware accepts angular velocity from `-1500` to `1500` mrad/s and linear
velocity from `-600` to `600` mm/s. These are initial software limits; tune
them to the measured robot and hoverboard response before driving on the floor.
The values are normalized to `-1000..1000` and sent to both hoverboard boards
over USART1 and USART3.

All MiniPC UDP motion senders must use this same field order and additive
checksum. The checksum is the 16-bit wrapped sum of the start marker and the
two signed command values (their two's-complement 16-bit representations).
Do not use the XOR checksum used by the separate hoverboard UART protocol.

## Camera pan servo (MiniPC to STM32F767)

Send a separate 4-byte UDP datagram to `192.168.10.1:5006`. This port is
reserved for the MG995 pan servo and does not change the wheel packet on port
5005.

| Offset | Type | Meaning |
| ---: | --- | --- |
| 0 | `uint8` | Header byte `0x53` (`S`) |
| 1 | `uint8` | Header byte `0x56` (`V`) |
| 2 | `uint8` | Servo angle in degrees, 0–180 |
| 3 | `uint8` | Additive checksum: `(0x53 + 0x56 + angle) & 0xFF` |

The firmware drives PB15/TIM12_CH2 at 50 Hz. The counter is configured for 1
microsecond ticks, with 500–2500 microsecond pulses mapped to 0–180 degrees.
The autonomous scan uses 30–150 degrees to avoid commanding the endpoints.
MG995 has no position feedback, so the commanded angle is an estimate.

The MiniPC listens on UDP 5002 for `SERVO_APPLIED:<angle>` and servo rejection
messages. A valid servo datagram is queued and applied by the main application
loop; the lwIP receive callback does not update PWM directly.

The text datagram `STOP` immediately sends zero speed and zero steering. The
`LEO` raises both rack steppers to their upper end switches and arms HC-SR04
descent after the one-second top settle. `LEO_CAU_THANG` runs the climb
sequence: raise both to their upper switches, advance at the command level
calibrated for 60 mm/s for 2 seconds, reverse the front stepper to its lower
switch, wait 2 seconds, then reverse the rear stepper to its lower switch.
HC-SR04 is re-enabled only after the complete `LEO_CAU_THANG` sequence.
`NANG_THAN` raises both steppers with HC-SR04 disabled; `HA_THAN` lowers both
to their bottom switches with HC-SR04 disabled. `NANG_TRUOC`, `NANG_SAU`,
`HA_TRUOC`, and `HA_SAU` move a single rack motor to its requested limit.
`XUONG` starts the same automatic sequence as the HC-SR04 trigger and requires
each stepper to be at one of its end switches. On three fresh HC-SR04 samples
above 35 cm, STM32 raises front motor 1 to its upper switch, advances the robot
at the command level calibrated for 60 mm/s for 2 seconds, raises rear motor 2
to its upper switch, then reverses both steppers together until both lower
switches activate. The robot stops after the two-second advance; bridge zero
setpoints are treated as keepalives and do not overwrite its local UART drive.
If no valid MiniPC control packet arrives for 350 ms during any active stair or
actuator operation, STM32 aborts the local sequence and reports a link fault. Status is
`ACT_BUSY:XUONG`, `ACT_STEP:XUONG_FRONT_TOP`,
`ACT_STEP:XUONG_REAR_TOP`, then `ACT_DONE:XUONG`; endpoint or UART failure
reports `ACT_FAULT:*`. `GAP_EARTH`, `GAP_SKY`, `GAP_MUSTIKA`, `THA_EARTH`,
`THA_SKY`, and `THA_MUSTIKA` start the corresponding two-cylinder sequences.
With commissioned wiring, pickup closes the grip cylinder then raises the
lift cylinder; placement lowers the lift cylinder then opens the grip. They
are rejected by default with `ACT_REJECTED:NOT_COMMISSIONED` until
`PNEUMATIC_IO_COMMISSIONED` is enabled after wiring and polarity checks.
Accepted actions report `ACT_BUSY:<command>` first and report
`ACT_DONE:<command>` only after both required end switches are reached. Stroke
timeout and contradictory switches turn valve outputs off and latch an
actuator fault until reset. Legacy `GAP` and `THA` text commands were removed.
Successful `THA_EARTH` completions are counted in STM32 RAM from boot. Earth
drops 1 and 3 use the normal actuator sequence. Before Earth drops 2 and 4,
STM32 raises both body steppers until both upper limit switches are active
(or reuses an already-confirmed top position after `NANG_THAN`),
performs the normal Earth placement sequence, then reverses both steppers until
both lower limit switches are active. For these stacked drops, the final
`ACT_DONE:THA_EARTH` is sent only after the lower switches confirm the body is
down. `ACT_STEP:EARTH_BODY_TOP`, `ACT_STEP:EARTH_RELEASED_BODY_LOWERING`, and
`ACT_STEP:EARTH_BODY_LOWERING` mark the intermediate steps. STOP
cancels the composite sequence; a stepper or actuator fault prevents a success
status. The counter resets on STM32 reboot, so this automatic numbering assumes
the agreed mission order starts from an empty Earth-drop count.
`AUTO_DOWN_ARM` and `AUTO_DOWN_DISARM` remain unsupported; descent is armed by
`LEO` or after the complete `LEO_CAU_THANG` sequence and is executed locally
by the STM32.

`LEO`, `LEO_CAU_THANG`, and `NANG_THAN` require both bottom switches active and
both top switches inactive. `LEO` and `NANG_THAN` stop after the synchronized
raise; `LEO_CAU_THANG` continues through the timed drive and front/rear lower
sequence before reporting done. HC-SR04 is disabled throughout that climb and
re-enabled after it completes; it is also disabled throughout `NANG_THAN` and
`HA_THAN`. During a stepper stroke or local stair sequence, nonzero MiniPC
velocity packets are rejected; only the local stair sequencer can command its
timed advances. A zero `MOTION` packet bypasses the yaw-rate PID. During the
local timed advance, it does not emit a UART command, preserving the local
forward setpoint.
The step pulse timer is TIM6; TIM2/TIM3/TIM4/TIM8 stay assigned to encoders.

Cylinder and lift limit inputs are configured as pull-ups and assume
normally-closed switches wired to GND, which read high when opened at the
endpoint. Stepper limit changes are debounced for 20 ms before they stop a
motor. Stepper direction, TB6600 enable polarity, and the 60 mm/s timed-drive
calibration must match the actual motor wiring and measured speed.

Outside local stair control, if no nonzero velocity datagram arrives for 300
ms, the firmware sends zero commands to both hoverboards. Independently, any
active stepper or pneumatic routine is aborted if no valid Protocol v1 control
packet arrives for 350 ms. The bridge ACK heartbeat timeout defaults to 350 ms;
its sequence counter synchronizes from STM32 accepted-sequence telemetry after
a bridge restart. A `STOP` also disarms a pending HC-SR04 descent trigger.

## Sky orientation servo over Protocol v1

`SERVO_SKY` (command ID 4) has the same 2-byte little-endian centidegree payload as the camera servo. The STM32 converts whole-degree values to 500–2500 µs PWM on PA0/TIM5_CH1. The camera MG995 remains on PB15/TIM12_CH2. ROS publishes the Sky angle on `/br/servo/sky/angle` (`std_msgs/UInt8`) through the ACK-tracked UDP bridge; motion must be enabled and STM32 ACKs fresh. Red-face-up angle must be calibrated on the actual Sky gripper before using it in a match.

PA0 was reassigned from the pressure switch to TIM5_CH1; the pressure-switch input is now PB0. Update the physical harness accordingly. PA0/TIM5_CH1 is AF2 on STM32F767 per the [ST STM32F767 datasheet](https://www.st.com/resource/en/datasheet/stm32f767bi.pdf).

## STM32F767 to MiniPC

The MiniPC should listen for UDP datagrams on ports `5001` and `5002`.

Port `5001` sends a 28-byte encoder packet:

| Offset | Type | Meaning |
| ---: | --- | --- |
| 0 | 2 bytes | ASCII `RB` |
| 2 | `uint8` | Version `1` |
| 3 | `uint8` | Packet size `28` |
| 4 | `uint32` | Sequence of last accepted motion command |
| 8 | `uint32` | STM32 tick in milliseconds |
| 12 | `int32` | Front-left cumulative timer counts (TIM2) |
| 16 | `int32` | Front-right cumulative timer counts (TIM3) |
| 20 | `int32` | Rear-left cumulative timer counts (TIM4) |
| 24 | `int32` | Rear-right cumulative timer counts (TIM8) |

Encoder values are raw accumulated timer counts; wheel-distance conversion
requires measured encoder counts per revolution and wheel circumference.

Port `5002` sends short UTF-8 status messages, including `MOTION_APPLIED:n`,
`SERVO_APPLIED:<angle>`, `SERVO_REJECTED:BAD_PACKET`,
`STOP_APPLIED`, `MOTION_TIMEOUT:STOPPED`, `ACT_BUSY:LEO`, `ACT_DONE:LEO`,
`ACT_BUSY:NANG_THAN`, `ACT_DONE:NANG_THAN`, `ACT_BUSY:HA_THAN`,
`ACT_DONE:HA_THAN`, `ACT_STEP:EARTH_BODY_TOP`,
`ACT_STEP:EARTH_RELEASED_BODY_LOWERING`, `ACT_BUSY:NANG_TRUOC`,
`ACT_DONE:NANG_TRUOC`,
`ACT_BUSY:NANG_SAU`, `ACT_DONE:NANG_SAU`, `ACT_BUSY:HA_TRUOC`,
`ACT_DONE:HA_TRUOC`, `ACT_BUSY:HA_SAU`, `ACT_DONE:HA_SAU`,
`ACT_STEP:LEO_BODY_TOP`, `ACT_STEP:LEO_FRONT_BOTTOM`,
`ACT_STEP:LEO_REAR_BOTTOM`, `ACT_DONE:LEO_CAU_THANG`,
`ACT_BUSY:XUONG`, `ACT_STEP:XUONG_FRONT_TOP`,
`ACT_STEP:XUONG_REAR_TOP`, `ACT_DONE:XUONG`,
`ACT_BUSY:GAP_EARTH`, `ACT_DONE:GAP_EARTH`, matching Sky/Mustika and THA
statuses, `ACT_REJECTED:*`, `ACT_ABORTED`, and `ACT_FAULT:*`. The current
firmware uses the 3-second compile-time stroke timeout; v1 ACTUATOR payload
timeout fields do not override it.
`MOTION_APPLIED` means both UART transmissions completed successfully; it does
not confirm that the robot reached a physical position or that either
hoverboard accepted the command.
