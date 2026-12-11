# MiniPC ↔ STM32F767 protocol

## MiniPC to STM32F767

Send an 8-byte UDP datagram to `192.168.10.1:5005` (the static address in
`Robocon.ioc`). Multi-byte values are little-endian and signed fields use
two's complement.

| Offset | Type | Meaning |
| ---: | --- | --- |
| 0 | `uint16` | Start marker `0xABCD` |
| 2 | `int16` | Angular velocity in milliradians/second |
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
MiniPC may send `LEO` or `LEO_CAU_THANG` to begin the two-stepper climb with
HC-SR04 auto-descent enabled at the top, or `NANG_THAN` to climb without
enabling HC-SR04. `GAP_EARTH`, `GAP_SKY`, `GAP_MUSTIKA`, `THA_EARTH`,
`THA_SKY`, and `THA_MUSTIKA` start the corresponding two-cylinder sequences.
With commissioned wiring, pickup closes the grip cylinder then raises the
lift cylinder; placement lowers the lift cylinder then opens the grip. They
are rejected by default with `ACT_REJECTED:NOT_COMMISSIONED` until
`PNEUMATIC_IO_COMMISSIONED` is enabled after wiring and polarity checks.
Accepted actions report `ACT_BUSY:<command>` first and report
`ACT_DONE:<command>` only after both required end switches are reached. Stroke
timeout and contradictory switches turn valve outputs off and latch an
actuator fault until reset. Legacy `GAP` and `THA` text commands were removed, while manual `XUONG`,
`AUTO_DOWN_ARM`, and `AUTO_DOWN_DISARM` remain unsupported. The firmware starts
the descent itself after the HC-SR04 condition is met (`LEO` / `LEO_CAU_THANG`).

`LEO` is accepted only when both bottom limit switches are active and both top
switches are inactive. The firmware drives the stepper outputs on PE4–PE9 and
stops each motor at its own top switch. It waits one second after both switches
confirm the top position, then enables HC-SR04. Three valid measurements above
35 cm start descent; both bottom switches stop the motors. HC-SR04 is disabled
during either stepper movement. While climbing or descending, nonzero velocity
commands are rejected. The step pulse timer is TIM6; TIM2/TIM3/TIM4/TIM8 stay
assigned to encoders.

The lift limit inputs are configured as pull-ups and assume normally-closed
switches wired to GND, which read high when pressed/open at the limit. Stepper
limit changes are debounced for 20 ms before they stop a motor. Stepper
direction and TB6600 enable polarity must match the actual motor wiring and
driver configuration.

If no nonzero velocity datagram arrives for 300 ms, the firmware sends zero
commands to both hoverboards.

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
`STAIR_AUTO_DOWN`, `ACT_BUSY:XUONG`, `ACT_DONE:XUONG`,
`ACT_BUSY:GAP_EARTH`, `ACT_DONE:GAP_EARTH`, matching Sky/Mustika and THA
statuses, `ACT_REJECTED:*`, `ACT_ABORTED`, and `ACT_FAULT:*`. The current
firmware uses the 3-second compile-time stroke timeout; v1 ACTUATOR payload
timeout fields do not override it.
`MOTION_APPLIED` means both UART transmissions completed successfully; it does
not confirm that the robot reached a physical position or that either
hoverboard accepted the command.
