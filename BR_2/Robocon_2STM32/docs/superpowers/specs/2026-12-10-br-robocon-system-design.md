# BR Robocon 2027 software architecture

## Goal

Build a testable BR software system with MiniPC/ROS 2 owning perception,
navigation and strategy, and STM32F767ZI owning deterministic motor, stepper,
servo, pneumatic and safety I/O. They communicate through a versioned,
validated Ethernet UDP interface.

## Components and boundaries

- `br_interfaces`: messages/actions for detections, robot state, actuator state,
  faults and task requests.
- `br_camera` / `br_vision`: Astra RGB-D ingestion, synchronized timestamps,
  Earth/Sky/Mustika detection and 3-D target estimates.
- `br_lidar`: validated driver for the actual installed LiDAR model.
- `br_localization` / `br_slam` / `br_navigation`: sensor transforms, odometry,
  mapping/localization and Nav2 goals. Wheel geometry must be measured before
  selecting a kinematic model.
- `br_udp_bridge`: typed protocol encoder/decoder, retries, sequence tracking,
  heartbeat, ACK/FAULT translation and ROS topics/actions.
- `br_task_manager`: rule-aware state machine. It never drives GPIO directly.
- STM32 application modules: communication, motion, hoverboard links, stepper,
  two servos, six double-coil valves, sensors, safety and task-command dispatch.

## Data flow

Camera/LiDAR/IMU and encoders feed perception and localization. Nav2 emits a
`Twist`; task manager combines navigation goals with block/actuator actions.
The UDP bridge translates those into a sequence-numbered packet. STM32 checks
CRC, sequence, state, limits and safety interlocks before accepting the
command. ACK confirms acceptance; separate state/telemetry confirms progress.
On disconnect or stop, STM32 independently zeros wheel commands and drops
actuator outputs to their configured safe state.

## Protocol direction

Version 1 uses UDP 5005 for typed MiniPC commands, UDP 5001 for telemetry and
sensor snapshots, and UDP 5002 for command ACK, actuator completion and FAULT.
The packet has magic/version/type/sequence/command/length/flags, payload, and
CRC-16/CCITT-FALSE. Full field widths and state rules are specified in
`Documentation/UDP_PROTOCOL.md`. The existing protocol remains active until
both implementations and shared vectors are ready.

## Safety rules

- STOP preempts queued operations.
- Heartbeat loss stops motion; actuator timeouts de-energize both valve coils.
- A double-coil valve's two outputs are mutually exclusive in one central
  valve driver.
- Sensor invalidity is represented explicitly, never converted to a plausible
  zero measurement.
- Limit-switch contradictions, stale sensor data, UART faults and queue overflow
  become latched faults that require explicit safe recovery.
- Physical coil current is never sourced by STM32 GPIO.

## Non-goals until hardware blockers are resolved

No final GPIO map, second servo output, BNO08x configuration, four-wheel
kinematic transform, Hoverboard feedback parser, or valve polarity is asserted
without connector/wiring/firmware evidence. The active `.ioc` is not replaced
or rewritten during initial inventory.

## Validation

Each wire codec has shared C/Python vectors and malformed-packet tests. ROS
packages build independently. Firmware builds with CubeIDE's ARM toolchain.
Simulation covers state transitions and stop/timeout behavior. Physical tests
must separately confirm wheel direction, pneumatic polarity/limits, IMU axes,
camera intrinsics, LiDAR topic/frame, Nucleo bridge state and emergency stop.
