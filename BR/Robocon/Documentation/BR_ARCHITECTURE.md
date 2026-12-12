# BR Robocon 2027 software architecture

This document records the MiniPC + STM32 division shown in the BR block
diagram. It distinguishes intended hardware from functions verified in the
current source tree.

## System view

```mermaid
flowchart LR
  subgraph PC[MiniPC · Ubuntu / ROS 2]
    Astra[Orbbec Astra RGB-D]
    Lidar[LiDAR · intended YDLIDAR A10]
    CameraNode[br_camera]
    Vision[br_vision]
    LidarNode[driver + br_lidar monitor]
    Mission[br_task_manager]
    WheelOdom[/br/odom/wheel · producer pending]
    ImuTopic[/br/imu/data · driver pending]
    Localization[br_localization EKF]
    Slam[br_slam · SLAM Toolbox]
    Nav[br_navigation · Nav2 + waypoint client]
    Bridge[br_udp_bridge]
    Astra --> CameraNode --> Vision
    Lidar --> LidarNode --> Slam --> Nav
    WheelOdom --> Localization
    ImuTopic --> Localization --> Slam
    Vision --> Mission
    Nav --> Mission
  Mission --> Nav
  Mission --> Bridge
  end

  subgraph MCU[STM32F767ZI · NUCLEO-F767ZI]
    UDP[Ethernet RMII / UDP]
    Safety[Safety + command validation]
    Motion[Motion / Hoverboard UART]
    Servo[Servo control]
    Stepper[TB6600 / stepper control]
    Pneumatic[Valve / cylinder control]
    Sensors[BNO08x · HC-SR04 · limit switches]
    UDP --> Safety
    Safety --> Motion
    Safety --> Servo
    Safety --> Stepper
    Safety --> Pneumatic
    Sensors --> Safety
  end

  Bridge <-->|UDP command · telemetry · ACK/FAULT| UDP
  Motion --> HB[2 Hoverboard boards / 4 BLDC]
  Servo --> Servos[MG995 camera + Sky]
  Stepper --> TB[2 TB6600 + 2 stepper motors]
  TB --> Rack[2 gears + 2 rack bars · body lift]
  Pneumatic --> Valves[6 double-coil 5/2 valves + 6 cylinders / 12 coils]
  Valves --> Limits[12 cylinder limits]
  Stepper --> StepLimits[4 stepper limits]
```

## Responsibilities and data flow

| System | Responsibilities | Boundary |
| --- | --- | --- |
| MiniPC | RGB-D capture, block recognition, LiDAR processing, mapping/localization/navigation, strategy state machine, operator diagnostics | Publishes validated motion/task requests; it does not directly drive MCU pins. |
| Ethernet UDP | Carries versioned commands from MiniPC to STM32 and telemetry/ACK/FAULT back | BR v1 bridge currently uses command port 5005 and status/telemetry paths documented in `UDP_PROTOCOL.md`; legacy ports remain for compatibility. |
| STM32 | Validates commands, enforces motion timeout, samples local sensors and controls motor/servo/stepper/pneumatic interfaces. The paired TB6600 motors drive gears and rack bars to lift the body; they do not propel the robot up the Ground-to-L1 ramp. The pneumatic sequencer exists, but its commissioning gate defaults off. A pure fail-closed Safety Manager policy is not yet connected to GPIO or RobotApp. | Owns real-time outputs and must reject invalid/stale commands. E-stop/fault polarity, reset source, hardware watchdog and physical stop chain remain unverified. |
| External drivers | Hoverboard controller boards, TB6600 modules and rated valve drivers switch motor/coil power | MCU GPIO must not drive motor or solenoid loads directly. |

The intended sensor flow is Astra RGB-D and LiDAR into the MiniPC; BNO08x,
HC-SR04, encoder/feedback signals and end switches go to the STM32 unless the
electrical design is later changed. MiniPC decisions cross Ethernet as commands;
STM32 state and faults return to ROS 2 for mission gating.

## Runtime command ownership

There are currently two MiniPC control paths. Only one should be allowed to
send commands to the robot at a time:

| Path | MiniPC process | Wire format | What currently works |
| --- | --- | --- | --- |
| Direct camera test / early strategy | `/home/codientu/Robocon/Robocon.py` | Legacy text and servo datagrams to UDP 5005/5006; reads status on 5002 | Earth RGB-D scan and base motion, MG995 camera pan, text helpers for `GAP_*`, `THA_*`, `NANG_THAN`, `LEO_CAU_THANG`. The pneumatic firmware gate rejects the six block actions by default. |
| ROS 2 BR runtime | `br_bringup` + `br_udp_bridge` | Versioned binary BR v1 over UDP 5005; telemetry/status on 5001/5002 | Motion, stop, camera and Sky servos, six individually addressable pneumatic valves, stepper climb, typed telemetry and ACK/fault routing. The valve gate remains disabled until the MOSFET and switch harness are commissioned. |

Do not launch both command publishers together: both target the same STM32 and
there is no cross-process command arbiter. The STM32 source-IP filter only
checks that datagrams come from `192.168.10.2`; it does not distinguish which
MiniPC process sent them. The bridge's ACK-gated enable policy applies only to
the ROS path. A legacy `sendto()` success or `ACT_BUSY` means a datagram was
sent/accepted, not that a cylinder moved. For pneumatic commands, require the
later `ACT_DONE:<action>` after endpoint completion and confirm the firmware
commissioning flag is intentionally enabled.

## Full control chain

```mermaid
sequenceDiagram
  participant V as Astra / Vision
  participant T as Task Manager
  participant N as Nav2 executor
  participant B as UDP bridge
  participant M as STM32 RobotApp
  participant A as Actuator / Stepper FSM
  V->>T: detections + confidence + calibrated pose
  T->>N: navigate to surveyed transfer/staging pose
  N-->>T: arrival or navigation fault
  T->>B: bounded motion / stop request
  B->>M: versioned motion command (ACK pending)
  M->>M: UART Hoverboard output + local timeout
  M-->>B: ACK / telemetry / FAULT
  T->>A: high-level GAP_* / THA_* action (integration pending)
  A-->>T: ACT_BUSY, then limit-confirmed ACT_DONE or ACT_FAULT
```

Vision and localization must produce measurements with valid timestamps and
calibration before the task manager may use distance or pose. Navigation arrival,
block possession, placement, standing tower state and Mustika stability each
need independent completion evidence. A packet ACK confirms command acceptance
only. STM32 now exposes front/rear rack-limit actions and runs the HC-SR04
descent sequence locally. ROS task-action routing, the MiniPC ascent sequence,
and field validation of the timed descent advances remain to be integrated.

## Current implementation status

- The repository contains two separate project trees: STM32CubeIDE firmware at
  `/home/codientu/STM32CubeIDE/workspace_2.2.0/Robocon` and MiniPC code at
  `/home/codientu/Robocon`. `Robocon.py` remains a separate legacy control path;
  the new ROS 2 workspace does not silently replace it.
- MiniPC BR ROS workspace currently has `br_interfaces`, `br_udp_bridge`,
  `br_task_manager` (four block handovers with Earth staging at L1/L2), `br_camera`, `br_vision`, `br_lidar`, `br_localization`,
  `br_slam`, `br_navigation`, `br_description`, and `br_bringup`. The EKF, SLAM,
  and Nav2 action integration packages exist. `br_description` launches
  `robot_state_publisher` only with a team-supplied calibrated URDF/Xacro;
  calibrated wheel-odometry and IMU producers, that physical model, measured
  waypoints/Nav2 parameters, and BR runtime TF are still unavailable.
- Firmware has Ethernet/LwIP, command validation, Hoverboard UART transmit,
  local wheel encoder counters, two MG995 PWM channels, two stepper interfaces
  for the rack lift, HC-SR04, synchronized and independent front/rear limit
  moves, a `LEO_CAU_THANG` climb state machine (raise both, forward 2 s, lower
  front, wait 2 s, lower rear), and an HC-SR04 descent state machine (raise
  front, forward 2 s, raise rear, lower both). The six-valve pickup/drop sequencer is gated off by
  default. MiniPC ascent sequencing and physical calibration of timed motion
  remain pending. Several requested
  sensor/actuator paths are incomplete; details are tracked in
  `BR_SYSTEM_AUDIT.md`.
- The block diagram is the target system view, not evidence that every wire or
  module has been installed and tested. The active `.ioc` and pin map remain the
  source of current MCU assignments. Do not infer new pins from the diagram.

## Physical integration still needed

1. Verify the exact NUCLEO revision, ST-LINK solder bridges, Ethernet PHY and
   UART wiring on the assembled robot.
2. Confirm Hoverboard protocol/baud and motor/encoder orientation on a safe
   lifted chassis before enabling drive.
3. Confirm MG995 signal/power/ground, travel limits and whether a second PWM
   output is physically available.
4. Map the six valve channels and 12 cylinder switches through the actual
   external driver and harness. Firmware's extra named signals are not proof of
   installed channels.
5. Identify BNO08x interface/address/orientation, LiDAR exact model/USB serial
   device, and Astra color-device path.
6. Measure robot geometry, wheel arrangement and odometry calibration before
   implementing transforms or navigation motion models.
