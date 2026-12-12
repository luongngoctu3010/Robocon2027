# BR Robocon 2027 — repository audit

Audit date: 2026-12-12. The initial inventory below is historical; some
statements are superseded by the correction record at the end. It does not
claim firmware has been tested on a robot.

## Repository and host

The architecture and two-project responsibility split are recorded in
`Documentation/BR_ARCHITECTURE.md`. The open workspace is the STM32CubeIDE
firmware project. MiniPC sources are in a sibling project tree. The `.git` entry in the
open workspace is not a usable Git repository, so status/history/commit review
is unavailable here.

Host: Ubuntu 26.04.1 LTS, Python 3.14.4, ROS 2 Lyrical. `rclpy`, Nav2,
`slam_toolbox`, `robot_localization`, `cv_bridge`, OpenCV, Ultralytics, OpenNI,
NumPy and PyYAML are installed. During cleanup, the delivery-only AI, bringup,
description, navigation and SLAM packages and their virtual environment were
removed. `delivery_robot/src` retains only the legacy BR vision helper sources
and the `delivery_robot_controller` / `sllidar_ros2` ROS packages still
referenced by older BR launch files. The dedicated BR ROS 2 workspace is
`ros2_ws` inside the MiniPC project. MiniPC `Robocon.py` is the single match
entry point; it coordinates mission actions through ROS 2 Task Manager,
navigation and the UDP bridge. Camera scripts are compatibility wrappers.

STM32CubeIDE's bundled GNU Arm toolchain was found in a machine-local install.
The existing `Debug` target builds when that toolchain directory is added to
`PATH`. A baseline build completed: text 99,832 bytes, data 440 bytes, BSS
34,968 bytes. This only verifies the current source build, not the requested
new modules or hardware behavior.

## Existing firmware

| Area | Existing state |
| --- | --- |
| Boot/configuration | `Core/Src/main.c`, CubeMX `.ioc`, HAL/MSP and LwIP initialization exist. |
| Ethernet | LwIP static STM32 address `192.168.10.1/24`; RMII is configured. |
| UDP | Control 5005, servo 5006, encoder telemetry 5001, text status 5002. Motion packet is 8 bytes with additive checksum; no sequence number or CRC. |
| Hoverboard | USART1 front and USART3 rear transmit the same normalized steer/speed packet. There is no receive/feedback parser in `uart_manager.c`. |
| Wheel feedback | TIM2, TIM3, TIM4, TIM8 count four quadrature encoders locally. This differs from reading feedback over the Hoverboard UART protocol. |
| Stepper | Two TB6600 STEP/DIR/ENABLE sets on PE4–PE9, four lift limits, acceleration ramp, limit debounce, synchronized body raise/lower and individual front/rear end-to-end moves. `LEO_CAU_THANG` raises both, advances 60 mm/s for 2 s, lowers front, waits 2 s, then lowers rear. HC-SR04 (>35 cm, three valid samples) starts the separate descent cycle: raise front, advance 60 mm/s for 2 s, raise rear, reverse both to their lower limits, then stop. `XUONG` requests this cycle manually. Timed travel and motor polarity still need hardware calibration. |
| Servo | Camera MG995 uses PB15/TIM12_CH2. Sky face MG995 uses PA0/TIM5_CH1; PB0 is not assigned in the active pin map. Calibrate each servo separately; no feedback is present. |
| Pneumatic outputs | `actuator.c` now implements two-cylinder pickup/drop sequences for Earth, Sky and Mustika, using 12 of the existing GPIO outputs and 12 corresponding endpoint inputs. It prevents both coils of one valve being active together, requires endpoint completion, times out and latches faults, reports `ACT_DONE:<action>` only after the final endpoint, and turns coils off on STOP. Coil A is configured as retract and coil B as release/extend; the compile-time default `PNEUMATIC_IO_COMMISSIONED=0` still rejects commands until the MOSFET harness and end-switch polarity are electrically commissioned. |
| Cylinder limits | The revised design has six cylinders and 12 endpoint switches: grip home/out and lift home/out for each block type. The old workbook includes extra proposed cylinder signals; they are marked unassigned and removed from the active CubeMX pin list. Physical signal wiring and active polarity still need confirmation. |
| Sensors | HC-SR04 on PC2/PC3 has a driver and is used by the stair routine. I2C1 PB8/PB9 is initialized, and the BNO08x driver reads yaw over that bus with interrupt input PG10. |
| Safety | `RobotApp` now samples E-stop, safety-chain and hoverboard-fault feedback through `Safety_Manager`; unknown/faulted signals latch a stop and reject commands. `SAFETY_IO_COMMISSIONED` defaults off, so the default build fails closed until the five input safe levels are measured and configured. A power cycle with all inputs safe is required to clear a latch. Main starts an approximately 6 s IWDG. These software measures do not replace a verified hardwired power-cut E-stop; physical wiring remains unverified. |

## Existing MiniPC software

The MiniPC `Robocon.py` coordinates Astra RGB-D vision, scans/tracks
`earth_red`, corrects the camera pan servo, and sends motion packets to STM32.
It contains text action helpers, but it is not connected to the ROS 2 navigation
stack. The repository has ROS 2 delivery/navigation/LiDAR packages, including
`sllidar_ros2`, which is a Slamtec driver, not a YDLIDAR driver. The BR workspace
has a `br_lidar` LaserScan validator/health monitor, but no model-specific
YDLIDAR A10 driver. The upstream YDLIDAR ROS 2 model table does not list A10
([driver](https://github.com/YDLIDAR/ydlidar_ros2_driver),
[model table](https://github.com/YDLIDAR/ydlidar_ros2_driver/blob/master/details.md));
the host also has no visible `/dev/ttyUSB*`/`ttyACM*` LiDAR device. Exact model
support and serial settings must be established before using it for BR
navigation. The
separate `ros2_ws/src` BR workspace now contains `br_udp_bridge`,
`br_task_manager`, `br_camera`, `br_vision`, `br_interfaces`, `br_lidar`,
`br_localization`, `br_slam`, `br_navigation`, `br_description`, and `br_bringup`. The bringup launch defaults to
a disarmed bridge and task manager; camera, vision, LiDAR monitor, localization, navigation,
and SLAM are opt-in, and no model-specific serial driver or motion enable is
started. `br_localization` wraps the installed `robot_localization` EKF for
`/br/odom/wheel` and `/br/imu/data`; those calibrated producers do not yet exist
in the BR ROS graph. `br_navigation` maps typed mission navigation actions to
Nav2 `NavigateToPose`, publishes arrival/failure events, and requires measured
waypoints plus a commissioned Nav2 parameters file; both are absent. `br_slam` wraps the
installed Lyrical SLAM Toolbox mapper and consumes validated `/br/lidar/scan`;
BR odometry and runtime `odom -> base_link` and `base_link -> LiDAR frame`
transforms are still missing.
The camera node streams OpenNI2 depth and V4L2 color; the vision node wraps the
existing RGB-D detector and publishes typed `/br/vision/detections`. The detector
now suppresses robot-frame distance/pose/orientation unless the shared config
explicitly marks camera geometry calibrated; current config remains false. A
non-executing inspection of `best.pt` checkpoint metadata found only the class
`earth_red`; startup now compares the model with required classes `earth_red`,
`sky_blue`, and `mustika` and refuses to start because Sky and Mustika are
absent. A `train_detector.py` utility now validates the dataset split paths, image/label pairs, YOLO boxes, and per-split presence of all three classes before training; it preserves `best.pt` and writes a separate checkpoint only after checking output class names. Validator tests use temporary synthetic files. No annotated RGB image dataset or dataset YAML is present, so actual multi-class training remains blocked; color auto-labeling cannot supply Mustika ground truth. The bridge
and mission manager also have typed telemetry/fault and event/action/state
topics, with JSON migration mirrors. The bridge exposes a generic pneumatic
command path, but STM32 returns `UNSUPPORTED` and logical channels have no
commissioned cylinder mapping. Task Manager `stop_*` actions now disable and
latch the UDP bridge until the FSM confirms ERROR→reconciled-resume, an explicit
`/br/enable=false` has been seen, and a new `/br/enable=true` is sent. This
software interlock does not replace the unverified hardwired E-stop circuit. These packages do not replace or modify
`Robocon.py`; mission navigation actions are bridged to Nav2 through
`br_navigation`, but measured routes and live actuator actions remain unavailable.
`br_description` provides a `robot_state_publisher` launch that requires a
team-supplied calibrated URDF/Xacro; the physical model is still unavailable.
OpenNI2 read a 640x480 Astra depth frame on this host, but `/dev/video*`
was absent, so RGB capture is not verified.

The latest mission plan now has four explicit block batches (Earth, Earth+Sky, Earth, Earth+Sky), with Earth staging flags at L1 and L2, surfaced through the typed MissionState and recovery payload. Five future vision assets are specified, but current deployed model remains Earth-only. The two TB6600 climb direction bits are now opposite in source to match the mirrored actuator request; polarity and 400 mm travel still require a supported bench check. `Documentation/BR_MECHANISM_PROFILE.md` records the requested pneumatic, height, stair timing and power-domain behavior.

## Configuration differences and blockers

The full status list is in `STM32_PIN_CONFLICTS.md`. Most urgent findings:

The source spreadsheet now has a checked-in 105-entry register in Markdown and C. Its inventory test reports 64 project-confirmed rows, 37 proposed rows, three conflicts and one unassigned row. Earth GRIP HOME moved from PF0 to PF14 (CN12 pin 50) in the active `.ioc` and firmware; move the physical switch lead. PC14, PC15 and PA0 remain missing from the `.ioc`.

The supplied 105-row workbook has 60 INPUT, 42 OUTPUT and 3 BIDIRECTIONAL rows, but one reserved input has no pin. The checked-in C/documentation inventory contains all 105 rows. Earth GRIP HOME was moved from PF0 to PF14 because UM1974 documents the default ST-LINK MCO route to PF0/PH0; PF14 is listed at CN12 pin 50. Three source drifts remain as test invariants: PC14, PC15 and PA0 are initialized in C but absent from `.ioc`.

1. The requested camera servo PA6/TIM3_CH1 conflicts with current PA6 safety
   feedback and with TIM3 being a wheel encoder timer on PB4/PB5. The current
   camera servo uses PB15/TIM12_CH2. Do not switch either mapping without a
   hardware/timer plan.
2. Current UDP already uses 5005 commands, 5001 encoder telemetry, and 5002
   text status, while requested telemetry includes sensors on 5001 and actuator
   ACK/FAULT on 5002. Servo commands currently use 5006. A versioned wire format
   is needed before changing either endpoint.
3. PD8/PD9 USART3 may be electrically shared with ST-LINK VCP on NUCLEO-F767ZI.
   The actual board revision and SB4/SB7/SB5/SB6 states must be checked.
4. The board's real pneumatic output driver, valve coil polarity/current,
   cylinder names, limit wiring, and emergency-stop wiring have not been
   supplied. GPIO must only command rated external drivers.
5. Four-wheel geometry, wheel order, encoder calibration, motor directions,
   and whether the chassis can move laterally are unknown. Do not assume
   mecanum kinematics.
6. BNO08x part/interface/address/mount orientation and exact LiDAR model/driver
   are blockers for sensor fusion and autonomous navigation.
7. The MiniPC project is outside the normal writable workspace; the initial
   bridge package was created using a separately approved filesystem
   escalation. Future writes there may still require escalation.

## Implementation sequence

1. Keep the current pin allocation synchronized across `.ioc`, C and pin-map
   documents; mark physical wiring and unverified signals explicitly.
2. Define and document one versioned UDP protocol with sequence, CRC, ACK,
   heartbeat/timeout, emergency stop, motion and actuator commands. Preserve a
   simulator/test endpoint before switching live firmware/MiniPC together.
3. Split STM32 application responsibilities into communication, motion,
   hoverboard, stepper, servo, pneumatic, sensors, safety and task interfaces.
   Implement independently testable protocol, safety-policy and actuator state
   machines, then connect them only through commissioned hardware adapters.
4. Add BR ROS 2 packages without replacing the existing delivery robot tree:
   interfaces, camera/vision, LiDAR, odometry/localization, SLAM/navigation,
   UDP bridge, task manager, description and bringup.
5. Integrate strategy as a sensor-driven state machine and verify game-rule
   preconditions (tower sequence, carry limits, Sanctuary Mandate, Mustika
   handover) before allowing each transition.
6. Run unit/simulation tests, ROS builds and firmware builds; mark all physical
   validation as pending until the robot and its wiring are available.

## Test/build evidence

- Current STM32 baseline: `make -C Debug all -j2` passed after adding the
  CubeIDE bundled GNU Arm compiler directory to `PATH`.
- Environment discovery after cleanup: only the retained controller and
  SLLidar support packages are available under
  `delivery_robot/src`; the BR-specific runtime is built from `ros2_ws/src` in
  the MiniPC project.
- `br_udp_bridge` protocol tests: 13 passed, including the 49-byte telemetry
  golden vector, invalid flags/masks, and nulling invalid sensor fields. The
  ROS node imports with the ROS environment and package source path active.
- `br_udp_bridge` now matches v1 ACK/FAULT payloads, tracks four pending ACKs,
  latches movement off after link faults, and has a loopback-only mock STM32.
- `br_task_manager`: 11 strategy/state-machine tests and one live typed topic
  integration test pass, including STM32 fault to latched emergency-stop routing. `br_camera` has
  three depth framing tests, `br_lidar` has five LaserScan validation tests,
  and `br_vision` has six detection-record/message contract tests. Total tests
  across ten runtime packages: 53, including 17 bridge protocol/ROS conversion/actuator routing/safety-latch tests, 12 task/FSM/topic tests (including STM32 fault routing), 2
  localization config/launch tests, 5 navigation contract/launch/action
  integration tests, 1 description launch test, and SLAM/bringup tests. `colcon build` and `colcon test` pass
  using `/tmp` build/install/log paths; generated interfaces and runtime ROS
  nodes import in ROS Lyrical. A local ROS topic smoke test confirmed valid
  scans forward unchanged and scans with unusable ranges are suppressed while
  health reports `TOO_FEW_VALID_RANGES`; a separate no-input run reports
  `STALE_SCAN`.
- C protocol, sequence wrap, ACK and telemetry serialization tests pass with
  `-Wall -Wextra -Werror`; STM32 firmware rebuild with the telemetry path passes
  (text 105,332, data 440, BSS 35,008 bytes).
- A localhost ACK peer confirmed the bridge sends motion only after ACK and
  explicit enable, latches after ACK loss, and requires re-arm. This did not
  test the STM32 firmware over Ethernet or any motor/physical behavior.
- The packaged loopback mock was also run with the ROS bridge and exchanged
  STOP/MOTION/ACK packets over localhost.
- The STM32 accepts v1 STOP, MOTION, camera servo and stair climb while keeping
  legacy traffic. It now sends fixed v1 telemetry alongside legacy encoder
  telemetry; the bridge decodes its validity flags. Typed actuator/task
  completion events remain unimplemented; no Nucleo MiniPC bench test has been
  run.
- Firmware UDP command and servo callbacks now discard packets unless the
  source IP is the configured MiniPC `192.168.10.2`, before remembering a peer
  or enqueueing commands. `./Tests/run_protocol_v1_test.sh` passes and provides
  a repeatable host-side protocol check; the STM32 target rebuilt
  (`text 105,548, data 440, BSS 35,016 bytes` on the latest rebuild). This is a source-IP filter, not
  authentication, and has not been bench-tested over Ethernet.

- `./Tests/run_io_map_test.sh` passes; it verifies all 105 inventory rows, unique assigned MCU pins, one unassigned row and three remaining `.ioc` conflicts. This checks only the inventory, not the harness.
- `./Tests/run_actuator_fsm_test.sh` passes both default-locked and simulated-commissioned builds. The commissioned mock covers Earth pickup/drop ordering, endpoint completion, timeout latch and outputs-off behavior; it is not a live valve test.
- ROS workspace rebuild after four-batch task changes passed all 11 packages. Task Manager tests passed 13/13 on isolated rerun, including staged inventory and recovery. The first whole-workspace test run had a transient typed-topic race in the fault assertion; rerun the whole suite before treating it as fully green.
- `./Tests/run_safety_manager_test.sh` passes four host-side policy tests with
  `-Wall -Wextra -Werror -pedantic`. The policy is now connected to `RobotApp`
  behind `SAFETY_IO_COMMISSIONED`, defaulting to off. Unknown inputs block all
  non-STOP commands. The active levels and real safety chain still require
  electrical commissioning before enabling the input adapter.


## Recheck after MiniPC Ethernet connection (2026-12-11)

Read-only network check from MiniPC `192.168.10.2` to STM32 `192.168.10.1`
succeeded: two ICMP replies, 0% loss, average 0.555 ms. No UDP control command
was sent. No STM32 telemetry was received passively within two seconds, and the
ROS graph had no BR nodes running. The ROS 2 Lyrical workspace builds all 11
packages into a temporary build directory. `Robocon.py --dry-run` now prints
the full fail-closed blockers: four model classes absent, RGB-D calibration
unconfirmed, seven field waypoints empty, four Nav2 commissioning gates false,
mission executor absent, and pneumatic firmware gate disabled.

## Correction record (2026-12-12)

- Host regression defects fixed: pin audit now matches CubeMX source (70
  allocated pins; 35 legacy entries explicitly unassigned); actuator FSM test
  models configured switch polarity and checks grip/lift sequence.
- The current MiniPC full mission executor and multi-model loader are present.
  The old `--dry-run` blocker list above is stale; use
  `python3 Robocon.py --preflight-only` for current blockers.
- `python3 Robocon.py` is the single match entry point. ROS bringup is for
  development/diagnostics; wrapper scripts call the same entry point.
- Runtime paths use project-relative defaults and environment variables
  (`BR_STM32_PROJECT`, `BR_OPENNI2_PATH`/`BR_SDK`, `BR_DEPTH_DUMP`,
  `BR_VISION_DIR`, `BR_VISION_CONFIG`) instead of personal home directories.
- Remaining blockers need real assets or hardware: five vision checkpoints,
  measured waypoints/Nav2 calibration, RGB-D/TF, LiDAR driver, wheel/IMU
  calibration, physical valves/limits/E-stop, servo and motor commissioning.
  The pneumatic firmware gate intentionally stays disabled.
- Host tests and ROS 2 build/test instructions are in each project's README;
  separate GitHub Actions workflows run firmware host tests and ROS 2 CI. A
  redistribution license has not been selected.
- Recheck after the 2026-12-12 bridge/firmware update: periodic zero-velocity
  MOTION packets now hold the wheels without aborting an active cylinder or
  stepper routine; explicit STOP still aborts and clears queued valve requests.
  Direct valve requests received during a stroke enter an eight-item FIFO.
  The motion stream no longer consumes the one-shot ACK window, and missing
  UDP sequence numbers are accepted as packet loss rather than a firmware
  fault. IWDG now uses nominal 6 s timeout and is refreshed by the main loop.
  High-motion commands arm a 400 ms no-encoder-progress cutoff. Neither change
  verifies the physical wiring. E-stop/safety GPIO is sampled by the fail-closed
  software interlock, but the default build keeps that adapter uncommissioned
  because input polarity and reset circuitry are unverified. Do not treat
  software faults as a substitute for a hardwired E-stop.
