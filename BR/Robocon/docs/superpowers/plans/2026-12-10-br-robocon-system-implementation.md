# BR Robocon 2027 System Implementation Plan

> **For agentic workers:** Execute one task at a time and keep each component independently buildable. Do not modify the active `.ioc` until the blockers below are resolved.

**Goal:** Incrementally complete the MiniPC ROS 2 and STM32 software stack for BR Robocon 2027 without inventing hardware pin assignments.

**Architecture:** ROS 2 owns perception, navigation and mission state. A dedicated UDP bridge uses a versioned CRC/sequence protocol. STM32 owns deterministic hardware drivers and safety interlocks. Existing delivery robot packages remain intact while BR packages are added separately.

**Tech Stack:** C11, STM32CubeIDE/CubeMX, STM32 HAL, LwIP, Ubuntu 26.04.1, ROS 2 Lyrical, C++/Python ROS 2 packages, Nav2, SLAM Toolbox, current Astra/OpenNI and LiDAR driver after exact model verification.

**Spec:** `docs/superpowers/specs/2026-12-10-br-robocon-system-design.md`

## Global Constraints

- Target hardware remains MiniPC + STM32F767ZIT6/NUCLEO-F767ZI + two Hoverboards.
- Preserve the active `.ioc` and current project until pin conflicts are resolved.
- Never mark a proposal as confirmed wiring without a schematic/harness check.
- Never drive a valve coil from STM32 GPIO.
- Do not assume mecanum motion or undocumented Hoverboard telemetry.
- Continue documenting physical validation separately from software build success.

---

### Task 1: Baseline inventory and pin conflicts

**Files:** `Documentation/BR_SYSTEM_AUDIT.md`, `Documentation/STM32_PIN_MAP_105.md`, `Documentation/STM32_PIN_CONFLICTS.md`, `Hardware/BR_IO_Map.h`, `Hardware/BR_IO_Map.c`.

- [x] Record actual repositories, OS/ROS/toolchain, existing modules and baseline firmware build.
- [x] Compare user-requested mappings with `.ioc` and board documentation.
- [ ] Confirm physical Nucleo revision, USART3 bridge state, Ethernet jumpers, valve driver and limit wiring.
- [ ] Reconcile 18 current cylinder inputs against the target 12 and map exactly 12 valve outputs.

### Task 2: Versioned UDP codec and loopback simulator

**Files:** `Core/Inc/protocol.h`, `Core/Src/protocol.c`, `Core/Src/udp.c`, MiniPC bridge package, `Documentation/UDP_PROTOCOL.md`, codec tests and loopback utility.

- [x] Implement CRC-16/CCITT-FALSE, typed payload validation and shared C/Python STOP plus ACK/FAULT golden vectors.
- [x] Integrate v1 STOP, MOTION, camera-servo and stair-climb handling into STM32 UDP while retaining legacy traffic; add modular sequence freshness, a four-entry duplicate ACK cache, STOP priority, ACK and sequence-gap FAULT.
- [x] Add ROS 2 bridge ACK tracking, disabled-by-default motion, stale-command STOP, lateral-motion rejection, ACK timeout and re-arm after link faults.
- [x] Add a loopback-only STM32 UDP simulator and malformed/duplicate/stale packet tests.
- [x] Build firmware and both implemented ROS endpoints; exercise ACK, motion gate, ACK loss and explicit re-arm on localhost.
- [ ] Implement v1 sensor telemetry and typed actuator/task completion events; bench-test against a real Nucleo before retiring legacy traffic.

### Task 3: STM32 safety and hardware services

**Files:** `Core/Inc` and `Core/Src` application modules, `Core/Src/main.c`, `.ioc` only after approved pin reconciliation.

- [x] Preserve the existing 300 ms motion watchdog; make v1 STOP clear queued controls and run first.
- [ ] Add independent hardware watchdog/safety latch policy and verify all physical outputs are safe at boot.
- [ ] Add measured four-wheel motion conversion; keep `vy` disabled until wheel geometry permits it.
- [ ] Add Hoverboard receive parser only from documented firmware telemetry.
- [ ] Add stepper homing/motion bounds and separate requested stair behavior.
- [ ] Allocate second servo only after resolving timer/pin conflicts.
- [ ] Add six double-coil valve drivers with mutual exclusion, end-switch state, timeout and fault reporting.
- [ ] Add BNO08x data path after confirming part/interface/address/mount orientation.

### Task 4: BR ROS 2 workspace

**Files:** add a separate `ros2_ws/src/br_*` tree under the MiniPC project; leave `delivery_robot` unchanged.

- [ ] Create `br_interfaces`, `br_camera`, `br_vision`, `br_lidar`, `br_localization`, `br_slam`, `br_navigation`, `br_description`, and `br_bringup`.
- [x] Create and colcon-build the initial `br_udp_bridge` package; Python codec tests pass. ROS node import passes when ROS and package paths are both present.
- [x] Create and colcon-build `br_task_manager`; 10 strategy FSM tests pass.
- [ ] Reuse installed ROS 2 Lyrical packages only after checking their local versions and build APIs.
- [ ] Validate Astra and exact LiDAR A10 model/driver, topics, timestamp quality and TF frames.
- [ ] Build packages incrementally with `colcon`.

### Task 5: Strategy state machine and simulation

**Files:** `br_task_manager`, simulation/test fixtures, strategy docs.

- [x] Implement the requested BOOT→SELF_CHECK→WAIT_START→TRANSFER/BUILD/MUSTIKA→MISSION_COMPLETE flow with per-state timeout, error, STOP and state reconciliation after E-stop.
- [x] Enforce two-block carry limit, Earth→Earth→Sky tower sequence, Sanctuary condition, direct Mustika handover, Mustika-only carry, stable placement and 180-second match stop using Official Rulebook V1.1.
- [ ] Connect action/event topics to navigation, perception and actuator completion sources; current field poses and sensor event contracts are unverified.
- [x] Unit-test happy path and invalid handovers, Sanctuary failure, premature/drop Mustika, carry violation, E-stop recovery, and phase/match timeout.

### Task 6: Integration and release evidence

- [x] Build the two implemented BR ROS packages and run their module tests; full firmware build passes.
- [ ] Build/test the complete BR stack after all packages and STM32 v1 protocol integration are implemented.
- [x] Exercise the ROS bridge against a localhost ACK peer to verify STOP, MOTION, ACK-loss latch and re-arm.
- [x] Run the packaged loopback STM32 simulator against the ROS bridge for STOP/MOTION/ACK exchange.
- [ ] Run against actual STM32 firmware and perform the Nucleo MiniPC bench test.
- [ ] Record firmware hash, ROS package versions, pin map revision, Nucleo solder bridge state and test result.
- [ ] Run hardware tests for E-stop, wheel directions/feedback, stepper limits, valve coil interlocks, servo ranges, IMU axes, HCSR04 and LiDAR before autonomous operation.

## Current blockers

- PA6/TIM3_CH1 camera servo conflicts with PA6 safety input and TIM3 encoder use; current camera servo is PB15/TIM12_CH2.
- Current UDP channels differ from target responsibilities and current servo port is 5006.
- Nucleo revision and solder bridge state are not available for inspection.
- Actual valve driver wiring/polarity, six-cylinder mapping and exact 16-limit wiring are not available.
- Wheel geometry and Hoverboard telemetry format are not documented in this repository.
- BNO08x exact interface and LiDAR A10 driver compatibility need physical/model verification.
- MiniPC files are outside current writable roots; edits there need filesystem escalation. Initial ROS 2 packages were added with reviewed escalation.

## Progress update — 2026-12-10

- Combined bridge/task-manager unit tests: 19 passed at this checkpoint.
- C protocol/sequence/ACK vector test passes with `-Wall -Wextra -Werror`.
- `colcon build` of both implemented BR packages and ROS node imports pass using `/tmp` build/install/log directories.
- STM32 firmware rebuild after rejecting gapped-sequence commands passes (text 103,964, data 440, BSS 35,008 bytes at this checkpoint).
- Packaged localhost STM32 mock and ROS bridge exchanged STOP/MOTION/ACK; separate ACK-loss exercise confirmed timeout latch and explicit re-arm. These runs did not exercise STM32 firmware or physical motors.
- v1 sensor telemetry and actuator/task completion messages remain unimplemented; legacy encoder/status traffic is exposed by the bridge during migration.
- `br_task_manager` now provides a deterministic ROS 2 event/state/action adapter and pure state machine. Ten unit tests cover the transfer/build/Mustika flow and safety/rule gates, including per-layer Earth ordering. Route poses, perception proof and actuator event sources remain integration blockers.
- `Documentation/TASK_MANAGER_PROTOCOL.md` records the event contract and rulebook-derived gates.
- Strategy rule gates use ABU Robocon 2027 Official Rulebook V1.1, published October 2026, clauses 3.5.3, 3.6.1–3.6.8, 4.2.2, 4.6.1, and 6.4.
