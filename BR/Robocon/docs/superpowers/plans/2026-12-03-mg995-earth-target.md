# MG995 Earth Target Autonomous Strategy Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** On startup, automatically pan the MG995 camera until YOLO locks `earth_red`, then steer and advance using Astra depth until 0.80 m from the block.

**Architecture:** Keep wheel motion on the existing UDP 5005 8-byte protocol and add a separate fixed-size servo-angle command on UDP 5006. STM32 applies angle commands through TIM12_CH2/PB15; `/home/codientu/Robocon/Robocon.py` orchestrates scan, target lock, and low-speed approach using existing camera, detector, depth, and motion APIs.

**Tech Stack:** STM32F767 HAL, lwIP UDP, Python 3, OpenCV, Ultralytics detector, OpenNI Astra depth.

**Spec:** `docs/superpowers/specs/2026-12-03-mg995-earth-target-design.md`

## Global Constraints

- Keep the wheel control datagram on UDP 5005 unchanged: little-endian 8-byte packet, start `0xABCD`, additive 16-bit checksum.
- Use UDP 5006 for servo angle only; validate its fixed-size frame and angle before applying PWM.
- Configure TIM12 so the counter ticks at 1 MHz and PWM repeats every 20 ms; use PB15/TIM12_CH2.
- Scan within 30°–150°; regard commanded angle as an estimate because MG995 has no position feedback.
- Start scanning automatically; keep wheels stopped until `earth_red` is locked; approach automatically and stop at depth distance ≤ 0.80 m.
- Stop wheels on stale/missing required sensor data, camera/depth errors, Q/ESC, or Ctrl+C.
- Do not implement block pickup/release or obstacle avoidance.

## Review Focus

- Servo frames with wrong length, header, checksum, or angle must not alter the output compare value.
- Motion frames on UDP 5005 must continue to be parsed exactly as before.
- Non-Earth detections and unlocked Earth detections must not start wheel motion.
- Camera pan sign must be included in the robot-frame bearing, while distance remains the measured depth distance and must not be held from an older frame.
- Missing/stale depth or stale frames after target lock must command zero wheel speed.

---

### Task 1: Add STM32 servo PWM manager

**Files:**
- Create: `Core/Inc/servo_manager.h`
- Create: `Core/Src/servo_manager.c`
- Modify: `Core/Src/main.c`
- Modify: `Robocon.ioc`
- Modify: `Core/Src/robot_app.c`

**Interfaces:**
- `void ServoManager_Init(void)` starts TIM12_CH2 PWM and sets the initial 90° command.
- `uint8_t ServoManager_SetAngle(uint8_t angle_deg)` rejects values above 180 and maps 0–180° to 500–2500 µs compare ticks.

- [x] Set TIM12 prescaler to 107, period to 19999, initial pulse to 1500; at the 108 MHz APB1 timer clock this yields a 1 MHz counter and 20 ms PWM period. Keep the CubeMX `.ioc` values in sync so regenerating code preserves the setup.
- [x] Implement `ServoManager_Init` and `ServoManager_SetAngle` using `htim12`, `TIM_CHANNEL_2`, and HAL compare/start APIs.
- [x] Call `ServoManager_Init` from `RobotApp_Init` after peripheral initialization; servo remains at its last commanded position when no new packet arrives.
- [x] Build firmware with `env PATH=/home/codientu/st/stm32cubeide_2.2.0/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.linux64_1.0.100.202602081740/tools/bin:/usr/bin:/bin make -C Debug all -j4` and resolve compile/link errors.

### Task 2: Add isolated UDP servo command

**Files:**
- Modify: `Core/Inc/protocol.h`
- Modify: `Core/Src/protocol.c`
- Modify: `Core/Inc/udp.h`
- Modify: `Core/Src/udp.c`
- Modify: `Core/Inc/robot_app.h`
- Modify: `Core/Src/robot_app.c`
- Modify: `MINIPC_PROTOCOL.md`

**Interfaces:**
- `uint8_t Protocol_ParseServoAngle(const uint8_t *data, size_t length, uint8_t *angle_deg)` accepts exactly four bytes: `0x53 0x56 angle checksum`, where checksum is the low 8 bits of the sum of the first three bytes and angle is 0–180.
- `RobotApp_QueueServo` stores a servo-kind item separately from `RobotApp_QueueControl`, preventing a servo datagram sent to port 5005 from being interpreted as a servo command.
- UDP receive callback for port 5006 queues a validated-size datagram for processing in `RobotApp_Task`; it does not call HAL/PWM directly.
- Existing `RobotApp_QueueControl` and port 5005 motion format stay unchanged.

- [x] Add the parser and reject malformed servo packets before queueing; validate 0–180 in the parser.
- [x] Bind a second lwIP PCB to UDP 5006 and route received servo datagrams through `RobotApp_QueueServo` into the existing queue with a servo type tag; keep 5005 PCB behavior unchanged.
- [x] Process a valid servo frame in `RobotApp_Task` through `ServoManager_SetAngle` and send `SERVO_APPLIED:<angle>` or a clear rejection status on UDP 5002.
- [x] Document servo frame, angle units, port, status, and the existing wheel packet in `MINIPC_PROTOCOL.md`.
- [x] Rebuild firmware with the command from Task 1.

### Task 3: Implement autonomous scan and approach in Python

**Files:**
- Modify: `/home/codientu/Robocon/Robocon.py`

**Interfaces:**
- Send servo frames to `192.168.10.1:5006`; continue sending wheel commands to `192.168.10.1:5005` with the existing packet format.
- Reuse `BlockDetector`, `astra_frames`, and the existing wheel packet/status behavior from `/home/codientu/Robocon/br_robot/br_vision`; do not copy or modify detector/depth implementations.

- [x] Add a UDP servo sender for the four-byte frame, with optional `--dry-run` that sends neither wheel nor servo commands.
- [x] Require a matching `SERVO_APPLIED:<angle>` status before counting frames at a new scan position; retry a missing acknowledgement up to three times, then stop safely. In dry-run, treat the local simulated angle as acknowledged.
- [x] On startup, keep wheels stopped and scan servo 30°–150° in 5° steps, reverse at endpoints, wait 150 ms after each move, then process at least five fresh frames at that position before advancing.
- [x] Accept only locked detections with `cls_name == "earth_red"`; on lock, save the commanded angle and stop changing servo angle.
- [x] Convert the saved pan offset around 90° to bearing in robot coordinates, with one explicit `PAN_SIGN` setting for installation direction; require current depth for movement.
- [x] Automatically use low-speed steering/forward control after lock; cap linear speed at 45 mm/s, reduce speed near the target, and command stop after three consecutive depth readings at or below 0.80 m.
- [x] If the target is not locked, depth is missing/held, or frame freshness is lost after lock, command wheel stop and wait for reacquisition without resuming scan; Q/ESC and Ctrl+C send repeated stop packets.
- [x] Run `python3 -m py_compile /home/codientu/Robocon/Robocon.py` and resolve syntax errors.

### Task 4: Synchronize operator protocol and run instructions

**Files:**
- Modify: `MINIPC_PROTOCOL.md`
- Modify: `/home/codientu/Robocon/Robocon.py` only if the usage text needs adjustment.
- Modify: `/home/codientu/Robocon/br_robot/br_vision/run_robot.sh`

- [x] Ensure startup usage states automatic scan and approach, wheel stop during search, automatic 0.80 m stop, and Q/ESC/Ctrl+C stop behavior.
- [x] Keep the existing venv activation and depth helper build in `run_robot.sh`, but launch the root `Robocon.py` strategy so the standard launcher uses the new autonomous flow.
- [x] Review diff for protocol compatibility: 5005 unchanged; 5006 used only for servo; no unrelated firmware behavior changed.
- [x] Report the firmware build and Python syntax-check results separately; note that PWM direction/range and physical 80 cm stopping behavior still require the robot hardware to be present.
