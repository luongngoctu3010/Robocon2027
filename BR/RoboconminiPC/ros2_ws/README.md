# BR Robocon 2027 ROS 2 workspace

This workspace contains the dedicated BR ROS 2 runtime. It is separate from the retained legacy BR helper packages under `delivery_robot/src`; delivery-only AI, bringup, description, navigation and SLAM packages were removed during cleanup. `br_interfaces` defines shared typed messages.

## Single-command BR strategy entry point

From `/home/codientu/Robocon`, edit the `STRATEGY` dictionary at the top of `Robocon.py`; run `python3 Robocon.py --show-strategy` to review it without camera or network access. `python3 Robocon.py` runs `--mode full` and performs a fail-closed preflight and will not start base motion until the full class set, calibrated RGB-D geometry, measured map-frame waypoints, Nav2 config, a multi-model perception/runtime action dispatcher, and commissioned STM32 valve outputs are present. The official Appendix gives field dimensions; it does not define this robot's SLAM origin or measured route poses.

Offline configuration check: `python3 Robocon.py --preflight-only`. The currently implemented vision-only bench run is explicit: `python3 Robocon.py --mode earth-approach`. It only scans for `earth_red` and approaches to 0.40 m; it does not perform the four-batch mission. The checked-in checkpoint is Earth-only and `calibration.confirmed` remains false, so the full preflight correctly stops today.

Build the STM32 CubeIDE project and flash `STM32CubeIDE/workspace_2.2.0/Robocon/Debug/Robocon.elf`; `main.c` is source and cannot be flashed by itself. Firmware initialization is in `main.c`, while UDP actuator protocol handling is in `robot_app.c` and `actuator.c`.

## Current packages

| Package | Implemented | Current interface / limitation |
| --- | --- | --- |
| `br_interfaces` | Block detections, STM32 telemetry/faults, LiDAR health, mission event/action/state, pneumatic and task-control messages | Typed contracts exist; direct pneumatic channels are implemented but firmware keeps them disabled until external MOSFET commissioning; TaskControl is unsupported. |
| `br_udp_bridge` | v1 UDP codec, ACK tracking, telemetry decode, fail-closed motion gate, loopback STM32 mock | Typed `/br/stm32/telemetry` and `/br/stm32/fault_typed`, with JSON packet/status topics; bridge faults latch off motion, Task Manager converts typed/text faults into `EMERGENCY_STOP`, and bridge consumes `stop_*` mission actions as a latched STOP. Reads `/cmd_vel` and generic `/br/actuator/pneumatic`; firmware returns UNSUPPORTED for actuator commands while its commissioning gate is closed; logical six-valve mapping is in firmware, but external drivers are not commissioned. |
| `br_task_manager` | Rule-gated event-driven mission FSM, timeout and recovery checks | Typed `/br/task/event`, `/br/task/action`, `/br/task/state`; JSON migration topics end in `_json`. Typed navigation actions are consumed by `br_navigation`; field waypoint/Nav2 configuration and actuator feedback remain uncommissioned. |
| `br_camera` | Astra depth through isolated Orbbec `depth_dump`; V4L2 RGB capture code | Publishes paired camera topics. Astra depth was read on this host, but `/dev/video*` was absent; RGB remains unverified. |
| `br_vision` | Synchronized RGB-D wrapper around existing BR YOLO/depth tracker | Publishes typed `BlockDetectionArray` and JSON mirror; geometry output is invalid until measured RGB-D calibration is confirmed, and vision startup is blocked until all required classes exist in the checkpoint. |
| `br_lidar` | LaserScan validation/forwarding and stale-scan health reporting | Expects an upstream driver on `/scan`; it does not configure/start a model-specific driver. YDLIDAR A10 integration remains unresolved. |
| `br_localization` | Planar `robot_localization` EKF wrapper for wheel odometry + IMU yaw | Expects calibrated `/br/odom/wheel` and `/br/imu/data`; disabled until both producers and covariances are verified. |
| `br_navigation` | Nav2 wrapper and typed mission-waypoint action client; global planner is SmacPlanner2D cost-aware A* | Requires measured waypoint file, commissioned Nav2 parameters/footprint, map/TF, LiDAR and E-stop gating; launch guard is fail-closed. |
| `br_description` | Calibration-gated `robot_state_publisher` launch | Requires a team-supplied measured URDF/Xacro; no geometry or sensor transform defaults are invented. |
| `br_slam` | SLAM Toolbox online async wrapper and BR parameter profile | Consumes `/br/lidar/scan`; requires upstream odometry and measured `base_link`-to-LiDAR TF. |
| `br_bringup` | Configurable launch entry point for current BR nodes | Bridge/task manager default on; camera, vision, LiDAR monitor, localization, navigation, description and SLAM opt-in; bridge stays disarmed until explicitly enabled. |

`br_camera` software-pairs the image timestamps; the sensor streams are not hardware-trigger synchronized. See the firmware workspace's `Documentation/BR_SYSTEM_AUDIT.md` for full blockers.

## Build and test

```sh
source /opt/ros/lyrical/setup.bash
colcon build --base-paths src
colcon test --base-paths src
```

All eleven packages build; generated interfaces and runtime nodes import. `colcon test` passes 53 tests: 17 bridge protocol/ROS conversion/actuator routing/safety-latch, 12 mission FSM/topic integration (including STM32 fault to emergency-stop routing), 3 camera framing, 6 vision contracts, 5 LiDAR scan validation tests, 2 localization config/launch tests, 5 navigation contract/launch/action integration tests, 1 description launch test, 1 SLAM launch contract test, and 1 bringup launch contract test. ROS topic smoke tests forwarded valid synthetic scans, rejected scans with no usable ranges, and reported `STALE_SCAN` before the first message. These checks do not establish RGB camera, YOLO inference, physical YDLIDAR, network, motor, actuator or field performance.

## Remaining model and integration work

`br_description` now provides a publisher launch but has no robot model until the team supplies measured chassis, wheel, and sensor transforms. Legacy navigation assets were removed as they belonged to the delivery robot; BR mapping and navigation must use BR-measured geometry, TF, waypoints and ROS 2 Lyrical-compatible packages. Do not infer robot geometry, transforms, match poses or STM32 actuator pins.
