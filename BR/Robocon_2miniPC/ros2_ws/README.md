# BR Robocon 2027 ROS 2 workspace

This workspace contains the dedicated BR ROS 2 runtime. It is separate from the retained legacy BR helper packages under `delivery_robot/src`; delivery-only AI, bringup, description, navigation and SLAM packages were removed during cleanup. `br_interfaces` defines shared typed messages.

## Single-command BR strategy entry point

From the repository root, edit the `STRATEGY` list at the top of `Robocon.py`; run `python3 Robocon.py --show-strategy` to review it without camera or network access. `python3 Robocon.py` is the only supported full-match entry point. It performs a fail-closed preflight, then uses the ROS 2 task manager, navigation action client and UDP bridge. It will not start a full match until required model checkpoints, calibrated RGB-D geometry, measured map-frame waypoints, commissioned Nav2 configuration, and commissioned STM32 valve outputs are present. The official Appendix gives field dimensions; it does not define this robot's SLAM origin or measured route poses.

Offline configuration check: `python3 Robocon.py --preflight-only`. `br_robot/br_vision/run_robot.sh` and `run_astra.sh` are compatibility wrappers that call the same entry point. ROS launch files are for isolated development/diagnostics, not a second match controller. Checkpoint paths are repository-relative; set `BR_STM32_PROJECT`, `BR_OPENNI2_PATH` (or `BR_SDK`), and optionally `BR_VISION_DIR` when dependencies are installed elsewhere. The checked-in checkpoint is Earth-only and calibration/waypoints remain uncommissioned, so the full preflight correctly stops today.

Build the STM32 CubeIDE project and flash its generated `Debug/Robocon.elf`; `main.c` is source and cannot be flashed by itself. Firmware initialization is in `main.c`, while UDP actuator protocol handling is in `robot_app.c` and `actuator.c`.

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
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --base-paths src
colcon test --base-paths src
colcon test-result --verbose
```

All eleven packages build. The current `colcon test` suite covers bridge protocol and actuator routing, mission FSM/topic integration, camera framing, vision contracts, LiDAR validation, localization/SLAM/navigation/bringup launch contracts and Nav2 action integration. ROS topic smoke checks forward valid synthetic scans and reject unusable or stale scans. Host checks do not establish RGB camera, YOLO inference, physical YDLIDAR, network, motor, actuator or field performance.

## Remaining model and integration work

`br_description` now provides a publisher launch but has no robot model until the team supplies measured chassis, wheel, and sensor transforms. Legacy navigation assets were removed as they belonged to the delivery robot; BR mapping and navigation must use BR-measured geometry, TF, waypoints and ROS 2 Lyrical-compatible packages. Do not infer robot geometry, transforms, match poses or STM32 actuator pins.
