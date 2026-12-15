# BR Robocon MiniPC

`Robocon.py` is the single supported full mission entry point. It coordinates the strategy with the ROS 2 task manager, Nav2 actions and STM32 UDP bridge. `br_robot/br_vision/run_robot.sh` and `run_astra.sh` are compatibility wrappers only.

The supported BR detector and RGB-D helper sources live in `br_robot/br_vision`; `br_vision_v3/br_vision` is a retained legacy snapshot and is not imported by the full mission. Keep new vision changes in the supported directory. Model checkpoints (`*.pt`) and the locally built `depth_dump` helper are ignored by Git; rebuild the helper from `depth_dump.cpp` and the local Orbbec SDK.

## Local AI brain

`python3 Robocon.py` starts the mission executor with the vendored `br_ai_core.robot_brain_v1.LocalRobotBrain` under `br_robot/ai_local`. The local planner selects or vetoes the next high-level task from mission state, fresh STM32 telemetry, safety status, localization, and local YOLO detections. It uses no cloud endpoint. Torch defaults to all logical CPUs allowed by process affinity (8 on the current MiniPC), with 8 intra-op and 4 inter-op threads. `BR_AI_CPU_THREADS` and `BR_AI_INTEROP_THREADS` can cap/tune it. This maximizes CPU throughput during inference; the host has no usable CUDA/XPU backend, and CPU thread count cannot make absent or weak model weights more capable. ROS/STM32 safety gates remain independent and fail closed.

This is a deterministic tactical planner, not a local LLM. The current host has no LLM/VLM weights or OpenVINO/ONNX/llama.cpp runtime. Five task-specific vision checkpoints are also absent, so preflight intentionally blocks full autonomous actuation until those checkpoints and field commissioning data are present.

The brain maintains timestamped sensor-health/world snapshots for RGB, depth, LiDAR, camera detections, TF localization, STM32 feedback and mission state. Decisions HOLD when a required source is stale or invalid. Mission completion events are accepted only with matching fresh evidence (stable RGB-D scene, gripper-presence switch, sensor fleet, or STM32 completion ACK). On a verification timeout it may repeat observation once without replaying motor/valve commands; actuator faults, uncertain in-flight commands, E-stop, stale safety state and localization failures stop the mission.

### Layered local agents

The local brain runs separate specialist roles: strategy proposes one action from the canonical Robocon planner; world-health checks timestamped sensor inputs; safety independently vetoes unsafe/controller-invalid actions; time-budget checks match slack; and a single arbiter publishes the only accepted task decision. Evidence and recovery agents separately verify results and allow only bounded passive re-observation. Agents cannot issue raw motor or valve commands. The audit trace is logged by `Robocon.py` as `[AI-AGENTS]`. The RL navigation policy remains disabled until a Gazebo-connected policy is trained and validated.

## Run

From this repository root:

```sh
python3 Robocon.py --show-strategy
python3 Robocon.py --preflight-only
python3 Robocon.py
```

The last command remains fail-closed until its printed preflight requirements have been commissioned. Do not treat a successful software build as hardware signoff.

## Paths and dependencies

Project assets use paths relative to this checkout. Set environment variables when dependencies live elsewhere:

- `BR_STM32_PROJECT`: STM32 CubeIDE project root (default is the sibling `STM32CubeIDE/workspace_2.2.0/Robocon`).
- `BR_OPENNI2_PATH` or `BR_SDK`: Orbbec OpenNI2 SDK root or its `libs` directory.
- `BR_DEPTH_DUMP`: built Astra depth utility. If unset, Robocon.py checks this checkout and `~/Downloads/br_robot/br_vision/depth_dump`.
- `BR_AI_CPU_THREADS`, `BR_AI_DEVICE`: local inference thread budget and accelerator (`auto` checks CUDA/XPU, then CPU).
- `BR_VISION_DIR`, `BR_VISION_CONFIG`: detector module directory and YAML configuration.
- `BR_VENV_ACTIVATE`: optional Python virtual environment activation script for the legacy camera wrapper.

Install ROS 2 Lyrical and package dependencies, then:

```sh
source /opt/ros/lyrical/setup.bash
cd ros2_ws
export ROS_HOME=/tmp/br-ros-home
rosdep install --from-paths src --ignore-src -r -y
colcon build --base-paths src
colcon test --base-paths src
colcon test-result --verbose
```

## Current field commissioning blockers

The five non-Earth checkpoints (`sky.pt`, `mustika.pt`, `stairs.pt`, `block_placement.pt`, `central_pillar.pt`), measured field waypoints/Nav2 settings, calibrated RGB-D and robot TF, verified LiDAR driver, calibrated wheel/IMU data, and physical actuator/E-stop commissioning are not supplied by this repository. The STM32 pneumatic gate stays disabled until the external MOSFET and limit switch harness is electrically checked. Use the readiness checklist and audit documents before operating the robot.

## Contributing and tests

See [CONTRIBUTING.md](CONTRIBUTING.md). Host tests and ROS 2 CI verify software contracts only; they do not verify physical motion or wiring.

## License

No redistribution license has been selected. See the package metadata and obtain the project owner's decision before adding a license grant.
