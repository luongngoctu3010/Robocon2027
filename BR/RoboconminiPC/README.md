# BR Robocon MiniPC

`Robocon.py` is the single supported full mission entry point. It coordinates the strategy with the ROS 2 task manager, Nav2 actions and STM32 UDP bridge. `br_robot/br_vision/run_robot.sh` and `run_astra.sh` are compatibility wrappers only.

The supported BR detector and RGB-D helper sources live in `br_robot/br_vision`; `br_vision_v3/br_vision` is a retained legacy snapshot and is not imported by the full mission. Keep new vision changes in the supported directory. Model checkpoints (`*.pt`) and the locally built `depth_dump` helper are ignored by Git; rebuild the helper from `depth_dump.cpp` and the local Orbbec SDK.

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
- `BR_DEPTH_DUMP`: built Astra depth utility.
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

The four non-Earth checkpoints (`sky.pt`, `mustika.pt`, `block_placement.pt`, `central_pillar.pt`), measured field waypoints/Nav2 settings, calibrated RGB-D and robot TF, verified LiDAR driver, calibrated wheel/IMU data, and physical actuator/E-stop commissioning are not supplied by this repository. The official field has no L1-L2 stairs; the level-transition route and mechanism require commissioning, and its software gate remains disabled. The STM32 pneumatic gate stays disabled until the external MOSFET and limit switch harness is electrically checked. Use the readiness checklist and audit documents before operating the robot.

## Contributing and tests

See [CONTRIBUTING.md](CONTRIBUTING.md). Host tests and ROS 2 CI verify software contracts only; they do not verify physical motion or wiring.

## License

No redistribution license has been selected. See the package metadata and obtain the project owner's decision before adding a license grant.
