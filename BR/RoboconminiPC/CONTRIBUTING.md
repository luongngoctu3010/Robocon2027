# Contributing

## Change workflow

1. Keep match sequencing in the top-level `Robocon.py` strategy and executor. Keep ROS 2 packages responsible for typed interfaces, bridge, navigation, and device nodes; do not create another match entry point.
2. Keep machine-specific SDK, firmware, model, and calibration locations in environment/configuration values. Do not commit personal home-directory paths, credentials, trained weights, or measured field data without authorization.
3. Preserve fail-closed startup: missing calibration, stale sensor data, missing ACK, or uncommissioned hardware must not enable motion.
4. Add or update focused tests for software behavior. Simulation and unit tests must be described as such, never as hardware commissioning.

## Local checks

```sh
source /opt/ros/lyrical/setup.bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --base-paths src
colcon test --base-paths src
colcon test-result --verbose
```

From repository root, also run `python3 -m compileall Robocon.py br_robot/br_vision` and `bash -n br_robot/br_vision/run_robot.sh br_robot/br_vision/run_astra.sh br_robot/br_vision/build_depth_dump.sh`.

## Hardware changes

Never mark an actuator or sensor commissioned based only on a mocked test. Record electrical polarity, pin mapping, power/driver rating, E-stop behavior, calibration method, and supervised bench evidence. Keep `PNEUMATIC_IO_COMMISSIONED` disabled until physical review is complete.

## License

The repository owner has not selected a license. Do not add a license header or change package license metadata until the owner specifies the intended redistribution terms.
