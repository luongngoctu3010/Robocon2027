# br_bringup

Unified launch entry point for the current BR ROS nodes:

```sh
ros2 launch br_bringup bringup.launch.py
```

The UDP bridge and logical task manager start by default. The bridge remains disarmed (`/br/enable` defaults false) and sends STOP frames unless valid enable/motion commands arrive. The camera, vision, LiDAR monitor, localization, navigation, robot description, and SLAM are opt-in (`enable_camera`, `enable_vision`, `enable_lidar_monitor`, `enable_localization`, `enable_navigation`, `enable_robot_description`, `enable_slam` default false) because this host currently lacks a V4L2 camera device, the A10 model-specific driver is unresolved, vision needs valid RGB-D calibration, localization needs calibrated wheel odometry and IMU topics, SLAM needs measured odometry/TF, and navigation needs commissioned Nav2 parameters and measured waypoint poses; robot description needs a team-supplied calibrated URDF/Xacro. Enable vision only when image topics exist; enable the LiDAR monitor only when an upstream driver publishes `LaserScan`; enable localization only when its configured wheel-odometry and IMU topics are valid; enable SLAM only when validated scans, odometry, `odom -> base_link`, and the measured base-to-LiDAR transform are available; enable navigation only after a field-specific Nav2 file and waypoint file are commissioned.

Useful arguments: `stm32_ip`, `color_source`, `depth_dump`, `scan_input_topic`, `robot_description_file`, `openni_path`, `detector_config`, `vision_module_path`, plus the `enable_*` switches. Paths can be supplied by launch arguments or environment (`BR_OPENNI2_PATH`, `BR_DEPTH_DUMP`, `BR_VISION_CONFIG`, `BR_VISION_DIR`). This launch starts no YDLIDAR serial driver and does not arm robot motion. For a match, run repository-root `python3 Robocon.py`; this launch is for isolated development/diagnostics and must not be run as a second mission controller.

To publish a calibrated robot model, set `enable_robot_description:=true` and provide `robot_description_file:=/path/to/measured_br.urdf.xacro`. No description file or physical transforms are guessed by this package.
