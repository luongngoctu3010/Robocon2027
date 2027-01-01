# br_localization

This package launches `robot_localization`'s planar EKF to fuse calibrated wheel
odometry and IMU yaw. It publishes filtered odometry and the `odom -> base_link`
transform for SLAM/navigation.

```sh
ros2 launch br_localization localization.launch.py
```

Configured input contracts are `/br/odom/wheel` (`nav_msgs/Odometry`) and
`/br/imu/data` (`sensor_msgs/Imu`); the config uses only forward velocity/yaw
rate from wheel odometry and yaw/yaw-rate from the IMU. The current BR stack
has no calibrated wheel-odometry producer and no BNO08x ROS driver publishing
these topics. Keep localization disabled until both inputs, frame IDs, units,
orientation convention, covariances, wheel calibration and static sensor TF
have been checked. Override `params_file` after commissioning. The launch itself
was checked, but sensor fusion and TF have not been validated on BR hardware.
