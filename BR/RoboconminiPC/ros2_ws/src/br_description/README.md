# br_description

This package provides the ROS 2 `robot_state_publisher` entry point for a BR
URDF/Xacro model supplied by the team after measurement. It intentionally has
no default geometry, wheel layout, or sensor transforms. Those values are
needed for `base_link`, wheel frames, Astra, LiDAR, and IMU alignment; inventing
them would create incorrect odometry, SLAM, and Nav2 transforms.

Supply a calibrated model explicitly:

```sh
ros2 launch br_description robot_state_publisher.launch.py \
  description_file:=/path/to/calibrated_br_robot.urdf.xacro
```

This package does not create `odom -> base_link`; the wheel odometry/localization
pipeline owns that transform. Do not enable this publisher for navigation until
the supplied model's sensor origins and frame names have been checked against
the assembled robot. See `Documentation/BR_SYSTEM_AUDIT.md` and
`Documentation/STM32_PIN_CONFLICTS.md` for unresolved physical blockers.
