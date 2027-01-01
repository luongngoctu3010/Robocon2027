# br_slam

`br_slam` wraps the installed ROS 2 Lyrical SLAM Toolbox asynchronous online
mapper and ships a BR parameter profile. It consumes validated `/br/lidar/scan`
from `br_lidar` and defaults to `map`, `odom`, and `base_link` frame names.

```sh
ros2 launch br_slam slam.launch.py
```

Run after a LiDAR driver, `br_lidar`, and a valid TF tree are available. This
package does not start LiDAR hardware, estimate wheel odometry, create
`odom -> base_link`, or publish `base_link -> laser`. The `LaserScan`
`header.frame_id` must have a measured static transform to the base. Override
`slam_params_file` when measured frame names differ. Set `use_sim_time:=true`
only when a simulation clock is available.

The profile follows the installed Lyrical SLAM Toolbox online-async defaults,
with the BR validated scan topic and existing `base_link` naming convention.
Mapping quality and transform timing still need validation with physical LiDAR,
calibrated odometry, and the match field.
