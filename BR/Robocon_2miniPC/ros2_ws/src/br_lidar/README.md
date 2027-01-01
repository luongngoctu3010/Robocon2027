# br_lidar

`lidar_monitor` subscribes to a driver-provided `sensor_msgs/LaserScan` (default `/scan`), validates angle/range metadata and the fraction of finite in-range measurements, publishes accepted scans unchanged on `/br/lidar/scan`, and publishes `br_interfaces/LidarHealth` on `/br/lidar/health`. No input after startup, malformed scans, and mostly invalid scans are reported; invalid scans are not forwarded. It does not start a model-specific serial driver.

The local `sllidar_ros2` package is the Slamtec driver, not a YDLIDAR driver. The requested YDLIDAR A10 model is absent from the official YDLIDAR ROS 2 driver's documented model table, and this machine has no visible serial LiDAR device. The A10 driver/model/serial configuration is therefore an integration blocker; do not substitute SLLiDAR or guess serial parameters. Once the actual driver publishes `LaserScan`, run:

```sh
ros2 launch br_lidar lidar_monitor.launch.py input_topic:=/scan
```

Tests validate scan metadata and range filtering, not a physical LiDAR. See [the YDLIDAR ROS 2 driver](https://github.com/YDLIDAR/ydlidar_ros2_driver) and [its model parameter table](https://github.com/YDLIDAR/ydlidar_ros2_driver/blob/master/details.md).
