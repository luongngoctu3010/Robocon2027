# br_vision

ROS 2 RGB-D wrapper for the existing BR detector at `../../../br_robot/br_vision`.
It synchronizes `sensor_msgs/Image` color/depth messages and publishes typed `br_interfaces/BlockDetectionArray` on `/br/vision/detections` and a migration JSON mirror on `/br/vision/detections_json` (`std_msgs/String`, schema `br_vision.detections.v2`). Each detection carries class/confidence, pixel box/center, tracker lock and ID, source/held flags, and orientation/robot-frame pose only when geometry is calibrated. The array exposes `geometry_calibrated`; by default the model config sets it false, so metric pose, distance, and orientation are invalid even when a depth image is present. 2D class detections remain available. The ROS wrapper checks the configured `required_classes` against its checkpoint at startup. The full-mission `Robocon.py` executor can merge independent checkpoints listed in the strategy and asset registry; startup remains blocked until all required files exist and calibrated geometry/waypoints pass preflight. Set `calibration.confirmed: true` only after camera intrinsics, color-depth registration, camera-to-robot transform, depth scale, and block dimensions are measured and validated on the robot. Missing/untrusted 3D pose is `null` and `pose_valid=false`.

The node expects the camera driver to publish color and registered depth topics. It does not open Astra hardware itself. `16UC1` depth is converted using parameter `depth_scale_16u_to_m` (default 0.001 m/unit); `32FC1` is treated as meters. Set `detector_module_path` and `detector_config` if the detector/model files are elsewhere. The config calibration gate is fail-closed by default; estimated intrinsics and mount values are not hardware-verified.

Run after sourcing ROS 2 and the workspace:

```sh
ros2 run br_vision vision
```

Parameters: `color_topic`, `depth_topic`, `sync_slop_sec`, `depth_scale_16u_to_m`, `detector_module_path`, `detector_config`.

The detector and ROS node require model/runtime dependencies including Ultralytics, OpenCV, NumPy, PyYAML, `cv_bridge`, and `message_filters`. The ROS package build does not validate model inference or camera calibration; bench verification remains pending.
