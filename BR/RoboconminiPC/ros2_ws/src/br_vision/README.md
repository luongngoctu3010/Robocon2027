# br_vision

ROS 2 RGB-D wrapper for the existing BR detector at `/home/codientu/Robocon/br_robot/br_vision`.
It synchronizes `sensor_msgs/Image` color/depth messages and publishes typed `br_interfaces/BlockDetectionArray` on `/br/vision/detections` and a migration JSON mirror on `/br/vision/detections_json` (`std_msgs/String`, schema `br_vision.detections.v2`). Each detection carries class/confidence, pixel box/center, tracker lock and ID, source/held flags, and orientation/robot-frame pose only when geometry is calibrated. The array exposes `geometry_calibrated`; by default the model config sets it false, so metric pose, distance, and orientation are invalid even when a depth image is present. 2D class detections remain available. The configured `required_classes` are checked against the checkpoint at startup. The checked-in Earth checkpoint only contains `earth_red`, so the current config requires only that class. Full-match model classes and their separate checkpoints/dataset ZIP paths are listed in the `STRATEGY` dictionary at the top of `/home/codientu/Robocon/Robocon.py`; full-match startup remains blocked until every model exists and multi-model inference is implemented. Set `calibration.confirmed: true` only after camera intrinsics, color-depth registration, camera-to-robot transform, depth scale, and block dimensions are measured and validated on the robot. Missing/untrusted 3D pose is `null` and `pose_valid=false`.

The node expects the camera driver to publish color and registered depth topics. It does not open Astra hardware itself. `16UC1` depth is converted using parameter `depth_scale_16u_to_m` (default 0.001 m/unit); `32FC1` is treated as meters. Set `detector_module_path` and `detector_config` if the detector/model files are elsewhere. The config calibration gate is fail-closed by default; estimated intrinsics and mount values are not hardware-verified.

Run after sourcing ROS 2 and the workspace:

```sh
ros2 run br_vision vision
```

Parameters: `color_topic`, `depth_topic`, `sync_slop_sec`, `depth_scale_16u_to_m`, `detector_module_path`, `detector_config`.

The detector and ROS node require model/runtime dependencies including Ultralytics, OpenCV, NumPy, PyYAML, `cv_bridge`, and `message_filters`. The ROS package build does not validate model inference or camera calibration; bench verification remains pending.
