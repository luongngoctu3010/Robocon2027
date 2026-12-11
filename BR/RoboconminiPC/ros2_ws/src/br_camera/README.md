# br_camera

Publishes Astra RGB-D images from two existing Linux sources: OpenCV/V4L2 for UVC color, and the existing isolated C++ `depth_dump` helper for Orbbec OpenNI2 depth. The subprocess isolation follows the current BR detector workflow because loading OpenNI2 in the YOLO process previously caused allocator instability.

Topics: `/camera/color/image_raw` (`bgr8`) and `/camera/depth/image_raw` (`16UC1`, millimeters). Both receive the same ROS timestamp only after their host arrival times are within `max_pair_skew_sec` (default 80 ms). This is approximate software pairing; Astra's color and depth are not hardware-trigger synchronized here. Depth is resized to requested output dimensions, matching the existing detector pipeline; depth-to-color alignment and camera extrinsics still need measured validation. The vision node keeps metric outputs invalid until the shared detector config explicitly confirms calibration.

Run with ROS 2 sourced:

```sh
ros2 run br_camera camera
```

Parameters: `color_source` (V4L2 index), `width`, `height`, `fps`, `openni_path`, `depth_dump`, `max_pair_skew_sec`, `color_frame_id`, `depth_frame_id`. The defaults match the current machine's extracted Orbbec SDK and project helper. Override paths on another machine. The OpenNI2 runtime directory must contain `libOpenNI2.so` and `OpenNI2/Drivers/liborbbec.so`.

A read-only OpenNI probe on this host successfully read Astra depth at 640x480. At the time of package implementation, `/dev/video*` was absent, so the RGB UVC side has not been verified and the complete ROS camera node is not yet confirmed on this host. See the system audit. Unit tests validate the binary depth framing only.
