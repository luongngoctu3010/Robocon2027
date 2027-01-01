# Earth vision mission

The default `Robocon.py` remains a bench diagnostic. The explicit mission
uses the Earth ONNX model, Astra RGB/depth and the green HSV detector.

1. Scan with the camera servo while stationary and transform detections using
   the calibrated camera pose.
2. Align the jaw with the red block. Stop with a 0.50 m gap between the jaw
   contact plane and the estimated near face of the block.
3. Lower and open the jaw, one second per stage. Approach slowly.
4. Stop when camera estimates put the face within the configured jaw tolerance
   for consecutive frames. Close and raise, one second per stage.
5. Find the green placement area. Align the held block centre and check its
   projected footprint against the observed area before commanding placement.

No contact or lift limit switches are required. Camera confirmation estimates
geometric proximity and cannot prove physical contact. The lift uses a timed
one-second dwell, so completion does not prove the cylinder has reached the top.
If the camera loses the red block, the drive stops. Optional RGB-only fitting
uses the projected cube bounding box when close-range depth is unavailable.
It assumes a fully visible cube standing on a level floor and a calibrated
camera. Occlusion or an inaccurate bounding box can invalidate the estimate.

For placement, calibrated wheel odometry carries the last observed green
polygon forward for a bounded distance and time when the camera cannot see it.
Wheel slip, camera occlusion and depth errors can invalidate this estimate.

## Commissioning

Edit `earth_mission.yaml` with measured values. The coordinate origin is the
chassis drive centre, x forward, y left, z up. The supplied 20 cm jaw and 50 cm
camera values are initial estimates. Measure the jaw contact plane and the
held block centre separately, including its yaw. Measure camera optical
position, pitch and servo pulse-to-yaw mapping. The implementation assumes
the camera rotates about its optical centre.

- Measure encoder counts per metre, left/right signs and effective track
  width. Encoder order is front-left, front-right, rear-left, rear-right.
- Verify the drive turn sign, servo centre, HSV thresholds, depth registration,
  camera intrinsics and the red model class name.
- Validate the visual contact tolerance and RGB projection against the real
  jaw and block. Disable `rgb_box_fallback` if the RGB fit is unreliable.
- Check valve polarity, continuous duty, physical E-stop and load support.
  STOP de-energizes coils and may drop a suspended load.

After verifying on a supported, attended robot, set `commissioned: true`.
Install dependencies from `br_vision/requirements.txt` and the Astra OpenNI
runtime on the MiniPC. Flash the updated STM32 firmware.

```sh
python3 Robocon.py --mission --enable-motion
python3 Robocon.py --stop
```

The mission is bounded by configured speed, phase time and blind travel
limits. The physical emergency stop remains necessary. Host tests do not
validate camera performance or physical contact.
