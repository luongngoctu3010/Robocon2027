# br_interfaces

Typed ROS 2 messages for the BR robot. `BlockDetectionArray` is the perception output and reports whether robot-frame geometry has passed calibration, with validity flags on individual metric fields. `RobotTelemetry` mirrors UDP telemetry fields and carries validity explicitly; `RobotFault` carries the fault event; mission event/action JSON payloads remain as migration envelopes around the existing rule FSM; pneumatic and task-control command payloads match the intended UDP command fields.

Units: robot-frame position in meters, bbox/center in pixels, yaw in degrees, range in millimeters, body velocity `[vx_mm_s, vy_mm_s, wz_mrad_s]`, encoder counters in raw ticks. `action` for PneumaticCommand is 1=extend, 2=retract; `operation` for TaskControl is 1=start, 2=pause, 3=resume, 4=cancel. Firmware implements the direct v1 ACTUATOR channel command with limit-switch completion, but `PNEUMATIC_IO_COMMISSIONED=0U` rejects it until the external MOSFET stage and wiring are commissioned. The v1 TASK_CONTROL command remains unsupported.

`LidarHealth` reports input-scan metadata/data validity, sample count, observed scan rate and valid-range fraction.
