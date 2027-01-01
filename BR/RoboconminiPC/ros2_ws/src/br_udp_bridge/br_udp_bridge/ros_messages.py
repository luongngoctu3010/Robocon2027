"""Conversions from validated wire records to generated ROS message types."""

def telemetry_to_message(values, stamp, frame_id="br_base"):
    from br_interfaces.msg import RobotTelemetry

    message = RobotTelemetry()
    message.header.stamp = stamp
    message.header.frame_id = frame_id
    message.firmware_uptime_ms = values["uptime_ms"]
    message.accepted_command_seq_valid = values["accepted_command_seq"] is not None
    message.accepted_command_seq = values["accepted_command_seq"] or 0
    message.robot_state = values["robot_state"]
    message.safety_flags = values["safety_flags"]
    message.validity_flags = values["validity_flags"]
    message.body_velocity_valid = values["body_velocity"] is not None
    message.body_velocity = list(values["body_velocity"] or (0, 0, 0))
    message.encoders_valid = values["encoder_counts"] is not None
    message.encoder_counts = list(values["encoder_counts"] or (0, 0, 0, 0))
    message.range_valid = values["range_mm"] is not None
    message.range_mm = values["range_mm"] or 0
    message.imu_yaw_valid = values["imu_yaw_centideg"] is not None
    message.imu_yaw_centideg = values["imu_yaw_centideg"] or 0
    message.cylinder_limits_valid = values["cylinder_limit_mask"] is not None
    message.cylinder_limit_mask = values["cylinder_limit_mask"] or 0
    message.stepper_limits_valid = values["stepper_limit_mask"] is not None
    message.stepper_limit_mask = values["stepper_limit_mask"] or 0
    object_presence = values.get("object_presence_mask")
    message.object_presence_valid = object_presence is not None
    message.object_presence_mask = object_presence or 0
    return message


def fault_to_message(fault_code, source_id, related_sequence, firmware_tick_ms, stamp,
                     detail="STM32 fault event"):
    from br_interfaces.msg import RobotFault

    message = RobotFault()
    message.header.stamp = stamp
    message.fault_code = fault_code
    message.source_id = source_id
    message.related_sequence = related_sequence
    message.firmware_tick_ms = firmware_tick_ms
    message.detail = detail
    return message
