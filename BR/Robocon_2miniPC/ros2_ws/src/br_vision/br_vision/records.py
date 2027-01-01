"""Serialization helpers for the documented /br/vision/detections JSON schema."""
import math


def missing_required_classes(required_classes, model_names):
    """Return configured classes absent from a YOLO names mapping or list."""
    if isinstance(model_names, dict):
        actual_names = model_names.values()
    elif isinstance(model_names, (list, tuple)):
        actual_names = model_names
    else:
        actual_names = ()
    actual = {str(name).strip().casefold() for name in actual_names}
    required = {str(name).strip() for name in (required_classes or ()) if str(name).strip()}
    return sorted(name for name in required if name.casefold() not in actual)


def _finite(value):
    if value is None:
        return None
    result = float(value)
    return result if math.isfinite(result) else None


def detection_record(detection, geometry_calibrated=False):
    geometry_calibrated = geometry_calibrated is True
    x1, y1, x2, y2 = (float(v) for v in detection.bbox)
    xyz = detection.xyz_robot
    pose_valid = (geometry_calibrated and xyz is not None and len(xyz) == 3
                  and all(_finite(v) is not None for v in xyz))
    return {
        "class": str(detection.cls_name),
        "confidence": _finite(detection.conf),
        "track_id": int(detection.track_id),
        "locked": bool(detection.locked),
        "bbox_xyxy_px": [x1, y1, x2, y2],
        "center_px": [float(detection.center_px[0]), float(detection.center_px[1])],
        "pose_valid": pose_valid,
        "position_robot_m": [float(v) for v in xyz] if pose_valid else None,
        "distance_m": _finite(detection.dist_m) if geometry_calibrated else None,
        "distance_source": (str(detection.dist_source) if geometry_calibrated else
                            ("uncalibrated" if detection.dist_source else "")),
        "distance_held": bool(detection.dist_held) if geometry_calibrated else False,
        "yaw_robot_deg": _finite(detection.yaw_deg) if geometry_calibrated else None,
        "pose_source": (str(detection.pose_src) if geometry_calibrated else
                        ("uncalibrated" if detection.pose_src or detection.dist_source else "")),
    }


def detections_record(detections, stamp_sec, stamp_nanosec, frame_id, geometry_calibrated=False):
    geometry_calibrated = geometry_calibrated is True
    return {
        "schema": "br_vision.detections.v2",
        "stamp": {"sec": int(stamp_sec), "nanosec": int(stamp_nanosec)},
        "frame_id": str(frame_id),
        "geometry_calibrated": bool(geometry_calibrated),
        "detections": [detection_record(d, geometry_calibrated) for d in detections],
    }


def detection_to_message(record):
    """Convert one JSON-compatible detector record into the typed ROS interface."""
    from br_interfaces.msg import BlockDetection

    message = BlockDetection()
    message.class_name = record["class"]
    message.confidence = _finite(record["confidence"]) or 0.0
    message.track_id = int(record["track_id"])
    message.locked = bool(record["locked"])
    message.bbox_xyxy_px = [float(v) for v in record["bbox_xyxy_px"]]
    message.center_px = [float(v) for v in record["center_px"]]
    message.pose_valid = bool(record["pose_valid"])
    message.position_robot_m = ([float(v) for v in record["position_robot_m"]]
                                if message.pose_valid else [0.0, 0.0, 0.0])
    message.distance_valid = record["distance_m"] is not None
    message.distance_m = _finite(record["distance_m"]) or 0.0
    message.distance_source = str(record["distance_source"])
    message.distance_held = bool(record["distance_held"])
    message.orientation_valid = record["yaw_robot_deg"] is not None
    message.yaw_robot_deg = _finite(record["yaw_robot_deg"]) or 0.0
    message.pose_source = str(record["pose_source"])
    return message
