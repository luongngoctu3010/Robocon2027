"""Pure validation rules for incoming sensor_msgs/LaserScan records."""
import math


def validate_scan(scan, min_valid_fraction=0.2):
    count = len(scan.ranges)
    angle_ok = (count >= 2 and math.isfinite(scan.angle_min) and
                math.isfinite(scan.angle_max) and math.isfinite(scan.angle_increment) and
                scan.angle_increment > 0.0 and scan.angle_max > scan.angle_min)
    range_ok = (math.isfinite(scan.range_min) and math.isfinite(scan.range_max) and
                0.0 <= scan.range_min < scan.range_max)
    valid_count = 0
    if range_ok:
        valid_count = sum(1 for value in scan.ranges
                          if math.isfinite(value) and scan.range_min <= value <= scan.range_max)
    fraction = valid_count / count if count else 0.0
    valid = angle_ok and range_ok and count > 0 and min_valid_fraction > 0.0 and fraction >= min_valid_fraction
    if count == 0:
        reason = "EMPTY_SCAN"
    elif not angle_ok:
        reason = "BAD_ANGLE_METADATA"
    elif not range_ok:
        reason = "BAD_RANGE_METADATA"
    elif fraction < min_valid_fraction:
        reason = "TOO_FEW_VALID_RANGES"
    else:
        reason = "OK"
    return {"valid": valid, "sample_count": count, "valid_fraction": fraction,
            "angle_metadata_valid": angle_ok, "range_metadata_valid": range_ok,
            "status": reason}
