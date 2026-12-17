"""Pure mapping/validation for mission navigation action inputs."""
import math
import re


NAVIGATION_ACTIONS = {
    "navigate_ramp_entry": ("ramp_entry", "ARRIVED_RAMP_ENTRY"),
    "navigate_transfer_up_ramp": ("transfer", "ARRIVED_TRANSFER"),
    "navigate_transfer": ("transfer", "ARRIVED_TRANSFER"),
    "navigate_transfer_for_round2": ("transfer", "ARRIVED_TRANSFER"),
    "navigate_transfer_for_round3": ("transfer", "ARRIVED_TRANSFER"),
    "navigate_transfer_for_round4": ("transfer", "ARRIVED_TRANSFER"),
    "navigate_transfer_and_wait_for_tr_handover": ("transfer", "ARRIVED_TRANSFER"),
    "navigate_stairs_l1": ("stairs_l1", "ARRIVED_STAIRS_L1"),
    "navigate_stairs_l2": ("stairs_l2", "ARRIVED_STAIRS_L2"),
    "navigate_tower1": ("tower1", "ARRIVED_TOWER1"),
    "navigate_l1_earth_staging": ("l1_earth_staging", "ARRIVED_EARTH_STAGE_L1"),
    "navigate_l2_earth_staging": ("l2_earth_staging", "ARRIVED_EARTH_STAGE_L2"),
    "navigate_tower2": ("tower2", "ARRIVED_TOWER2"),
    "navigate_l2_tower2": ("tower2", "ARRIVED_TOWER2"),
    "navigate_l2_central_pillar": ("central_pillar", "ARRIVED_CENTRAL_PILLAR"),
    "navigate_transfer_for_post_mustika_earth": ("transfer", "ARRIVED_TRANSFER"),
    "navigate_transfer_for_post_mustika_earth_sky": ("transfer", "ARRIVED_TRANSFER"),
}


def resolve_waypoint_action(action_name):
    """Return (waypoint key, success event) or None for non-navigation actions."""
    route = NAVIGATION_ACTIONS.get(action_name)
    if route is not None:
        return route
    match = re.fullmatch(r"navigate_extra_tower_spot_(\d+)", action_name)
    if match:
        return ("extra_tower_spot_" + match.group(1), "ARRIVED_POST_MUSTIKA_SPOT")
    return None


def parse_waypoint(values):
    """Accept a configured [x_m, y_m, yaw_rad] finite pose, else return None."""
    if not isinstance(values, (list, tuple)) or len(values) != 3:
        return None
    try:
        pose = tuple(float(value) for value in values)
    except (TypeError, ValueError, OverflowError):
        return None
    return pose if all(math.isfinite(value) for value in pose) else None
