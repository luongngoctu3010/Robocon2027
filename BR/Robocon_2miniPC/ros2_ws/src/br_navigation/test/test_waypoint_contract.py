import unittest

from br_navigation.waypoint_contract import parse_waypoint, resolve_waypoint_action


class WaypointContractTest(unittest.TestCase):
    def test_mission_navigation_actions_map_to_expected_waypoints_and_events(self):
        self.assertEqual(resolve_waypoint_action("navigate_ramp_entry"),
                         ("ramp_entry", "ARRIVED_RAMP_ENTRY"))
        self.assertEqual(resolve_waypoint_action("navigate_transfer_up_ramp"),
                         ("transfer", "ARRIVED_TRANSFER"))
        self.assertEqual(resolve_waypoint_action("navigate_transfer"),
                         ("transfer", "ARRIVED_TRANSFER"))
        self.assertEqual(resolve_waypoint_action("navigate_transfer_for_round3"),
                         ("transfer", "ARRIVED_TRANSFER"))
        self.assertEqual(resolve_waypoint_action("navigate_tower1"),
                         ("tower1", "ARRIVED_TOWER1"))
        self.assertEqual(resolve_waypoint_action("navigate_l1_earth_staging"),
                         ("l1_earth_staging", "ARRIVED_EARTH_STAGE_L1"))
        self.assertEqual(resolve_waypoint_action("navigate_l2_earth_staging"),
                         ("l2_earth_staging", "ARRIVED_EARTH_STAGE_L2"))
        self.assertEqual(resolve_waypoint_action("navigate_tower2"),
                         ("tower2", "ARRIVED_TOWER2"))
        self.assertEqual(resolve_waypoint_action("navigate_l2_tower2"),
                         ("tower2", "ARRIVED_TOWER2"))
        self.assertEqual(resolve_waypoint_action("navigate_l2_central_pillar"),
                         ("central_pillar", "ARRIVED_CENTRAL_PILLAR"))
        self.assertEqual(resolve_waypoint_action(
            "navigate_transfer_and_wait_for_tr_handover"),
            ("transfer", "ARRIVED_TRANSFER"))
        self.assertIsNone(resolve_waypoint_action("place_mustika"))

    def test_pose_requires_three_finite_coordinates(self):
        self.assertEqual(parse_waypoint([1, -2.5, 3.14]), (1.0, -2.5, 3.14))
        self.assertIsNone(parse_waypoint([]))
        self.assertIsNone(parse_waypoint([1, 2]))
        self.assertIsNone(parse_waypoint([1, 2, float("nan")]))
        self.assertIsNone(parse_waypoint([1, 2, "bad"]))


if __name__ == "__main__":
    unittest.main()
