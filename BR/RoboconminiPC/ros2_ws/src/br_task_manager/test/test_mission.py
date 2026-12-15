import unittest

from br_task_manager.mission import MissionMachine, State


class MissionTest(unittest.TestCase):
    def setUp(self):
        self.m = MissionMachine()
        self.t = 0.0
        self.m.tick(self.t)  # BOOT -> SELF_CHECK

    def next_time(self):
        self.t += 1
        return self.t

    def go_to_transfer(self):
        self.m.handle({"name": "SELF_CHECK_OK"}, self.next_time())
        self.m.handle({"name": "START_SIGNAL"}, self.next_time())
        self.m.handle({"name": "INITIALIZED"}, self.next_time())
        self.m.handle({"name": "ARRIVED_RAMP_ENTRY"}, self.next_time())
        self.m.handle({"name": "ARRIVED_TRANSFER"}, self.next_time())

    def climb_to_l2(self):
        self.m.handle({"name": "ARRIVED_STAIRS_L1"}, self.next_time())
        self.m.handle({"name": "L2_REACHED"}, self.next_time())

    def descend_to_l1(self):
        self.m.handle({"name": "ARRIVED_STAIRS_L2"}, self.next_time())
        self.m.handle({"name": "L1_REACHED"}, self.next_time())

    def run_two_towers_to_sanctuary(self):
        self.go_to_transfer()
        self.m.handle({"name": "BLOCKS_SECURED", "earth": 1, "sky": 0}, self.next_time())
        self.m.handle({"name": "ARRIVED_EARTH_STAGE_L1"}, self.next_time())
        self.m.handle({"name": "EARTH_STAGED_L1"}, self.next_time())
        self.m.handle({"name": "ARRIVED_TRANSFER"}, self.next_time())
        self.m.handle({"name": "BLOCKS_SECURED", "earth": 1, "sky": 1}, self.next_time())
        self.m.handle({"name": "ARRIVED_TOWER1"}, self.next_time())
        self.m.handle({"name": "TOWER1_EARTH_BOTTOM_PLACED"}, self.next_time())
        self.m.handle({"name": "TOWER1_EARTH_MIDDLE_PLACED"}, self.next_time())
        self.m.handle({"name": "TOWER1_COMPLETE"}, self.next_time())
        self.m.handle({"name": "ARRIVED_TRANSFER"}, self.next_time())
        self.m.handle({"name": "BLOCKS_SECURED", "earth": 1, "sky": 0}, self.next_time())
        self.climb_to_l2()
        self.m.handle({"name": "ARRIVED_EARTH_STAGE_L2"}, self.next_time())
        self.m.handle({"name": "EARTH_STAGED_L2"}, self.next_time())
        self.descend_to_l1()
        self.m.handle({"name": "ARRIVED_TRANSFER"}, self.next_time())
        self.m.handle({"name": "BLOCKS_SECURED", "earth": 1, "sky": 1}, self.next_time())
        self.climb_to_l2()
        self.m.handle({"name": "ARRIVED_TOWER2"}, self.next_time())
        self.m.handle({"name": "TOWER2_EARTH_BASE_PLACED"}, self.next_time())
        self.m.handle({"name": "TOWER2_EARTH_MIDDLE_PLACED"}, self.next_time())
        self.m.handle({"name": "TOWER2_COMPLETE"}, self.next_time())

    def test_happy_path_enforces_two_towers_then_waits_when_no_extra_spots_exist(self):
        self.m.post_mustika_spot_count = 0
        self.run_two_towers_to_sanctuary()
        self.assertEqual(self.m.state, State.CHECK_SANCTUARY)
        self.assertEqual(self.m.handle({"name": "SANCTUARY_VERIFIED", "complete_towers": 2,
                                        "complete_tower_in_shared_area": True}, self.next_time())[0]["state"], State.NAVIGATE_STAIRS_L2.value)
        self.descend_to_l1()
        self.m.handle({"name": "MUSTIKA_HANDOVER_READY"}, self.next_time())
        self.m.handle({"name": "MUSTIKA_SECURED", "stable_grip": True}, self.next_time())
        self.climb_to_l2()
        self.m.handle({"name": "ARRIVED_CENTRAL_PILLAR"}, self.next_time())
        self.m.handle({"name": "MUSTIKA_ENSHRINED", "stable_in_receptacle": True}, self.next_time())
        self.assertEqual(self.m.state, State.NAVIGATE_STAIRS_L2)
        self.assertFalse(self.m.mustika_carried)
        self.descend_to_l1()
        self.assertEqual(self.m.state, State.POST_MUSTIKA_WAITING_FOR_SPOTS)
        self.assertEqual(self.m.tick(self.m.match_started_at + 180.0)[0]["action"],
                         "stop_match_timer_expired")
        self.assertEqual(self.m.state, State.MATCH_ENDED)

    def test_rejects_wrong_initial_handover(self):
        self.go_to_transfer()
        self.m.handle({"name": "BLOCKS_SECURED", "earth": 2, "sky": 0}, self.next_time())
        self.assertEqual(self.m.state, State.ERROR)

    def test_rejects_sanctuary_without_shared_area_tower(self):
        self.run_two_towers_to_sanctuary()
        self.m.handle({"name": "SANCTUARY_VERIFIED", "complete_towers": 2,
                       "complete_tower_in_shared_area": False}, self.next_time())
        self.assertEqual(self.m.state, State.ERROR)

    def test_rejects_mustika_before_sanctuary(self):
        self.go_to_transfer()
        self.m.handle({"name": "BLOCKS_SECURED", "earth": 1, "sky": 0}, self.next_time())
        self.m.handle({"name": "MUSTIKA_SECURED", "stable_grip": True}, self.next_time())
        self.assertEqual(self.m.state, State.ERROR)

    def test_rejects_middle_earth_before_bottom(self):
        self.m.state = State.BUILD_TOWER1
        self.m.transfer_round = 2
        self.m.earth_staged_l1 = True
        self.m.earth_carried = 1
        self.m.sky_carried = 1
        self.m.handle({"name": "TOWER1_EARTH_MIDDLE_PLACED"}, self.next_time())
        self.assertEqual(self.m.state, State.ERROR)

    def test_mustika_drop_latches_error_and_clears_carry_flag(self):
        self.m.sanctuary_achieved = True
        self.m.mustika_carried = True
        self.m.state = State.NAVIGATE_CENTRAL_PILLAR
        self.m.handle({"name": "MUSTIKA_DROPPED"}, self.next_time())
        self.assertEqual(self.m.state, State.ERROR)
        self.assertFalse(self.m.mustika_carried)

    def test_four_transfer_rounds_stage_earth_before_tower_placement(self):
        self.go_to_transfer()
        a = self.m.handle({"name": "BLOCKS_SECURED", "earth": 1, "sky": 0}, self.next_time())
        self.assertEqual(a[0]["action"], "navigate_l1_earth_staging")
        self.m.handle({"name": "ARRIVED_EARTH_STAGE_L1"}, self.next_time())
        self.m.handle({"name": "EARTH_STAGED_L1"}, self.next_time())
        self.assertTrue(self.m.earth_staged_l1)
        self.assertEqual((self.m.earth_carried, self.m.sky_carried), (0, 0))
        self.m.handle({"name": "ARRIVED_TRANSFER"}, self.next_time())
        self.m.handle({"name": "BLOCKS_SECURED", "earth": 1, "sky": 1}, self.next_time())
        self.assertEqual(self.m.state, State.NAVIGATE_TOWER1)
        self.m.handle({"name": "ARRIVED_TOWER1"}, self.next_time())
        self.m.handle({"name": "TOWER1_EARTH_BOTTOM_PLACED"}, self.next_time())
        self.m.handle({"name": "TOWER1_EARTH_MIDDLE_PLACED"}, self.next_time())
        self.m.handle({"name": "TOWER1_COMPLETE"}, self.next_time())
        self.assertTrue(self.m.tower1_complete)
        self.m.handle({"name": "ARRIVED_TRANSFER"}, self.next_time())
        self.m.handle({"name": "BLOCKS_SECURED", "earth": 1, "sky": 0}, self.next_time())
        self.climb_to_l2()
        self.m.handle({"name": "ARRIVED_EARTH_STAGE_L2"}, self.next_time())
        self.m.handle({"name": "EARTH_STAGED_L2"}, self.next_time())
        self.descend_to_l1()
        self.assertTrue(self.m.earth_staged_l2)
        self.m.handle({"name": "ARRIVED_TRANSFER"}, self.next_time())
        self.m.handle({"name": "BLOCKS_SECURED", "earth": 1, "sky": 1}, self.next_time())
        self.climb_to_l2()
        self.m.handle({"name": "ARRIVED_TOWER2"}, self.next_time())
        self.m.handle({"name": "TOWER2_EARTH_BASE_PLACED"}, self.next_time())
        self.m.handle({"name": "TOWER2_EARTH_MIDDLE_PLACED"}, self.next_time())
        self.m.handle({"name": "TOWER2_COMPLETE"}, self.next_time())
        self.assertEqual(self.m.state, State.CHECK_SANCTUARY)
        self.assertFalse(self.m.earth_staged_l1)
        self.assertFalse(self.m.earth_staged_l2)

    def test_emergency_stop_requires_physical_reset(self):
        self.m.handle({"name": "EMERGENCY_STOP"}, self.next_time())
        self.assertEqual(self.m.state, State.EMERGENCY_STOP)
        self.m.handle({"name": "CLEAR_EMERGENCY_STOP", "safety_ok": True}, self.next_time())
        self.assertEqual(self.m.state, State.EMERGENCY_STOP)
        self.m.handle({"name": "CLEAR_EMERGENCY_STOP", "physical_reset": True,
                       "safety_ok": True}, self.next_time())
        self.assertEqual(self.m.state, State.ERROR)
        self.m.handle({"name": "RECOVER", "safety_ok": True, "mission_reconciled": True,
                       "resume_state": "SELF_CHECK", "transfer_round": 0,
                       "earth_carried": 0, "sky_carried": 0,
                       "mustika_carried": False, "sanctuary_achieved": False,
                       "earth_staged_l1": False, "earth_staged_l2": False,
                       "tower1_earth_complete": False, "tower1_complete": False,
                       "tower2_base_complete": False, "tower2_middle_complete": False,
                       "tower2_complete": False}, self.next_time())
        self.assertEqual(self.m.state, State.SELF_CHECK)

    def test_recovery_accepts_post_mustika_transfer_descent(self):
        event = {
            "name": "RECOVER", "safety_ok": True, "mission_reconciled": True,
            "resume_state": "DESCEND_TO_L1", "transfer_round": 4,
            "earth_carried": 0, "sky_carried": 0, "mustika_carried": False,
            "sanctuary_achieved": True, "earth_staged_l1": False,
            "earth_staged_l2": False, "tower1_earth_complete": True,
            "tower1_complete": True, "tower2_base_complete": True,
            "tower2_middle_complete": True, "tower2_complete": True,
            "l1_destination": "post_mustika_transfer",
        }
        self.m.state = State.ERROR
        actions = self.m.handle(event, self.next_time())
        self.assertEqual(self.m.state, State.DESCEND_TO_L1)
        self.assertEqual(actions[0]["action"], "resume_reconciled_phase")

    def test_match_timeout_stops_at_three_minutes(self):
        self.m.handle({"name": "SELF_CHECK_OK"}, self.next_time())
        self.m.handle({"name": "START_SIGNAL"}, self.next_time())
        actions = self.m.tick(self.m.match_started_at + 180.0)
        self.assertEqual(self.m.state, State.MATCH_ENDED)
        self.assertEqual(actions[0]["action"], "stop_match_timer_expired")

    def test_initial_route_reaches_red_ramp_before_l1_transfer(self):
        self.m.handle({"name": "SELF_CHECK_OK"}, self.next_time())
        self.m.handle({"name": "START_SIGNAL"}, self.next_time())
        action = self.m.handle({"name": "INITIALIZED"}, self.next_time())
        self.assertEqual(self.m.state, State.NAVIGATE_RAMP_ENTRY)
        self.assertEqual(action[0]["action"], "navigate_ramp_entry")
        action = self.m.handle({"name": "ARRIVED_RAMP_ENTRY"}, self.next_time())
        self.assertEqual(self.m.state, State.NAVIGATE_TRANSFER)
        self.assertEqual(action[0]["action"], "navigate_transfer_up_ramp")
        self.m.handle({"name": "ARRIVED_TRANSFER"}, self.next_time())
        self.assertEqual(self.m.state, State.RECEIVE_BLOCKS)

    def test_navigation_failure_latches_error_during_navigation(self):
        self.m.state = State.NAVIGATE_TRANSFER
        actions = self.m.handle({"name": "NAVIGATION_FAILED", "reason": "Nav2 unavailable"},
                                self.next_time())
        self.assertEqual(self.m.state, State.ERROR)
        self.assertEqual(actions[0]["action"], "stop_and_report_error")
        self.assertIn("Nav2 unavailable", self.m.last_error)

    def test_state_timeout_enters_error(self):
        actions = self.m.tick(self.m.entered_at + self.m.timeouts[State.SELF_CHECK])
        self.assertEqual(self.m.state, State.ERROR)
        self.assertIn("timeout", actions[0]["detail"])

    def test_carry_limit_violation_is_rejected(self):
        self.go_to_transfer()
        self.m.handle({"name": "BLOCKS_SECURED", "earth": 1, "sky": 0}, self.next_time())
        self.assertEqual(self.m.earth_carried + self.m.sky_carried, 1)
        # Corrupt/stale inventory cannot accept another batch in the same receive phase.
        self.m.state = State.RECEIVE_BLOCKS
        self.m.handle({"name": "BLOCKS_SECURED", "earth": 2, "sky": 0}, self.next_time())
        self.assertEqual(self.m.state, State.ERROR)


if __name__ == "__main__":
    unittest.main()
