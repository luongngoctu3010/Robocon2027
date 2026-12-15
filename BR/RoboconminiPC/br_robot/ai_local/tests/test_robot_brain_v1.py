"""Unit tests for local world state, decision, proof and recovery policies."""
from __future__ import annotations

import time
import unittest

from br_ai_core.robot_brain_v1 import LocalRobotBrain
from br_ai_core.strategy_v1.domain import (
    DecisionStatus, MatchState, RobotZone, TaskKind,
)


class LocalRobotBrainTests(unittest.TestCase):
    def setUp(self) -> None:
        self.brain = LocalRobotBrain()
        self.state = MatchState(
            elapsed_s=1.0,
            state_age_s=0.01,
            robot_zone=RobotZone.TRANSFER,
            safety_ok=True,
            localization_valid=True,
            controller_connected=True,
        )

    def _observe_all(self) -> None:
        now = time.monotonic()
        for source in ("rgb", "depth", "vision", "lidar", "stm32",
                       "localization", "mission", "map", "route", "motion",
                       "actuator"):
            self.brain.observe_world(source, {"valid": True}, now)

    def test_stale_world_blocks_ready_strategy(self) -> None:
        decision = self.brain.decide(self.state)
        self.assertEqual(decision.status, DecisionStatus.HOLD)
        self.assertIn("rgb", decision.reason)

    def test_fresh_world_allows_next_task(self) -> None:
        self._observe_all()
        decision = self.brain.decide(self.state)
        self.assertEqual(decision.status, DecisionStatus.READY)
        self.assertEqual(decision.task, TaskKind.RECEIVE_BLOCKS)
        self.assertAlmostEqual(self.brain.world_snapshot()["confidence"], 1.0)

    def test_invalid_sensor_fact_degrades_world_confidence(self) -> None:
        self._observe_all()
        self.brain.observe_world("lidar", {"valid": False})
        world = self.brain.world_snapshot()
        self.assertFalse(world["sources"]["lidar"]["healthy"])
        self.assertIn("lidar", world["degraded_sources"])
        self.assertLess(world["confidence"], 1.0)

    def test_specialist_agents_concur_and_arbiter_unifies_strategy(self) -> None:
        self._observe_all()
        decision = self.brain.decide(self.state)
        self.assertEqual(decision.status, DecisionStatus.READY)
        trace = self.brain.last_agent_trace
        self.assertEqual(
            [vote.agent for vote in trace],
            ["strategy", "world_health", "perception", "localization", "map",
             "route", "motion", "manipulation", "rules", "mission_progress",
             "safety", "time_budget", "arbiter"],
        )
        self.assertTrue(all(vote.approved for vote in trace))

    def test_safety_agent_vetoes_unsafe_state_independently(self) -> None:
        from dataclasses import replace

        self._observe_all()
        unsafe_state = replace(self.state, safety_ok=False)
        decision = self.brain.decide(unsafe_state)
        self.assertEqual(decision.status, DecisionStatus.HOLD)
        self.assertIn("safety", decision.reason)
        self.assertFalse(self.brain.last_agent_trace[-3].approved)
        self.assertFalse(self.brain.last_agent_trace[-1].approved)

    def test_result_confirmation_requires_correct_fresh_evidence(self) -> None:
        evidence = {"source": "rgbd_scene", "samples": 5,
                    "at": time.monotonic(), "details": {"object": "earth_red"}}
        accepted, _ = self.brain.confirm_result("EARTH_STAGED_L1", evidence)
        self.assertTrue(accepted)
        self.assertIn("EARTH_STAGED_L1", self.brain.verified_results)
        wrong_source = dict(evidence, source="stm32_command_ack")
        accepted, _ = self.brain.confirm_result("EARTH_STAGED_L2", wrong_source)
        self.assertFalse(accepted)

    def test_result_confirmation_rejects_stale_or_insufficient_samples(self) -> None:
        stale = {"source": "rgbd_scene", "samples": 5,
                 "at": time.monotonic() - 3.0}
        accepted, _ = self.brain.confirm_result("TOWER1_COMPLETE", stale)
        self.assertFalse(accepted)
        too_few = {"source": "rgbd_scene", "samples": 2,
                   "at": time.monotonic()}
        accepted, _ = self.brain.confirm_result("TOWER1_COMPLETE", too_few)
        self.assertFalse(accepted)

    def test_recovery_retries_only_passive_observation_once(self) -> None:
        first = self.brain.recover("verification_timeout", 0,
                                   command_in_flight=False, safety_ok=True)
        self.assertTrue(first.retry_observation_only)
        second = self.brain.recover("verification_timeout", 1,
                                    command_in_flight=False, safety_ok=True)
        self.assertEqual(second.action, "stop")

    def test_recovery_stops_on_unsafe_or_inflight_actuator(self) -> None:
        unsafe = self.brain.recover("verification_timeout", 0,
                                    command_in_flight=False, safety_ok=False)
        inflight = self.brain.recover("verification_timeout", 0,
                                     command_in_flight=True, safety_ok=True)
        self.assertEqual(unsafe.action, "stop")
        self.assertEqual(inflight.action, "stop")


if __name__ == "__main__":
    unittest.main()
