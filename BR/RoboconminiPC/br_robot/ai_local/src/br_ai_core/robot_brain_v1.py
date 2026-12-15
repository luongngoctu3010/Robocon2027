"""Local BR brain: world snapshot, tactical decisions, result proofs, recovery policy.

It never emits PWM, pneumatic, or raw actuator commands. ROS 2 and the STM32
remain the execution and safety layers.
"""
from __future__ import annotations

import time
from typing import Any

from br_ai_core.agents import (
    EvidenceAgent, MultiAgentCoordinator, RecoveryAgent, RecoveryDecision,
)
from br_ai_core.strategy_v1.domain import Decision, DecisionStatus, MatchState, TaskKind
from br_ai_core.strategy_v1.planner import StrategicPlanner


class LocalRobotBrain:
    """State-based tactical brain with evidence ledger and bounded recovery."""

    _SOURCE_MAX_AGE_S = {
        "rgb": 0.35, "depth": 0.35, "vision": 0.50, "lidar": 0.60,
        "stm32": 0.40, "localization": 0.50, "mission": 1.00,
        "map": 1.00, "route": 0.50, "motion": 0.40, "actuator": 0.40,
    }

    def __init__(self, planner: StrategicPlanner | None = None) -> None:
        canonical_planner = planner or StrategicPlanner()
        self._coordinator = MultiAgentCoordinator(planner=canonical_planner)
        self._evidence_agent = EvidenceAgent()
        self._recovery_agent = RecoveryAgent()
        self._last_decision: Decision | None = None
        self._observations: dict[str, dict[str, Any]] = {}
        self._last_world: dict[str, Any] = {}

    @property
    def last_decision(self) -> Decision | None:
        return self._last_decision

    @property
    def verified_results(self) -> dict[str, dict[str, Any]]:
        return dict(self._evidence_agent.verified_results)

    @property
    def last_agent_trace(self):
        return self._coordinator.last_trace

    def observe_world(self, source: str, facts: dict[str, Any], at: float | None = None) -> None:
        """Store one local sensor/world-model update using monotonic time."""
        if source not in self._SOURCE_MAX_AGE_S:
            raise ValueError(f"unsupported world source: {source}")
        self._observations[source] = {
            "at": time.monotonic() if at is None else float(at),
            "facts": dict(facts),
        }

    def world_snapshot(self, now: float | None = None) -> dict[str, Any]:
        """Return a fused, freshness-tagged snapshot; no cloud or inferred facts."""
        now = time.monotonic() if now is None else float(now)
        sources: dict[str, Any] = {}
        fresh_count = 0
        for name, max_age in self._SOURCE_MAX_AGE_S.items():
            observation = self._observations.get(name)
            age = None if observation is None else max(0.0, now - observation["at"])
            fresh = age is not None and age <= max_age
            valid = bool(observation and observation["facts"].get("valid", True))
            healthy = fresh and valid
            fresh_count += int(healthy)
            sources[name] = {
                "fresh": fresh, "valid": valid, "healthy": healthy,
                "age_s": age,
                "facts": observation["facts"] if healthy and observation else {},
            }
        self._last_world = {
            "sources": sources,
            "confidence": fresh_count / len(self._SOURCE_MAX_AGE_S),
            "all_sources_fresh": fresh_count == len(self._SOURCE_MAX_AGE_S),
            "degraded_sources": [name for name, source in sources.items()
                                 if not source["healthy"]],
        }
        return self._last_world

    def decide(self, state: MatchState) -> Decision:
        """Select a task only while the fused sensor/world snapshot is fresh."""
        world = self.world_snapshot()
        decision = self._coordinator.decide(state, world)
        self._last_decision = decision
        return decision

    def authorizes(self, decision: Decision, task: TaskKind) -> bool:
        return decision.status == DecisionStatus.READY and decision.task == task

    def confirm_result(self, event_name: str, evidence: dict[str, Any] | None) -> tuple[bool, str]:
        """Ask the evidence specialist to verify physical completion."""
        return self._evidence_agent.verify(event_name, evidence)

    def recover(self, failure: str, attempt: int, *, command_in_flight: bool,
                safety_ok: bool) -> RecoveryDecision:
        """Delegate bounded recovery to the recovery specialist."""
        return self._recovery_agent.decide(
            failure, attempt, command_in_flight=command_in_flight,
            safety_ok=safety_ok)
