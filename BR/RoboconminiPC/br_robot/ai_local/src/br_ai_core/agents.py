"""Deterministic specialist agents and single decision arbiter for BR."""
from __future__ import annotations

from dataclasses import dataclass
import time
from typing import Any

from br_ai_core.strategy_v1.domain import (
    Decision, DecisionStatus, MatchState, PlannerConfig, TaskKind,
)
from br_ai_core.strategy_v1.planner import StrategicPlanner


@dataclass(frozen=True, slots=True)
class AgentVote:
    agent: str
    approved: bool
    reason: str


@dataclass(frozen=True, slots=True)
class RecoveryDecision:
    action: str
    reason: str
    retry_observation_only: bool = False


class StrategyAgent:
    """Uses the canonical Robocon mission planner to propose one next task."""

    def __init__(self, planner: StrategicPlanner | None = None) -> None:
        self.planner = planner or StrategicPlanner()

    def propose(self, state: MatchState) -> Decision:
        return self.planner.plan(state)


class WorldHealthAgent:
    """Checks the shared clocked snapshot; specialist layers gate task sensors."""

    REQUIRED_SOURCES = ("stm32", "mission")

    def evaluate(self, decision: Decision, world: dict[str, Any]) -> AgentVote:
        stale = [name for name in self.REQUIRED_SOURCES
                 if not world["sources"].get(name, {}).get("healthy", False)]
        if decision.status == DecisionStatus.READY and stale:
            return AgentVote("world_health", False,
                             "required world sources stale/invalid: " + ", ".join(stale))
        return AgentVote("world_health", True,
                         "required sensor/world sources are fresh" if not stale
                         else "no physical action proposed")


class PerceptionAgent:
    """Requires RGB-D and a detection result only for scene-dependent tasks."""

    SCENE_TASKS = frozenset({
        TaskKind.RECEIVE_BLOCKS, TaskKind.STAGE_EARTH, TaskKind.BUILD_TOWER,
        TaskKind.ENTER_SANCTUARY, TaskKind.RECEIVE_MUSTIKA, TaskKind.PLACE_MUSTIKA,
        TaskKind.PLACE_EXTRA_BASE, TaskKind.PLACE_EXTRA_MIDDLE, TaskKind.PLACE_EXTRA_TOP,
    })

    def evaluate(self, decision: Decision, world: dict[str, Any]) -> AgentVote:
        if decision.status != DecisionStatus.READY or decision.task not in self.SCENE_TASKS:
            return AgentVote("perception", True, "scene inference is not required for this task")
        missing = [name for name in ("rgb", "depth", "vision")
                   if not world["sources"].get(name, {}).get("healthy", False)]
        return AgentVote("perception", not missing,
                         "scene detections are fresh" if not missing else
                         "scene sources stale/invalid: " + ", ".join(missing))


class LocalizationAgent:
    """Gates navigation when the fused map-to-base transform is not fresh."""

    def evaluate(self, state: MatchState, decision: Decision,
                 world: dict[str, Any]) -> AgentVote:
        if decision.status != DecisionStatus.READY or decision.task != TaskKind.NAVIGATE:
            return AgentVote("localization", True, "this task does not move to a map goal")
        healthy = (state.localization_valid and
                   world["sources"].get("localization", {}).get("healthy", False))
        return AgentVote("localization", healthy,
                         "map pose is fresh" if healthy else "map-to-base pose is missing/stale")


class MapAgent:
    """Requires an active occupancy map for map-based A* navigation."""

    def evaluate(self, decision: Decision, world: dict[str, Any]) -> AgentVote:
        if decision.status != DecisionStatus.READY or decision.task != TaskKind.NAVIGATE:
            return AgentVote("map", True, "this task does not require the occupancy map")
        healthy = world["sources"].get("map", {}).get("healthy", False)
        return AgentVote("map", healthy,
                         "map grid is fresh" if healthy else "no fresh SLAM/static occupancy grid")


class RouteAgent:
    """Requires Nav2's NavigateToPose server only for navigation tasks."""

    def evaluate(self, decision: Decision, world: dict[str, Any]) -> AgentVote:
        if decision.status != DecisionStatus.READY or decision.task != TaskKind.NAVIGATE:
            return AgentVote("route", True, "this task does not require Nav2")
        healthy = world["sources"].get("route", {}).get("healthy", False)
        return AgentVote("route", healthy,
                         "A* route server is ready" if healthy else "Nav2 route server is unavailable")


class MotionAgent:
    """Uses encoder/IMU validity for navigation decisions."""

    def evaluate(self, decision: Decision, world: dict[str, Any]) -> AgentVote:
        if decision.status != DecisionStatus.READY or decision.task != TaskKind.NAVIGATE:
            return AgentVote("motion", True, "navigation feedback is not needed for this task")
        healthy = world["sources"].get("motion", {}).get("healthy", False)
        return AgentVote("motion", healthy,
                         "encoder/IMU motion feedback is fresh" if healthy else
                         "encoder/IMU motion feedback is invalid or stale")


class ManipulationAgent:
    """Gates manipulation tasks on fresh cylinder, stepper and gripper feedback."""

    TASKS = PerceptionAgent.SCENE_TASKS

    def evaluate(self, decision: Decision, world: dict[str, Any]) -> AgentVote:
        if decision.status != DecisionStatus.READY or decision.task not in self.TASKS:
            return AgentVote("manipulation", True, "no manipulator output is requested")
        healthy = world["sources"].get("actuator", {}).get("healthy", False)
        return AgentVote("manipulation", healthy,
                         "actuator limits and object-presence feedback are fresh" if healthy else
                         "actuator limit/object-presence feedback is invalid or stale")


class CompetitionRulesAgent:
    """Checks the BR carry limit and Mustika/block mutual exclusion."""

    def evaluate(self, state: MatchState, decision: Decision) -> AgentVote:
        if decision.status != DecisionStatus.READY:
            return AgentVote("rules", True, "no competition action proposed")
        if len(state.carried_blocks) > 2:
            return AgentVote("rules", False, "BR may carry at most two blocks")
        if state.mustika_received and state.carried_blocks:
            return AgentVote("rules", False, "Mustika and blocks cannot be carried together")
        return AgentVote("rules", True, "payload obeys competition limits")


class MissionProgressAgent:
    """Requires fresh task-manager state before an action is authorized."""

    def evaluate(self, decision: Decision, world: dict[str, Any]) -> AgentVote:
        if decision.status != DecisionStatus.READY:
            return AgentVote("mission_progress", True, "no transition is proposed")
        healthy = world["sources"].get("mission", {}).get("healthy", False)
        return AgentVote("mission_progress", healthy,
                         "mission state is fresh" if healthy else "task-manager state is stale")


class SafetySupervisorAgent:
    """Independent veto for controller, E-stop, safety, and localization."""

    ACTUATOR_TASKS = frozenset({
        TaskKind.RECEIVE_BLOCKS, TaskKind.STAGE_EARTH, TaskKind.BUILD_TOWER,
        TaskKind.ENTER_SANCTUARY, TaskKind.RECEIVE_MUSTIKA, TaskKind.PLACE_MUSTIKA,
        TaskKind.PLACE_EXTRA_BASE, TaskKind.PLACE_EXTRA_MIDDLE, TaskKind.PLACE_EXTRA_TOP,
    })

    def evaluate(self, state: MatchState, decision: Decision) -> AgentVote:
        if state.emergency_stop:
            return AgentVote("safety", False, "emergency stop is latched")
        if not state.safety_ok:
            return AgentVote("safety", False, "safety supervisor has not granted permission")
        if decision.status != DecisionStatus.READY:
            return AgentVote("safety", True, "strategy proposed no executable action")
        if decision.task == TaskKind.NAVIGATE and not state.localization_valid:
            return AgentVote("safety", False, "localization is invalid for navigation")
        if decision.task in self.ACTUATOR_TASKS and not state.controller_connected:
            return AgentVote("safety", False, "STM32 controller is not connected")
        return AgentVote("safety", True, "state safety and required controller checks passed")


class TimeBudgetAgent:
    """Vetoes plans that exceed remaining match time plus configured reserve."""

    def __init__(self, config: PlannerConfig | None = None) -> None:
        self.config = config or PlannerConfig()

    def evaluate(self, decision: Decision) -> AgentVote:
        required = decision.estimated_duration_s + self.config.reserve_time_s
        if decision.status == DecisionStatus.READY and required > decision.remaining_s:
            return AgentVote("time_budget", False,
                             f"needs {required:.1f}s with {decision.remaining_s:.1f}s remaining")
        return AgentVote("time_budget", True, "deadline fits or no executable action proposed")


class DecisionArbiter:
    """Accepts the strategy proposal only if every mandatory specialist approves."""

    def arbitrate(self, decision: Decision, votes: tuple[AgentVote, ...]) -> Decision:
        rejected = [vote for vote in votes if not vote.approved]
        if not rejected:
            return decision
        reasons = "; ".join(f"{vote.agent}: {vote.reason}" for vote in rejected)
        return Decision.hold(
            reason="Multi-agent veto: " + reasons,
            elapsed_s=decision.elapsed_s,
            remaining_s=decision.remaining_s,
        )


class EvidenceAgent:
    """Validates sensor proof before the mission state can advance."""

    VERIFICATION_SOURCE = {
        "SELF_CHECK_OK": "sensor_fleet",
        "INITIALIZED": "stm32_command_ack",
        "BLOCKS_SECURED": "stm32_object_switch",
        "EARTH_STAGED_L1": "rgbd_scene",
        "EARTH_STAGED_L2": "rgbd_scene",
        "TOWER1_EARTH_BOTTOM_PLACED": "rgbd_scene",
        "TOWER2_EARTH_BASE_PLACED": "rgbd_scene",
        "TOWER1_EARTH_MIDDLE_PLACED": "rgbd_scene",
        "TOWER2_EARTH_MIDDLE_PLACED": "rgbd_scene",
        "TOWER1_COMPLETE": "rgbd_scene",
        "TOWER2_COMPLETE": "rgbd_scene",
        "SANCTUARY_VERIFIED": "rgbd_scene",
        "MUSTIKA_HANDOVER_READY": "rgbd_scene",
        "MUSTIKA_SECURED": "stm32_object_switch",
        "MUSTIKA_ENSHRINED": "rgbd_scene",
        "L2_REACHED": "stm32_command_ack",
        "L1_REACHED": "stm32_command_ack",
        "POST_MUSTIKA_EARTH_BASE_PLACED": "rgbd_scene",
        "POST_MUSTIKA_EARTH_MIDDLE_PLACED": "rgbd_scene",
        "POST_MUSTIKA_TOWER_COMPLETE": "rgbd_scene",
    }

    def __init__(self) -> None:
        self.verified_results: dict[str, dict[str, Any]] = {}

    def verify(self, event_name: str, evidence: dict[str, Any] | None) -> tuple[bool, str]:
        required = self.VERIFICATION_SOURCE.get(event_name)
        if required is None:
            return True, "no physical-result proof required"
        if not isinstance(evidence, dict):
            return False, f"{event_name} has no evidence"
        try:
            age = time.monotonic() - float(evidence.get("at", 0.0))
            samples = int(evidence.get("samples", 0))
        except (TypeError, ValueError):
            return False, f"{event_name} evidence timestamp/sample count is invalid"
        if evidence.get("source") != required or age < 0.0 or age > 2.0:
            return False, f"{event_name} needs fresh {required} evidence"
        if required in {"rgbd_scene", "stm32_object_switch", "sensor_fleet"} and samples < 5:
            return False, f"{event_name} needs at least five consistent samples"
        record = dict(evidence)
        record["event"] = event_name
        record["verified_at"] = time.monotonic()
        self.verified_results[event_name] = record
        return True, "confirmed by " + required


class RecoveryAgent:
    """Retries passive sensing once; never replays uncertain actuator commands."""

    def decide(self, failure: str, attempt: int, *, command_in_flight: bool,
               safety_ok: bool) -> RecoveryDecision:
        if not safety_ok:
            return RecoveryDecision("stop", "safety or controller state is not healthy")
        if command_in_flight:
            return RecoveryDecision("stop", "an actuator command is still in flight")
        if failure == "verification_timeout" and attempt < 1:
            return RecoveryDecision(
                "retry_observation",
                "repeat sensor verification once without reissuing actuator commands",
                retry_observation_only=True,
            )
        return RecoveryDecision("stop", "no safe automatic recovery remains")


class MultiAgentCoordinator:
    """Thirteen-layer deterministic specialist stack with one arbitration point."""

    def __init__(self, config: PlannerConfig | None = None,
                 planner: StrategicPlanner | None = None) -> None:
        self.strategy = StrategyAgent(planner)
        self.world = WorldHealthAgent()
        self.perception = PerceptionAgent()
        self.localization = LocalizationAgent()
        self.map = MapAgent()
        self.route = RouteAgent()
        self.motion = MotionAgent()
        self.manipulation = ManipulationAgent()
        self.rules = CompetitionRulesAgent()
        self.mission = MissionProgressAgent()
        self.safety = SafetySupervisorAgent()
        self.time = TimeBudgetAgent(config or (planner.config if planner else None))
        self.arbiter = DecisionArbiter()
        self.last_trace: tuple[AgentVote, ...] = ()

    def decide(self, state: MatchState, world: dict[str, Any]) -> Decision:
        proposal = self.strategy.propose(state)
        votes = (
            AgentVote("strategy", proposal.status != DecisionStatus.HOLD,
                      proposal.reason),
            self.world.evaluate(proposal, world),
            self.perception.evaluate(proposal, world),
            self.localization.evaluate(state, proposal, world),
            self.map.evaluate(proposal, world),
            self.route.evaluate(proposal, world),
            self.motion.evaluate(proposal, world),
            self.manipulation.evaluate(proposal, world),
            self.rules.evaluate(state, proposal),
            self.mission.evaluate(proposal, world),
            self.safety.evaluate(state, proposal),
            self.time.evaluate(proposal),
        )
        decision = self.arbiter.arbitrate(proposal, votes)
        self.last_trace = votes + (AgentVote(
            "arbiter", not any(not vote.approved for vote in votes),
            "one unified decision: " + decision.status.value + "/" + decision.task.value),)
        return decision
