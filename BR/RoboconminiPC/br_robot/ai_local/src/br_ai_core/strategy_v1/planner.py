"""Deterministic, deadline-aware Robocon 2027 mission planner."""

from __future__ import annotations

from dataclasses import dataclass

from br_ai_core.strategy_v1.domain import (
    Decision,
    DecisionStatus,
    MatchState,
    PlannerConfig,
    RobotZone,
    TaskKind,
)


@dataclass(frozen=True, slots=True)
class _Candidate:
    task: TaskKind
    target: str | None
    blocks: tuple[str, ...]
    duration_s: float
    reason: str
    verification: bool = False


class StrategicPlanner:
    """Select exactly one next strategic action from verified match facts.

    The planner is deliberately deterministic. It does not send motor or
    valve commands. Its output must pass the execution and safety layers.
    """

    def __init__(self, config: PlannerConfig | None = None) -> None:
        self.config = config or PlannerConfig()

    def plan(self, state: MatchState) -> Decision:
        cfg = self.config
        remaining = max(0.0, cfg.match_duration_s - state.elapsed_s)

        safety_reason = self._safety_block_reason(state)
        if safety_reason is not None:
            return Decision.hold(
                reason=safety_reason,
                elapsed_s=state.elapsed_s,
                remaining_s=remaining,
            )

        candidate = self._next_candidate(state)
        if candidate is None:
            return Decision(
                status=DecisionStatus.FINISHED,
                task=TaskKind.FINISH,
                target=None,
                blocks=(),
                reason="All configured strategic objectives are verified or exhausted.",
                estimated_duration_s=0.0,
                elapsed_s=state.elapsed_s,
                remaining_s=remaining,
                deadline_s=state.elapsed_s,
            )

        if candidate.task == TaskKind.HOLD:
            return Decision.hold(
                reason=candidate.reason,
                elapsed_s=state.elapsed_s,
                remaining_s=remaining,
            )

        if state.state_age_s > cfg.state_max_age_s:
            return Decision.hold(
                reason=(
                    f"World state is stale ({state.state_age_s:.3f}s); "
                    f"maximum allowed age is {cfg.state_max_age_s:.3f}s."
                ),
                elapsed_s=state.elapsed_s,
                remaining_s=remaining,
            )

        if candidate.task == TaskKind.NAVIGATE and not state.localization_valid:
            return Decision.hold(
                reason="Navigation is blocked because localization is invalid.",
                elapsed_s=state.elapsed_s,
                remaining_s=remaining,
            )

        if candidate.task in {
            TaskKind.RECEIVE_BLOCKS,
            TaskKind.STAGE_EARTH,
            TaskKind.BUILD_TOWER,
            TaskKind.ENTER_SANCTUARY,
            TaskKind.RECEIVE_MUSTIKA,
            TaskKind.PLACE_MUSTIKA,
            TaskKind.PLACE_EXTRA_BASE,
            TaskKind.PLACE_EXTRA_MIDDLE,
            TaskKind.PLACE_EXTRA_TOP,
        } and not state.controller_connected:
            return Decision.hold(
                reason="Actuator controller is not connected.",
                elapsed_s=state.elapsed_s,
                remaining_s=remaining,
            )

        required = candidate.duration_s + cfg.reserve_time_s
        if required > remaining:
            return Decision(
                status=DecisionStatus.NO_TIME,
                task=TaskKind.HOLD,
                target=None,
                blocks=(),
                reason=(
                    f"Insufficient match time for {candidate.task.value}: "
                    f"estimated {candidate.duration_s:.1f}s plus "
                    f"{cfg.reserve_time_s:.1f}s reserve, "
                    f"but only {remaining:.1f}s remains. "
                    "Match timeout is not mission success."
                ),
                estimated_duration_s=candidate.duration_s,
                elapsed_s=state.elapsed_s,
                remaining_s=remaining,
                deadline_s=state.elapsed_s,
            )

        return Decision(
            status=DecisionStatus.READY,
            task=candidate.task,
            target=candidate.target,
            blocks=candidate.blocks,
            reason=candidate.reason,
            estimated_duration_s=candidate.duration_s,
            elapsed_s=state.elapsed_s,
            remaining_s=remaining,
            deadline_s=min(
                cfg.match_duration_s,
                state.elapsed_s + candidate.duration_s + cfg.reserve_time_s,
            ),
            requires_physical_verification=candidate.verification,
        )

    def _safety_block_reason(self, state: MatchState) -> str | None:
        if state.emergency_stop:
            return "Emergency stop is latched; manual physical reset is required."
        if not state.safety_ok:
            return "Safety system has not granted permission to execute."
        if state.elapsed_s >= self.config.match_duration_s:
            return "Match time has expired; no new mission action is permitted."
        if len(state.carried_blocks) > 2:
            return "Carried-block limit exceeded."
        return None

    def _navigate(self, state: MatchState, zone: RobotZone, reason: str) -> _Candidate:
        return _Candidate(
            task=TaskKind.NAVIGATE,
            target=zone.value,
            blocks=(),
            duration_s=self.config.navigation_estimate_s,
            reason=reason,
            verification=True,
        )

    def _next_candidate(self, state: MatchState) -> _Candidate | None:
        cfg = self.config

        # Phase A: stage the first Earth at L1.
        if not state.earth_staged_l1:
            if state.carried_blocks:
                if "earth" not in state.carried_blocks:
                    return _Candidate(
                        TaskKind.HOLD, None, (), 0.0,
                        "Unexpected payload: an Earth block is required for L1 staging."
                    )
                if state.robot_zone != RobotZone.L1:
                    return self._navigate(
                        state, RobotZone.L1, "Carry the first Earth to the L1 staging area."
                    )
                return _Candidate(
                    TaskKind.STAGE_EARTH, "l1", ("earth",), cfg.stage_earth_s,
                    "Stage the first Earth at L1; completion requires physical confirmation.",
                    True,
                )
            if state.robot_zone != RobotZone.TRANSFER:
                return self._navigate(
                    state, RobotZone.TRANSFER, "Move to Transfer to receive the first Earth."
                )
            return _Candidate(
                TaskKind.RECEIVE_BLOCKS, "transfer", ("earth",), cfg.receive_single_s,
                "Receive one Earth for the initial L1 staging round.",
            )

        # Phase B: build and verify Tower 1 from staged Earth + Earth + Sky.
        if not state.tower1_verified:
            if not state.tower1_built:
                if state.carried_blocks:
                    if set(state.carried_blocks) != {"earth", "sky"}:
                        return _Candidate(
                            TaskKind.HOLD, None, (), 0.0,
                            "Tower 1 requires exactly one Earth and one Sky in the payload."
                        )
                    if state.robot_zone != RobotZone.L1:
                        return self._navigate(
                            state, RobotZone.L1, "Transport Earth and Sky to Tower 1 at L1."
                        )
                    return _Candidate(
                        TaskKind.BUILD_TOWER, "tower1_l1", ("earth", "sky"),
                        cfg.build_tower_s,
                        "Build Tower 1 using the staged Earth, received Earth and Sky.",
                        True,
                    )
                if state.robot_zone != RobotZone.TRANSFER:
                    return self._navigate(
                        state, RobotZone.TRANSFER,
                        "Return to Transfer to receive Earth and Sky for Tower 1."
                    )
                return _Candidate(
                    TaskKind.RECEIVE_BLOCKS, "transfer", ("earth", "sky"),
                    cfg.receive_pair_s, "Receive Earth and Sky for Tower 1."
                )
            if state.robot_zone != RobotZone.L1:
                return self._navigate(
                    state, RobotZone.L1, "Return to L1 to physically verify Tower 1."
                )
            return _Candidate(
                TaskKind.VERIFY_TOWER, "tower1_l1", (), cfg.verify_tower_s,
                "Verify Tower 1 structure, block order and standing stability.",
                True,
            )

        # Phase C: stage the first Earth at L2.
        if not state.earth_staged_l2:
            if state.carried_blocks:
                if state.carried_blocks != ("earth",):
                    return _Candidate(
                        TaskKind.HOLD, None, (), 0.0,
                        "L2 staging requires exactly one Earth block."
                    )
                if state.robot_zone != RobotZone.L2:
                    return self._navigate(
                        state, RobotZone.L2, "Carry the first Earth to the L2 staging area."
                    )
                return _Candidate(
                    TaskKind.STAGE_EARTH, "l2", ("earth",), cfg.stage_earth_s,
                    "Stage the first Earth at L2.",
                    True,
                )
            if state.robot_zone != RobotZone.TRANSFER:
                return self._navigate(
                    state, RobotZone.TRANSFER, "Move to Transfer to receive the first L2 Earth."
                )
            return _Candidate(
                TaskKind.RECEIVE_BLOCKS, "transfer", ("earth",), cfg.receive_single_s,
                "Receive one Earth for the initial L2 staging round."
            )

        # Phase D: build and verify Tower 2.
        if not state.tower2_verified:
            if not state.tower2_built:
                if state.carried_blocks:
                    if set(state.carried_blocks) != {"earth", "sky"}:
                        return _Candidate(
                            TaskKind.HOLD, None, (), 0.0,
                            "Tower 2 requires exactly one Earth and one Sky in the payload."
                        )
                    if state.robot_zone != RobotZone.L2:
                        return self._navigate(
                            state, RobotZone.L2, "Transport Earth and Sky to Tower 2 at L2."
                        )
                    return _Candidate(
                        TaskKind.BUILD_TOWER, "tower2_l2", ("earth", "sky"),
                        cfg.build_tower_s,
                        "Build Tower 2 using the staged Earth, received Earth and Sky.",
                        True,
                    )
                if state.robot_zone != RobotZone.TRANSFER:
                    return self._navigate(
                        state, RobotZone.TRANSFER,
                        "Return to Transfer to receive Earth and Sky for Tower 2."
                    )
                return _Candidate(
                    TaskKind.RECEIVE_BLOCKS, "transfer", ("earth", "sky"),
                    cfg.receive_pair_s, "Receive Earth and Sky for Tower 2."
                )
            if state.robot_zone != RobotZone.L2:
                return self._navigate(
                    state, RobotZone.L2, "Return to L2 to physically verify Tower 2."
                )
            return _Candidate(
                TaskKind.VERIFY_TOWER, "tower2_l2", (), cfg.verify_tower_s,
                "Verify Tower 2 structure, block order and standing stability.",
                True,
            )

        # Phase E: Sanctuary is legal only after both towers are verified.
        if not state.sanctuary_completed:
            if not (state.tower1_verified and state.tower2_verified):
                return _Candidate(
                    TaskKind.HOLD, None, (), 0.0,
                    "Sanctuary preconditions are not satisfied."
                )
            if state.robot_zone != RobotZone.SANCTUARY:
                return self._navigate(
                    state, RobotZone.SANCTUARY,
                    "Both towers are verified; move to satisfy Sanctuary conditions."
                )
            return _Candidate(
                TaskKind.ENTER_SANCTUARY, "sanctuary", (), cfg.sanctuary_s,
                "Verify Sanctuary conditions, including the required Shared Area condition.",
                True,
            )

        # Phase F: Mustika after Sanctuary.
        if not state.mustika_verified:
            if not state.mustika_received:
                if state.carried_blocks:
                    return _Candidate(
                        TaskKind.HOLD, None, (), 0.0,
                        "Unexpected payload before Mustika has been received."
                    )
                if state.robot_zone != RobotZone.TRANSFER:
                    return self._navigate(
                        state, RobotZone.TRANSFER,
                        "Return to Transfer to receive Mustika after Sanctuary."
                    )
                return _Candidate(
                    TaskKind.RECEIVE_MUSTIKA, "transfer", ("mustika",),
                    cfg.receive_mustika_s,
                    "Receive Mustika from TR at Transfer.",
                )
            if not state.mustika_placed:
                if "mustika" not in state.carried_blocks:
                    return _Candidate(
                        TaskKind.HOLD, None, (), 0.0,
                        "Mustika is marked received but is not present in the robot payload."
                    )
                if state.robot_zone != RobotZone.CENTRAL_PILLAR:
                    return self._navigate(
                        state, RobotZone.CENTRAL_PILLAR,
                        "Transport Mustika to the Central Pillar."
                    )
                return _Candidate(
                    TaskKind.PLACE_MUSTIKA, "central_pillar", ("mustika",),
                    cfg.place_mustika_s, "Place Mustika at the Central Pillar.",
                    True,
                )
            if state.robot_zone != RobotZone.CENTRAL_PILLAR:
                return self._navigate(
                    state, RobotZone.CENTRAL_PILLAR,
                    "Return to the Central Pillar to verify Mustika placement."
                )
            return _Candidate(
                TaskKind.VERIFY_MUSTIKA, "central_pillar", (),
                cfg.verify_mustika_s,
                "Verify Mustika is correctly placed and physically stable.",
                True,
            )

        # Phase G: additional towers, one configured spot at a time.
        if state.extra_spot_index >= len(state.extra_spots):
            return None

        spot = state.extra_spots[state.extra_spot_index]

        if state.extra_stage == 0:
            if state.carried_blocks:
                if state.carried_blocks != ("earth",):
                    return _Candidate(
                        TaskKind.HOLD, None, (), 0.0,
                        "An additional tower base requires exactly one Earth."
                    )
                if (state.robot_location or state.robot_zone.value) != spot:
                    return _Candidate(
                        TaskKind.NAVIGATE, spot, (), cfg.navigation_estimate_s,
                        f"Carry Earth to configured additional Building Spot {spot}.",
                        True,
                    )
                return _Candidate(
                    TaskKind.PLACE_EXTRA_BASE, spot, ("earth",),
                    cfg.place_extra_base_s, f"Place the Earth base at {spot}.", True,
                )
            if state.robot_zone != RobotZone.TRANSFER:
                return self._navigate(
                    state, RobotZone.TRANSFER,
                    "Return to Transfer for the next additional tower Earth base."
                )
            return _Candidate(
                TaskKind.RECEIVE_BLOCKS, "transfer", ("earth",),
                cfg.receive_single_s, "Receive one Earth for the next additional tower."
            )

        if state.extra_stage == 1:
            if state.carried_blocks:
                if set(state.carried_blocks) != {"earth", "sky"}:
                    return _Candidate(
                        TaskKind.HOLD, None, (), 0.0,
                        "The additional tower upper levels require Earth and Sky."
                    )
                if (state.robot_location or state.robot_zone.value) != spot:
                    return _Candidate(
                        TaskKind.NAVIGATE, spot, (), cfg.navigation_estimate_s,
                        f"Carry Earth and Sky to the same Building Spot {spot}.",
                        True,
                    )
                return _Candidate(
                    TaskKind.PLACE_EXTRA_MIDDLE, spot, ("earth",),
                    cfg.place_extra_middle_s, f"Place the Earth middle level at {spot}.",
                    True,
                )
            if state.robot_zone != RobotZone.TRANSFER:
                return self._navigate(
                    state, RobotZone.TRANSFER,
                    "Return to Transfer for Earth and Sky for the same tower."
                )
            return _Candidate(
                TaskKind.RECEIVE_BLOCKS, "transfer", ("earth", "sky"),
                cfg.receive_pair_s, "Receive Earth and Sky for the additional tower."
            )

        if state.extra_stage == 2:
            if "sky" not in state.carried_blocks:
                return _Candidate(
                    TaskKind.HOLD, None, (), 0.0,
                    "Sky must remain available to complete the additional tower."
                )
            if (state.robot_location or state.robot_zone.value) != spot:
                return _Candidate(
                    TaskKind.NAVIGATE, spot, (), cfg.navigation_estimate_s,
                    f"Return to the same Building Spot {spot} to place Sky.",
                    True,
                )
            return _Candidate(
                TaskKind.PLACE_EXTRA_TOP, spot, ("sky",),
                cfg.place_extra_top_s, f"Place the Sky top level at {spot}.", True,
            )

        if state.extra_stage == 3:
            if (state.robot_location or state.robot_zone.value) != spot:
                return _Candidate(
                    TaskKind.NAVIGATE, spot, (), cfg.navigation_estimate_s,
                    f"Verify the additional tower at {spot}.",
                    True,
                )
            return _Candidate(
                TaskKind.VERIFY_EXTRA_TOWER, spot, (),
                cfg.verify_extra_tower_s,
                f"Verify the complete additional tower at {spot}.",
                True,
            )

        return _Candidate(
            TaskKind.HOLD, None, (), 0.0,
            "Invalid additional-tower stage; operator reconciliation is required."
        )
