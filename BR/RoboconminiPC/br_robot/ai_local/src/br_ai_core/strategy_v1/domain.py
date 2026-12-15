"""Typed domain objects for the Robocon 2027 strategic planner."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import StrEnum


class RobotZone(StrEnum):
    UNKNOWN = "unknown"
    TRANSFER = "transfer"
    L1 = "l1"
    L2 = "l2"
    SANCTUARY = "sanctuary"
    CENTRAL_PILLAR = "central_pillar"


class TaskKind(StrEnum):
    HOLD = "hold"
    NAVIGATE = "navigate"
    RECEIVE_BLOCKS = "receive_blocks"
    STAGE_EARTH = "stage_earth"
    BUILD_TOWER = "build_tower"
    VERIFY_TOWER = "verify_tower"
    ENTER_SANCTUARY = "enter_sanctuary"
    RECEIVE_MUSTIKA = "receive_mustika"
    PLACE_MUSTIKA = "place_mustika"
    VERIFY_MUSTIKA = "verify_mustika"
    PLACE_EXTRA_BASE = "place_extra_base"
    PLACE_EXTRA_MIDDLE = "place_extra_middle"
    PLACE_EXTRA_TOP = "place_extra_top"
    VERIFY_EXTRA_TOWER = "verify_extra_tower"
    FINISH = "finish"


class DecisionStatus(StrEnum):
    READY = "ready"
    HOLD = "hold"
    NO_TIME = "no_time"
    FINISHED = "finished"


@dataclass(frozen=True, slots=True)
class PlannerConfig:
    match_duration_s: float = 180.0
    state_max_age_s: float = 0.5
    reserve_time_s: float = 5.0
    navigation_estimate_s: float = 8.0
    receive_single_s: float = 4.0
    receive_pair_s: float = 6.0
    stage_earth_s: float = 5.0
    build_tower_s: float = 12.0
    verify_tower_s: float = 3.0
    sanctuary_s: float = 5.0
    receive_mustika_s: float = 4.0
    place_mustika_s: float = 8.0
    verify_mustika_s: float = 3.0
    place_extra_base_s: float = 6.0
    place_extra_middle_s: float = 6.0
    place_extra_top_s: float = 6.0
    verify_extra_tower_s: float = 3.0

    def __post_init__(self) -> None:
        numeric = (
            self.match_duration_s,
            self.state_max_age_s,
            self.reserve_time_s,
            self.navigation_estimate_s,
            self.receive_single_s,
            self.receive_pair_s,
            self.stage_earth_s,
            self.build_tower_s,
            self.verify_tower_s,
            self.sanctuary_s,
            self.receive_mustika_s,
            self.place_mustika_s,
            self.verify_mustika_s,
            self.place_extra_base_s,
            self.place_extra_middle_s,
            self.place_extra_top_s,
            self.verify_extra_tower_s,
        )
        if any(value < 0 for value in numeric):
            raise ValueError("Planner timing values cannot be negative")
        if self.match_duration_s <= 0:
            raise ValueError("match_duration_s must be positive")


@dataclass(frozen=True, slots=True)
class MatchState:
    """Authoritative facts consumed by the planner.

    Completion flags must only be updated after physical verification.
    An ACK alone must never set a completion flag.
    """

    elapsed_s: float = 0.0
    state_age_s: float = 0.0
    robot_zone: RobotZone = RobotZone.UNKNOWN
    robot_location: str | None = None

    safety_ok: bool = True
    localization_valid: bool = False
    emergency_stop: bool = False
    controller_connected: bool = False

    carried_blocks: tuple[str, ...] = field(default_factory=tuple)

    earth_staged_l1: bool = False
    tower1_built: bool = False
    tower1_verified: bool = False

    earth_staged_l2: bool = False
    tower2_built: bool = False
    tower2_verified: bool = False

    sanctuary_completed: bool = False
    mustika_received: bool = False
    mustika_placed: bool = False
    mustika_verified: bool = False

    extra_spots: tuple[str, ...] = field(default_factory=tuple)
    extra_spot_index: int = 0
    extra_stage: int = 0
    extra_tower_verified: bool = False

    def __post_init__(self) -> None:
        if self.elapsed_s < 0:
            raise ValueError("elapsed_s cannot be negative")
        if self.state_age_s < 0:
            raise ValueError("state_age_s cannot be negative")
        if len(self.carried_blocks) > 2:
            raise ValueError("BR cannot carry more than two blocks")
        if any(block not in {"earth", "sky", "mustika"} for block in self.carried_blocks):
            raise ValueError("Unknown block type in carried_blocks")
        if self.extra_spot_index < 0 or self.extra_spot_index > len(self.extra_spots):
            raise ValueError("extra_spot_index is outside extra_spots")
        if self.extra_stage not in {0, 1, 2, 3}:
            raise ValueError("extra_stage must be 0, 1, 2, or 3")
        if self.extra_spot_index == len(self.extra_spots) and self.extra_stage != 0:
            raise ValueError("No active extra spot exists at this index")


@dataclass(frozen=True, slots=True)
class Decision:
    status: DecisionStatus
    task: TaskKind
    target: str | None
    blocks: tuple[str, ...]
    reason: str
    estimated_duration_s: float
    elapsed_s: float
    remaining_s: float
    deadline_s: float
    requires_physical_verification: bool = False

    @classmethod
    def hold(
        cls,
        *,
        reason: str,
        elapsed_s: float,
        remaining_s: float,
    ) -> Decision:
        return cls(
            status=DecisionStatus.HOLD,
            task=TaskKind.HOLD,
            target=None,
            blocks=(),
            reason=reason,
            estimated_duration_s=0.0,
            elapsed_s=elapsed_s,
            remaining_s=remaining_s,
            deadline_s=elapsed_s,
        )
