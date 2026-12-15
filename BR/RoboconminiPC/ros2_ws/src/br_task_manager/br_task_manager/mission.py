"""Event-driven BR mission state machine; no hardware commands are issued here."""
from dataclasses import dataclass, field
from enum import Enum
from typing import Any


class State(str, Enum):
    BOOT = "BOOT"
    SELF_CHECK = "SELF_CHECK"
    WAIT_START = "WAIT_START"
    INITIALIZE = "INITIALIZE"
    NAVIGATE_RAMP_ENTRY = "NAVIGATE_RAMP_ENTRY"
    NAVIGATE_TRANSFER = "NAVIGATE_TRANSFER"
    RECEIVE_BLOCKS = "RECEIVE_BLOCKS"
    NAVIGATE_EARTH_STAGE_L1 = "NAVIGATE_EARTH_STAGE_L1"
    STAGE_EARTH_L1 = "STAGE_EARTH_L1"
    NAVIGATE_TOWER1 = "NAVIGATE_TOWER1"
    BUILD_TOWER1 = "BUILD_TOWER1"
    NAVIGATE_STAIRS_L1 = "NAVIGATE_STAIRS_L1"
    CLIMB_TO_L2 = "CLIMB_TO_L2"
    NAVIGATE_EARTH_STAGE_L2 = "NAVIGATE_EARTH_STAGE_L2"
    STAGE_EARTH_L2 = "STAGE_EARTH_L2"
    NAVIGATE_STAIRS_L2 = "NAVIGATE_STAIRS_L2"
    DESCEND_TO_L1 = "DESCEND_TO_L1"
    NAVIGATE_TOWER2 = "NAVIGATE_TOWER2"
    BUILD_TOWER2 = "BUILD_TOWER2"
    CHECK_SANCTUARY = "CHECK_SANCTUARY"
    WAIT_MUSTIKA = "WAIT_MUSTIKA"
    RECEIVE_MUSTIKA = "RECEIVE_MUSTIKA"
    NAVIGATE_CENTRAL_PILLAR = "NAVIGATE_CENTRAL_PILLAR"
    PLACE_MUSTIKA = "PLACE_MUSTIKA"
    NAVIGATE_POST_MUSTIKA_TRANSFER = "NAVIGATE_POST_MUSTIKA_TRANSFER"
    RECEIVE_POST_MUSTIKA_EARTH = "RECEIVE_POST_MUSTIKA_EARTH"
    NAVIGATE_POST_MUSTIKA_SPOT = "NAVIGATE_POST_MUSTIKA_SPOT"
    BUILD_POST_MUSTIKA_TOWER = "BUILD_POST_MUSTIKA_TOWER"
    RECEIVE_POST_MUSTIKA_SKY = "RECEIVE_POST_MUSTIKA_SKY"
    POST_MUSTIKA_WAITING_FOR_SPOTS = "POST_MUSTIKA_WAITING_FOR_SPOTS"
    MISSION_COMPLETE = "MISSION_COMPLETE"
    MATCH_ENDED = "MATCH_ENDED"
    ERROR = "ERROR"
    EMERGENCY_STOP = "EMERGENCY_STOP"


# Defaults are operational limits, not field-validated timings; ROS parameters can override them.
DEFAULT_TIMEOUTS = {
    State.SELF_CHECK: 15.0, State.WAIT_START: 180.0, State.INITIALIZE: 15.0,
    State.NAVIGATE_RAMP_ENTRY: 30.0, State.NAVIGATE_TRANSFER: 60.0,
    State.RECEIVE_BLOCKS: 20.0,
    State.NAVIGATE_EARTH_STAGE_L1: 30.0, State.STAGE_EARTH_L1: 20.0,
    State.NAVIGATE_TOWER1: 30.0, State.BUILD_TOWER1: 30.0,
    State.NAVIGATE_STAIRS_L1: 45.0, State.CLIMB_TO_L2: 60.0,
    State.NAVIGATE_EARTH_STAGE_L2: 60.0, State.STAGE_EARTH_L2: 25.0,
    State.NAVIGATE_STAIRS_L2: 45.0, State.DESCEND_TO_L1: 60.0,
    State.NAVIGATE_TOWER2: 60.0, State.BUILD_TOWER2: 30.0,
    State.CHECK_SANCTUARY: 10.0, State.WAIT_MUSTIKA: 180.0,
    State.RECEIVE_MUSTIKA: 20.0, State.NAVIGATE_CENTRAL_PILLAR: 30.0,
    State.PLACE_MUSTIKA: 20.0,
    State.NAVIGATE_POST_MUSTIKA_TRANSFER: 60.0,
    State.RECEIVE_POST_MUSTIKA_EARTH: 30.0,
    State.NAVIGATE_POST_MUSTIKA_SPOT: 60.0,
    State.BUILD_POST_MUSTIKA_TOWER: 60.0,
    State.RECEIVE_POST_MUSTIKA_SKY: 30.0,
}


@dataclass
class MissionMachine:
    timeouts: dict[State, float] = field(default_factory=lambda: dict(DEFAULT_TIMEOUTS))
    state: State = State.BOOT
    entered_at: float = 0.0
    match_started_at: float | None = None
    transfer_round: int = 0
    earth_carried: int = 0
    sky_carried: int = 0
    mustika_carried: bool = False
    sanctuary_achieved: bool = False
    earth_staged_l1: bool = False
    earth_staged_l2: bool = False
    tower1_earth_complete: bool = False
    tower1_complete: bool = False
    tower2_base_complete: bool = False
    tower2_middle_complete: bool = False
    tower2_complete: bool = False
    build_step: int = 0
    last_error: str = ""
    l2_destination: str = ""
    l1_destination: str = ""
    post_mustika_spot_index: int = 0
    post_mustika_next_pick: str = "earth_base"
    post_mustika_spot_count: int = 0

    def start(self, now: float = 0.0) -> list[dict[str, Any]]:
        if self.state != State.BOOT:
            return self._error("start called outside BOOT", now)
        return self._transition(State.SELF_CHECK, now, "stop_and_self_check")

    def handle(self, event: dict[str, Any], now: float) -> list[dict[str, Any]]:
        if not isinstance(event, dict) or not isinstance(event.get("name"), str):
            return self._error("event must be an object with string name", now)
        name = event["name"]

        if name == "MUSTIKA_SECURED" and (self.state != State.RECEIVE_MUSTIKA or not self.sanctuary_achieved or self.earth_carried + self.sky_carried != 0):
            return self._error("Mustika cannot be accepted before Sanctuary or together with blocks", now)
        if name == "MUSTIKA_DROPPED" and self.mustika_carried:
            self.mustika_carried = False
            return self._error("Mustika dropped and invalidated; referee/field reset required", now)
        if name == "EMERGENCY_STOP":
            if self.state == State.EMERGENCY_STOP:
                return []
            detail = str(event.get("detail") or event.get("fault") or "emergency stop requested")
            self.last_error = detail
            return self._transition(State.EMERGENCY_STOP, now, "stop_all_and_latch", detail=detail)
        if name == "MATCH_END":
            if self.match_started_at is not None:
                self.match_started_at = None
            if self.state not in (State.MATCH_ENDED, State.EMERGENCY_STOP):
                return self._transition(State.MATCH_ENDED, now, "stop_match_timer_expired")
            return []
        if self.state == State.EMERGENCY_STOP:
            if name == "CLEAR_EMERGENCY_STOP" and event.get("physical_reset") is True and event.get("safety_ok") is True:
                return self._transition(State.ERROR, now, "stop_and_require_mission_reconciliation",
                                        detail="provide verified field state in RECOVER event")
            return []
        if self.state in (State.ERROR, State.MISSION_COMPLETE, State.MATCH_ENDED):
            if self.state == State.ERROR and name == "RECOVER":
                return self._recover(event, now)
            return []

        if name == "NAVIGATION_FAILED":
            if self.state in (State.NAVIGATE_RAMP_ENTRY, State.NAVIGATE_TRANSFER,
                              State.NAVIGATE_EARTH_STAGE_L1, State.NAVIGATE_TOWER1,
                              State.NAVIGATE_EARTH_STAGE_L2,
                              State.NAVIGATE_STAIRS_L1, State.NAVIGATE_STAIRS_L2,
                              State.NAVIGATE_TOWER2, State.NAVIGATE_CENTRAL_PILLAR,
                              State.WAIT_MUSTIKA, State.NAVIGATE_POST_MUSTIKA_TRANSFER,
                              State.NAVIGATE_POST_MUSTIKA_SPOT,
                              State.NAVIGATE_POST_MUSTIKA_SPOT):
                reason = event.get("reason", "unspecified navigation failure")
                return self._error("navigation failed: " + str(reason), now)
            return []

        # The official match is three minutes from start signal, regardless of phase.
        if self.match_started_at is not None and now - self.match_started_at >= 180.0:
            return self.handle({"name": "MATCH_END"}, now)

        if self.state == State.SELF_CHECK:
            if name == "SELF_CHECK_OK":
                return self._transition(State.WAIT_START, now, "wait_for_physical_start_switch")
            if name == "SELF_CHECK_FAILED":
                return self._error("self-check failed", now)
        elif self.state == State.WAIT_START and name == "START_SIGNAL":
            self.match_started_at = now
            return self._transition(State.INITIALIZE, now, "initialize_mission")
        elif self.state == State.INITIALIZE and name == "INITIALIZED":
            return self._transition(State.NAVIGATE_RAMP_ENTRY, now, "navigate_ramp_entry")
        elif self.state == State.NAVIGATE_RAMP_ENTRY and name == "ARRIVED_RAMP_ENTRY":
            return self._transition(State.NAVIGATE_TRANSFER, now, "navigate_transfer_up_ramp")
        elif self.state == State.NAVIGATE_TRANSFER and name == "ARRIVED_TRANSFER":
            return self._transition(State.RECEIVE_BLOCKS, now, "wait_direct_block_handover")
        elif self.state == State.RECEIVE_BLOCKS and name == "BLOCKS_SECURED":
            return self._accept_transfer(event, now)
        elif self.state == State.NAVIGATE_EARTH_STAGE_L1 and name == "ARRIVED_EARTH_STAGE_L1":
            return self._transition(State.STAGE_EARTH_L1, now, "stage_earth_at_l1")
        elif self.state == State.STAGE_EARTH_L1 and name == "EARTH_STAGED_L1":
            if self.transfer_round != 1 or self.earth_carried != 1 or not self._consume(earth=1):
                return self._error("L1 staged Earth does not match transfer round 1", now)
            self.earth_staged_l1 = True
            return self._transition(State.NAVIGATE_TRANSFER, now, "descend_or_return_transfer_for_round2")
        elif self.state == State.NAVIGATE_STAIRS_L1 and name == "ARRIVED_STAIRS_L1":
            actions = {"earth_stage": "climb_to_l2_for_earth_stage",
                       "tower2": "climb_to_l2_for_tower2",
                       "central_pillar": "climb_to_l2_for_mustika"}
            action = actions.get(self.l2_destination)
            if action is None:
                return self._error("L1 stairs reached without a valid L2 destination", now)
            return self._transition(State.CLIMB_TO_L2, now, action)
        elif self.state == State.CLIMB_TO_L2 and name == "L2_REACHED":
            if self.l2_destination == "earth_stage":
                return self._transition(State.NAVIGATE_EARTH_STAGE_L2, now, "navigate_l2_earth_staging")
            if self.l2_destination == "tower2":
                return self._transition(State.NAVIGATE_TOWER2, now, "navigate_l2_tower2")
            if self.l2_destination == "central_pillar":
                return self._transition(State.NAVIGATE_CENTRAL_PILLAR, now, "navigate_l2_central_pillar")
            return self._error("L2 reached without a valid destination", now)
        elif self.state == State.NAVIGATE_STAIRS_L2 and name == "ARRIVED_STAIRS_L2":
            actions = {"round4": "descend_to_l1_for_round4",
                       "mustika": "descend_to_l1_for_mustika",
                       "post_mustika_transfer": "descend_to_l1_for_post_mustika_transfer"}
            action = actions.get(self.l1_destination)
            if action is None:
                return self._error("L2 stairs reached without a valid L1 destination", now)
            return self._transition(State.DESCEND_TO_L1, now, action)
        elif self.state == State.DESCEND_TO_L1 and name == "L1_REACHED":
            if self.l1_destination == "round4":
                return self._transition(State.NAVIGATE_TRANSFER, now, "navigate_transfer_for_round4")
            if self.l1_destination == "mustika":
                return self._transition(State.WAIT_MUSTIKA, now, "navigate_transfer_and_wait_for_tr_handover")
            if self.l1_destination == "post_mustika_transfer":
                if self.post_mustika_spot_index >= self.post_mustika_spot_count:
                    return self._transition(
                        State.POST_MUSTIKA_WAITING_FOR_SPOTS, now,
                        "wait_for_match_end_after_all_configured_spots_used")
                return self._transition(State.NAVIGATE_POST_MUSTIKA_TRANSFER, now,
                                        "navigate_transfer_for_post_mustika_earth")
            return self._error("L1 reached without a valid return route", now)
        elif self.state == State.NAVIGATE_EARTH_STAGE_L2 and name == "ARRIVED_EARTH_STAGE_L2":
            return self._transition(State.STAGE_EARTH_L2, now, "stage_earth_at_l2")
        elif self.state == State.STAGE_EARTH_L2 and name == "EARTH_STAGED_L2":
            if self.transfer_round != 3 or self.earth_carried != 1 or not self._consume(earth=1):
                return self._error("L2 staged Earth does not match transfer round 3", now)
            self.earth_staged_l2 = True
            self.l1_destination = "round4"
            return self._transition(State.NAVIGATE_STAIRS_L2, now, "navigate_stairs_l2")
        elif self.state == State.NAVIGATE_TOWER1 and name == "ARRIVED_TOWER1":
            self.build_step = 0
            return self._transition(State.BUILD_TOWER1, now, "build_tower1_next_layer")
        elif self.state == State.BUILD_TOWER1:
            if name == "TOWER1_EARTH_BOTTOM_PLACED":
                if self.transfer_round != 2 or self.build_step != 0 or not self.earth_staged_l1:
                    return self._error("tower1 bottom Earth requires staged L1 Earth and transfer round 2", now)
                self.earth_staged_l1 = False
                self.build_step = 1
                return [{"action": "place_tower1_earth_middle", "state": self.state.value}]
            if name == "TOWER1_EARTH_MIDDLE_PLACED":
                if self.transfer_round != 2 or self.build_step != 1:
                    return self._error("tower1 middle Earth out of sequence", now)
                if not self._consume(earth=1):
                    return self._error("tower1 middle Earth placed without carried block", now)
                self.tower1_earth_complete = True
                self.build_step = 2
                return [{"action": "place_tower1_sky", "state": self.state.value}]
            if name == "TOWER1_COMPLETE":
                if self.transfer_round != 2 or self.build_step != 2 or not self.tower1_earth_complete or not self._consume(sky=1):
                    return self._error("tower1 Sky invalid or Earth layers not proven", now)
                self.tower1_complete = True
                return self._transition(State.NAVIGATE_TRANSFER, now, "navigate_transfer_for_round3")
        elif self.state == State.NAVIGATE_TOWER2 and name == "ARRIVED_TOWER2":
            self.build_step = 0
            return self._transition(State.BUILD_TOWER2, now, "build_tower2_next_layer")
        elif self.state == State.BUILD_TOWER2:
            if name == "TOWER2_EARTH_BASE_PLACED":
                if self.transfer_round != 4 or not self.tower1_complete or not self.earth_staged_l2:
                    return self._error("tower2 base requires staged L2 Earth after transfer round 4", now)
                self.earth_staged_l2 = False
                self.tower2_base_complete = True
                self.build_step = 1
                return [{"action": "place_tower2_earth_middle", "state": self.state.value}]
            if name == "TOWER2_EARTH_MIDDLE_PLACED":
                if self.transfer_round != 4 or not self.tower2_base_complete or self.build_step != 1 or not self._consume(earth=1):
                    return self._error("tower2 middle Earth out of sequence or missing", now)
                self.tower2_middle_complete = True
                self.build_step = 2
                return [{"action": "place_tower2_sky", "state": self.state.value}]
            if name == "TOWER2_COMPLETE":
                if self.transfer_round != 4 or not self.tower2_middle_complete or self.build_step != 2 or not self._consume(sky=1):
                    return self._error("tower2 Sky placement out of sequence", now)
                self.tower2_complete = True
                return self._transition(State.CHECK_SANCTUARY, now, "verify_two_complete_towers_and_shared_area")
        elif self.state == State.CHECK_SANCTUARY and name == "SANCTUARY_VERIFIED":
            complete = event.get("complete_towers")
            shared = event.get("complete_tower_in_shared_area")
            if (type(complete) is not int or complete < 2 or shared is not True or
                    not self.tower1_complete or not self.tower2_complete):
                return self._error("Sanctuary requires two standing Complete Towers, one in Shared Area, with BR tower proofs", now)
            self.sanctuary_achieved = True
            self.l1_destination = "mustika"
            return self._transition(State.NAVIGATE_STAIRS_L2, now, "navigate_stairs_l2")
        elif self.state == State.WAIT_MUSTIKA and name == "MUSTIKA_HANDOVER_READY":
            return self._transition(State.RECEIVE_MUSTIKA, now, "support_mustika_for_direct_handover")
        elif self.state == State.RECEIVE_MUSTIKA and name == "MUSTIKA_SECURED":
            if not self.sanctuary_achieved or self.earth_carried + self.sky_carried != 0:
                return self._error("Mustika must follow Sanctuary and be carried without blocks", now)
            if event.get("stable_grip") is not True:
                return self._error("Mustika handover not confirmed stable", now)
            self.mustika_carried = True
            self.l2_destination = "central_pillar"
            return self._transition(State.NAVIGATE_STAIRS_L1, now, "navigate_stairs_l1")
        elif self.state == State.NAVIGATE_POST_MUSTIKA_TRANSFER and name == "ARRIVED_TRANSFER":
            if self.post_mustika_next_pick == "earth_sky":
                return self._transition(State.RECEIVE_POST_MUSTIKA_SKY, now,
                                        "wait_post_mustika_earth_sky_handover")
            return self._transition(State.RECEIVE_POST_MUSTIKA_EARTH, now,
                                    "wait_post_mustika_earth_handover")
        elif self.state in (State.RECEIVE_POST_MUSTIKA_EARTH, State.RECEIVE_POST_MUSTIKA_SKY) and name == "BLOCKS_SECURED":
            if self.state == State.RECEIVE_POST_MUSTIKA_SKY:
                if (event.get("earth"), event.get("sky")) != (1, 1) or self.earth_carried or self.sky_carried:
                    return self._error("second pickup for a post-Mustika tower requires one Earth and one Sky", now)
                self.earth_carried = 1
                self.sky_carried = 1
                return self._transition(State.NAVIGATE_POST_MUSTIKA_SPOT, now,
                                        f"navigate_extra_tower_spot_{self.post_mustika_spot_index}",
                                        spot_index=self.post_mustika_spot_index)
            if (event.get("earth"), event.get("sky")) != (1, 0) or self.earth_carried or self.sky_carried:
                return self._error("first pickup for a post-Mustika tower requires one Earth only", now)
            self.earth_carried = 1
            return self._transition(State.NAVIGATE_POST_MUSTIKA_SPOT, now,
                                    f"navigate_extra_tower_spot_{self.post_mustika_spot_index}",
                                    spot_index=self.post_mustika_spot_index)
        elif self.state == State.NAVIGATE_POST_MUSTIKA_SPOT and name == "ARRIVED_POST_MUSTIKA_SPOT":
            if event.get("spot_index") != self.post_mustika_spot_index:
                return self._error("arrival spot index does not match next empty Building Spot", now)
            action = ("place_post_mustika_earth_middle" if self.build_step == 1
                      else "place_post_mustika_earth_base")
            return self._transition(State.BUILD_POST_MUSTIKA_TOWER, now, action,
                                    spot_index=self.post_mustika_spot_index)
        elif self.state == State.BUILD_POST_MUSTIKA_TOWER:
            if name == "POST_MUSTIKA_EARTH_BASE_PLACED":
                if self.build_step != 0 or self.earth_carried != 1 or self.sky_carried:
                    return self._error("post-Mustika Earth base requires the single Earth gripper", now)
                self._consume(earth=1)
                self.build_step = 1
                self.post_mustika_next_pick = "earth_sky"
                return self._transition(State.NAVIGATE_POST_MUSTIKA_TRANSFER, now,
                                        "navigate_transfer_for_post_mustika_earth_sky")
            if name == "POST_MUSTIKA_EARTH_MIDDLE_PLACED":
                if self.build_step != 1 or self.earth_carried != 1 or self.sky_carried != 1:
                    return self._error("post-Mustika middle Earth requires one Earth and one Sky carried", now)
                if not self._consume(earth=1):
                    return self._error("post-Mustika Earth middle missing", now)
                self.build_step = 2
                return [{"action": "place_post_mustika_sky", "state": self.state.value,
                         "spot_index": self.post_mustika_spot_index}]
        elif self.state == State.BUILD_POST_MUSTIKA_TOWER and name == "POST_MUSTIKA_TOWER_COMPLETE":
            if self.build_step != 2 or not self._consume(sky=1):
                return self._error("post-Mustika Sky completion requires the carried Sky after both Earth blocks", now)
            self.post_mustika_spot_index += 1
            self.post_mustika_next_pick = "earth_base"
            self.build_step = 0
            if self.post_mustika_spot_index >= self.post_mustika_spot_count:
                return self._transition(State.POST_MUSTIKA_WAITING_FOR_SPOTS, now,
                                        "wait_for_match_end_after_all_configured_spots_used")
            return self._transition(State.NAVIGATE_POST_MUSTIKA_TRANSFER, now,
                                    "navigate_transfer_for_post_mustika_earth",
                                    next_spot_index=self.post_mustika_spot_index)
        elif self.state == State.NAVIGATE_CENTRAL_PILLAR and name == "ARRIVED_CENTRAL_PILLAR":
            return self._transition(State.PLACE_MUSTIKA, now, "place_mustika")
        elif self.state == State.PLACE_MUSTIKA and name == "MUSTIKA_ENSHRINED":
            if not self.mustika_carried or event.get("stable_in_receptacle") is not True:
                return self._error("Mustika not confirmed stable in Central Pillar receptacle", now)
            self.mustika_carried = False
            self.post_mustika_spot_index = 0
            self.post_mustika_next_pick = "earth_base"
            self.build_step = 0
            self.l1_destination = "post_mustika_transfer"
            return self._transition(State.NAVIGATE_STAIRS_L2, now, "navigate_stairs_l2")
        return []

    def tick(self, now: float) -> list[dict[str, Any]]:
        if self.state == State.BOOT:
            return self.start(now)
        if self.match_started_at is not None and now - self.match_started_at >= 180.0:
            return self.handle({"name": "MATCH_END"}, now)
        timeout = self.timeouts.get(self.state)
        if timeout is not None and timeout > 0 and now - self.entered_at >= timeout:
            if self.state == State.WAIT_START:
                return self._error("physical start signal timeout", now)
            return self._error("timeout in " + self.state.value, now)
        return []

    def _accept_transfer(self, event: dict[str, Any], now: float) -> list[dict[str, Any]]:
        earth, sky = event.get("earth"), event.get("sky")
        if type(earth) is not int or type(sky) is not int or earth < 0 or sky < 0:
            return self._error("block inventory must be nonnegative integers", now)
        expected = {1: (1, 0), 2: (1, 1), 3: (1, 0), 4: (1, 1)}.get(self.transfer_round + 1)
        if (earth, sky) != expected:
            return self._error("handover composition does not match planned round", now)
        if earth + sky > 2 or self.earth_carried + self.sky_carried + earth + sky > 2:
            return self._error("BR carry limit is two blocks", now)
        self.earth_carried += earth
        self.sky_carried += sky
        self.transfer_round += 1
        if self.transfer_round == 1:
            return self._transition(State.NAVIGATE_EARTH_STAGE_L1, now, "navigate_l1_earth_staging")
        if self.transfer_round == 2:
            if not self.earth_staged_l1:
                return self._error("round 2 requires the Earth staged at L1", now)
            return self._transition(State.NAVIGATE_TOWER1, now, "navigate_tower1")
        if self.transfer_round == 3:
            self.l2_destination = "earth_stage"
            return self._transition(State.NAVIGATE_STAIRS_L1, now, "navigate_stairs_l1")
        if not self.earth_staged_l2 or not self.tower1_complete:
            return self._error("round 4 requires staged L2 Earth and complete Tower 1", now)
        self.l2_destination = "tower2"
        return self._transition(State.NAVIGATE_STAIRS_L1, now, "navigate_stairs_l1")

    def _consume(self, earth: int = 0, sky: int = 0) -> bool:
        if self.earth_carried < earth or self.sky_carried < sky:
            return False
        self.earth_carried -= earth
        self.sky_carried -= sky
        return True

    def _recover(self, event: dict[str, Any], now: float) -> list[dict[str, Any]]:
        if event.get("safety_ok") is not True or event.get("mission_reconciled") is not True:
            return []
        try:
            resume_state = State(event["resume_state"])
        except (KeyError, ValueError, TypeError):
            return []
        if resume_state in (State.BOOT, State.ERROR, State.EMERGENCY_STOP, State.MATCH_ENDED):
            return []
        earth, sky = event.get("earth_carried"), event.get("sky_carried")
        mustika, round_no = event.get("mustika_carried"), event.get("transfer_round")
        sanctuary = event.get("sanctuary_achieved")
        t1earth, t1done = event.get("tower1_earth_complete"), event.get("tower1_complete")
        staged_l1, staged_l2 = event.get("earth_staged_l1"), event.get("earth_staged_l2")
        t2base, t2middle, t2done = (event.get("tower2_base_complete"),
                                     event.get("tower2_middle_complete"),
                                     event.get("tower2_complete"))
        l2_destination = event.get("l2_destination", "")
        l1_destination = event.get("l1_destination", "")
        if (type(earth) is not int or type(sky) is not int or type(round_no) is not int or
                earth < 0 or sky < 0 or earth + sky > 2 or round_no not in range(5) or
                type(mustika) is not bool or type(sanctuary) is not bool or
                type(staged_l1) is not bool or type(staged_l2) is not bool or
                any(type(v) is not bool for v in (t1earth, t1done, t2base, t2middle, t2done)) or
                (t1done and not t1earth) or (t2middle and not t2base) or
                (t2done and not t2middle) or
                (sanctuary and not (t1done and t2done)) or
                (mustika and (earth + sky != 0 or not sanctuary)) or
                (staged_l1 and round_no != 1) or (staged_l2 and round_no != 3) or
                (staged_l1 and t1done) or (staged_l2 and not t1done) or
                (staged_l2 and t2base) or
                (resume_state in (State.NAVIGATE_STAIRS_L1, State.CLIMB_TO_L2) and
                 l2_destination not in ("earth_stage", "tower2", "central_pillar")) or
                (resume_state in (State.NAVIGATE_STAIRS_L2, State.DESCEND_TO_L1) and
                 l1_destination not in ("round4", "mustika", "post_mustika_transfer"))):

            return []
        self.state = resume_state
        self.entered_at = now
        self.earth_carried, self.sky_carried = earth, sky
        self.mustika_carried, self.transfer_round = mustika, round_no
        self.sanctuary_achieved = sanctuary
        self.earth_staged_l1, self.earth_staged_l2 = staged_l1, staged_l2
        self.tower1_earth_complete, self.tower1_complete = t1earth, t1done
        self.tower2_base_complete, self.tower2_middle_complete = t2base, t2middle
        self.tower2_complete = t2done
        self.l2_destination = l2_destination
        self.l1_destination = l1_destination
        self.last_error = ""
        return [{"action": "resume_reconciled_phase", "state": self.state.value,
                 "transfer_round": round_no, "earth_carried": earth,
                 "sky_carried": sky, "mustika_carried": mustika,
                 "sanctuary_achieved": sanctuary,
                 "earth_staged_l1": staged_l1, "earth_staged_l2": staged_l2,
                 "l2_destination": l2_destination, "l1_destination": l1_destination}]

    def _error(self, reason: str, now: float) -> list[dict[str, Any]]:
        self.last_error = reason
        return self._transition(State.ERROR, now, "stop_and_report_error", detail=reason)

    def _transition(self, state: State, now: float, action: str, **extra: Any) -> list[dict[str, Any]]:
        previous = self.state
        self.state = state
        self.entered_at = now
        record = {"action": action, "from": previous.value, "state": state.value,
                  "transfer_round": self.transfer_round,
                  "earth_carried": self.earth_carried,
                  "sky_carried": self.sky_carried,
                  "mustika_carried": self.mustika_carried,
                  "earth_staged_l1": self.earth_staged_l1,
                  "earth_staged_l2": self.earth_staged_l2,
                  "sanctuary_achieved": self.sanctuary_achieved,
                  "tower1_complete": self.tower1_complete,
                  "tower2_complete": self.tower2_complete}
        record.update(extra)
        return [record]
