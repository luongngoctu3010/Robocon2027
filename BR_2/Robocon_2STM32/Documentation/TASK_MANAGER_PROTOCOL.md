# BR task manager event contract

**Status:** typed `br_interfaces` events/actions/state and JSON compatibility
mirrors are implemented. Publishers for verified field observations, physical
navigation arrival, and actuator results remain to be integrated.

## Topics

| Topic | Direction | Content |
| --- | --- | --- |
| `/br/task/event` | observation/executor → manager | One JSON object with a string `name` and the event-specific fields below. |
| `/br/task/state` | manager → stack | Current state, carried inventory, staged Earth at L1/L2, transfer round, tower proof flags, Sanctuary latch, and last error. |
| `/br/task/action` | manager → executor | JSON action request; an ACK is not completion evidence. |

## Event sequence

The manager starts in `BOOT`, emits `stop_and_self_check`, then waits for
`SELF_CHECK_OK`. `START_SIGNAL` must represent the physical match start switch.
`INITIALIZED` and `ARRIVED_TRANSFER` progress to a handover event:

| Round | Required `BLOCKS_SECURED` event | Subsequent placement evidence |
| --- | --- | --- |
| 1 | `{"name":"BLOCKS_SECURED","earth":1,"sky":0}` | Navigate to L1 staging; `EARTH_STAGED_L1` confirms the Earth is safely staged. |
| 2 | `{"name":"BLOCKS_SECURED","earth":1,"sky":1}` | At Tower 1, staged Earth bottom, carried Earth middle, then Sky; report `TOWER1_COMPLETE`. |
| 3 | `{"name":"BLOCKS_SECURED","earth":1,"sky":0}` | Climb to L2 staging; `EARTH_STAGED_L2` confirms the Earth is staged. |
| 4 | `{"name":"BLOCKS_SECURED","earth":1,"sky":1}` | At Tower 2, staged Earth base, carried Earth middle, then Sky; report `TOWER2_COMPLETE`. |

The total planned handover is 4 Earth and 2 Sky. Staged blocks do not count as carried, but their state is part of recovery reconciliation.

Every event must correspond to observed completion. The manager checks each
Earth placement in order, maintains a maximum of two carried blocks, and only
accepts the planned round contents. After two towers are individually proven,
`SANCTUARY_VERIFIED` must include an integer `complete_towers >= 2` and
`complete_tower_in_shared_area: true`. The event producer is responsible for
verifying that towers are currently standing, and must continue reporting the
Sanctuary latch after it has been achieved.

Mustika handover is enabled only after Sanctuary. `MUSTIKA_HANDOVER_READY`
enters receive mode; `MUSTIKA_SECURED` requires `stable_grip: true`. A robot
carrying Mustika may not have Earth or Sky in its carried inventory. At the
Central Pillar, `MUSTIKA_ENSHRINED` requires `stable_in_receptacle: true`.
`MUSTIKA_DROPPED` while carrying invalidates the object and latches ERROR.

`EMERGENCY_STOP` latches stop immediately. Clearing requires
`CLEAR_EMERGENCY_STOP` with `physical_reset: true` and `safety_ok: true`; the
machine then remains in ERROR until a `RECOVER` event supplies
`safety_ok:true`, `mission_reconciled:true`, `resume_state`, `transfer_round`,
`earth_carried`, `sky_carried`, `mustika_carried`, `sanctuary_achieved`,
`earth_staged_l1`, `earth_staged_l2`, and booleans
`tower1_earth_complete`, `tower1_complete`, `tower2_base_complete`,
`tower2_middle_complete`, and `tower2_complete`. Carried items and the previous
Sanctuary latch are never silently cleared by a reset.

The match timer begins at `START_SIGNAL`. At 180 seconds the manager emits
`stop_match_timer_expired` and enters `MATCH_ENDED`, independent of mission
progress. Default per-state timeouts are provisional, exposed as ROS parameters
`timeout_<state>`, and must be tuned on the field.

## Rule source

This sequence applies ABU Robocon 2027 Official Rulebook V1.1: blocks must be
actively lifted/carried (3.5.3), tower sequence is Earth→Earth→Sky (8.6.2), a
team needs two Complete Towers standing at the same time and one in a Shared
Area for Sanctuary (3.6.1), the mandate remains fulfilled (3.6.2), BR receives
Mustika by direct handover (3.6.3), cannot carry it with a block (3.6.7), and
Mustika is complete only when released and stable in the Central Pillar
receptacle (3.6.8). Match time is 180 seconds (3.7.1) and robots stop at the
buzzer (4.6.1). See the [official rulebook PDF](https://aburobocon2027.id/wp-content/uploads/2026/10/ABU_Robocon_2027_Rulebook_V1.1.pdf).

## Unimplemented integrations

- Navigation executor must map staging, transfer, tower and Central Pillar actions
  to surveyed poses and report arrival only from localization. Floor changes
  still require a stair coordinator that sequences Nav2, STM32 stepper limits,
  hoverboard motion and the specified delays; the waypoint navigator alone does
  not climb or descend the robot.
- STM32 telemetry carries an object-presence mask (bit 0 Earth, bit 1 Sky,
  bit 2 Mustika). MiniPC waits for five consecutive present samples after each
  GAP command; firmware also rejects a completed pick if the matching switch
  does not report the object. The switches are PA8/PA11/PA12, NO-to-GND with
  pull-ups. Commission their physical wiring before enabling pneumatic IO.
- Vision/actuator fusion must publish block possession, ordered placements,
  standing-tower counts, Shared Area membership and stable Mustika evidence.
- `br_interfaces` should replace JSON strings with typed events and action
  definitions after these field semantics are agreed and tested.
