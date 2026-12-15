# AI Local BR Robocon 2027 — Milestone report

Date: 2026-12-14

## Delivered in this milestone

- Vendored the deterministic `br_ai_core` tactical planner under `br_robot/ai_local`; MiniPC runtime imports it locally and does not call cloud AI APIs.
- Added a time-stamped world snapshot and health/confidence model for mission state, STM32 telemetry, camera/depth detections, LiDAR, and localization. Stale or invalid required inputs prevent a READY decision.
- Added a structured next-task decision gate and evidence ledger. Mission events are accepted only with fresh, sufficiently sampled evidence from the configured evidence sources.
- Added bounded recovery: a verification timeout may request one passive observation retry. It never replays a valve/motor command. E-stop, stale safety state, a hardware fault, localization failure, or uncertain command in flight stops recovery.
- Connected the AI gate to `Robocon.py` mission event handling and added local CPU/device budget reporting.
- Updated MiniPC bridge telemetry conversion for optional object-presence data and tests for the current protocol bits.
- Fixed recovery validation for the post-Mustika descent destination and added regression coverage.
- Updated host actuator FSM test inputs to represent the three debounced object-presence samples and empty-gripper state accurately.

## Verification

- AI local unit tests: 9 passed (including independent safety veto and agent arbitration).
- ROS 2 workspace: 11 packages passed (`colcon test --base-paths src`).
- Firmware host tests: actuator FSM, IO map/pin-source audit, protocol V1, and Safety Manager passed.
- Python syntax compilation passed for `Robocon.py`, block detector, and local brain.
- MiniPC preflight remains fail-closed. Ruff is not installed in the current host environment, so Ruff/BLE001 has not been verified.

## Capability boundary

This milestone is a deterministic local decision and verification layer integrated with existing ROS 2/YOLO/STM32 pathways. It is not an LLM, does not learn online, and is not proof of a complete autonomous robot. No simulated or host test establishes physical hardware commissioning.

`python3 Robocon.py` is still blocked from mission execution until all real field dependencies are supplied and verified:

- trained Sky, Mustika, stairs, block-placement and central-pillar checkpoints;
- camera/depth calibration and registration;
- measured map-frame waypoints, including post-Mustika building spots;
- commissioned Nav2 footprint, localization/TF, LiDAR and velocity/E-stop configuration;
- physical verification of the stair/stepper sequence and body lowering;
- camera servo limits, Sky orientation calibration and Mustika 800 mm reach;
- pneumatic wiring/IO commissioning (`PNEUMATIC_IO_COMMISSIONED=0U` currently keeps valves disabled).

Until these gates are resolved, the system must remain in preflight/hold and must not be represented as ready to run a full match.

## Layered agents and simulation learning (2026-12-14)

- Added specialist agents for canonical strategy proposal, timestamped world-health checks, independent safety veto, match-time budget, decision arbitration, physical-result evidence, and bounded observation-only recovery. Their trace is logged by `Robocon.py`; the selected tactic still comes from the same mission planner.
- Added a Gymnasium + Stable-Baselines3 PPO navigation environment backed by Gazebo and ROS-Gazebo bridge. It trains only the simulated wheel navigation skill; it has no actuator route to STM32 and is not enabled in the match mission.
- The runtime RL policy is experimental until evaluation across seeded episodes demonstrates acceptable goal success and collision rates. Simulation does not commission physical hardware.
