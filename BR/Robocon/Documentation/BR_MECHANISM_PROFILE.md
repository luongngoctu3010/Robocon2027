# BR mechanism and strategy profile (user-provided requirements)

This profile updates the earlier three-transfer plan. It records requested behavior, not proof that the mechanisms, power rails, end switches or game-field coordinates have been commissioned.

## Six cylinders and six double-solenoid valves

Use two cylinders per block type: a grip cylinder and a lift cylinder for Earth, Sky and Mustika. Each cylinder has two end switches, giving 12 cylinder limit switches total. Each cylinder uses one 5/2 double-coil valve, so firmware needs 12 mutually interlocked coil outputs. For pickup, close the grip cylinder and wait for its endpoint, then raise the lift cylinder and wait for its endpoint. For placement, lower the lift cylinder first, then open the grip cylinder. Never energize both coils on one valve simultaneously. Each stroke needs endpoint-confirmed timeout and a latched fault; a UDP ACK is not completion evidence.

The present CubeMX/IO table contains 18 proposed valve outputs and 18 proposed cylinder endpoint inputs because it models three cylinders per block type. The new logical plan uses 12 outputs and 12 cylinder endpoint inputs. Separately, the two TB6600/step-motor body-lift channels use four end switches total: one top and one bottom switch per motor. The complete mechanism therefore has 16 end switches. The actual MOSFET channel-to-GPIO harness and end-switch active polarity still need confirmation. The 24 V valve supply must be switched only through rated MOSFET drivers with appropriate inductive-load suppression, fuse and shared signal reference; STM32 pins cannot source valve current. Firmware outputs remain uncommissioned until that driver board and wiring are checked.

## Ground-to-L1 ramp and rack-and-pinion body lift

Ground/L0 to L1 uses the field ramp. The hoverboard drive does this movement: MiniPC Nav2 publishes bounded `/cmd_vel`, the UDP bridge sends the binary motion packet to STM32F767, and the STM32 UART drives the two Hoverboard controllers. Do not call the TB6600 stepper command to move the robot up this ramp.

The two TB6600 stepper motors drive the front and rear rack-and-pinion lifts; their DIR signals are opposite because the motors are mirrored. Firmware supports synchronized full-height `NANG_THAN`/`HA_THAN` as well as separate `NANG_TRUOC`, `NANG_SAU`, `HA_TRUOC` and `HA_SAU` endpoint moves. The user-specified body travel is nominally 400 mm. Measure rack travel, direction, synchronization, backlash, current/torque margin and load holding on a supported bench before lifting the robot or blocks.

The mechanism currently has one top and one bottom switch per motor (four total). These switches confirm only the endpoints; they do not identify a 300 mm intermediate L1-to-L2 position. L2 is 300 mm above L1, while the requested 400 mm lift is a separate nominal mechanism stroke. To stop repeatably at L2 height, add a calibrated position sensor/encoder or an intermediate position switch and update the firmware state machine. Do not estimate the intermediate height using an uncalibrated delay.

Earth placement sequence: successful Earth drop 1 and 3 use the normal cylinder sequence. Before successful drop 2 and 4, firmware raises both body steppers until both upper limit switches activate; it then lowers the Earth lift cylinder, opens the grip cylinder, and lowers both body steppers until both lower limit switches activate. MiniPC receives the final `ACT_DONE:THA_EARTH` only after this full sequence. The STM32 drop counter is volatile and resets at boot, so the mission must begin with an empty counter and preserve the agreed Earth drop order. The second and fourth drops therefore must be the ones placed on top of the first and third Earth blocks, respectively.

Ground/L0 to L1 remains a hoverboard drive over the field ramp. `LEO_CAU_THANG` raises both stepper mechanisms to their upper limits, advances at the command calibrated for 60 mm/s for 2 s, lowers the front mechanism to its lower limit, waits 2 s, then lowers the rear mechanism to its lower limit. For descent from L2, three HC-SR04 readings above 35 cm start the separate `XUONG` cycle: raise the front mechanism to its upper limit, advance for 2 s, raise the rear mechanism to its upper limit, then reverse both mechanisms together to their lower limits. Four end switches confirm all stepper movements. Validate timed travel and stopping points on the field before autonomous operation.

## Block heights and orientation

- Earth pickup closes grip then raises lift. Before Earth drops 2 and 4, raise the body to the upper limit; after each placement, lower it to both lower limits.
- Sky placement combines its nominal 300 mm lift with the 400 mm body lift (nominal 700 mm total). The Sky two-face orientation uses MG995 to orient the red face upward; servo angle-to-face mapping and feedback have not been calibrated.
- Mustika is received from TR at the user-specified 500 mm transfer location, kept supported before TR releases, then raised to the user-specified 800 mm placement height for the Central Pillar. Whether 500 mm describes field offset or height must be checked against the team's field layout.

Do not substitute timed open-loop travel for physical limit/end feedback. If height is calibrated linear travel rather than a hard-stop position, add a position sensor/encoder and calibrate its scale. The current two stepper end-switch pairs alone only report endpoint states.

## MiniPC vision assets

Requested future detector assets are five separate files: Earth (current `best.pt`, renamed semantically to Earth-red), Sky, Mustika, block-placement-area and stair detectors. The current Earth checkpoint's embedded class name is `earth_red`; renaming the file alone does not change its class metadata or make it detect other targets. The current ROS detector supports one configured checkpoint and requires `earth_red`, `sky_blue`, `mustika`, so a multi-checkpoint ensemble or one correctly trained multi-class model is still needed. No Sky, Mustika, placement-area or stair training dataset has been found. Preserve the original checkpoint until a verified replacement is available.

## Power-domain note

The proposed domains are: 24 V battery rail, a 36 V rail for the two Hoverboard boards, 24 V for TB6600/motor power and pneumatic valves, and a 19.5 V MiniPC supply. These are design requirements only. Confirm battery chemistry/range, peak currents, converter ratings, grounding, fusing, isolation and Hoverboard board input limits from actual model documentation before connecting these rails. BNO08x is an IMU that can provide orientation/motion observations; wheel encoders provide wheel-speed feedback. It does not replace encoder inputs or by itself close BLDC velocity loops. Acceleration/velocity limiting must use measured wheel feedback and calibrated kinematics.

## MiniPC mission handovers

The mission state machine now represents four transfer batches:

1. Earth ×1, stage at L1.
2. Earth ×1 + Sky ×1, use staged Earth and build Tower 1 Earth→Earth→Sky.
3. Earth ×1, climb and stage at L2.
4. Earth ×1 + Sky ×1, use staged Earth and build Tower 2 Earth→Earth→Sky.

The two staged Earth flags are explicit in mission state and recovery. After two standing towers and the Sanctuary condition are independently verified, receive Mustika alone at transfer and place it on the L2 Central Pillar.

ROS waypoint actions exist for the two staging locations but remain unset until surveyed coordinates are supplied. Waypoint navigation does not yet trigger the STM32 stair sequence or pneumatic placement. The mission therefore remains a tested planning state machine, not a fully autonomous physical robot.
