# BR Robocon STM32F767 firmware

This repository is the STM32F767 firmware project. `Robocon.ioc` is the CubeMX source of pin/peripheral configuration; `Core/` and `Hardware/` contain firmware source. The sibling MiniPC project has its own `Robocon.py` full-mission entry point.

## Build and host tests

Open this project in STM32CubeIDE and build the `Robocon` Debug or Release configuration. Flash the generated ELF, not `main.c` by itself. A host C compiler can run the software-only regression checks:

```sh
for test in Tests/run_*test.sh; do bash "$test"; done
```

These tests cover protocol serialization, safety policy, source/pin-map consistency, and a simulated actuator FSM. They do not validate the actual board harness, valves, motors, sensors, E-stop, or physical safety.

## Safety and commissioning

`PNEUMATIC_IO_COMMISSIONED` must remain `0U` until external MOSFET outputs, coil polarity/current, all limit inputs, and STOP behavior are checked on the physical robot. `SAFETY_IO_COMMISSIONED` also defaults to `0U`; while it is off or any safety input is unknown/faulted, firmware rejects motion, servo, stepper, and actuator commands and latches a stop. The latch clears only after a power cycle with every feedback input at its measured safe level. Enable it only after measuring and defining all five `SAFETY_*_SAFE_LEVEL` build macros (0 or 1) and confirming the external safety chain. This software interlock does not replace an independent hardwired E-stop that puts drive and pneumatic energy in a safe state. See `Documentation/FULL_STRATEGY_READINESS.md` and `Documentation/BR_SYSTEM_AUDIT.md`.

## Configuration and license

Keep `Robocon.ioc`, active pin allocation, and `Documentation/STM32_PIN_MAP_105.md` synchronized. Unassigned legacy pins are not reserved hardware wiring. No redistribution license has been selected; ask the project owner before adding a license grant.


## MiniPC AI boundary

The MiniPC runs local perception and high-level strategy in `Robocon.py`. It sends only the existing validated motion/mission protocol over Ethernet/UDP. The STM32 remains the deterministic low-level controller for motion, servos, steppers, actuator sequences, watchdogs, and safety latching. AI output must never bypass the STM32 command parser or safety manager. Changes to strategy or AI do not commission wiring: `PNEUMATIC_IO_COMMISSIONED` and `SAFETY_IO_COMMISSIONED` stay disabled until the physical checks described above are completed.
