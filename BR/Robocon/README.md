# BR Robocon STM32F767 firmware

This repository is the STM32F767 firmware project. `Robocon.ioc` is the CubeMX source of pin/peripheral configuration; `Core/` and `Hardware/` contain firmware source. The sibling MiniPC project has its own `Robocon.py` full-mission entry point.

## Build and host tests

Open this project in STM32CubeIDE and build the `Robocon` Debug or Release configuration. Flash the generated ELF, not `main.c` by itself. A host C compiler can run the software-only regression checks:

```sh
for test in Tests/run_*test.sh; do bash "$test"; done
```

These tests cover protocol serialization, safety policy, source/pin-map consistency, and a simulated actuator FSM. They do not validate the actual board harness, valves, motors, sensors, E-stop, or physical safety.

## Safety and commissioning

`PNEUMATIC_IO_COMMISSIONED` must remain `0U` until external MOSFET outputs, coil polarity/current, all limit inputs, and STOP behavior are checked on the physical robot. The safety policy is not a substitute for a hardwired E-stop. See `Documentation/FULL_STRATEGY_READINESS.md` and `Documentation/BR_SYSTEM_AUDIT.md`.

## Configuration and license

Keep `Robocon.ioc`, active pin allocation, and `Documentation/STM32_PIN_MAP_105.md` synchronized. Unassigned legacy pins are not reserved hardware wiring. No redistribution license has been selected; ask the project owner before adding a license grant.
