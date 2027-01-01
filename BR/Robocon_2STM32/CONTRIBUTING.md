# Contributing

1. Preserve `Robocon.ioc` as the CubeMX pin/peripheral source and update pin-map tests whenever allocations change.
2. Keep unverified signals unassigned. Never set `PNEUMATIC_IO_COMMISSIONED` from a host test or without physical harness review.
3. Add host-side regression tests for protocol, state machine, pin-source, or safety policy changes. Clearly label mocked tests.
4. Do not commit machine-specific absolute paths, build outputs, credentials, or unapproved hardware assumptions.

Run all host checks from the project root with `for test in Tests/run_*test.sh; do sh "$test"; done`. Then build the appropriate CubeIDE configuration and review the generated ELF/map before flashing.

Physical actuator, motor, sensor, and E-stop changes require supervised commissioning evidence; passing host tests alone does not authorize field operation.

No redistribution license has been selected by the project owner. Do not add license metadata until the intended terms are confirmed.
