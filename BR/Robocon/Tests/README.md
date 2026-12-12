# STM32 host-side tests

Run the protocol v1 framing and serialization test without the MCU or CubeIDE:

```sh
./Tests/run_protocol_v1_test.sh
```

The script compiles the production `Core/Src/protocol.c` against the host test
with `-Wall -Wextra -Werror`, runs the binary from a temporary directory, and
removes that directory when finished. The test covers framing/CRC, sequence
wrap and stale detection, command validation, motion decoding, ACK encoding,
and telemetry serialization with invalid fields zeroed.

Run the pure Safety Manager policy test without GPIO or CubeIDE:

```sh
./Tests/run_safety_manager_test.sh
```

This tests fail-closed handling of unknown/active logical observations, a
latched fault, and explicit reset after all observations are safe. It does not
map GPIO levels to logical observations or connect the manager to RobotApp;
those steps require verified E-stop and hoverboard-fault wiring/polarity.

The protocol test does not execute LwIP receive callbacks or validate
source-IP filtering at runtime. Neither host test proves Ethernet, UART, GPIO,
sensor or actuator behavior. Build the target separately with STM32CubeIDE to check
MCU-specific compilation.

The complete signal allocation inventory is checked independently from the
HAL GPIO manager:

```sh
./Tests/run_io_map_test.sh
```

This verifies the 105-row count, statuses, and unique assigned MCU pins. A
source audit checks that Earth GRIP HOME is allocated to PF14 and the known
`.ioc` drift (PC14, PC15 and PA0) remains visible, along with the unassigned
reserved row. It does not verify the harness or physical NUCLEO board.

The six-cylinder pneumatic state machine can be checked on a host without
energizing outputs:

```sh
./Tests/run_actuator_fsm_test.sh
```

The first run confirms pneumatic commands are rejected with the default
`PNEUMATIC_IO_COMMISSIONED=0`. The simulated commissioned build checks Earth
grip-close then lift-up, lift-down then grip-open, opposite-coil interlocking,
endpoint completion, timeout latching and valve-off fault behavior. It uses
mock GPIO and does not verify coil direction, limit polarity or the real valves.
