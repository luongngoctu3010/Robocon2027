# Robocon_2 — bench diagnostics

This checkout is reset to a motor and sensor test harness. The normal
`python3 Robocon.py` entry does not launch the competition mission, ROS 2,
Nav2, SLAM, camera AI, valves, or stepper sequences.

## MiniPC commands

Run from this directory on the MiniPC:

```sh
python3 Robocon.py
python3 Robocon.py --linear-mm-s 30
python3 Robocon.py --linear-mm-s -30 --duration 2
python3 Robocon.py --turn-mrad-s 150 --duration 2
```

The default command reads sensor telemetry only. Motor commands are sent at
50 Hz; Ctrl+C sends STOP. The STM32 also stops drive output after 300 ms without
a fresh motion packet. Test wheels with the chassis secured on stands.

Default link addresses are MiniPC `192.168.10.2` and STM32 `192.168.10.1`;
override them with `BR_MINIPC_IP`, `BR_STM32_IP`, or command-line options.

## STM32 firmware

`Robocon.ioc`, `Core/Inc/main.h`, and `Hardware/BR_IO_Map.*` remain the source
of pin/peripheral configuration. `Core/Src/main.c` is now the bench firmware:
USART1/USART3 drive both hoverboards; UDP port 5005 receives motion/STOP and
sensor queries; UDP port 5002 returns encoder, BNO08x, HC-SR04, limit-switch,
object-switch, and E-stop feedback raw readings.

Build `Robocon_2` in STM32CubeIDE. The sensor values are raw diagnostics, not
calibrated odometry or a verified safety state. This test does not energize
pneumatic outputs or stepper drivers. Keep the independent hardware E-stop
available during any motor test.
