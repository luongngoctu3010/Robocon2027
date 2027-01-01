# Robocon_2 STM32F767 — motor/sensor bench firmware

This project no longer contains the Robocon mission dispatcher, pneumatic
sequencer, servo logic, stepper-climb logic, or commissioning lock manager.
`Robocon.ioc`, `Core/Inc/main.h`, `Hardware/BR_IO_Map.*`, and the generated
GPIO/peripheral setup remain the pin configuration source. Low-level
hoverboard, encoder, HC-SR04, and BNO08x drivers remain for bench checks.

## Build

Build the `Robocon_2` Debug configuration in STM32CubeIDE. The active entry is
`Core/Src/main.c` (also kept as `Diagnostics/main_bench_test.c`). The firmware
does not launch an autonomous strategy and leaves pneumatic and stepper outputs
inactive.

## MiniPC test interface

- STM32: `192.168.10.1`, UDP command port `5005`
- MiniPC source/status: `192.168.10.2`, UDP status port `5002`
- Motion packet: existing 8-byte little-endian motion packet, currently bounded
  to +/-60 mm/s and +/-300 mrad/s for bench testing.
- `SENSORS` query returns raw four-channel encoder counts, BNO08x yaw/gyro,
  HC-SR04 distance, 16 limit input levels, three object input levels, and three
  E-stop/safety feedback input levels.
- STOP or 300 ms without fresh motion commands sends zero to USART1 and USART3.

Run the host side from the MiniPC checkout with `python3 Robocon.py`. The default
mode reads sensor telemetry only. Examples for slow forward/reverse and turn
tests are in the MiniPC README. Keep the chassis secured on stands and retain
the independent hardware E-stop during motor tests. Sensor readings are raw and
not calibrated for navigation.
