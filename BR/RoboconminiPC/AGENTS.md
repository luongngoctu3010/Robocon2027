# Robocon_2 project scope

This checkout is currently for isolated motor and sensor bench diagnostics.
Do not restore or run the competition strategy, ROS mission manager, Nav2,
SLAM, camera AI, pneumatic sequences, or stair-climbing from the default
`python3 Robocon.py` command unless the user explicitly asks to rebuild them.

Keep the STM32 pin/peripheral configuration synchronized across `Robocon.ioc`,
`Core/Inc/main.h`, and `Hardware/BR_IO_Map.*`. Bench motion is bounded and uses
the existing UDP protocol; preserve STOP handling and the firmware motion
timeout. Never treat uncalibrated sensor telemetry as commissioned navigation.
