# Earth timed valve sequence

Run from `BR/RoboconminiPC` after flashing the updated STM32 firmware.

```sh
python3 Robocon.py --earth pick
python3 Robocon.py --earth place
python3 Robocon.py --stop
```

Each command runs one sequence. Each row is held for at least 1000 ms.
The final row remains selected after completion until the next command or STOP.

| Pick step | PE0 | PE1 | PE2 | PE3 |
| --- | --- | --- | --- | --- |
| Open, raised | 0 | 1 | 0 | 1 |
| Lower | 0 | 1 | 1 | 0 |
| Close | 1 | 0 | 1 | 0 |
| Raise | 1 | 0 | 0 | 1 |

| Place step | PE0 | PE1 | PE2 | PE3 |
| --- | --- | --- | --- | --- |
| Lower | 1 | 0 | 1 | 0 |
| Open | 0 | 1 | 1 | 0 |
| Raise | 0 | 1 | 0 | 1 |
| Close | 1 | 0 | 0 | 1 |

The MiniPC polls `EARTH_STATUS` while a sequence runs. If polling stops for
1000 ms during the sequence, the firmware clears all four outputs. STOP also
clears them. A motion command is rejected while the sequence is running.

These are timed commands without limit-switch confirmation. Completion reports
elapsed time only. Check valve polarity, driver ratings and continuous coil duty
before energizing. Clearing coils does not guarantee that a double-solenoid
valve or suspended load stops or holds. Use the physical emergency stop and
support the mechanism during commissioning.

The vision mission additionally uses `EARTH_PREP` (lower, open) and
`EARTH_GRAB` (close, raise), each with 1000 ms per stage. `DRIVE_STOP`
stops the drive without clearing the Earth outputs. The camera
command `CAM_US:dddd` accepts a calibrated 1000–2000 microsecond pulse on
PB15/TIM12 channel 2. See MiniPC `Documentation/EARTH_MISSION.md` for
camera calibration and commissioning requirements.
