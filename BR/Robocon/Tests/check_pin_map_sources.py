#!/usr/bin/env python3
"""Guard current source-vs-.ioc pin discrepancies and the PF0→PF14 move."""
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
ioc = (ROOT / "Robocon.ioc").read_text(encoding="utf-8")
main = (ROOT / "Core/Src/main.c").read_text(encoding="utf-8")
header = (ROOT / "Core/Inc/main.h").read_text(encoding="utf-8")
conflicts = (ROOT / "Documentation/STM32_PIN_CONFLICTS.md").read_text(encoding="utf-8")

# These signals are initialized/read by the C source but have no Mcu.Pin entry.
for pin in ("PC14", "PC15", "PA0"):
    assert not re.search(rf"^Mcu\.Pin\d+={pin}$", ioc, re.M), pin
assert "GPIO_PIN_14|E_Stop_Feedback_2_Pin" in main
assert "#define E_Stop_Feedback_2_Pin GPIO_PIN_15" in header
assert "#define Pressure_Switch_Pin GPIO_PIN_0" in header
assert "Pressure_Switch_Pin|Safety_Feedback_Pin" in main

# Earth grip home was moved off the board's default ST-LINK MCO route.
assert "PF14.Signal=GPIO_Input" in ioc
assert "#define Earth_GRIP_HOME_Pin GPIO_PIN_14" in header
io_manager = (ROOT / "Core/Src/io_manager.c").read_text(encoding="utf-8")
assert "[IO_EARTH_GRIP_HOME]       = {GPIOF, GPIO_PIN_14, IO_INPUT}" in io_manager
assert "HAL_GPIO_Init(GPIOF" in main and "Earth_GRIP_HOME_Pin" in main
assert "SB112/SB149" in conflicts and "PF14" in conflicts

print("Pin source audit: Earth switch PF14; PC14, PC15, PA0 .ioc drift retained")
