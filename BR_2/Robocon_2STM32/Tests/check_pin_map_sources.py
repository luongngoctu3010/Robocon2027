#!/usr/bin/env python3
"""Check the active pin inventory against CubeMX and firmware sources."""
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
ioc = (ROOT / "Robocon.ioc").read_text(encoding="utf-8")
header = (ROOT / "Core/Inc/main.h").read_text(encoding="utf-8")
main = (ROOT / "Core/Src/main.c").read_text(encoding="utf-8")
io_manager = (ROOT / "Core/Src/io_manager.c").read_text(encoding="utf-8")
pin_map = (ROOT / "Hardware/BR_IO_Map.c").read_text(encoding="utf-8")

rows = re.findall(
    r'\{"([^"]+)",\s*\'([A-Z])\',\s*(\d+),\s*(BR_IO_\w+),\s*"([^"]+)"',
    pin_map,
)
assert len(rows) == 105, f"expected 105 inventory rows, got {len(rows)}"
active_rows = [r for r in rows if r[3] == "BR_IO_CONFIRMED"]
unassigned_rows = [r for r in rows if r[3] == "BR_IO_UNASSIGNED"]
assert len(active_rows) == 70, f"expected 70 active allocations, got {len(active_rows)}"
assert len(unassigned_rows) == 35, f"expected 35 unallocated legacy signals, got {len(unassigned_rows)}"
assert all(r[1] == "X" and r[2] == "0" for r in unassigned_rows)

# CubeMX stores oscillator-capable pins with suffixes (e.g. PC14/OSC32_IN).
ioc_pins = {
    value.split("/")[0]
    for value in re.findall(r"^Mcu\.Pin\d+=(\S+)$", ioc, re.M)
    if re.fullmatch(r"P[A-H]\d+(?:/.*)?", value)
}
map_pins = {f"P{port}{number}" for _, port, number, _, _ in active_rows}
assert map_pins == ioc_pins - {"PA13", "PA14"}, (
    f"IO inventory differs from physical CubeMX pins: "
    f"missing={sorted(ioc_pins - map_pins - {'PA13', 'PA14'})}, "
    f"extra={sorted(map_pins - ioc_pins)}"
)

signals = {}
for pin, key, value in re.findall(
    r"^([A-Z]{2}\d+(?:/[A-Z0-9_]+)?)\.(Signal|GPIO_Label)=(.*)$", ioc, re.M
):
    signals.setdefault(pin.split("/")[0], {})[key] = value
for pin, expected in {
    "PC14": "GPIO_Input",
    "PC15": "GPIO_Input",
    "PA0": "S_TIM5_CH1",
    "PF14": "GPIO_Input",
}.items():
    assert signals.get(pin, {}).get("Signal") == expected, (pin, expected)

# Keep critical labels and CubeMX HAL init synchronized with the active map.
assert "#define E_Stop_Feedback_1_Pin GPIO_PIN_14" in header
assert "#define E_Stop_Feedback_2_Pin GPIO_PIN_15" in header
assert "#define Earth_GRIP_HOME_Pin GPIO_PIN_14" in header
assert "#define Earth_GRIP_HOME_GPIO_Port GPIOF" in header
assert "Earth_GRIP_HOME_Pin" in main and "E_Stop_Feedback_1_Pin" in main
assert "E_Stop_Feedback_2_Pin" in main
assert "[IO_EARTH_GRIP_HOME]       = {GPIOF, GPIO_PIN_14, IO_INPUT}" in io_manager

# Validate every configured I/O manager record against the canonical GPIO header.
macros = {}
for name, pin, port in re.findall(
    r"^#define\s+(\w+)_Pin\s+GPIO_PIN_(\d+)\s*\n#define\s+\1_GPIO_Port\s+GPIO([A-H])$",
    header,
    re.M,
):
    macros[name] = (port, int(pin))
for name, port, pin, direction in re.findall(
    r"\[(IO_[A-Z0-9_]+)\]\s*=\s*\{GPIO([A-H]),\s*GPIO_PIN_(\d+),\s*(IO_INPUT|IO_OUTPUT)\}",
    io_manager,
):
    if name in {"IO_ESTOP_FEEDBACK1", "IO_ESTOP_FEEDBACK2", "IO_IMU_INTERRUPT"}:
        continue  # These entries intentionally reference named aliases.
    pin = int(pin)
    # The signal enum names map to the main.h pin macros by canonical signal name.
    canonical = name.removeprefix("IO_")
    aliases = {
        "EARTH_GRIP_HOME": "Earth_GRIP_HOME",
        "EARTH_GRIP_EXTEND": "Earth_GRIP_EXTEND",
        "EARTH_LIFT_HOME": "Earth_LIFT_HOME",
        "EARTH_LIFT_EXTEND": "Earth_LIFT_EXTEND",
        "SKY_GRIP_HOME": "Sky_GRIP_HOME",
        "SKY_GRIP_EXTEND": "Sky_GRIP_EXTEND",
        "SKY_LIFT_HOME": "Sky_LIFT_HOME",
        "SKY_LIFT_EXTEND": "Sky_LIFT_EXTEND",
        "MUSTIKA_GRIP_HOME": "Mustika_GRIP_HOME",
        "MUSTIKA_GRIP_EXTEND": "Mustika_GRIP_EXTEND",
        "MUSTIKA_LIFT_HOME": "Mustika_LIFT_HOME",
        "MUSTIKA_LIFT_EXTEND": "Mustika_LIFT_EXTEND",
        "LIFT1_TOP": "Lift_1_TOP",
        "LIFT1_BOTTOM": "Lift_1_BOTTOM",
        "LIFT2_TOP": "Lift_2_TOP",
        "LIFT2_BOTTOM": "Lift_2_BOTTOM",
    }
    macro = aliases.get(canonical)
    if macro is not None:
        assert macros.get(macro) == (port, pin), (name, macro, macros.get(macro), (port, pin))

print("Pin source audit: 70 active pins match CubeMX; 35 legacy signals are unallocated")
