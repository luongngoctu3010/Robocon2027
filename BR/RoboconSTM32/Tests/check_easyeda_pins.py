#!/usr/bin/env python3
"""Check named BR EasyEDA nets against CubeMX and the generated header."""
from pathlib import Path
import re

root = Path(__file__).resolve().parents[1]
header = (root / "Core/Inc/main.h").read_text()
ioc = (root / "Robocon.ioc").read_text()
expected = {
    "Earth_GRIP_HOME": "PF14", "Earth_GRIP_EXTEND": "PF1",
    "Earth_LIFT_HOME": "PF2", "Earth_LIFT_EXTEND": "PF3",
    "Sky_GRIP_HOME": "PF6", "Sky_GRIP_EXTEND": "PF7",
    "Sky_LIFT_HOME": "PG0", "Sky_LIFT_EXTEND": "PG1",
    "Mustika_GRIP_HOME": "PG4", "Mustika_GRIP_EXTEND": "PG5",
    "Mustika_LIFT_HOME": "PG6", "Mustika_LIFT_EXTEND": "PG7",
    "Lift_1_BOTTOM": "PF8", "Lift_1_TOP": "PF9",
    "Lift_2_BOTTOM": "PF10", "Lift_2_TOP": "PF11",
    "Earth_GRIP_Coil_A": "PE0", "Earth_GRIP_Coil_B": "PE1",
    "Earth_LIFT_Coil_A": "PE2", "Earth_LIFT_Coil_B": "PE3",
    "Sky_GRIP_Coil_A": "PE12", "Sky_GRIP_Coil_B": "PE14",
    "Sky_LIFT_Coil_A": "PE15", "Sky_LIFT_Coil_B": "PB1",
    "Mustika_GRIP_Coil_A": "PB11", "Mustika_GRIP_Coil_B": "PB12",
    "Mustika_LIFT_Coil_A": "PD10", "Mustika_LIFT_Coil_B": "PD11",
    "STEP1": "PE4", "DIR1": "PE5", "ENA1": "PE6",
    "STEP2": "PE7", "DIR2": "PE8", "ENA2": "PE9",
    "Hoverboard_Front_TX": "PA9", "Hoverboard_Front_RX": "PA10",
    "Hoverboard_Rear_TX": "PD8", "Hoverboard_Rear_RX": "PD9",
    "BNO08X_INT": "PG10", "BNO08X_RST": "PE13",
    "HC_SR04_TRIG": "PC2", "HC_SR04_ECHO": "PC3", "Buzzer": "PD4",
}
for name, pin in expected.items():
    port, number = pin[1], int(pin[2:])
    assert re.search(rf"^#define {name}_Pin GPIO_PIN_{number}$", header, re.M), name
    assert re.search(rf"^#define {name}_GPIO_Port GPIO{port}$", header, re.M), name
    assert re.search(rf"^Mcu\.Pin\d+={pin}(?:/[^\n]+)?$", ioc, re.M), pin
for pin, signal in {"PB8": "I2C1_SCL", "PB9": "I2C1_SDA"}.items():
    assert f"{pin}.Signal={signal}" in ioc, pin
print(f"EasyEDA BR: {len(expected)} GPIO assignments and I2C pins match")

# The runtime IO manager must use the same GPIOs as the CubeMX header.
io = (root / "Core/Src/io_manager.c").read_text()
io_aliases = {
    **{f"IO_{group.upper()}_{part}": f"{group}_{part.replace('COIL', 'Coil')}"
       for group in ("Earth", "Sky", "Mustika")
       for part in ("GRIP_HOME", "GRIP_EXTEND", "LIFT_HOME", "LIFT_EXTEND",
                    "GRIP_COIL_A", "GRIP_COIL_B", "LIFT_COIL_A", "LIFT_COIL_B")},
    **{f"IO_LIFT{i}_{end}": f"Lift_{i}_{end}"
       for i in (1, 2) for end in ("TOP", "BOTTOM")},
    **{f"IO_STEPPER{i}_{part}": f"{'STEP' if part == 'STEP' else part}{i}"
       for i in (1, 2) for part in ("STEP", "DIR", "ENA")},
    "IO_HCSR04_TRIG": "HC_SR04_TRIG", "IO_HCSR04_ECHO": "HC_SR04_ECHO",
    "IO_BUZZER": "Buzzer",
}
records = {name: f"P{port}{number}" for name, port, number in re.findall(
    r"\[(IO_\w+)\]\s*=\s*\{GPIO([A-H]),\s*GPIO_PIN_(\d+),\s*IO_(?:INPUT|OUTPUT)\}", io)}
for signal, macro in io_aliases.items():
    pin = expected[macro]
    assert records.get(signal) == pin, (signal, records.get(signal), pin)
print(f"EasyEDA BR: {len(io_aliases)} runtime IO records match the header")
