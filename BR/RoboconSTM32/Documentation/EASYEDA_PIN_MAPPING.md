# EasyEDA pin mapping

Source pairs in [hardware/easyeda](../../../hardware/easyeda/):

- BR: `SCH_ROBOCON_2027_BR_MAINBOARD_2026-12-31.json` and `PCB_PCB_ROBOCON_2027_BR_MAINBOARD_2026-12-31.json`
- TR: `SCH_ROBOCON_2027_MAINBOARD_2026-12-22.json` and `PCB_PCB_ROBOCON_2027_MAINBOARD_2026-12-22.json`

## BR named nets

The following MCU assignments come from matching Nucleo schematic pin labels
with PCB pad nets. Existing assignments are retained where they match.

| PCB net | STM32 pin |
|---|---|
| EGMin / EGMax | PF14 / PF1 |
| ELMin / ELMax | PF2 / PF3 |
| SGMin / SGMax | PF6 / PF7 |
| SLMin / SLMax | PG0 / PG1 |
| MGMin / MGMax | PG4 / PG5 |
| MLMin / MLMax | PG6 / PG7 |
| DLim1 / ULim1 | PF8 / PF9 |
| DLim2 / ULim2 | PF10 / PF11 |
| EGRIPA / EGRIPB | PE0 / PE1 |
| ELIFTA / ELIFTB | PE2 / PE3 |
| SGRIPA / SGRIPB | PE12 / PE14 |
| SLIFTA / SLIFTB | PE15 / PB1 |
| MGRIPA / MGRIPB | PB11 / PB12 |
| MLIFTA / MLIFTB | PD10 / PD11 |
| PUL1 / DIR1 / ENA1 | PE4 / PE5 / PE6 |
| PUL2 / DIR2 / ENA2 | PE7 / PE8 / PE9 |
| HV1TX / HV1RX | PA9 / PA10 |
| HV2TX / HV2RX | PD8 / PD9 |
| IMU_SCL / IMU_SDA / IMU_INT / IMU_RST | PB8 / PB9 / PG10 / PE13 |
| TRIG / ECHO / BUZZER | PC2 / PC3 / PD4 |

**MLIFTA correction:** The original EasyEDA Nucleo library labeled pad 38 PG10
incorrectly. The repository copy now labels it PD10. The surrounding pad sequence matches CN12 odd pins 69, 67, 65,
63, 61 (PG4, PG7, PD10, GND, PG14). ST UM1974 Rev 11 Table 21 identifies
CN12-65 as PD10 and CN11-66 as PG10. IMU_INT remains PG10.
The existing firmware assignment PD10 for MLIFTA is therefore retained.
The original files in Downloads remain unchanged.

Reference: [ST UM1974, Table 21](https://www.st.com/resource/en/user_manual/dm00244518-stm32-nucleo144-boards-mb1137-stmicroelectronics.pdf#page=72).

ECHO reaches PC3 through the PCB resistor divider.
The PCB named nets do not establish the existing wheel encoder, servo,
object sensor, E-stop or other auxiliary GPIO assignments. Those settings remain
in the bench configuration pending a wiring check. An unnamed `U1_n` pad is
not evidence of a connection. The bench entry point remains unchanged.

## TR

| Function | Mega pins |
|---|---|
| M1 encoder A/B | D2 / D4 |
| M2 encoder A/B | D3 / D13 |
| M3 encoder A/B | D18 / D31 |
| M4 encoder A/B | D19 / D33 |
| Valve 1 A/B | D34 / D35 |
| Valve 2 A/B | D36 / D37 |
| Valve 3 A/B | D38 / D39 |
| ESP-TX / ESP-RX | D17 (RX2) / D16 (TX2) |

Motor PWM and enable pins remain D5–D12 and D22–D29 respectively.
ESP32 GPIO17 is TX and GPIO16 is RX. Mega receives on Serial2.
Valve pairing assumes consecutive VALVE1–VALVE6 nets correspond to
A/B pairs in order. Confirm valve coil polarity and signal voltage levels
on the assembled board before connecting loads.
