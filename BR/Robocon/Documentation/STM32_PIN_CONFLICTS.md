# STM32F767ZI pin and hardware conflicts

Status terms: **CONFIRMED** means present in the current `.ioc`/firmware and
supported by the referenced MCU/board mapping; it does not certify the user's
external harness. **PROPOSED** is a candidate that still needs board/harness
verification. **UNASSIGNED** means no defensible function-to-pin mapping exists
yet. **CONFLICT** means the requested and current uses cannot coexist as-is.

## Confirmed current project assignments

| Function | Current assignment | Status / notes |
| --- | --- | --- |
| Ethernet RMII | PA1, PA2, PA7, PB13, PC1, PC4, PC5, PG11, PG13 | CONFIRMED in `.ioc`; preserve Ethernet solder bridges/jumpers on Nucleo. |
| Hoverboard front | USART1 PA9 TX / PA10 RX | CONFIRMED in `.ioc` and firmware. |
| Hoverboard rear | USART3 PD8 TX / PD9 RX | CONFIRMED in `.ioc` and firmware; board bridge state must be checked below. |
| SWD | PA13 SWDIO / PA14 SWCLK | CONFIRMED system debug assignment; keep available. |
| Stepper 1 | PE4 STEP / PE5 DIR / PE6 ENABLE | CONFIRMED current firmware. |
| Stepper 2 | PE7 STEP / PE8 DIR / PE9 ENABLE | CONFIRMED current firmware. |
| Stair limits | PF8/PF9 and PF10/PF11 | CONFIRMED current project as two top/bottom pairs. |
| HC-SR04 | PC2 TRIG / PC3 ECHO | CONFIRMED current project. |
| Camera MG995 | PB15 / TIM12_CH2 | CONFIRMED current project; requested historical mapping differs. |
| BNO08x bus candidate | PB8/PB9 I2C1 SCL/SDA | I2C1 is initialized; actual IMU wiring and driver are UNASSIGNED. |

The current `io_manager.c` also assigns six pairs/12 GPIOs as valve-like
Earth/Sky/Mustika grip/lift/extend coils: PE0/1, PE2/3, PE10/11, PE12/14,
PE15/PB1, PB2/PB10, PB11/12, PD10/11, PG14/15. These are software output
names only; no circuit diagram proves they connect to the requested six 5/2
valves. Do not treat them as confirmed valve wiring.

## Conflicts / unresolved allocation

| Request | Current project | State | Required resolution |
| --- | --- | --- | --- |
| Camera servo PA6/TIM3_CH1 | PA6 is safety feedback; TIM3 is encoder mode on PB4/PB5 | CONFLICT | Keep PB15 for now, or redesign timer/encoder assignment only after wiring review. TIM3_CH1 and TIM3 encoder channels cannot be independently operated as servo PWM and encoder on one TIM3 instance. |
| Second MG995 for Sky | PA0 / TIM5_CH1, 50 Hz PWM; pressure switch moved to PB0 | CONFIGURED in firmware and `.ioc` | Wire Sky orientation servo to PA0, pressure switch to PB0; calibrate red-up angle and servo travel before fitting the block. ST datasheet lists PA0 as TIM5_CH1 (AF2). |
| Six dual-coil valves | Firmware selects 12 logical outputs from the existing 18 names: Earth PE0/1 + PE2/3; Sky PE12/14 + PE15/PB1; Mustika PB11/12 + PD10/11 | PROPOSED | Map those GPIOs to the actual MOSFET channels; confirm A/B polarity and driver input compatibility before enabling. |
| Twelve cylinder limit inputs | Firmware selects 4 endpoints per block type: PF14/PF1 + PF2/PF3; PF6/PF7 + PG0/PG1; PG4/PG5 + PG6/PG7 | PROPOSED | Confirm switch wiring and active level. The six unused legacy inputs/outputs describe a third cylinder per block type. |
| BNO08x | PB8/PB9 I2C1 peripheral exists, but no BNO driver | PROPOSED | Confirm exact BNO08x breakout, voltage, bus address/interface, interrupt/reset wiring, and sensor orientation. |
| Earth GRIP HOME | Moved from PF0 to PF14 in `Robocon.ioc`, `main.h`, `io_manager.c`, and `main.c` | PROPOSED until rewired | NUCLEO-F767ZI UM1974 lists PF14 at ST Morpho CN12 pin 50. Move the switch lead to CN12-50 and confirm the exact board revision. PF0 can now remain available for its default MCO/clock role. |
| USART3 on NUCLEO | PD8/PD9 go to Morpho via SB4/SB7; ST-LINK PA2/PA3 VCP shares them via SB5/SB6 | CONFLICT until checked | For external USART3 use, inspect board silkscreen/revision and set bridges so ST-LINK VCP is disconnected while required Morpho connections remain. ST UM1974 states SB5/SB6 must be OFF when PD8/PD9 are used on Morpho. |
| PE2 header duplication | PE2 is assigned Earth lift coil output in `.ioc` | PROPOSED external hookup | Verify connector pins against the board revision's NUCLEO-F767ZI pinout/schematic before wiring; MCU signal appearing on multiple expansion headers is not a second independent GPIO. |
| Requested motion feedback over Hoverboard UART | Firmware only transmits on USART1/3; four current local timer encoders use separate pins | CONFLICT with stated feedback architecture | Obtain exact Hoverboard firmware telemetry packet and wiring before implementing UART feedback. |

## Candidate GPIOs, not approved allocations

The `.ioc` does not assign PB0, PB7, PC0 or PF15 to this application; PF14 now carries Earth GRIP HOME.
These are **PROPOSED candidates only**, not confirmed board-header connections.
On NUCLEO-F767ZI, PB0 drives LD1 and PB7 drives LD2 unless their solder bridges
are changed; account for LED loading. PF14 is assigned to Earth GRIP HOME at
CN12 pin 50; do not treat it as spare. PF0 is no longer assigned and may be a
candidate only after its MCO/clock configuration is reviewed. Check
connector access and the exact board schematic before using any candidate. None of these GPIOs can directly drive a valve coil.


## 105-line source schedule and project drift

The supplied `STM32F767_105_signal_pin_map_BR.xlsx` contains 105 logical rows (60 INPUT, 42 OUTPUT, 3 BIDIRECTIONAL), but `INPUT_60_RESERVED` has no MCU pin; there are only 104 pin-assigned rows. `Documentation/STM32_PIN_MAP_105.md` and `Hardware/BR_IO_Map.c` now enumerate all rows. The source workbook is provisional and is not a harness drawing.

Comparison with the active project initially found the PF0/MCO conflict and three `.ioc` omissions. Earth GRIP HOME has now moved to PF14 (NUCLEO-F767ZI CN12 pin 50) in the `.ioc` and C sources, so PF0 is no longer assigned as GPIO. Three conflicts remain: PC14, PC15 and PA0 are initialized in C but have no entries in `.ioc`. The physical switch harness must be rewired to PF14.

## Board source

The official STM32 Nucleo-144 User Manual UM1974 documents Ethernet RMII
bridges/jumpers and the PD8/PD9 Morpho/ST-LINK VCP sharing. It also documents
PB0/PB7 user LEDs, the PF0/PH0 MCO clock option, and PF14 at CN12 pin 50. UM1974 documents SB112/SB149 ON as the default ST-LINK MCO route to PF0/PH0. See
[UM1974](https://www.st.com/resource/en/user_manual/dm00244518-stm32-nucleo144-boards-mb1137-stmicroelectronics.pdf)
and the [STM32F767 datasheet](https://www.st.com/resource/en/datasheet/stm32f767zi.pdf).
The physical board revision, fitted bridge state, and external driver schematic
remain unverified.
