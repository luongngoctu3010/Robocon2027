# STM32F767ZI BR pin map (active project)

This file documents the current firmware configuration in `Robocon.ioc`,
`Core/Src/main.c`, `Core/Src/stm32f7xx_hal_msp.c`, and
`Core/Src/io_manager.c`. It describes software assignments only; it does not
confirm the physical harness, switch polarity, MOSFET board, or Nucleo solder
bridges.

## Pneumatic outputs and cylinder limits

The six 5/2 double-coil valves are ordered as requested. Coil A retracts the
cylinder; coil B releases/extends it. Firmware drives one coil at a time and
turns it off when the matching end switch is reached.

| Order | Cylinder | Coil A: retract | Coil B: release/extend | Retracted switch | Released/extended switch |
|---:|---|---|---|---|---|
| 1 | Earth grip | PE0 | PE1 | PF14 | PF1 |
| 2 | Earth lift | PE2 | PE3 | PF2 | PF3 |
| 3 | Sky grip | PE12 | PE14 | PF6 | PF7 |
| 4 | Sky lift | PE15 | PB1 | PG0 | PG1 |
| 5 | Mustika grip | PB11 | PB12 | PG4 | PG5 |
| 6 | Mustika lift | PD10 | PD11 | PG6 | PG7 |

## Object-in-gripper confirmation switches

Three normally-open switches connect the input pin to GND while a block is held.
The MCU uses internal pull-ups, so `LOW` means present and an open/broken wire
means absent. They are separate from the 12 cylinder stroke switches.

| Piece in gripper | GPIO | Presence bit |
|---|---|---:|
| Earth | PA8 | 0x01 |
| Sky | PA11 | 0x02 |
| Mustika | PA12 | 0x04 |

Keep these logic signals at 3.3 V and use a suitable switch harness; do not
apply valve supply voltage to MCU inputs.

## TB6600 body-lift outputs and limits

| Mechanism | STEP | DIR | ENA | Lower limit | Upper limit |
|---|---|---|---|---|---|
| Motor 1, front | PE4 | PE5 | PE6 | PF8 | PF9 |
| Motor 2, rear | PE7 | PE8 | PE9 | PF10 | PF11 |

The configured ENA idle level is high so the drivers remain disabled during
GPIO initialization. Verify the TB6600 enable polarity against the actual
modules before operation.

## Motion, sensors, safety, and communications

| Function | Pin assignment |
|---|---|
| Hoverboard front UART | USART1: PA9 TX, PA10 RX |
| Hoverboard rear UART | USART3: PD8 TX, PD9 RX |
| Ethernet RMII | PA1, PA2, PA7, PB13, PC1, PC4, PC5, PG11, PG13 |
| Wheel encoder timers | TIM2: PA15/PB3; TIM3: PB4/PB5; TIM4: PD12/PD13; TIM8: PC6/PC7 |
| Camera MG995 | TIM12 CH2: PB15 |
| Sky MG995 | TIM5 CH1: PA0 |
| BNO08x I2C and interrupt | I2C1: PB8 SCL, PB9 SDA; PG10 interrupt |
| HC-SR04 | PC2 trigger, PC3 echo |
| E-stop feedback | PC14 and PC15 |
| Safety feedback | PA6 |
| Hoverboard fault feedback | PD14 front, PD15 rear |
| Status/fault indicators and buzzer | PA4 status LED, PA5 fault LED, PD4 buzzer |
| SWD debug/programming | PA13 SWDIO, PA14 SWCLK |

## Pins left unassigned

The following stale/unused signals were removed from the active CubeMX pin list
and are not initialized by `MX_GPIO_Init()`: PA3, PB0,
PB2, PB6, PB10, PB14, PC8–PC13, PD0–PD3, PD5–PD7, PE10, PE11, PE13, PF4, PF5, PF12,
PF13, PG2, PG3, PG8, PG9, PG12, PG14, and PG15. They remain at their MCU reset
configuration unless another startup component changes them.

The original 105-row workbook allocation is an inventory of older proposed
signals, not the active pin map above. Use this document and `Robocon.ioc` for
the current project allocation. Telemetry keeps its 49-byte size: cylinder
limits occupy bits 0–11 of the 16-bit limit field and Earth/Sky/Mustika presence
occupies bits 12–14 when the presence-valid flag is set.
