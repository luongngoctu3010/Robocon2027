# STM32F767ZI BR signal pin map

This is an inventory of project-assigned signals from `Robocon.ioc`,
`Core/Inc/main.h`, `Core/Src/io_manager.c`, and timer/UART MSP code. It is not a
claim that a specific external wire has been continuity-tested. Status meaning
and unresolved conflicts are detailed in `STM32_PIN_CONFLICTS.md`.

## Communication and timing

| Signal | MCU pin(s) | Current use | Status |
| --- | --- | --- | --- |
| Ethernet RMII | PA1, PA2, PA7, PB13, PC1, PC4, PC5, PG11, PG13 | 10/100 Ethernet PHY | CONFIRMED in project |
| USART1 | PA9 TX, PA10 RX | Front Hoverboard | CONFIRMED in project |
| USART3 | PD8 TX, PD9 RX | Rear Hoverboard | CONFIRMED in project; Nucleo bridge check required |
| USART2 | PD5 TX, PD6 RX | Existing secondary/radio serial | CONFIRMED in project; exact peer use needs verification |
| SWD | PA13, PA14 | Debug/program | CONFIRMED; reserve |
| I2C1 | PB8 SCL, PB9 SDA | Peripheral bus initialized; no BNO08x reader | PROPOSED for BNO08x until wiring verified |
| Camera servo | PB15 / TIM12_CH2 | Existing MG995 pan | CONFIRMED in project |
| Sky face servo | PA0 / TIM5_CH1 | MG995 that turns Sky red face upward; pressure switch moved to PB0 | CONFIGURED; verify header/wiring |
| Camera servo (requested historical) | PA6 / TIM3_CH1 | Conflicts with PA6 safety input and TIM3 encoder | CONFLICT |
| Wheel encoder timers | PA15/PB3 (TIM2), PB4/PB5 (TIM3), PD12/PD13 (TIM4), PC6/PC7 (TIM8) | Four local quadrature counters | CONFIRMED in project; not Hoverboard UART feedback |

## Motion, pneumatics, and end switches

| Group | MCU pin(s) | Current project signal names | Status |
| --- | --- | --- | --- |
| Stepper 1 driver | PE4 STEP, PE5 DIR, PE6 EN | TB6600 1 | CONFIRMED |
| Stepper 2 driver | PE7 STEP, PE8 DIR, PE9 EN | TB6600 2 | CONFIRMED |
| Earth coil outputs | PE0/PE1 grip A/B; PE2/PE3 lift A/B | Two valves / 4 outputs | PROPOSED physical valve mapping |
| Sky coil outputs | PE12/PE14 grip A/B; PE15/PB1 lift A/B | Two valves / 4 outputs | PROPOSED physical valve mapping |
| Mustika coil outputs | PB11/PB12 grip A/B; PD10/PD11 lift A/B | Two valves / 4 outputs | PROPOSED physical valve mapping |
| Stepper lift limits | PF8/PF9 and PF10/PF11 | Lift 1 top/bottom; Lift 2 top/bottom | CONFIRMED |
| Earth cylinder end switches | PF14/PF1 grip; PF2/PF3 lift | 4 used inputs | PROPOSED physical use; PF14 is CN12 pin 50 |
| Sky cylinder end switches | PF6/PF7 grip; PG0/PG1 lift | 4 used inputs | PROPOSED physical use |
| Mustika cylinder end switches | PG4/PG5 grip; PG6/PG7 lift | 4 used inputs | PROPOSED physical use |
| Sky flip switches | PF12/PF13 | Two inputs | PROPOSED physical use |
| Sky flip motor direction | PD0/PD1 | IN1/IN2 outputs | PROPOSED physical use |

The supplied source workbook still catalogs 18 legacy cylinder endpoint inputs and 18 legacy coil outputs. The current target uses six cylinders (12 endpoints) and six double-coil valves (12 outputs): grip and lift for each block type. The remaining six endpoint inputs and six coil outputs are not assigned in the new target. Earth GRIP HOME moved from PF0 to PF14 to avoid the default ST-LINK MCO route; wire it to NUCLEO CN12 pin 50 and verify the installed board bridges.

## Other inputs and outputs

| Function | MCU pin(s) | Current signal |
| --- | --- | --- |
| HC-SR04 | PC2 TRIG, PC3 ECHO | Distance sensor |
| Pressure switch | PB0 | Input; moved from PA0 to free TIM5_CH1 for Sky MG995 |
| Safety feedback | PA6 | Input; conflicts with requested PA6 servo |
| Earth/Sky/Mustika object sensors | PA8, PA11, PA12 | Inputs |
| Object sensor 4 | PB6 | Input |
| Start/E-stop feedback | PC13, PC14, PC15 | Inputs |
| Lift encoders | PC8/PC9, PC10/PC11, PC12/PD7 | Inputs; not timer-encoder mode in current code |
| IMU interrupt candidate | PG10 | Input; IMU itself not initialized |
| Hoverboard fault inputs | PD14, PD15 | Inputs |
| Safety enable | PG12 | Output |
| Status/fault LEDs | PA4, PA5 | Outputs |
| Lift brake release | PD2, PD3 | Outputs |
| Buzzer | PD4 | Output |

## Unassigned/proposed pins

PB0, PB7, PC0 and PF15 are not assigned by this application's `.ioc`; PF14 now carries Earth GRIP HOME.
They are candidates only. PB0/PB7 connect to Nucleo user LEDs under the default
board bridges. Physical header access, external circuit loading, and solder
bridge state must be verified. No extra output is selected for a valve until
the actual valve driver channel map is provided.

## 105-line allocation register

The source workbook has 105 rows: 60 INPUT, 42 OUTPUT, 3 BIDIRECTIONAL. Row 60 (`INPUT_60_RESERVED`) has no MCU pin, so only 104 rows have a proposed pin. This register reflects the project allocation and compares it with the active CubeMX `.ioc`; Earth GRIP HOME is intentionally moved from source PF0 to PF14 (CN12-50) to avoid the board MCO route; `CONFIRMED` means configured in the project only, never verified on the harness.

| # | Dir | Subsystem | Signal | Source pin | `.ioc` signal | Status |
|---:|---|---|---|---|---|---|
| 1 | INPUT | Pneumatic | Earth GRIP HOME | PF14 (source workbook PF0) | GPIO_Input | **PROPOSED** |
| 2 | INPUT | Pneumatic | Earth GRIP EXTEND | PF1 | GPIO_Input | **PROPOSED** |
| 3 | INPUT | Pneumatic | Earth LIFT HOME | PF2 | GPIO_Input | **PROPOSED** |
| 4 | INPUT | Pneumatic | Earth LIFT EXTEND | PF3 | GPIO_Input | **PROPOSED** |
| 5 | INPUT | Pneumatic | Earth EXTEND HOME | PF4 | GPIO_Input | **PROPOSED** |
| 6 | INPUT | Pneumatic | Earth EXTEND EXTEND | PF5 | GPIO_Input | **PROPOSED** |
| 7 | INPUT | Pneumatic | Sky GRIP HOME | PF6 | GPIO_Input | **PROPOSED** |
| 8 | INPUT | Pneumatic | Sky GRIP EXTEND | PF7 | GPIO_Input | **PROPOSED** |
| 9 | INPUT | Pneumatic | Sky LIFT HOME | PG0 | GPIO_Input | **PROPOSED** |
| 10 | INPUT | Pneumatic | Sky LIFT EXTEND | PG1 | GPIO_Input | **PROPOSED** |
| 11 | INPUT | Pneumatic | Sky EXTEND HOME | PG2 | GPIO_Input | **PROPOSED** |
| 12 | INPUT | Pneumatic | Sky EXTEND EXTEND | PG3 | GPIO_Input | **PROPOSED** |
| 13 | INPUT | Pneumatic | Mustika GRIP HOME | PG4 | GPIO_Input | **PROPOSED** |
| 14 | INPUT | Pneumatic | Mustika GRIP EXTEND | PG5 | GPIO_Input | **PROPOSED** |
| 15 | INPUT | Pneumatic | Mustika LIFT HOME | PG6 | GPIO_Input | **PROPOSED** |
| 16 | INPUT | Pneumatic | Mustika LIFT EXTEND | PG7 | GPIO_Input | **PROPOSED** |
| 17 | INPUT | Pneumatic | Mustika EXTEND HOME | PG8 | GPIO_Input | **PROPOSED** |
| 18 | INPUT | Pneumatic | Mustika EXTEND EXTEND | PG9 | GPIO_Input | **PROPOSED** |
| 19 | INPUT | Lift/Sky Flip | Lift 1 TOP | PF8 | GPIO_Input | **CONFIRMED** |
| 20 | INPUT | Lift/Sky Flip | Lift 1 BOTTOM | PF9 | GPIO_Input | **CONFIRMED** |
| 21 | INPUT | Lift/Sky Flip | Lift 2 TOP | PF10 | GPIO_Input | **CONFIRMED** |
| 22 | INPUT | Lift/Sky Flip | Lift 2 BOTTOM | PF11 | GPIO_Input | **CONFIRMED** |
| 23 | INPUT | Lift/Sky Flip | Sky Flip Limit A | PF12 | GPIO_Input | **CONFIRMED** |
| 24 | INPUT | Lift/Sky Flip | Sky Flip Limit B | PF13 | GPIO_Input | **CONFIRMED** |
| 25 | INPUT | Wheel Encoder | Front Left Encoder A | PA15 | S_TIM2_CH1_ETR | **CONFIRMED** |
| 26 | INPUT | Wheel Encoder | Front Left Encoder B | PB3 | S_TIM2_CH2 | **CONFIRMED** |
| 27 | INPUT | Wheel Encoder | Front Right Encoder A | PB4 | S_TIM3_CH1 | **CONFIRMED** |
| 28 | INPUT | Wheel Encoder | Front Right Encoder B | PB5 | S_TIM3_CH2 | **CONFIRMED** |
| 29 | INPUT | Wheel Encoder | Rear Left Encoder A | PD12 | S_TIM4_CH1 | **CONFIRMED** |
| 30 | INPUT | Wheel Encoder | Rear Left Encoder B | PD13 | S_TIM4_CH2 | **CONFIRMED** |
| 31 | INPUT | Wheel Encoder | Rear Right Encoder A | PC6 | S_TIM8_CH1 | **CONFIRMED** |
| 32 | INPUT | Wheel Encoder | Rear Right Encoder B | PC7 | S_TIM8_CH2 | **CONFIRMED** |
| 33 | INPUT | Lift/Sky Encoder | Lift 1 Encoder A | PC8 | GPIO_Input | **CONFIRMED** |
| 34 | INPUT | Lift/Sky Encoder | Lift 1 Encoder B | PC9 | GPIO_Input | **CONFIRMED** |
| 35 | INPUT | Lift/Sky Encoder | Lift 2 Encoder A | PC10 | GPIO_Input | **CONFIRMED** |
| 36 | INPUT | Lift/Sky Encoder | Lift 2 Encoder B | PC11 | GPIO_Input | **CONFIRMED** |
| 37 | INPUT | Lift/Sky Encoder | Sky Flip Encoder A | PC12 | GPIO_Input | **CONFIRMED** |
| 38 | INPUT | Lift/Sky Encoder | Sky Flip Encoder B | PD7 | GPIO_Input | **CONFIRMED** |
| 39 | INPUT | Sensors/Safety | HC-SR04 ECHO | PC3 | GPIO_Input | **CONFIRMED** |
| 40 | INPUT | Sensors/Safety | Start Switch | PC13 | GPIO_Input | **CONFIRMED** |
| 41 | INPUT | Sensors/Safety | E-Stop Feedback 1 | PC14 | missing | **CONFLICT** |
| 42 | INPUT | Sensors/Safety | E-Stop Feedback 2 | PC15 | missing | **CONFLICT** |
| 43 | INPUT | Sensors/Safety | Safety Feedback | PA6 | GPIO_Input | **CONFIRMED** |
| 44 | INPUT | Sensors/Safety | Pressure Switch | PA0 | missing | **CONFLICT** |
| 45 | INPUT | Sensors/Safety | Analog Pressure Sensor | PA3 | ADCx_IN3 | **CONFIRMED** |
| 46 | INPUT | Sensors/Safety | Earth Object Sensor | PA8 | GPIO_Input | **CONFIRMED** |
| 47 | INPUT | Sensors/Safety | Sky Object Sensor | PA11 | GPIO_Input | **CONFIRMED** |
| 48 | INPUT | Sensors/Safety | Mustika Object Sensor | PA12 | GPIO_Input | **CONFIRMED** |
| 49 | INPUT | Sensors/Safety | Object Sensor 4 | PB6 | GPIO_Input | **CONFIRMED** |
| 50 | INPUT | Sensors/Safety | IMU Interrupt | PG10 | GPIO_Input | **CONFIRMED** |
| 51 | INPUT | Communication | Hoverboard Front RX | PA10 | USART1_RX | **CONFIRMED** |
| 52 | INPUT | Communication | Hoverboard Rear RX | PD9 | USART3_RX | **CONFIRMED** |
| 53 | INPUT | Communication | Radio RX | PD6 | USART2_RX | **CONFIRMED** |
| 54 | INPUT | Ethernet | RMII REF_CLK | PA1 | ETH_REF_CLK | **CONFIRMED** |
| 55 | INPUT | Ethernet | RMII CRS_DV | PA7 | ETH_CRS_DV | **CONFIRMED** |
| 56 | INPUT | Ethernet | RMII RXD0 | PC4 | ETH_RXD0 | **CONFIRMED** |
| 57 | INPUT | Ethernet | RMII RXD1 | PC5 | ETH_RXD1 | **CONFIRMED** |
| 58 | INPUT | Motor/Safety | Hoverboard Front Fault | PD14 | GPIO_Input | **CONFIRMED** |
| 59 | INPUT | Motor/Safety | Hoverboard Rear Fault | PD15 | GPIO_Input | **CONFIRMED** |
| 60 | INPUT | Dự phòng cần xác nhận | INPUT_60_RESERVED | CHƯA GÁN | — | **UNASSIGNED** |
| 61 | OUTPUT | Pneumatic | Earth GRIP Valve Coil A | PE0 | GPIO_Output | **PROPOSED** |
| 62 | OUTPUT | Pneumatic | Earth GRIP Valve Coil B | PE1 | GPIO_Output | **PROPOSED** |
| 63 | OUTPUT | Pneumatic | Earth LIFT Valve Coil A | PE2 | GPIO_Output | **PROPOSED** |
| 64 | OUTPUT | Pneumatic | Earth LIFT Valve Coil B | PE3 | GPIO_Output | **PROPOSED** |
| 65 | OUTPUT | Pneumatic | Earth EXTEND Valve Coil A | PE10 | GPIO_Output | **PROPOSED** |
| 66 | OUTPUT | Pneumatic | Earth EXTEND Valve Coil B | PE11 | GPIO_Output | **PROPOSED** |
| 67 | OUTPUT | Pneumatic | Sky GRIP Valve Coil A | PE12 | GPIO_Output | **PROPOSED** |
| 68 | OUTPUT | Pneumatic | Sky GRIP Valve Coil B | PE14 | GPIO_Output | **PROPOSED** |
| 69 | OUTPUT | Pneumatic | Sky LIFT Valve Coil A | PE15 | GPIO_Output | **PROPOSED** |
| 70 | OUTPUT | Pneumatic | Sky LIFT Valve Coil B | PB1 | GPIO_Output | **PROPOSED** |
| 71 | OUTPUT | Pneumatic | Sky EXTEND Valve Coil A | PB2 | GPIO_Output | **PROPOSED** |
| 72 | OUTPUT | Pneumatic | Sky EXTEND Valve Coil B | PB10 | GPIO_Output | **PROPOSED** |
| 73 | OUTPUT | Pneumatic | Mustika GRIP Valve Coil A | PB11 | GPIO_Output | **PROPOSED** |
| 74 | OUTPUT | Pneumatic | Mustika GRIP Valve Coil B | PB12 | GPIO_Output | **PROPOSED** |
| 75 | OUTPUT | Pneumatic | Mustika LIFT Valve Coil A | PD10 | GPIO_Output | **PROPOSED** |
| 76 | OUTPUT | Pneumatic | Mustika LIFT Valve Coil B | PD11 | GPIO_Output | **PROPOSED** |
| 77 | OUTPUT | Pneumatic | Mustika EXTEND Valve Coil A | PG14 | GPIO_Output | **PROPOSED** |
| 78 | OUTPUT | Pneumatic | Mustika EXTEND Valve Coil B | PG15 | GPIO_Output | **PROPOSED** |
| 79 | OUTPUT | Lift/TB6600 | Stepper 1 STEP | PE4 | GPIO_Output | **CONFIRMED** |
| 80 | OUTPUT | Lift/TB6600 | Stepper 1 DIR | PE5 | GPIO_Output | **CONFIRMED** |
| 81 | OUTPUT | Lift/TB6600 | Stepper 1 ENA | PE6 | GPIO_Output | **CONFIRMED** |
| 82 | OUTPUT | Lift/TB6600 | Stepper 2 STEP | PE7 | GPIO_Output | **CONFIRMED** |
| 83 | OUTPUT | Lift/TB6600 | Stepper 2 DIR | PE8 | GPIO_Output | **CONFIRMED** |
| 84 | OUTPUT | Lift/TB6600 | Stepper 2 ENA | PE9 | GPIO_Output | **CONFIRMED** |
| 85 | OUTPUT | Sky Flip | Sky Flip PWM | PE13 | S_TIM1_CH3 | **CONFIRMED** |
| 86 | OUTPUT | Sky Flip | Sky Flip IN1 | PD0 | GPIO_Output | **CONFIRMED** |
| 87 | OUTPUT | Sky Flip | Sky Flip IN2 | PD1 | GPIO_Output | **CONFIRMED** |
| 88 | OUTPUT | Camera | MG995 PWM | PB15 | S_TIM12_CH2 | **CONFIRMED** |
| 89 | OUTPUT | Ultrasonic | HC-SR04 TRIG | PC2 | GPIO_Output | **CONFIRMED** |
| 90 | OUTPUT | Safety | Safety Enable | PG12 | GPIO_Output | **PROPOSED** |
| 91 | OUTPUT | Communication | Hoverboard Front TX | PA9 | USART1_TX | **CONFIRMED** |
| 92 | OUTPUT | Communication | Hoverboard Rear TX | PD8 | USART3_TX | **CONFIRMED** |
| 93 | OUTPUT | Communication | Radio TX | PD5 | USART2_TX | **CONFIRMED** |
| 94 | OUTPUT | Ethernet | RMII MDC | PC1 | ETH_MDC | **CONFIRMED** |
| 95 | OUTPUT | Ethernet | RMII TX_EN | PG11 | ETH_TX_EN | **CONFIRMED** |
| 96 | OUTPUT | Ethernet | RMII TXD0 | PG13 | ETH_TXD0 | **CONFIRMED** |
| 97 | OUTPUT | Ethernet | RMII TXD1 | PB13 | ETH_TXD1 | **CONFIRMED** |
| 98 | OUTPUT | Status/Brake | Status LED 1 | PA4 | GPIO_Output | **CONFIRMED** |
| 99 | OUTPUT | Status/Brake | Fault LED | PA5 | GPIO_Output | **CONFIRMED** |
| 100 | OUTPUT | Status/Brake | Lift Brake Release 1 | PD2 | GPIO_Output | **CONFIRMED** |
| 101 | OUTPUT | Status/Brake | Lift Brake Release 2 | PD3 | GPIO_Output | **CONFIRMED** |
| 102 | OUTPUT | Status/Brake | Buzzer | PD4 | GPIO_Output | **CONFIRMED** |
| 103 | BIDIRECTIONAL | Ethernet | RMII MDIO | PA2 | ETH_MDIO | **CONFIRMED** |
| 104 | BIDIRECTIONAL | IMU | IMU SDA | PB9 | I2C1_SDA | **CONFIRMED** |
| 105 | BIDIRECTIONAL | IMU | IMU SCL | PB8 | I2C1_SCL | **CONFIRMED** |
