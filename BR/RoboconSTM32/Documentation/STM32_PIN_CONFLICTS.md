# STM32F767ZI pin allocation notes

The current allocation is listed in [STM32_PIN_MAP_105.md](STM32_PIN_MAP_105.md)
and `Robocon.ioc`. GPIOs marked unused there have been removed from the CubeMX
pin list and are not initialized by `MX_GPIO_Init()`.

## Active allocations

- Six pneumatic valves use 12 outputs in this order: Earth grip, Earth lift,
  Sky grip, Sky lift, Mustika grip, Mustika lift. For each 5/2 valve, coil A
  retracts and coil B releases/extends.
- Twelve cylinder end switches are paired in the same cylinder order. Each
  pair reports fully retracted then fully released/extended.
- Three separate NO-to-GND gripper-presence switches use PA8 (Earth), PA11
  (Sky) and PA12 (Mustika), with internal pull-ups. LOW means a piece is held;
  an open wire is treated as absent.
- Two TB6600s drive the body rack lift: motor 1 is at the front, motor 2 at the
  rear. Limit order is lower motor 1 PF8, upper motor 1 PF9, lower motor 2
  PF10, upper motor 2 PF11.
- PA0/TIM5_CH1 drives the Sky MG995. PB15/TIM12_CH2 drives the camera MG995.
- BNO08x is assigned I2C1 PB8/PB9 plus interrupt PG10. HC-SR04 is PC2/PC3.
- Ethernet RMII, USART1/USART3 hoverboard links, four wheel encoder timers,
  E-stop/safety/fault inputs, PA4/PA5 indicators, and PD4 buzzer remain active.

## Electrical and board checks still needed

The pin map is a software allocation, not a harness continuity report. Before
energizing the mechanism, check the MOSFET channel order and polarity, the
limit-switch contact type and active level, the three object-switch contacts,
and the TB6600 ENA polarity. Verify PA8/PA11/PA12 are available on the exact
board revision and connector before wiring; the presence inputs require dry
contacts to GND, never a 5 V signal. The
firmware currently keeps `PNEUMATIC_IO_COMMISSIONED=0`, so pneumatic commands
remain rejected until those electrical assumptions are verified.

PC14 and PC15 are assigned as E-stop feedback inputs. They are also the MCU's
LSE oscillator pins, so confirm the board and any fitted 32.768 kHz crystal do
not load these signals. PA13/PA14 remain reserved for SWD programming.

On the NUCLEO-F767ZI, verify solder bridges before using PD8/PD9 USART3 with an
external hoverboard; the board's ST-LINK VCP routing may share these pins.
Check the exact board revision and wiring diagram before changing bridges.
