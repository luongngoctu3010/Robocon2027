# BR 2027 field and selected IO profile

## Official field dimensions

Use `ros2_ws/src/br_navigation/config/field_abu_robocon_2027_v1_1.yaml` for
published geometry. It records the official ABU Robocon 2027 Appendix V1.1:
11,000 × 11,000 mm field; L1 6,000 × 6,000 mm at +600 mm; L2 3,000 ×
3,000 mm at +300 mm from L1; Ground-to-L1 ramp 3,500 mm; 1,000 × 1,000 mm
transfer area; 500 × 500 mm building spots; Earth edge 350 mm; Sky edge
200 mm; Mustika about 210 mm diameter; Mustika pillar 500 mm high; Central
Pillar 800 mm high. Field dimensions are not a substitute for local SLAM map
alignment or measured waypoint poses. Official sources: [Rulebook V1.1](https://aburobocon2027.id/wp-content/uploads/2026/10/ABU_Robocon_2027_Rulebook_V1.1.pdf), [Appendix V1.1](https://aburobocon2027.id/download/837/).

For the user-measured 160 mm drive wheels, nominal radius is 80 mm. Calibrate
effective rolling radius under the complete robot load before using encoder
odometry. Wheelbase/track, wheel order, slip and encoder counts per revolution
remain physical measurements, not field dimensions.

Ground/L0-to-L1 route uses the 3.5 m ramp and hoverboard drive; the six auxiliary
wheels are passive rollers. The two TB6600 motors drive the paired rack-and-pinion body lift. L1-to-L2 is 300 mm elevation
and the rulebook says BR can access L2 from any position on L1; there are no
L1-to-L2 stairs. The user-requested nominal 400 mm rack stroke exceeds this
level difference and must be separately calibrated. Top/bottom switches only
prove endpoints, not an intermediate 300 mm stop.

## Selected STM32 logical IO allocation

Logical valves are six total, one double-coil 5/2 valve per cylinder. The
existing project pins are retained as the proposed 12 MOSFET gate inputs:

| Valve ID | Cylinder | Coil A / extend | Coil B / retract | End switch home | End switch extended |
|---:|---|---|---|---|---|
| 1 | Earth grip/close | PE0 | PE1 | PF14 | PF1 |
| 2 | Earth lift | PE2 | PE3 | PF2 | PF3 |
| 3 | Sky grip/close | PE12 | PE14 | PF6 | PF7 |
| 4 | Sky lift | PE15 | PB1 | PG0 | PG1 |
| 5 | Mustika grip/close | PB11 | PB12 | PG4 | PG5 |
| 6 | Mustika lift | PD10 | PD11 | PG6 | PG7 |

The table assigns GPIO logic signals only. STM32 pins do not drive 24 V coils.
The MOSFETs are separate external components and are not installed yet. Later,
use a fused 24 V valve rail and twelve separately protected MOSFET channels
rated for measured coil current, with flyback suppression and a common logic
reference as required by the selected components. Interlock each valve in
firmware so both coils cannot energize together. Keep the pneumatic commission
flag disabled until the external driver, polarity, coil mapping, endpoint levels,
pressure, emergency stop and a supported bench stroke have been verified.

The camera MG995 remains on PB15/TIM12_CH2. A second MG995 for Sky red-face-up orientation is selected on PA0/TIM5_CH1 (AF2). PA0's pressure-switch input is moved to PB0. STM32F767 lists PA0/TIM5_CH1 on AF2 in its [ST datasheet](https://www.st.com/resource/en/datasheet/stm32f767bi.pdf). Calibrate servo endpoints and the red-up angle; the servo has no position feedback.

The two TB6600 channels are STEP/DIR/ENA on PE4/PE5/PE6 and PE7/PE8/PE9;
limits are Lift 1 top/bottom PF8/PF9 and Lift 2 top/bottom PF10/PF11. Mirrored
motor direction is set oppositely in firmware. Confirm driver enable polarity,
step pulse requirements, direction and synchronization with the mechanism
unloaded before coupling the rack to the robot. Keep the mechanism supported;
stepper holding torque is not a safety brake.

The robot has six passive auxiliary wheels; they have no motor or control IO.
The two TB6600-driven rack-and-pinion mechanisms lift the body, with four rack
endpoint switches. Together with twelve cylinder endpoint switches, the design
uses sixteen limit-switch inputs. Ground-to-L1 travel is by driving the red ramp
with the hoverboard; the passive wheels do not perform a powered stair-climb
sequence. BR starts in the Red Ground area to the right of TR. Exact map-frame
coordinates and heading must be surveyed on the field before autonomous
navigation is enabled.

## Actuator protocol

Protocol v1 `ACTUATOR` command now maps `mechanism_id` 1..6 to the table above;
`action=1` means extend/coil A and `action=2` means retract/coil B. Firmware
returns command ACK for accepted start, and later sends `ACT_DONE:VALVE_n_EXTEND`
or `ACT_DONE:VALVE_n_RETRACT` only after the selected end switch is reached.
A timeout, contradictory switches or output error latches the actuator fault.
This direct single-cylinder primitive does not itself implement a pick/drop
sequence; the MiniPC must await each completion before issuing the next valve
command. The compile-time pneumatic commissioning gate remains disabled by
default.
