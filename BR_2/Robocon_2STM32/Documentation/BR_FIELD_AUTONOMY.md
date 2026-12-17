# BR field route and automatic mission entry

## Field basis

This plan follows the official ABU Robocon 2027 Rulebook V1.1. Ground/L0 to
L1 has a 3,500 mm ramp and L1 is 600 mm above Ground. L2 is 300 mm above L1
(900 mm above Ground), and the V1.1 rulebook says there are no stairs between
L1 and L2. BR's team side is Red. See the
[official rulebook, field definitions](https://aburobocon2027.id/wp-content/uploads/2026/10/ABU_Robocon_2027_Rulebook_V1.1.pdf#page=9)
and [field map](https://aburobocon2027.id/wp-content/uploads/2026/10/ABU_Robocon_2027_Rulebook_V1.1.pdf#page=11).

## Startup route

1. Run startup diagnostics and wait for the configured start signal.
2. Navigate from the Red Ground start pose to `ramp_entry`.
3. Drive up the ramp to the Red Transfer Area on L1 using Hoverboards. The
   chain is Nav2 `/cmd_vel` → MiniPC UDP bridge → STM32F767 → UART → Hoverboard
   controllers.
4. Begin the previously agreed four block handovers once arrival at Transfer
   is confirmed by Nav2.

The two TB6600 stepper motors are not the ramp drive. They rotate two gears
engaging two rack bars to raise or lower the robot body. The current firmware
moves both motors together between endpoint switches. L2's 300 mm rise cannot
be stopped accurately using only those top/bottom switches; add calibrated
position feedback or an intermediate switch before depending on a 300 mm lift.

## Configuration and commissioning

`ros2_ws/src/br_navigation/config/waypoints.yaml` selects `team_color: RED` and
leaves map-frame positions empty. This is deliberate: the rulebook diagram
does not define the team's SLAM map origin, robot start pose or waypoint yaw.
Fill in measured `waypoint_ramp_entry` and `waypoint_transfer` coordinates
after mapping/localizing the real field, then validate the entire ramp route at
low speed with the chassis attended. Configure the Nav2 footprint, LiDAR,
controller limits and costmaps for the robot and ramp. The bridge `/br/enable`
gate must be supplied by the commissioned operator/safety path.

The current mission emits an initial ramp-entry navigation action, then a
transfer waypoint action. It is a route/state-machine integration; it does not
by itself confirm a physical start switch, arm the bridge, perform a rack lift,
or execute pneumatic pickup/placement. The autonomous four-batch strategy
still requires those device events and actuators to be connected to the ROS
mission executor and validated on the robot.
