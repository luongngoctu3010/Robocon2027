# br_navigation

Nav2 global planning is configured with `nav2_smac_planner::SmacPlanner2D`
(cost-aware 2D A*); unknown cells are forbidden. The Nav2 launch and
`python3 Robocon.py` both check the selected plugin and commissioning gates.

This package wraps Nav2's `navigation_launch.py` and bridges typed
`br_task_manager/MissionAction` navigation actions to Nav2 `NavigateToPose`
goals. On successful arrival it publishes the matching typed `MissionEvent`;
missing poses, unavailable Nav2, rejected goals, and failed goals publish
`NAVIGATION_FAILED`, which moves a navigation-phase mission into ERROR.
`stop_*` mission actions cancel the active Nav2 goal. If a stop arrives while
Nav2 is still deciding whether to accept a goal, the adapter cancels that goal
when its late acceptance response arrives and ignores its result.

The startup route sends BR from its measured ground start pose to the Red
Ground-to-L1 ramp entry, then to the Red Transfer Area waypoint at the ramp
exit. `team_color` is set to `RED`; ramp-entry and transfer poses remain empty
until measured in the field's `map` frame. Supply actual measured positions in
`waypoints_file` and a commissioned `nav2_params_file` using SmacPlanner2D A* and containing
measured robot footprint, scan topics, speed/acceleration limits, and
costmap/controller settings. The checked-in A* profile keeps unknown space
blocked and has a launch guard requiring footprint, localization/TF, LiDAR,
velocity bridge and E-stop confirmation before Nav2 can start. The Nav2 parameter file is intentionally required; no delivery-robot
footprint, field pose, or obstacle geometry is copied into BR configuration.

```sh
ros2 launch br_navigation navigation.launch.py \
  nav2_params_file:=/path/to/commissioned_nav2.yaml \
  waypoints_file:=/path/to/measured_br_waypoints.yaml
```

Requires a valid map/localization transform, `/br/lidar/scan`, Nav2-compatible
`/cmd_vel`, and an enabled `/br/enable` gate on the UDP bridge. Do not enable
navigation in robot bringup until those inputs and the physical safety chain
have been commissioned.


The mission also requests waypoint actions for the L1 Earth staging area and L2 Earth staging area. Their parameter defaults are empty; supply surveyed map-frame coordinates in a commissioned waypoints file. The Ground-to-L1 path uses the ramp: Nav2 emits `/cmd_vel`, the BR UDP bridge sends bounded motion commands to STM32F767, and STM32 transmits to the Hoverboard controllers. The two TB6600 rack-and-pinion motors lift the body and are not the ramp drive. This ramp route remains uncommissioned until its field map, localization, transfer pose, costmap and constrained speed are measured and checked.
