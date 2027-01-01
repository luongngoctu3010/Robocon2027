# ROS 2 development launch

This launch file is not used by the bench test entry point. The previous task
manager / competition mission package has been removed from this checkout.
For motor and sensor checks, use the repository-root `python3 Robocon.py` and
the STM32 bench firmware. The default entry point does not start ROS 2.

This package retains camera, vision, LiDAR, localization, SLAM, navigation,
and robot-description launch options for future isolated development. These
components do not form or execute a Robocon competition strategy here.
