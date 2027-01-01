import unittest

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription

from br_slam.slam_launch import generate_launch_description


class SlamLaunchTest(unittest.TestCase):
    def test_uses_installed_slam_toolbox_with_explicit_runtime_gates(self):
        description = generate_launch_description()
        arguments = {
            action.name: action.default_value
            for action in description.entities
            if isinstance(action, DeclareLaunchArgument)
        }
        includes = [
            action for action in description.entities
            if isinstance(action, IncludeLaunchDescription)
        ]
        self.assertEqual(len(includes), 1)
        self.assertEqual(
            set(arguments),
            {"slam_params_file", "use_sim_time", "autostart", "use_lifecycle_manager"},
        )
        context = LaunchContext()
        self.assertEqual(arguments["use_sim_time"][0].perform(context), "false")
        self.assertEqual(arguments["autostart"][0].perform(context), "true")


if __name__ == "__main__":
    unittest.main()
