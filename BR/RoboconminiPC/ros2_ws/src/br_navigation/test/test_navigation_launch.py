import unittest

from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch_ros.actions import Node

from br_navigation.nav_launch import generate_launch_description


class NavigationLaunchTest(unittest.TestCase):
    def test_nav2_requires_field_params_and_starts_waypoint_adapter(self):
        description = generate_launch_description()
        args = {action.name: action for action in description.entities
                if isinstance(action, DeclareLaunchArgument)}
        includes = [action for action in description.entities
                    if isinstance(action, IncludeLaunchDescription)]
        nodes = [action for action in description.entities if isinstance(action, Node)]
        self.assertIn("nav2_params_file", args)
        self.assertIsNone(args["nav2_params_file"].default_value)
        self.assertIn("waypoints_file", args)
        self.assertEqual(len(includes), 1)
        self.assertEqual(len(nodes), 1)
        self.assertEqual(nodes[0]._Node__package, "br_navigation")
        self.assertEqual(nodes[0]._Node__node_executable, "waypoint_navigator")


if __name__ == "__main__":
    unittest.main()
