import unittest

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch_ros.actions import Node

from br_bringup.bringup_launch import generate_launch_description


class BringupLaunchTest(unittest.TestCase):
    def test_contains_all_current_br_nodes_and_hardware_gates(self):
        description = generate_launch_description()
        args = {item.name: item.default_value for item in description.entities
                if isinstance(item, DeclareLaunchArgument)}
        nodes = [item for item in description.entities if isinstance(item, Node)]
        includes = [item for item in description.entities
                    if isinstance(item, IncludeLaunchDescription)]
        self.assertEqual({node._Node__node_executable for node in nodes},
                         {"udp_bridge", "task_manager", "camera", "vision", "lidar_monitor"})
        context = LaunchContext()
        self.assertEqual(args["enable_udp_bridge"][0].perform(context), "true")
        self.assertEqual(args["enable_camera"][0].perform(context), "false")
        self.assertEqual(args["enable_vision"][0].perform(context), "false")
        self.assertEqual(args["enable_lidar_monitor"][0].perform(context), "false")
        self.assertEqual(args["enable_slam"][0].perform(context), "false")
        self.assertEqual(args["enable_localization"][0].perform(context), "false")
        self.assertEqual(args["enable_navigation"][0].perform(context), "false")
        self.assertEqual(args["enable_robot_description"][0].perform(context), "false")
        self.assertEqual(len(includes), 4)
        self.assertIn("openni_path", args)
        self.assertIn("depth_dump", args)
        self.assertIn("vision_module_path", args)
        self.assertIn("detector_config", args)


if __name__ == "__main__":
    unittest.main()
