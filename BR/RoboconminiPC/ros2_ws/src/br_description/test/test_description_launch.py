import importlib.util
import unittest
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node

LAUNCH_FILE = Path(__file__).parents[1] / "launch" / "robot_state_publisher.launch.py"
SPEC = importlib.util.spec_from_file_location("br_robot_state_publisher_launch", LAUNCH_FILE)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class DescriptionLaunchTest(unittest.TestCase):
    def test_requires_team_model_and_starts_robot_state_publisher(self):
        description = MODULE.generate_launch_description()
        args = {entity.name: entity for entity in description.entities
                if isinstance(entity, DeclareLaunchArgument)}
        nodes = [entity for entity in description.entities if isinstance(entity, Node)]

        self.assertIsNone(args["description_file"].default_value)
        self.assertEqual(args["use_sim_time"].default_value[0].perform(LaunchContext()), "false")
        self.assertEqual(len(nodes), 1)
        self.assertEqual(nodes[0].node_package, "robot_state_publisher")
        self.assertEqual(nodes[0].node_executable, "robot_state_publisher")


if __name__ == "__main__":
    unittest.main()
