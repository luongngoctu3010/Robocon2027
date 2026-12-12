import unittest
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile

from br_localization.localization_launch import generate_launch_description


class LocalizationLaunchTest(unittest.TestCase):
    def test_launches_robot_localization_with_overridable_configuration(self):
        description = generate_launch_description()
        args = {item.name: item.default_value for item in description.entities
                if isinstance(item, DeclareLaunchArgument)}
        nodes = [item for item in description.entities if isinstance(item, Node)]
        self.assertEqual(len(nodes), 1)
        self.assertEqual(nodes[0]._Node__package, "robot_localization")
        self.assertEqual(nodes[0]._Node__node_executable, "ekf_node")
        self.assertEqual(set(args), {"params_file", "use_sim_time"})
        self.assertEqual(args["use_sim_time"][0].perform(LaunchContext()), "false")
        self.assertIsInstance(nodes[0]._Node__parameters[0], ParameterFile)

    def test_ekf_config_fuses_only_planar_wheel_and_imu_axes(self):
        config_path = Path(get_package_share_directory("br_localization")) / "config" / "ekf.yaml"
        params = yaml.safe_load(config_path.read_text())["br_ekf_filter"]["ros__parameters"]
        self.assertTrue(params["two_d_mode"])
        self.assertEqual(params["odom0"], "/br/odom/wheel")
        self.assertEqual(params["imu0"], "/br/imu/data")
        self.assertEqual(len(params["odom0_config"]), 15)
        self.assertEqual(len(params["imu0_config"]), 15)
        self.assertEqual([i for i, enabled in enumerate(params["odom0_config"]) if enabled], [6, 11])
        self.assertEqual([i for i, enabled in enumerate(params["imu0_config"]) if enabled], [5, 11])


if __name__ == "__main__":
    unittest.main()
