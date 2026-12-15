import unittest

from br_interfaces.msg import RobotTelemetry
from br_udp_bridge.ros_messages import telemetry_to_message


class RosMessagesTest(unittest.TestCase):
    def test_invalid_sensor_fields_are_zero_but_remain_invalid(self):
        values = {"uptime_ms": 10, "accepted_command_seq": None, "robot_state": 0,
                  "safety_flags": 2, "validity_flags": 2, "body_velocity": None,
                  "encoder_counts": (1, 2, 3, 4), "range_mm": None,
                  "imu_yaw_centideg": None, "cylinder_limit_mask": None,
                  "stepper_limit_mask": 5}
        message = telemetry_to_message(values, RobotTelemetry().header.stamp)
        self.assertFalse(message.accepted_command_seq_valid)
        self.assertFalse(message.body_velocity_valid)
        self.assertEqual(list(message.body_velocity), [0, 0, 0])
        self.assertTrue(message.encoders_valid)
        self.assertEqual(list(message.encoder_counts), [1, 2, 3, 4])
        self.assertFalse(message.range_valid)
        self.assertEqual(message.range_mm, 0)
        self.assertTrue(message.stepper_limits_valid)
        self.assertEqual(message.stepper_limit_mask, 5)
        self.assertFalse(message.object_presence_valid)
        self.assertEqual(message.object_presence_mask, 0)


if __name__ == "__main__":
    unittest.main()
