import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from earth_mission import (face_half_extent, gripper_control, propagate_target, odometry_ready,
                           visual_contact_ready, projected_box, fit_rgb_box)


class EarthGeometryTests(unittest.TestCase):
    def setUp(self):
        self.odom = dict(counts_per_meter=1000, track_m=0.5,
                         encoder_signs=[1, 1, 1, 1], max_blind_m=0.9, max_blind_seconds=30)

    def test_visual_contact(self):
        self.assertTrue(visual_contact_ready(0.01, -0.01, 0.015))
        self.assertFalse(visual_contact_ready(0.02, 0, 0.015))
        self.assertFalse(visual_contact_ready(0, 0.02, 0.015))

    def test_rgb_projection_fit(self):
        rotation = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
        translation = [0, 0, 0.5]
        K = (550, 550, 320, 240)
        box = projected_box((2.0, 0.2), 12, 0.35, K, rotation, translation)
        fit = fit_rgb_box(box, (2.05, 0.22, 0.175), 10, 0.35, K,
                          rotation, translation, 640, 480, 3.0)
        self.assertIsNotNone(fit)
        self.assertAlmostEqual(fit[0][0], 2.0, delta=0.03)
        self.assertAlmostEqual(fit[0][1], 0.2, delta=0.03)
        self.assertIsNone(fit_rgb_box((0, 10, 100, 100), (2, 0, 0.175), 0,
                                      0.35, K, rotation, translation, 640, 480, 3))

    def test_face_extent(self):
        self.assertAlmostEqual(face_half_extent(0.35, 0), 0.175)
        self.assertAlmostEqual(face_half_extent(0.35, 45), 0.175 * math.sqrt(2))

    def test_gripper_offset_and_direction(self):
        v, w = gripper_control(0.7, 0.2, 0.2, 0.2, 0.04, 0.25)
        self.assertEqual((v, w), (0.04, 0))
        _, left = gripper_control(0.7, 0.3, 0.2, 0.2, 0.04, 0.25)
        _, right = gripper_control(0.7, 0.1, 0.2, 0.2, 0.04, 0.25)
        self.assertGreater(left, 0)
        self.assertLess(right, 0)

    def test_odometry_forward_and_wrap(self):
        p, yaw, distance = propagate_target((1, 0.2, 0.175), 0, (0,)*4, (100,)*4, self.odom)
        self.assertAlmostEqual(p[0], 0.9)
        self.assertAlmostEqual(p[1], 0.2)
        self.assertAlmostEqual(distance, 0.1)
        p, _, _ = propagate_target((1, 0, 0), 0, (2**31-5,)*4, (-2**31+5,)*4, self.odom)
        self.assertAlmostEqual(p[0], 0.99)

    def test_turn_and_calibration(self):
        p, yaw, _ = propagate_target((1, 0, 0), 0, (0,)*4, (-50, 50, -50, 50), self.odom)
        self.assertLess(p[1], 0)
        self.assertLess(yaw, 0)
        self.assertTrue(odometry_ready({"odometry": self.odom}))
        self.assertFalse(odometry_ready({"odometry": {}}))


if __name__ == "__main__":
    unittest.main()
