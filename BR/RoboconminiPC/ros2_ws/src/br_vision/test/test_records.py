import json
import unittest
from types import SimpleNamespace

from br_vision.records import (detection_to_message, detections_record,
                                missing_required_classes)


class DetectionRecordTest(unittest.TestCase):
    def test_required_model_classes_are_checked(self):
        required = ["earth_red", "sky_blue", "mustika"]
        self.assertEqual(missing_required_classes(required, {0: "earth_red"}),
                         ["mustika", "sky_blue"])
        self.assertEqual(missing_required_classes(required,
                                                  ["earth_red", "sky_blue", "mustika"]), [])

    def test_missing_pose_is_explicitly_invalid(self):
        detection = SimpleNamespace(cls_name="earth_red", conf=0.91, bbox=(1, 2, 3, 4),
                                    center_px=(2, 3), track_id=8, locked=True,
                                    xyz_robot=None, dist_m=None, dist_source="",
                                    dist_held=False, yaw_deg=None, pose_src="")
        result = detections_record([detection], 12, 34, "camera_color_optical_frame")
        self.assertEqual(result["schema"], "br_vision.detections.v2")
        self.assertFalse(result["detections"][0]["pose_valid"])
        self.assertIsNone(result["detections"][0]["position_robot_m"])
        json.dumps(result, allow_nan=False)

    def test_valid_geometry_is_invalid_by_default(self):
        detection = SimpleNamespace(cls_name="earth_red", conf=0.9, bbox=(0, 0, 20, 20),
                                    center_px=(10, 10), track_id=3, locked=True,
                                    xyz_robot=(0.4, 0.1, 0.2), dist_m=0.46,
                                    dist_source="depth", dist_held=False,
                                    yaw_deg=10.0, pose_src="depth")
        result = detections_record([detection], 1, 2, "camera")
        item = result["detections"][0]
        self.assertFalse(result["geometry_calibrated"])
        self.assertFalse(item["pose_valid"])
        self.assertIsNone(item["distance_m"])
        self.assertIsNone(item["yaw_robot_deg"])

    def test_typed_message_keeps_invalid_pose_explicit(self):
        record = {"class": "earth_red", "confidence": 0.9, "track_id": 1,
                  "locked": True, "bbox_xyxy_px": [1, 2, 3, 4], "center_px": [2, 3],
                  "pose_valid": False, "position_robot_m": None, "distance_m": None,
                  "distance_source": "", "distance_held": False,
                  "yaw_robot_deg": None, "pose_source": ""}
        message = detection_to_message(record)
        self.assertFalse(message.pose_valid)
        self.assertEqual(list(message.position_robot_m), [0.0, 0.0, 0.0])
        self.assertFalse(message.distance_valid)
        self.assertFalse(message.orientation_valid)


    def test_uncalibrated_geometry_is_suppressed_but_2d_detection_remains(self):
        detection = SimpleNamespace(cls_name="earth_red", conf=0.93, bbox=(1, 2, 30, 40),
                                    center_px=(15.5, 21.0), track_id=4, locked=True,
                                    xyz_robot=(1.0, 0.2, 0.1), dist_m=1.03,
                                    dist_source="depth", dist_held=False,
                                    yaw_deg=15.0, pose_src="depth")
        result = detections_record([detection], 10, 20, "camera", geometry_calibrated=False)
        item = result["detections"][0]
        self.assertFalse(result["geometry_calibrated"])
        self.assertEqual(item["class"], "earth_red")
        self.assertEqual(item["bbox_xyxy_px"], [1.0, 2.0, 30.0, 40.0])
        self.assertFalse(item["pose_valid"])
        self.assertIsNone(item["position_robot_m"])
        self.assertIsNone(item["distance_m"])
        self.assertIsNone(item["yaw_robot_deg"])
        self.assertEqual(item["pose_source"], "uncalibrated")
        message = detection_to_message(item)
        self.assertFalse(message.pose_valid)
        self.assertFalse(message.distance_valid)
        self.assertFalse(message.orientation_valid)

    def test_valid_pose_and_track_fields_are_preserved(self):
        detection = SimpleNamespace(cls_name="sky_blue", conf=0.8, bbox=(0, 0, 10, 10),
                                    center_px=(5, 5), track_id=2, locked=False,
                                    xyz_robot=(0.5, 0.1, 0.2), dist_m=0.6,
                                    dist_source="depth", dist_held=False,
                                    yaw_deg=90.0, pose_src="depth")
        item = detections_record([detection], 1, 2, "cam",
                                 geometry_calibrated=True)["detections"][0]
        self.assertTrue(item["pose_valid"])
        self.assertEqual(item["position_robot_m"], [0.5, 0.1, 0.2])
        self.assertEqual(item["yaw_robot_deg"], 90.0)


if __name__ == "__main__":
    unittest.main()
