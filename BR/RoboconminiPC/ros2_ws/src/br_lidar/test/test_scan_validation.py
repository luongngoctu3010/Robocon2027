import math
import unittest
from types import SimpleNamespace

from br_lidar.scan_validation import validate_scan


def scan(**kwargs):
    values = dict(ranges=[1.0, 1.2, float("inf"), 2.0], angle_min=-1.5,
                  angle_max=1.5, angle_increment=1.0, range_min=0.1, range_max=10.0)
    values.update(kwargs)
    return SimpleNamespace(**values)


class ScanValidationTest(unittest.TestCase):
    def test_valid_scan_reports_valid_fraction(self):
        result = validate_scan(scan())
        self.assertTrue(result["valid"])
        self.assertEqual(result["sample_count"], 4)
        self.assertEqual(result["valid_fraction"], 0.75)
        self.assertEqual(result["status"], "OK")

    def test_invalid_ranges_suppress_scan(self):
        result = validate_scan(scan(ranges=[float("nan"), float("inf"), 0.01, 50.0]))
        self.assertFalse(result["valid"])
        self.assertEqual(result["status"], "TOO_FEW_VALID_RANGES")

    def test_bad_metadata_is_rejected(self):
        result = validate_scan(scan(angle_increment=math.nan))
        self.assertFalse(result["valid"])
        self.assertEqual(result["status"], "BAD_ANGLE_METADATA")

    def test_zero_valid_fraction_threshold_is_not_permitted_as_valid(self):
        result = validate_scan(scan(ranges=[float("inf")] * 4), min_valid_fraction=0.0)
        self.assertFalse(result["valid"])

    def test_empty_scan_is_rejected(self):
        self.assertEqual(validate_scan(scan(ranges=[]))["status"], "EMPTY_SCAN")


if __name__ == "__main__":
    unittest.main()
