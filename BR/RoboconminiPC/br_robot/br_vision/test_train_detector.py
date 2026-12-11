import tempfile
import unittest
from pathlib import Path

import yaml

from train_detector import DatasetError, validate_dataset


class DatasetValidationTest(unittest.TestCase):
    def make_dataset(self, root):
        names = ["earth_red", "sky_blue", "mustika"]
        for split in ("train", "val"):
            (root / "images" / split).mkdir(parents=True)
            (root / "labels" / split).mkdir(parents=True)
            for idx in range(3):
                (root / "images" / split / f"{idx}.jpg").write_bytes(b"fake image")
                (root / "labels" / split / f"{idx}.txt").write_text(
                    f"{idx} 0.5 0.5 0.2 0.2\n", encoding="utf-8")
        cfg = {"path": str(root), "train": "images/train", "val": "images/val", "names": names}
        path = root / "data.yaml"
        path.write_text(yaml.safe_dump(cfg), encoding="utf-8")
        return path

    def test_accepts_three_classes_in_both_splits(self):
        with tempfile.TemporaryDirectory() as d:
            cfg, counts = validate_dataset(self.make_dataset(Path(d)))
            self.assertEqual(cfg["names"], ["earth_red", "sky_blue", "mustika"])
            self.assertEqual(set(counts), {"train", "val"})

    def test_rejects_missing_mustika_class(self):
        with tempfile.TemporaryDirectory() as d:
            path = self.make_dataset(Path(d))
            cfg = yaml.safe_load(path.read_text())
            cfg["names"] = ["earth_red", "sky_blue"]
            path.write_text(yaml.safe_dump(cfg))
            with self.assertRaisesRegex(DatasetError, "mustika"):
                validate_dataset(path)

    def test_rejects_class_missing_from_validation_labels(self):
        with tempfile.TemporaryDirectory() as d:
            path = self.make_dataset(Path(d))
            (Path(d) / "labels/val/2.txt").write_text("1 0.5 0.5 0.2 0.2\n")
            with self.assertRaisesRegex(DatasetError, "Split val.*mustika"):
                validate_dataset(path)

    def test_rejects_invalid_box_values(self):
        with tempfile.TemporaryDirectory() as d:
            path = self.make_dataset(Path(d))
            (Path(d) / "labels/train/0.txt").write_text("0 1.5 0.5 0.2 0.2\n")
            with self.assertRaisesRegex(DatasetError, "bbox"):
                validate_dataset(path)


if __name__ == "__main__":
    unittest.main()
