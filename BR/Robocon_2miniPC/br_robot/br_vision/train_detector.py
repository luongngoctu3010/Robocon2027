#!/usr/bin/env python3
"""Validate a YOLO dataset and train a BR three-class detector safely."""
from __future__ import annotations

import argparse
import shutil
import sys
from pathlib import Path

import yaml

REQUIRED_CLASSES = ("earth_red", "sky_blue", "mustika")
IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff", ".webp"}


class DatasetError(ValueError):
    pass


def _names_tuple(names):
    if isinstance(names, dict):
        try:
            return tuple(str(names[i]) for i in range(len(names)))
        except (KeyError, TypeError):
            raise DatasetError("'names' phải là danh sách liên tục hoặc dict chỉ số 0..nc-1")
    if isinstance(names, list):
        return tuple(str(v) for v in names)
    raise DatasetError("data.yaml thiếu 'names' dạng list/dict")


def validate_dataset(data_yaml: Path):
    """Return parsed config and split class counts; fail closed on weak datasets."""
    data_yaml = Path(data_yaml).expanduser().resolve()
    if not data_yaml.is_file():
        raise DatasetError(f"Không tìm thấy dataset YAML: {data_yaml}")
    try:
        cfg = yaml.safe_load(data_yaml.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise DatasetError(f"Không đọc được dataset YAML: {exc}") from exc
    if not isinstance(cfg, dict):
        raise DatasetError("Nội dung dataset YAML phải là object")
    names = _names_tuple(cfg.get("names"))
    absent = [name for name in REQUIRED_CLASSES if name not in names]
    if absent:
        raise DatasetError("Thiếu lớp trong names: " + ", ".join(absent))
    root = Path(cfg.get("path", data_yaml.parent))
    if not root.is_absolute():
        root = (data_yaml.parent / root).resolve()

    counts = {}
    for split in ("train", "val"):
        if split not in cfg:
            raise DatasetError(f"Thiếu đường dẫn '{split}' trong dataset YAML")
        image_dir = Path(cfg[split])
        if not image_dir.is_absolute():
            image_dir = (root / image_dir).resolve()
        if not image_dir.is_dir():
            raise DatasetError(f"Không tìm thấy thư mục {split}: {image_dir}")
        images = [p for p in image_dir.rglob("*") if p.is_file() and p.suffix.lower() in IMAGE_SUFFIXES]
        if not images:
            raise DatasetError(f"Không có ảnh trong {split}: {image_dir}")
        label_dir = image_dir.parent.parent / "labels" / image_dir.name
        found = set()
        for image in images:
            label = label_dir / f"{image.stem}.txt"
            if not label.is_file():
                raise DatasetError(f"Thiếu nhãn tương ứng ảnh: {label}")
            try:
                lines = label.read_text(encoding="utf-8").splitlines()
            except OSError as exc:
                raise DatasetError(f"Không đọc được {label}: {exc}") from exc
            for line_no, line in enumerate(lines, 1):
                fields = line.split()
                if not fields:
                    continue
                if len(fields) != 5:
                    raise DatasetError(f"{label}:{line_no}: cần 5 cột YOLO (class cx cy w h)")
                try:
                    cls = int(fields[0])
                    box = [float(v) for v in fields[1:]]
                except ValueError as exc:
                    raise DatasetError(f"{label}:{line_no}: nhãn không phải số hợp lệ") from exc
                if cls < 0 or cls >= len(names):
                    raise DatasetError(f"{label}:{line_no}: class id {cls} ngoài names")
                cx, cy, w, h = box
                if not all(0.0 <= v <= 1.0 for v in box) or w <= 0 or h <= 0:
                    raise DatasetError(f"{label}:{line_no}: bbox phải chuẩn hóa [0,1], w/h > 0")
                found.add(names[cls])
        missing = [name for name in REQUIRED_CLASSES if name not in found]
        if missing:
            raise DatasetError(f"Split {split} không có nhãn cho: " + ", ".join(missing))
        counts[split] = {name: sum(1 for image in images for line in (label_dir / f"{image.stem}.txt").read_text(encoding="utf-8").splitlines() if line.split() and names[int(line.split()[0])] == name) for name in REQUIRED_CLASSES}
    return cfg, counts


def checkpoint_names(model):
    names = model.names
    return set(str(v) for v in names.values()) if isinstance(names, dict) else set(map(str, names))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", required=True, type=Path, help="dataset data.yaml đã gán nhãn")
    parser.add_argument("--init", type=Path, default=Path(__file__).with_name("best.pt"), help="checkpoint khởi tạo (mặc định best.pt hiện có)")
    parser.add_argument("--output", type=Path, default=Path(__file__).with_name("weights/br_multiclass_best.pt"))
    parser.add_argument("--epochs", type=int, default=100)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--batch", type=int, default=16)
    parser.add_argument("--device", default="auto")
    args = parser.parse_args(argv)
    try:
        _, counts = validate_dataset(args.data)
    except DatasetError as exc:
        parser.error(str(exc))
    init = args.init.expanduser().resolve()
    output = args.output.expanduser().resolve()
    if not init.is_file():
        parser.error(f"Không tìm thấy checkpoint khởi tạo: {init}")
    if output.exists():
        parser.error(f"Từ chối ghi đè checkpoint: {output}; chọn --output mới")
    if args.epochs <= 0 or args.imgsz <= 0 or args.batch <= 0:
        parser.error("epochs, imgsz, batch phải > 0")
    print(f"Dataset hợp lệ; số ảnh có nhãn theo split: {counts}")
    print(f"Train từ {init}; checkpoint nguồn best.pt sẽ không bị sửa.")
    try:
        from ultralytics import YOLO
        model = YOLO(str(init))
        run = model.train(data=str(args.data.resolve()), epochs=args.epochs, imgsz=args.imgsz,
                          batch=args.batch, device=args.device, project=str(output.parent),
                          name=output.stem + "_run", exist_ok=False)
        run_dir = Path(run.save_dir)
        candidate = run_dir / "weights" / "best.pt"
        if not candidate.is_file():
            raise RuntimeError(f"Ultralytics không tạo checkpoint: {candidate}")
        trained = YOLO(str(candidate))
        absent = sorted(set(REQUIRED_CLASSES) - checkpoint_names(trained))
        if absent:
            raise RuntimeError("Checkpoint sau train vẫn thiếu lớp: " + ", ".join(absent))
        output.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(candidate, output)
        print(f"Đã lưu checkpoint đã kiểm tra: {output}")
    except Exception as exc:
        print(f"TRAIN FAILED: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
