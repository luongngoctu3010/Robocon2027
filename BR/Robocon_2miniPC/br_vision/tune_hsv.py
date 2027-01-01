"""Cong cu keo thanh truot chinh nguong mau HSV cho O XANH LA ngay tai san (30 giay).

Chay voi Astra Pro (anh mau UVC, khong can bat OpenNI2):
  python tune_hsv.py --source 2
Hoac webcam laptop:
  python tune_hsv.py --source 0

Phim tat:
  [s] Luu nguong vao hsv_green.json (SlotDetector tu dong nap file nay)
  [r] Dat lai nguong mac dinh
  [q] hoac ESC: Thoat
"""
import argparse
import json
import os
import sys

import cv2
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))


def main():
    ap = argparse.ArgumentParser(description="Chinh nguong HSV cho o xanh la (green_slot)")
    ap.add_argument("--source", default="2", help="so thu tu camera UVC Astra Pro (vd 0 / 1 / 2)")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--config", default=os.path.join(HERE, "config.yaml"))
    args = ap.parse_args()

    cfg_lower, cfg_upper, roi_y_min = [35, 80, 50], [85, 255, 255], 0.35
    if os.path.isfile(args.config):
        with open(args.config, "r", encoding="utf-8") as f:
            sc = (yaml.safe_load(f) or {}).get("green_slot") or {}
        cfg_lower = sc.get("hsv_lower", cfg_lower)
        cfg_upper = sc.get("hsv_upper", cfg_upper)
        roi_y_min = float(sc.get("roi_y_min", roi_y_min))

    json_path = os.path.join(HERE, "hsv_green.json")
    init_lower, init_upper = list(cfg_lower), list(cfg_upper)
    if os.path.isfile(json_path):
        try:
            d = json.load(open(json_path, "r", encoding="utf-8"))
            init_lower, init_upper = d["lower"], d["upper"]
            print(f"Dang mo nguong da luu tu {json_path}")
        except Exception:
            pass

    backend = cv2.CAP_DSHOW if sys.platform.startswith("win") else cv2.CAP_ANY
    cap = cv2.VideoCapture(int(args.source) if str(args.source).isdigit() else args.source, backend)
    if not cap.isOpened():
        raise SystemExit(f"Khong mo duoc camera {args.source}. Thu --source 0 / 1 / 2.")
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)

    win = "HSV_Tuner (bam [s] luu | [r] mac dinh | [q] thoat)"
    cv2.namedWindow(win)
    bars = [
        ("H_min", init_lower[0], 179), ("H_max", init_upper[0], 179),
        ("S_min", init_lower[1], 255), ("S_max", init_upper[1], 255),
        ("V_min", init_lower[2], 255), ("V_max", init_upper[2], 255),
    ]
    for name, val, maxv in bars:
        cv2.createTrackbar(name, win, int(val), maxv, lambda _: None)

    print("Keo thanh truot cho o xanh la trang dac, nen den sach -> bam [s] de luu hsv_green.json.")
    k = np.ones((5, 5), np.uint8)

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                continue
            H, W = frame.shape[:2]
            y0 = int(H * roi_y_min)

            vals = [cv2.getTrackbarPos(n, win) for n, _, _ in bars]
            lower = np.array([vals[0], vals[2], vals[4]], dtype=np.uint8)
            upper = np.array([vals[1], vals[3], vals[5]], dtype=np.uint8)

            hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
            mask = cv2.inRange(hsv, lower, upper)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)

            vis = frame.copy()
            cv2.line(vis, (0, y0), (W, y0), (0, 255, 255), 1)
            roi_mask = mask[y0:H, :]
            cnts, _ = cv2.findContours(roi_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if cnts:
                best = max(cnts, key=cv2.contourArea)
                area = cv2.contourArea(best)
                if area >= 1000:
                    cv2.drawContours(vis, [best + np.array([0, y0])], -1, (0, 255, 0), 2)
                    cv2.putText(vis, f"area={int(area)} px", (12, 30),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 255, 0), 2)

            mask_bgr = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
            cv2.line(mask_bgr, (0, y0), (W, y0), (0, 255, 255), 1)
            panel = np.hstack([vis, mask_bgr])
            scale = min(1.0, 1280.0 / panel.shape[1])
            if scale < 1.0:
                panel = cv2.resize(panel, (int(panel.shape[1] * scale), int(panel.shape[0] * scale)))
            cv2.imshow(win, panel)

            key = cv2.waitKey(1) & 0xFF
            if key == ord("s"):
                with open(json_path, "w", encoding="utf-8") as f:
                    json.dump({"lower": lower.tolist(), "upper": upper.tolist()}, f, indent=2)
                print(f"[DA LUU] {json_path} -> lower={lower.tolist()}, upper={upper.tolist()}")
            elif key == ord("r"):
                for (name, _, _), val in zip(bars, [cfg_lower[0], cfg_upper[0], cfg_lower[1], cfg_upper[1], cfg_lower[2], cfg_upper[2]]):
                    cv2.setTrackbarPos(name, win, int(val))
                print("Da dat lai nguong mac dinh.")
            elif key in (ord("q"), 27):
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
