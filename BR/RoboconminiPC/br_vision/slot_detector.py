"""Phat hien o dat mau xanh la (Building Spot) bang OpenCV HSV + loc hinh hoc + Depth Astra Pro.

Khong can train YOLO rieng, chay cuc nhanh tren CPU (~2-4 ms/khung) khi robot quay quet tim o tha.
Tu dong doc file hsv_green.json (luu tu tune_hsv.py) neu co; neu khong thi dung nguong trong config.yaml.
"""
from __future__ import annotations

import json
import os
from typing import Optional

import cv2
import numpy as np


class SlotDetector:
    def __init__(self, cfg: dict, base_dir: str = "."):
        self.base_dir = base_dir
        sc = cfg.get("green_slot") or {}
        self.default_lower = np.array(sc.get("hsv_lower", [35, 80, 50]), dtype=np.uint8)
        self.default_upper = np.array(sc.get("hsv_upper", [85, 255, 255]), dtype=np.uint8)
        self.lower = self.default_lower.copy()
        self.upper = self.default_upper.copy()

        self.roi_y_min = float(sc.get("roi_y_min", 0.35))
        self.min_area = float(sc.get("min_area_px", 1500))
        self.min_solidity = float(sc.get("min_solidity", 0.72))
        self.center_zone_ratio = float(sc.get("center_zone_ratio", 0.18))
        self.arm_offset_m = float(sc.get("arm_offset_m", 0.0))
        self.lock_frames = int(sc.get("lock_frames", 5))
        self.alpha = float(sc.get("alpha", 0.4))
        self.jump_m = float(sc.get("jump_m", 0.25))

        self.streak = 0
        self.xyz_ema: Optional[np.ndarray] = None
        self.dist_ema: Optional[float] = None
        self.reload_hsv(quiet=False)

    def reload_hsv(self, quiet: bool = True) -> bool:
        """Nap lai nguong mau tu hsv_green.json (co the bam phim [r] khi dang chay)."""
        p = os.path.join(self.base_dir, "hsv_green.json")
        if os.path.isfile(p):
            try:
                with open(p, "r", encoding="utf-8") as f:
                    data = json.load(f)
                self.lower = np.array(data["lower"], dtype=np.uint8)
                self.upper = np.array(data["upper"], dtype=np.uint8)
                if not quiet:
                    print(f"SlotDetector: da nap nguong HSV tu {p} -> {self.lower.tolist()} .. {self.upper.tolist()}")
                return True
            except Exception as e:
                print(f"[CANH BAO] Loi doc {p}: {e} -> dung nguong config.yaml")
        self.lower = self.default_lower.copy()
        self.upper = self.default_upper.copy()
        return False

    def reset(self):
        self.streak = 0
        self.xyz_ema = None
        self.dist_ema = None

    def detect(self, color_bgr: np.ndarray, depth_m: Optional[np.ndarray],
               K: tuple, R_mount: np.ndarray, t_mount: np.ndarray,
               depth_shift: tuple = (0, 0)) -> Optional[dict]:
        """Tra ve dict thong tin o xanh (co xyz_robot, xyz_place, dist_m, in_center, locked) hoac None."""
        H, W = color_bgr.shape[:2]
        y0 = int(H * self.roi_y_min)
        roi = color_bgr[y0:H, :]

        hsv = cv2.cvtColor(cv2.GaussianBlur(roi, (5, 5), 0), cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower, self.upper)
        k = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)

        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best, best_area = None, 0.0
        for c in cnts:
            area = cv2.contourArea(c)
            if area < self.min_area:
                continue
            hull_area = cv2.contourArea(cv2.convexHull(c))
            if hull_area <= 0 or (area / hull_area) < self.min_solidity:
                continue
            _, _, bw, bh = cv2.boundingRect(c)
            if bh == 0 or not (0.25 <= bw / float(bh) <= 4.5):
                continue
            if area > best_area:
                best, best_area = c, area

        if best is None:
            self.reset()
            return None

        M = cv2.moments(best)
        if M["m00"] == 0:
            self.reset()
            return None

        u = int(M["m10"] / M["m00"])
        v = int(M["m01"] / M["m00"]) + y0
        cnt_full = best + np.array([0, y0])

        err_x_norm = round((u - W / 2.0) / (W / 2.0), 3)
        in_center = abs(u - W / 2.0) <= (W * self.center_zone_ratio)

        xyz_robot = None
        xyz_place = None
        dist_m = None
        if depth_m is not None:
            fx, fy, cx, cy = K
            dx, dy = depth_shift
            du = int(np.clip(u + dx, 0, W - 1))
            dv = int(np.clip(v + dy, 0, H - 1))
            r = 5
            patch = depth_m[max(0, dv - r):min(H, dv + r + 1), max(0, du - r):min(W, du + r + 1)]
            valid = patch[(patch > 0.15) & (patch < 5.0)]
            if valid.size >= 10:
                z = float(np.median(valid))
                xc = (u - cx) * z / fx
                yc = (v - cy) * z / fy
                cam_p = np.array([xc, yc, z], dtype=float)
                axes = np.array([z, -xc, -yc], dtype=float)
                xyz_new = R_mount @ axes + t_mount
                dist_new = float(np.linalg.norm(cam_p))

                if self.xyz_ema is None or np.linalg.norm(xyz_new - self.xyz_ema) > self.jump_m:
                    self.xyz_ema, self.dist_ema = xyz_new, dist_new
                else:
                    self.xyz_ema = (1 - self.alpha) * self.xyz_ema + self.alpha * xyz_new
                    self.dist_ema = (1 - self.alpha) * self.dist_ema + self.alpha * dist_new

                xyz_robot = [round(float(val), 3) for val in self.xyz_ema]
                xyz_place = [round(max(0.0, float(self.xyz_ema[0]) - self.arm_offset_m), 3),
                             round(float(self.xyz_ema[1]), 3),
                             round(float(self.xyz_ema[2]), 3)]
                dist_m = round(float(self.dist_ema), 3)

        self.streak += 1
        locked = (self.streak >= self.lock_frames) and (xyz_robot is not None)
        return {
            "center_px": [u, v],
            "area_px": int(best_area),
            "err_x_norm": err_x_norm,
            "in_center": in_center,
            "dist_m": dist_m,
            "xyz_robot": xyz_robot,
            "xyz_place": xyz_place,
            "locked": locked,
            "_contour": cnt_full,
            "_roi_y": y0,
        }

    def draw(self, frame: np.ndarray, slot: Optional[dict]) -> np.ndarray:
        H, W = frame.shape[:2]
        y0 = int(H * self.roi_y_min)
        cv2.line(frame, (0, y0), (W, y0), (120, 120, 120), 1)
        band = int(W * self.center_zone_ratio)
        cv2.line(frame, (W // 2 - band, y0), (W // 2 - band, H), (80, 160, 80), 1)
        cv2.line(frame, (W // 2 + band, y0), (W // 2 + band, H), (80, 160, 80), 1)

        if slot is None:
            return frame
        color = (0, 255, 0) if slot["locked"] else (0, 200, 255)
        cv2.drawContours(frame, [slot["_contour"]], -1, color, 2)
        u, v = slot["center_px"]
        cv2.circle(frame, (u, v), 6, (0, 0, 255), -1)
        lbl = "SLOT LOCK" if slot["locked"] else "SLOT"
        if slot["in_center"]:
            lbl += " [CENTER]"
        if slot["xyz_robot"] is not None:
            x, y, z = slot["xyz_robot"]
            lbl += f" | x={x:.2f} y={y:.2f} z={z:.2f}m"
        else:
            lbl += f" | area={slot['area_px']}"
        cv2.putText(frame, lbl, (max(10, u - 110), max(25, v - 14)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv2.LINE_AA)
        return frame
