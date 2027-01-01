"""BR vision v4.0: detect blocks (Earth Red/Blue + Sky Cube), estimate 3D pose and draw 3D cube.

Pipeline:
  1. YOLO detection (.onnx hoac .pt) - chi chay 1 model tai 1 thoi diem (earth hoac sky) de toi uu FPS CPU
  2. 3D position from depth (Astra Pro OpenNI2) via camera intrinsics, then camera -> robot frame
  3. Pose 3D: diem be mat khoi (mau do/xanh duong + depth) -> yaw quanh truc thang dung + tam khoi (cuboid.py)
  4. Temporal filter (ghep cap gan nhat, EMA, yaw loc theo vong tron 90 do, lock sau N khung LIEN TIEP)
  5. Ve khoi hop lap phuong 12 canh + mat truoc + mui ten huong

Camera frame : x right, y down, z forward (OpenCV / RealSense / Astra Pro)
Robot frame  : x forward, y left, z up
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np
import yaml

from cuboid import (EDGES_A, EDGES_B, EDGES_Z, cuboid_corners_robot, estimate_block_pose,
                    front_face, robot_points_to_px, visible_edges)


@dataclass
class Detection:
    cls_name: str
    conf: float
    bbox: tuple
    center_px: tuple
    yaw_deg: Optional[float] = None
    xyz_cam: Optional[tuple] = None
    xyz_robot: Optional[tuple] = None
    locked: bool = False
    track_id: int = -1
    dist_m: Optional[float] = None
    dist_source: str = ""
    dist_held: bool = False
    center_robot: Optional[tuple] = None
    size_m: Optional[tuple] = None
    pose_src: str = ""
    cube_px: Optional[np.ndarray] = None
    front_idx: Optional[tuple] = None
    arrow_px: Optional[tuple] = None
    edge_vis: Optional[tuple] = None


def _rot_rpy(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    r, p, y = (math.radians(a) for a in (roll_deg, pitch_deg, yaw_deg))
    rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return rz @ ry @ rx


def _yaw_to_vec(yaw_deg: float) -> complex:
    return complex(np.exp(1j * 4.0 * math.radians(yaw_deg)))


def _vec_to_yaw(v: complex) -> float:
    return math.degrees(float(np.angle(v))) / 4.0


class _Track:
    def __init__(self, tid, det):
        self.id = tid
        self.cls = det.cls_name
        self.center = np.array(det.center_px, dtype=float)
        self.xyz = None
        self.src = ""
        self.dist = None
        self.xyz_age = 0
        self.yaw_vec = None
        self.ctr = None
        self.size = None
        self.pose_age = 0
        self.streak = 0
        self.miss = 0


class TargetTracker:
    """Ghep cap gan nhat toan cuc trong khong gian pixel + lam muot EMA."""

    def __init__(self, lock_frames=5, max_miss=8, gate_px=80, alpha=0.4, hold_frames=3, jump_m=0.25):
        self.lock_frames, self.max_miss, self.gate_px, self.alpha = lock_frames, max_miss, gate_px, alpha
        self.hold_frames, self.jump_m = hold_frames, jump_m
        self.tracks: list[_Track] = []
        self._next = 0

    def reset(self):
        self.tracks.clear()

    def _ema(self, old, new):
        return new if old is None else (1 - self.alpha) * old + self.alpha * new

    def update(self, dets: list[Detection], frame_w: int = 640) -> list[Detection]:
        gate = self.gate_px * frame_w / 640.0
        pairs = []
        for ti, t in enumerate(self.tracks):
            for di, d in enumerate(dets):
                if d.cls_name == t.cls:
                    dist = float(np.hypot(d.center_px[0] - t.center[0], d.center_px[1] - t.center[1]))
                    if dist < gate:
                        pairs.append((dist, ti, di))
        match, used_t = {}, set()
        for _, ti, di in sorted(pairs):
            if ti not in used_t and di not in match:
                match[di] = self.tracks[ti]
                used_t.add(ti)
        for ti, t in enumerate(self.tracks):
            if ti not in used_t:
                t.miss += 1
                t.streak = 0
        for di, d in enumerate(dets):
            t = match.get(di)
            if t is None:
                t = _Track(self._next, d)
                self._next += 1
                self.tracks.append(t)
            self._apply(t, d)
        self.tracks = [t for t in self.tracks if t.miss <= self.max_miss]
        return dets

    def _apply(self, t: _Track, d: Detection) -> None:
        if t.miss > self.hold_frames:
            t.xyz = t.dist = t.yaw_vec = t.ctr = t.size = None
        t.miss = 0
        t.streak += 1
        t.center = np.array(d.center_px, dtype=float)

        if d.xyz_robot is not None:
            new = np.array(d.xyz_robot, dtype=float)
            if t.xyz is None or t.src != d.dist_source or np.linalg.norm(new - t.xyz) > self.jump_m:
                t.xyz, t.dist = new, d.dist_m
            else:
                t.xyz, t.dist = self._ema(t.xyz, new), self._ema(t.dist, d.dist_m)
            t.src, t.xyz_age = d.dist_source, 0
        else:
            t.xyz_age += 1
            if t.xyz_age > self.hold_frames:
                t.xyz = t.dist = None
        if t.xyz is not None:
            d.xyz_robot = tuple(float(v) for v in t.xyz)
            d.dist_m, d.dist_source = float(t.dist), t.src
            d.dist_held = t.xyz_age > 0

        if d.pose_src == "depth":
            v, c = _yaw_to_vec(d.yaw_deg), np.array(d.center_robot, dtype=float)
            if t.ctr is None or np.linalg.norm(c - t.ctr) > self.jump_m:
                t.yaw_vec, t.ctr = v, c
            else:
                t.yaw_vec, t.ctr = self._ema(t.yaw_vec, v), self._ema(t.ctr, c)
            t.size, t.pose_age = d.size_m, 0
        else:
            t.pose_age += 1
            if t.pose_age > self.hold_frames:
                t.yaw_vec = t.ctr = t.size = None
            elif t.ctr is not None:
                d.pose_src = "held"
        if t.ctr is not None:
            d.yaw_deg = _vec_to_yaw(t.yaw_vec)
            d.center_robot = tuple(float(v) for v in t.ctr)
            d.size_m = t.size

        d.track_id = t.id
        d.locked = t.streak >= self.lock_frames


def _resolve_weight(path_str: str, base_dir: str) -> Optional[str]:
    """Tim file weight (uu tien .onnx, tu fallback .pt <-> .onnx cung ten neu file kia ton tai)."""
    if not path_str:
        return None
    p = path_str if os.path.isabs(path_str) else os.path.join(base_dir, path_str)
    if os.path.isfile(p):
        return p
    root, ext = os.path.splitext(p)
    alt = root + (".pt" if ext.lower() == ".onnx" else ".onnx")
    if os.path.isfile(alt):
        return alt
    if os.path.isfile(path_str):
        return path_str
    return None


class BlockDetector:
    def __init__(self, config_path: str = "config.yaml", initial_model: str = "earth"):
        with open(config_path, "r", encoding="utf-8") as f:
            self.cfg = yaml.safe_load(f)
        self.base_dir = os.path.dirname(os.path.abspath(config_path))

        dev = self.cfg.get("device", "auto")
        if dev == "auto":
            try:
                import torch
                dev = 0 if torch.cuda.is_available() else "cpu"
            except Exception:
                dev = "cpu"
        self.device = dev
        self.imgsz = int(self.cfg.get("imgsz", 640))
        self.conf = float(self.cfg.get("conf", 0.45))
        self.roi = self.cfg.get("roi")
        self.max_det = int(self.cfg.get("max_det", 10))
        self._half_cfg = bool(self.cfg.get("half", True))

        self.model_paths: dict[str, str] = {}
        models_cfg = self.cfg.get("models") or {}
        for k, v in models_cfg.items():
            resolved = _resolve_weight(str(v), self.base_dir)
            if resolved:
                self.model_paths[k] = resolved
        if not self.model_paths and self.cfg.get("weights"):
            resolved = _resolve_weight(str(self.cfg["weights"]), self.base_dir)
            if resolved:
                self.model_paths["earth"] = resolved

        if not self.model_paths:
            raise FileNotFoundError(
                f"Khong tim thay file model (.onnx/.pt) trong '{self.base_dir}'. "
                "Hay chep earth_blocks.onnx/.pt (va sky_cube.onnx/.pt) vao thu muc br_vision."
            )

        self._loaded_models: dict[str, tuple] = {}
        self.active_key = initial_model if initial_model in self.model_paths else next(iter(self.model_paths))
        self.model = None
        self.names = {}
        self.half = False

        k = dict(self.cfg["intrinsics"])
        self.base_k = (float(k["fx"]), float(k["fy"]), float(k["cx"]), float(k["cy"]))
        self.calib_size = (int(k.get("width") or round(2 * k["cx"])), int(k.get("height") or round(2 * k["cy"])))
        self._frame_size = None
        m = self.cfg["mount"]
        self.R_mount = _rot_rpy(m["roll"], m["pitch"], m["yaw"])
        self.t_mount = np.array([m["x"], m["y"], m["z"]], dtype=float)
        self._set_frame_size(*self.calib_size)

        bs = self.cfg.get("block_size_m") or [0.35, 0.35, 0.35]
        self.default_block_size = tuple(float(v) for v in bs)
        self.block_sizes = {
            key: tuple(float(v) for v in val)
            for key, val in (self.cfg.get("block_sizes_m") or {}).items()
        }
        self.draw_cube = bool(self.cfg.get("draw_cube", True))
        hs = self.cfg.get("red_hsv") or {}
        self.sat_min, self.val_min = int(hs.get("sat_min", 140)), int(hs.get("val_min", 60))
        self.blue_hsv = self.cfg.get("blue_hsv") or {}
        self.depth_shift = tuple(int(v) for v in (self.cfg.get("depth_shift_px") or (0, 0)))
        self.tracker = TargetTracker(**self.cfg.get("tracker", {}))
        sd = self.cfg.get("size_distance") or {}
        self.sd_h = sd.get("real_height_m")
        self.sd_f = sd.get("focal_px")
        self.sd_w = sd.get("calib_width")

        self.set_active_model(self.active_key)

    def set_active_model(self, key: str) -> bool:
        """Chuyen doi model dang chay (earth / sky). Lazy-load & warm-up 1 lan duy nhat."""
        if key not in self.model_paths:
            print(f"[CANH BAO] Khong co model '{key}' (hien co: {list(self.model_paths.keys())})")
            return False
        if key not in self._loaded_models:
            from ultralytics import YOLO
            w_path = self.model_paths[key]
            is_onnx = w_path.lower().endswith(".onnx")
            mdl = YOLO(w_path, task="detect")
            use_half = (self.device != "cpu") and (not is_onnx) and self._half_cfg
            mdl.predict(np.zeros((self.imgsz, self.imgsz, 3), np.uint8), imgsz=self.imgsz,
                        device=self.device, half=use_half, verbose=False)
            self._loaded_models[key] = (mdl, use_half)
            print(f"Da nap model [{key}]: {os.path.basename(w_path)} "
                  f"({'GPU' if self.device != 'cpu' else 'CPU'}, imgsz={self.imgsz}, names={mdl.names})")
        self.active_key = key
        self.model, self.half = self._loaded_models[key]
        self.names = self.model.names
        self.tracker.reset()
        return True

    def _get_block_size(self) -> tuple:
        return self.block_sizes.get(self.active_key, self.default_block_size)

    def _set_frame_size(self, w: int, h: int) -> None:
        if self._frame_size == (w, h):
            return
        self._frame_size = (w, h)
        fx, fy, cx, cy = self.base_k
        cw, ch = self.calib_size
        sx, sy = w / cw, h / ch
        if abs(sx - sy) < 0.01:
            self.fx, self.fy, self.cx, self.cy = fx * sx, fy * sy, cx * sx, cy * sy
        else:
            self.fx, self.fy, self.cx, self.cy = fx * sx, fy * sx, w / 2.0, h / 2.0
            print(f"CANH BAO: anh {w}x{h} khac ti le voi intrinsics {cw}x{ch} -> intrinsics chi la uoc luong.")
        self.K = (self.fx, self.fy, self.cx, self.cy)

    def _pixel_to_cam(self, u, v, z):
        return ((u - self.cx) * z / self.fx, (v - self.cy) * z / self.fy, z)

    def _cam_to_robot(self, p):
        x, y, z = p
        axes = np.array([z, -x, -y])
        return tuple(float(v) for v in (self.R_mount @ axes + self.t_mount))

    def _size_distance(self, box, frame_w):
        if not (self.sd_h and self.sd_f):
            return None
        f = float(self.sd_f) * (frame_w / float(self.sd_w) if self.sd_w else 1.0)
        h = box[3] - box[1]
        if h < 8:
            return None
        return f * float(self.sd_h) / h, f

    def _depth_in_box(self, depth_m, box):
        H, W = depth_m.shape[:2]
        x1, y1, x2, y2 = box
        w, h = x2 - x1, y2 - y1
        dx, dy = self.depth_shift
        xa, xb = (int(min(max(v + dx, 0), W)) for v in (x1 + w * 0.25, x2 - w * 0.25))
        ya, yb = (int(min(max(v + dy, 0), H)) for v in (y1 + h * 0.25, y2 - h * 0.25))
        patch = depth_m[ya:yb, xa:xb]
        valid = patch[(patch > 0.1) & (patch < 5.0)]
        return float(np.median(valid)) if valid.size > 20 else None

    def detect(self, color_bgr: np.ndarray, depth_m: Optional[np.ndarray] = None) -> list[Detection]:
        h_img, w_img = color_bgr.shape[:2]
        self._set_frame_size(w_img, h_img)
        ox = oy = 0
        frame = color_bgr
        if self.roi:
            ox, oy, rw, rh = self.roi
            frame = color_bgr[oy:oy + rh, ox:ox + rw]
        res = self.model.predict(frame, imgsz=self.imgsz, conf=self.conf, device=self.device,
                                 half=self.half, max_det=self.max_det, verbose=False)[0]
        dets: list[Detection] = []
        bsize = self._get_block_size()
        for b in res.boxes:
            x1, y1, x2, y2 = (float(v) for v in b.xyxy[0].tolist())
            box = (x1 + ox, y1 + oy, x2 + ox, y2 + oy)
            cu, cv_ = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
            cls_name = self.names[int(b.cls)]
            d = Detection(cls_name, float(b.conf), box, (cu, cv_))
            pose = None
            if depth_m is not None:
                pose = estimate_block_pose(
                    color_bgr, depth_m, box, self.K, self.R_mount, self.t_mount,
                    bsize, self.sat_min, self.val_min, self.depth_shift,
                    cls_name=cls_name, blue_hsv=self.blue_hsv
                )
            if pose is not None:
                d.yaw_deg, d.center_robot, d.size_m, d.pose_src = pose["yaw"], pose["center"], pose["dims"], "depth"
                d.xyz_cam, d.dist_source = pose["surface_cam"], "depth"
            elif depth_m is not None:
                z = self._depth_in_box(depth_m, box)
                if z is not None:
                    d.xyz_cam, d.dist_source = self._pixel_to_cam(cu, cv_, z), "depth"
            if d.xyz_cam is None:
                r = self._size_distance(box, w_img)
                if r is not None:
                    z, fs = r
                    d.xyz_cam = ((cu - self.cx) * z / fs, (cv_ - self.cy) * z / fs, z)
                    d.dist_source = "size"
            if d.xyz_cam is not None:
                d.dist_m = float(np.linalg.norm(d.xyz_cam))
                d.xyz_robot = self._cam_to_robot(d.xyz_cam)
            dets.append(d)
        dets = self.tracker.update(dets, w_img)
        for d in dets:
            self._build_cube(d)
        return dets

    def _build_cube(self, d: Detection) -> None:
        if not self.draw_cube or d.center_robot is None or d.yaw_deg is None or d.size_m is None:
            return
        corners = cuboid_corners_robot(d.center_robot, d.yaw_deg, d.size_m)
        px, ok = robot_points_to_px(corners, self.K, self.R_mount, self.t_mount)
        if not ok:
            return
        idx, normal = front_face(d.center_robot, d.yaw_deg, self.t_mount[:2])
        d.cube_px, d.front_idx = px, idx
        d.edge_vis = visible_edges(d.center_robot, d.yaw_deg, d.size_m, self.t_mount)
        fc = corners[list(idx)].mean(axis=0)
        tip = fc + np.array([normal[0], normal[1], 0.0]) * 0.15
        ap, ok2 = robot_points_to_px(np.stack([fc, tip]), self.K, self.R_mount, self.t_mount)
        if ok2:
            d.arrow_px = (tuple(ap[0]), tuple(ap[1]))

    @staticmethod
    def _ipt(p):
        return (int(max(-30000, min(30000, round(float(p[0]))))), int(max(-30000, min(30000, round(float(p[1]))))))

    @staticmethod
    def _draw_cube(frame: np.ndarray, d: Detection, color) -> None:
        ip = BlockDetector._ipt
        pts = [ip(p) for p in d.cube_px]
        poly = np.array([pts[i] for i in d.front_idx], dtype=np.int32)
        bx, by, bw, bh = cv2.boundingRect(poly)
        x0, y0 = max(bx, 0), max(by, 0)
        x1, y1 = min(bx + bw, frame.shape[1]), min(by + bh, frame.shape[0])
        if x1 > x0 and y1 > y0:
            roi = frame[y0:y1, x0:x1]
            overlay = roi.copy()
            cv2.fillPoly(overlay, [poly - (x0, y0)], color)
            cv2.addWeighted(overlay, 0.30, roi, 0.70, 0, roi)
        dim = tuple(int(c * 0.5) for c in color)
        vis = d.edge_vis or (True,) * 12
        edges = EDGES_A + EDGES_B + EDGES_Z
        for k in range(12):
            if not vis[k]:
                cv2.line(frame, pts[edges[k][0]], pts[edges[k][1]], dim, 1, cv2.LINE_AA)
        for k in range(12):
            if vis[k]:
                i, j = edges[k]
                cv2.line(frame, pts[i], pts[j], color, 3 if min(i, j) >= 4 and k < 8 else 2, cv2.LINE_AA)
        if d.arrow_px is not None:
            cv2.arrowedLine(frame, ip(d.arrow_px[0]), ip(d.arrow_px[1]), (0, 255, 255), 2, cv2.LINE_AA, tipLength=0.35)

    @staticmethod
    def draw(frame: np.ndarray, dets: list[Detection]) -> np.ndarray:
        for d in dets:
            if d.locked:
                color = (255, 160, 0) if "blue" in d.cls_name.lower() else (0, 255, 0)
            else:
                color = (0, 165, 255)
            if d.cube_px is not None and d.front_idx is not None:
                BlockDetector._draw_cube(frame, d, color)
                ax, ay = BlockDetector._ipt((d.cube_px[:, 0].min(), d.cube_px[:, 1].min()))
            else:
                ax, ay, x2, y2 = (int(v) for v in d.bbox)
                cv2.rectangle(frame, (ax, ay), (x2, y2), color, 2)
            lines = [f"#{d.track_id} {d.cls_name} {d.conf:.2f}" + (" LOCK" if d.locked else "")]
            if d.yaw_deg is not None:
                lines.append(f"yaw {d.yaw_deg:+.1f}deg" + (" (giu)" if d.pose_src == "held" else ""))
            if d.dist_m is not None:
                lines.append(("~" if d.dist_source == "size" else "") + f"dist {d.dist_m:.2f} m")
            if d.xyz_robot is not None:
                lines.append(("~" if d.dist_source == "size" else "") + "x%.2f y%.2f z%.2f m" % d.xyz_robot)
            for i, t in enumerate(lines):
                cv2.putText(frame, t, (ax, max(ay - 6 - 16 * (len(lines) - 1 - i), 12)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)
        return frame
