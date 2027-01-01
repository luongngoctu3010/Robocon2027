"""BR vision: detect blocks (khối hộp), estimate their 3D pose (huong + vi tri) and draw a 3D cube.

Pipeline:
  1. YOLO detection (class + bbox)
  2. 3D position from depth (RGB-D) via camera intrinsics, then camera -> robot frame
  3. Pose 3D: diem be mat khoi (mau do + depth) -> yaw quanh truc thang dung + tam khoi (cuboid.py)
     (khong co depth: yaw = None; mat depth tam thoi thi giu pose cu vai khung, pose_src="held")
  4. Temporal filter (ghep cap gan nhat, EMA, yaw loc theo vong tron 90 do, lock sau N khung LIEN TIEP)
  5. Ve khoi hop lap phuong 12 canh + mat truoc + mui ten huong

Camera frame : x right, y down, z forward (OpenCV / RealSense)
Robot frame  : x forward, y left, z up
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass, field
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
    bbox: tuple  # x1, y1, x2, y2 in full-frame pixels
    center_px: tuple
    yaw_deg: Optional[float] = None       # yaw quanh truc thang dung, he robot (chi tu depth)
    xyz_cam: Optional[tuple] = None       # metres, camera frame
    xyz_robot: Optional[tuple] = None     # metres, robot frame
    locked: bool = False
    track_id: int = -1
    dist_m: Optional[float] = None        # khoang cach thang tu camera den khoi (m)
    dist_source: str = ""                 # "depth" (camera depth) hoac "size" (uoc luong tu kich thuoc khung)
    dist_held: bool = False               # True = khoang cach giu tu khung truoc
    center_robot: Optional[tuple] = None  # tam hinh hoc cua khoi (m, he robot) - chi co khi co depth
    size_m: Optional[tuple] = None        # (kich thuoc theo truc a, truc b, cao) m
    pose_src: str = ""                    # "depth" = pose do o khung nay; "held" = giu tu khung truoc; "" = khong co
    cube_px: Optional[np.ndarray] = None  # (8,2) pixel cac dinh khoi hop
    front_idx: Optional[tuple] = None     # 4 chi so dinh cua mat huong ve camera
    arrow_px: Optional[tuple] = None      # (goc, dau) mui ten huong (phap tuyen mat truoc)
    edge_vis: Optional[tuple] = None      # 12 co: canh co nhin thay tu camera khong


def _rot_rpy(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    r, p, y = (math.radians(a) for a in (roll_deg, pitch_deg, yaw_deg))
    rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return rz @ ry @ rx


def _yaw_to_vec(yaw_deg: float) -> complex:
    """Yaw co chu ky 90 do -> nhan 4 de thanh vong tron 360 do (loc EMA khong bi nhay o +-45)."""
    return complex(np.exp(1j * 4.0 * math.radians(yaw_deg)))


def _vec_to_yaw(v: complex) -> float:
    return math.degrees(float(np.angle(v))) / 4.0


class _Track:
    def __init__(self, tid, det):
        self.id = tid
        self.cls = det.cls_name
        self.center = np.array(det.center_px, dtype=float)
        self.xyz = None          # diem be mat (he robot)
        self.src = ""            # nguon khoang cach cua xyz: "depth" / "size"
        self.dist = None
        self.xyz_age = 0
        self.yaw_vec = None
        self.ctr = None
        self.size = None
        self.pose_age = 0
        self.streak = 0          # so khung nhan duoc LIEN TIEP
        self.miss = 0


class TargetTracker:
    """Ghep cap gan nhat toan cuc trong khong gian pixel + lam muot EMA.

    gate_px tinh cho anh rong 640 px. Mat do do trong toi da hold_frames khung thi giu gia tri cu;
    vi tri nhay qua jump_m met thi lay gia tri moi ngay (khong keo le do EMA).
    """

    def __init__(self, lock_frames=5, max_miss=8, gate_px=80, alpha=0.4, hold_frames=3, jump_m=0.25):
        self.lock_frames, self.max_miss, self.gate_px, self.alpha = lock_frames, max_miss, gate_px, alpha
        self.hold_frames, self.jump_m = hold_frames, jump_m
        self.tracks: list[_Track] = []
        self._next = 0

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
        for _, ti, di in sorted(pairs):                 # cap gan nhat duoc ghep truoc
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
        if t.miss > self.hold_frames:                   # mat dau lau -> bo gia tri cu
            t.xyz = t.dist = t.yaw_vec = t.ctr = t.size = None
        t.miss = 0
        t.streak += 1
        t.center = np.array(d.center_px, dtype=float)

        # --- vi tri be mat + khoang cach (khong tron "depth" voi "size") ---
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

        # --- yaw + tam khoi: chi nhan pose 3D tu depth ---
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


class BlockDetector:
    def __init__(self, config_path: str = "config.yaml"):
        with open(config_path, "r", encoding="utf-8") as f:
            self.cfg = yaml.safe_load(f)
        from ultralytics import YOLO

        w = str(self.cfg["weights"])
        if not os.path.isabs(w):      # duong dan tuong doi -> tinh tu thu muc chua config.yaml
            cand = os.path.join(os.path.dirname(os.path.abspath(config_path)), w)
            w = cand if os.path.exists(cand) else w
        self.model = YOLO(w)
        calibration = self.cfg.get("calibration") or {}
        self.geometry_calibrated = calibration.get("confirmed") is True
        dev = os.environ.get("BR_AI_DEVICE", self.cfg.get("device", "auto"))
        self.torch_threads = max(1, int(os.environ.get(
            "BR_AI_CPU_THREADS", os.cpu_count() or 1)))
        self.torch_interop_threads = max(1, int(os.environ.get(
            "BR_AI_INTEROP_THREADS", min(4, self.torch_threads))))
        if dev == "auto":
            try:
                import torch
                torch.set_num_threads(self.torch_threads)
                try:
                    torch.set_num_interop_threads(self.torch_interop_threads)
                except RuntimeError:
                    # Another local Torch model may have initialized the pool.
                    pass
                if torch.cuda.is_available():
                    dev = 0
                elif hasattr(torch, "xpu") and torch.xpu.is_available():
                    dev = "xpu:0"
                else:
                    dev = "cpu"
            except Exception:
                dev = "cpu"
        else:
            try:
                import torch
                torch.set_num_threads(self.torch_threads)
                try:
                    torch.set_num_interop_threads(self.torch_interop_threads)
                except RuntimeError:
                    pass
            except Exception:
                pass
        self.device = dev
        self.half = (dev != "cpu") and bool(self.cfg.get("half", True))
        print(f"YOLO chay tren: {dev} threads={self.torch_threads}  (imgsz={self.cfg.get('imgsz', 640)})")
        self.imgsz = int(self.cfg.get("imgsz", 640))
        self.conf = float(self.cfg.get("conf", 0.4))
        self.roi = self.cfg.get("roi")  # [x, y, w, h] or None
        self.max_det = int(self.cfg.get("max_det", 10))
        self.names = self.model.names
        k = dict(self.cfg["intrinsics"])
        self.base_k = (float(k["fx"]), float(k["fy"]), float(k["cx"]), float(k["cy"]))
        self.calib_size = (int(k.get("width") or round(2 * k["cx"])), int(k.get("height") or round(2 * k["cy"])))
        self._frame_size = None
        m = self.cfg["mount"]
        self.R_mount = _rot_rpy(m["roll"], m["pitch"], m["yaw"])
        self.t_mount = np.array([m["x"], m["y"], m["z"]], dtype=float)
        self._set_frame_size(*self.calib_size)
        bs = self.cfg.get("block_size_m") or [0.35, 0.35, 0.35]       # [rong, sau, cao] m - DO BANG THUOC
        self.block_size = tuple(float(v) for v in bs)
        self.draw_cube = bool(self.cfg.get("draw_cube", True))
        hs = self.cfg.get("red_hsv") or {}
        self.sat_min, self.val_min = int(hs.get("sat_min", 140)), int(hs.get("val_min", 60))
        self.depth_shift = tuple(int(v) for v in (self.cfg.get("depth_shift_px") or (0, 0)))
        self.tracker = TargetTracker(**self.cfg.get("tracker", {}))
        sd = self.cfg.get("size_distance") or {}      # uoc luong khoang cach khi KHONG co camera depth
        self.sd_h = sd.get("real_height_m")
        self.sd_f = sd.get("focal_px")
        self.sd_w = sd.get("calib_width")
        self.model.predict(np.zeros((self.imgsz, self.imgsz, 3), np.uint8), imgsz=self.imgsz,
                           device=self.device, half=self.half, verbose=False)   # khoi dong truoc (warm-up)

    # ---- geometry -------------------------------------------------------
    def _set_frame_size(self, w: int, h: int) -> None:
        """Tu doi intrinsics theo do phan giai anh dang chay."""
        if self._frame_size == (w, h):
            return
        self._frame_size = (w, h)
        fx, fy, cx, cy = self.base_k
        cw, ch = self.calib_size
        sx, sy = w / cw, h / ch
        if abs(sx - sy) < 0.01:                     # cung ti le khung hinh -> scale chinh xac
            self.fx, self.fy, self.cx, self.cy = fx * sx, fy * sy, cx * sx, cy * sy
        else:                                       # khac ti le: chi la uoc luong
            self.fx, self.fy, self.cx, self.cy = fx * sx, fy * sx, w / 2.0, h / 2.0
            print(f"CANH BAO: anh {w}x{h} khac ti le voi intrinsics {cw}x{ch} -> intrinsics chi la uoc luong, "
                  "nen hieu chuan lai o do phan giai nay.")
        self.K = (self.fx, self.fy, self.cx, self.cy)

    def _pixel_to_cam(self, u, v, z):
        return ((u - self.cx) * z / self.fx, (v - self.cy) * z / self.fy, z)

    def _cam_to_robot(self, p):
        x, y, z = p
        axes = np.array([z, -x, -y])  # camera axes -> robot axes
        return tuple(float(v) for v in (self.R_mount @ axes + self.t_mount))

    def _size_distance(self, box, frame_w):
        """Khoang cach tu chieu cao khung: Z = f * H_that / h_pixel. Tra ve (Z, f) hoac None."""
        if not (self.sd_h and self.sd_f):
            return None
        f = float(self.sd_f) * (frame_w / float(self.sd_w) if self.sd_w else 1.0)
        h = box[3] - box[1]
        if h < 8:
            return None
        return f * float(self.sd_h) / h, f

    def _depth_in_box(self, depth_m, box):
        """Du phong khi khong tinh duoc pose: trung vi depth vung giua khung (co bu depth_shift)."""
        H, W = depth_m.shape[:2]
        x1, y1, x2, y2 = box
        w, h = x2 - x1, y2 - y1
        dx, dy = self.depth_shift
        xa, xb = (int(min(max(v + dx, 0), W)) for v in (x1 + w * 0.25, x2 - w * 0.25))
        ya, yb = (int(min(max(v + dy, 0), H)) for v in (y1 + h * 0.25, y2 - h * 0.25))
        patch = depth_m[ya:yb, xa:xb]
        valid = patch[(patch > 0.1) & (patch < 5.0)]
        return float(np.median(valid)) if valid.size > 20 else None

    # ---- main entry -----------------------------------------------------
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
        for b in res.boxes:
            x1, y1, x2, y2 = (float(v) for v in b.xyxy[0].tolist())
            box = (x1 + ox, y1 + oy, x2 + ox, y2 + oy)
            cu, cv_ = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
            d = Detection(self.names[int(b.cls)], float(b.conf), box, (cu, cv_))
            pose = None
            if depth_m is not None and self.geometry_calibrated:
                pose = estimate_block_pose(color_bgr, depth_m, box, self.K, self.R_mount, self.t_mount,
                                           self.block_size, self.sat_min, self.val_min, self.depth_shift)
            if pose is not None:
                d.yaw_deg, d.center_robot, d.size_m, d.pose_src = pose["yaw"], pose["center"], pose["dims"], "depth"
                d.xyz_cam, d.dist_source = pose["surface_cam"], "depth"
            elif depth_m is not None and self.geometry_calibrated:
                z = self._depth_in_box(depth_m, box)
                if z is not None:
                    d.xyz_cam, d.dist_source = self._pixel_to_cam(cu, cv_, z), "depth"
            if d.xyz_cam is None and self.geometry_calibrated:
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
        """Tinh 8 dinh khoi hop (da loc EMA) chieu ve anh, mat truoc va mui ten huong."""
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
        bx, by, bw, bh = cv2.boundingRect(poly)                          # chi tron mau trong vung mat truoc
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
        for k in range(12):                                              # canh khuat: mo, mong (ve truoc)
            if not vis[k]:
                cv2.line(frame, pts[edges[k][0]], pts[edges[k][1]], dim, 1, cv2.LINE_AA)
        for k in range(12):                                              # canh nhin thay: dam (canh tren day hon)
            if vis[k]:
                i, j = edges[k]
                cv2.line(frame, pts[i], pts[j], color, 3 if min(i, j) >= 4 and k < 8 else 2, cv2.LINE_AA)
        if d.arrow_px is not None:                                       # mui ten: phap tuyen mat truoc
            cv2.arrowedLine(frame, ip(d.arrow_px[0]), ip(d.arrow_px[1]), (0, 255, 255), 2, cv2.LINE_AA, tipLength=0.35)

    @staticmethod
    def draw(frame: np.ndarray, dets: list[Detection]) -> np.ndarray:
        for d in dets:
            color = (0, 255, 0) if d.locked else (0, 165, 255)
            if d.cube_px is not None and d.front_idx is not None:
                BlockDetector._draw_cube(frame, d, color)
                ax, ay = BlockDetector._ipt((d.cube_px[:, 0].min(), d.cube_px[:, 1].min()))
            else:                                                        # khong co pose 3D -> khung chu nhat nhu cu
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
