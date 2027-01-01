"""Explicitly enabled Earth mission. Coordinates are in the robot frame."""
from __future__ import annotations

import math
from pathlib import Path
import select
import sys
import threading
import time

from Robocon import build_motion_packet, run_earth


def clamp(value, limit):
    return max(-limit, min(limit, value))


def gripper_control(target_x, target_y, grip_x, grip_y, max_v, max_w):
    """Control a point fixed ahead and left of a differential-drive origin.

    v and w are in m/s and rad/s, with positive w turning left.
    """
    if grip_x <= 0:
        raise ValueError("grip_x must be positive")
    ex, ey = target_x - grip_x, target_y - grip_y
    w = clamp(1.0 * ey / grip_x, max_w)
    v = max(0.0, min(max_v, 0.45 * ex + w * grip_y))
    return v, w


def face_half_extent(size, yaw_deg):
    a = math.radians(yaw_deg)
    return size * 0.5 * (abs(math.cos(a)) + abs(math.sin(a)))


def visual_contact_ready(ex, ey, tolerance):
    """A visual estimate of jaw-to-face alignment, not physical contact."""
    return abs(ex) <= tolerance and abs(ey) <= tolerance


def projected_box(center, yaw, size, K, rotation, translation):
    """Project a floor-standing cube into the RGB image."""
    fx, fy, cx, cy = K
    a = math.radians(yaw)
    c, sn = math.cos(a), math.sin(a)
    pixels = []
    for u in (-size / 2, size / 2):
        for v in (-size / 2, size / 2):
            for z in (0.0, size):
                p = (center[0] + c*u - sn*v, center[1] + sn*u + c*v, z)
                delta = [p[i] - translation[i] for i in range(3)]
                axes = [sum(rotation[j][i] * delta[j] for j in range(3)) for i in range(3)]
                if axes[0] <= 0.05:
                    return None
                pixels.append((cx - fx * axes[1] / axes[0], cy - fy * axes[2] / axes[0]))
    return (min(p[0] for p in pixels), min(p[1] for p in pixels),
            max(p[0] for p in pixels), max(p[1] for p in pixels))


def fit_rgb_box(box, seed, yaw, size, K, rotation, translation, width, height, max_error):
    """Fit a known floor-standing cube to a fully visible RGB bounding box."""
    if (box[0] < 3 or box[1] < 3 or box[2] > width - 3 or box[3] > height - 3
            or box[2] - box[0] < 12 or box[3] - box[1] < 12):
        return None
    def cost(q):
        pred = projected_box(q, q[2], size, K, rotation, translation)
        return sum((a-b)**2 for a, b in zip(pred, box)) if pred else float("inf")
    q = [seed[0], seed[1], yaw]
    best = cost(q)
    # Coordinate descent with decreasing steps. Bound changes from the last
    # reliable estimate to reject unrelated detections.
    for steps in ((0.08, 0.06, 12), (0.04, 0.03, 6), (0.02, 0.015, 3),
                  (0.01, 0.0075, 1.5), (0.005, 0.004, 0.75)):
        for _ in range(5):
            improved = False
            for axis, step in enumerate(steps):
                for sign in (-1, 1):
                    trial = q.copy()
                    trial[axis] += sign * step
                    if (abs(trial[0] - seed[0]) > 0.30 or
                            abs(trial[1] - seed[1]) > 0.15 or abs(trial[2] - yaw) > 25):
                        continue
                    score = cost(trial)
                    if score < best:
                        q, best, improved = trial, score, True
            if not improved:
                break
    if math.sqrt(best / 4) > max_error:
        return None
    return (q[0], q[1], size / 2), q[2]


def validate(cfg):
    if cfg.get("commissioned") is not True:
        raise ValueError("Chưa hiệu chuẩn earth_mission.yaml (commissioned: false)")
    motion = cfg["motion"]
    if motion.get("visual_contact_tolerance_m", 0) <= 0 or motion.get("visual_contact_frames", 0) < 2:
        raise ValueError("Cần cấu hình sai số và số khung xác nhận bằng camera")
    if motion.get("turn_sign") not in (-1, 1):
        raise ValueError("Cần hiệu chuẩn dấu quay BLDC")
    if not 0 < motion["max_linear_mm_s"] <= 60 or not 0 < motion["max_angular_mrad_s"] <= 300:
        raise ValueError("Vận tốc vượt giới hạn bench STM32")
    if cfg["geometry"]["grip_center_x"] <= 0:
        raise ValueError("Tọa độ kẹp x phải dương")
    if not cfg["camera"].get("scan_deg") or 0 not in cfg["camera"]["scan_deg"]:
        raise ValueError("Danh sách góc quét phải chứa 0")
    if cfg["geometry"]["jaw_tip_x"] <= 0 or motion["position_tolerance_m"] <= 0:
        raise ValueError("Tọa độ đầu kẹp và sai số phải hợp lệ")
    center = cfg["camera"]["center_us"]
    slope = cfg["camera"]["us_per_left_degree"]
    if not slope or any(not 1000 <= round(center + slope * a) <= 2000
                        for a in cfg["camera"]["scan_deg"]):
        raise ValueError("Góc quét vượt giới hạn PWM")
    g = cfg["geometry"]
    if not all(isinstance(g.get(k), (int, float)) for k in
               ("held_block_center_x", "held_block_center_y", "held_block_yaw_deg")):
        raise ValueError("Cần đo tâm và góc block khi đã kẹp")
    if not odometry_ready(cfg):
        raise ValueError("Cần hiệu chuẩn encoder và khoảng cách hai bên bánh")


class Link:
    """Motion heartbeat stops when fresh vision data is no longer supplied."""
    def __init__(self, sock, destination, cfg):
        self.sock, self.destination, self.cfg = sock, destination, cfg
        self.lock = threading.Lock()
        self.motion = None
        self.last_frame = 0.0
        self.fault = None
        self.closed = threading.Event()
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self):
        while not self.closed.wait(0.02):
            with self.lock:
                try:
                    if self.motion is not None:
                        if time.monotonic() - self.last_frame > 0.5:
                            self.motion = None
                            self.fault = "Mất dữ liệu thị giác"
                            self.sock.sendto(b"DRIVE_STOP", self.destination)
                        else:
                            self.sock.sendto(build_motion_packet(*self.motion), self.destination)
                except (OSError, RuntimeError) as exc:
                    self.fault = str(exc)
                    self.motion = None
                    self.sock.sendto(b"DRIVE_STOP", self.destination)

    def drive(self, v, w):
        m = self.cfg["motion"]
        with self.lock:
            if self.fault:
                raise RuntimeError(self.fault)
            linear = round(clamp(v * 1000, m["max_linear_mm_s"]))
            angular = round(clamp(w * 1000, m["max_angular_mrad_s"])) * m["turn_sign"]
            if not linear and not angular:
                raise RuntimeError("Lệnh vận tốc quá nhỏ")
            self.motion = (angular, linear)
            self.last_frame = time.monotonic()
            return True

    def stop_drive(self):
        with self.lock:
            self.motion = None
            self.sock.sendto(b"DRIVE_STOP", self.destination)

    def request(self, payload, prefix, timeout=0.7):
        # Discard old telemetry before a request. No other thread receives.
        while True:
            try:
                self.sock.recvfrom(512)
            except BlockingIOError:
                break
        self.sock.sendto(payload, self.destination)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.fault:
                raise RuntimeError(self.fault)
            ready, _, _ = select.select([self.sock], [], [], 0.05)
            if ready:
                data, addr = self.sock.recvfrom(512)
                if addr[0] != self.destination[0]:
                    continue
                msg = data.decode("ascii", errors="replace")
                if msg.startswith(prefix):
                    return msg
                if msg.startswith(("FAULT:", "BENCH_REJECTED:", "CAM_FAULT", "CAM_REJECTED")):
                    raise RuntimeError(msg)
        raise RuntimeError(f"Không nhận được {prefix}")

    def stop_confirmed(self):
        self.stop_drive()
        self.request(b"DRIVE_STOP", "DRIVE_STOP_APPLIED")

    def camera(self, pulse):
        self.request(f"CAM_US:{pulse:04d}".encode(), "CAM_APPLIED")

    def encoders(self):
        msg = self.request(b"SENSORS", "SENSORS:ENC=")
        try:
            counts = tuple(int(v) for v in msg.split("ENC=", 1)[1].split(";", 1)[0].split(","))
        except (ValueError, IndexError) as exc:
            raise RuntimeError("Dữ liệu encoder không hợp lệ") from exc
        if len(counts) != 4:
            raise RuntimeError("Thiếu encoder")
        return counts

    def earth(self, operation):
        self.stop_confirmed()
        if run_earth(self.sock, self.destination, operation):
            raise RuntimeError(f"Chu trình {operation} thất bại")

    def close(self, success):
        self.closed.set()
        self.thread.join(timeout=1)
        self.stop_drive()
        if not success:
            for _ in range(5):
                self.sock.sendto(b"STOP", self.destination)
                time.sleep(0.02)


def odometry_ready(cfg):
    o = cfg.get("odometry") or {}
    signs = o.get("encoder_signs")
    return (isinstance(o.get("counts_per_meter"), (int, float))
            and o["counts_per_meter"] > 0 and isinstance(o.get("track_m"), (int, float))
            and o["track_m"] > 0 and isinstance(signs, list)
            and len(signs) == 4 and all(v in (-1, 1) for v in signs)
            and o.get("max_blind_m", 0) > 0 and o.get("max_blind_seconds", 0) > 0)


def propagate_target(target, yaw, before, after, odom):
    """Transform a stationary target into the new differential-drive frame."""
    delta = [((b - a + 2**31) % 2**32 - 2**31) * sign / odom["counts_per_meter"]
             for a, b, sign in zip(before, after, odom["encoder_signs"])]
    dl, dr = (delta[0] + delta[2]) / 2, (delta[1] + delta[3]) / 2
    d, theta = (dl + dr) / 2, (dr - dl) / odom["track_m"]
    if abs(theta) < 1e-8:
        dx, dy = d, 0.0
    else:
        dx = d * math.sin(theta) / theta
        dy = d * (1 - math.cos(theta)) / theta
    x, y = target[0] - dx, target[1] - dy
    c, sn = math.cos(theta), math.sin(theta)
    return (c * x + sn * y, -sn * x + c * y, target[2]), yaw - math.degrees(theta), abs(d)


def slot_polygon(slot, depth, K, rotation, translation, shift):
    """Project the observed green region into the robot's horizontal plane."""
    import cv2
    import numpy as np

    contour = slot["_contour"]
    mask = np.zeros(depth.shape, dtype=np.uint8)
    cv2.drawContours(mask, [contour.astype(np.int32)], -1, 1, -1)
    ys, xs = np.nonzero(mask)
    if len(xs) > 6000:
        idx = np.linspace(0, len(xs) - 1, 6000).astype(int)
        ys, xs = ys[idx], xs[idx]
    h, w = depth.shape
    dx, dy = shift
    z = depth[np.clip(ys + dy, 0, h - 1), np.clip(xs + dx, 0, w - 1)]
    valid = (z > 0.15) & (z < 5.0)
    if valid.sum() < 100:
        return None
    xs, ys, z = xs[valid], ys[valid], z[valid]
    fx, fy, cx, cy = K
    axes = np.stack([z, -(xs - cx) * z / fx, -(ys - cy) * z / fy], axis=1)
    points = axes @ rotation.T + translation
    hull = cv2.convexHull(points[:, :2].astype(np.float32))
    return hull


def footprint_fits(hull, center, size, yaw_deg):
    import cv2
    if hull is None:
        return False
    a = math.radians(yaw_deg)
    c, sn = math.cos(a), math.sin(a)
    r = size / 2 + 0.01
    return all(cv2.pointPolygonTest(
        hull, (float(center[0] + c*x - sn*y), float(center[1] + sn*x + c*y)), False) >= 0
        for x in (-r, r) for y in (-r, r))


def propagate_polygon(hull, before, after, odom):
    import numpy as np
    points = [propagate_target((float(x), float(y), 0.0), 0.0, before, after, odom)[0][:2]
              for x, y in hull.reshape(-1, 2)]
    return np.asarray(points, dtype=np.float32).reshape(-1, 1, 2)


def run_mission(sock, destination, config_path):
    import numpy as np
    import yaml
    cfg = yaml.safe_load(Path(config_path).read_text())
    validate(cfg)
    vision_dir = Path(__file__).resolve().parent / "br_vision"
    sys.path.insert(0, str(vision_dir))
    from block_detector import BlockDetector, _rot_rpy
    from slot_detector import SlotDetector
    from run_demo import astra_stream, find_openni
    detector = BlockDetector(str(vision_dir / "config.yaml"), initial_model="earth")
    slots = SlotDetector(detector.cfg, base_dir=str(vision_dir))
    g, m, cam = cfg["geometry"], cfg["motion"], cfg["camera"]
    detector.t_mount = np.array([g["camera_x"], g["camera_y"], g["camera_z"]])
    link = Link(sock, destination, cfg)
    stream = None
    success = False
    try:
        link.stop_confirmed()
        angles = list(cam["scan_deg"])
        angle_index = 0
        angle = 0
        def set_camera(a):
            nonlocal angle
            link.stop_confirmed()
            link.camera(round(cam["center_us"] + a * cam["us_per_left_degree"]))
            angle = a
            detector.tracker.reset()
            slots.reset()
            detector.R_mount = _rot_rpy(g["camera_roll_deg"], g["camera_pitch_deg"],
                                         g["camera_yaw_at_center_deg"] + a)
            time.sleep(0.7)

        set_camera(0)
        stream = astra_stream(int(cfg["vision"]["source"]), 640, 480,
                              find_openni(cfg["vision"].get("openni_path"), None))
        phase = "pregrasp"
        phase_start = time.monotonic()
        last_seen = time.monotonic()
        last_scan = time.monotonic()
        stable = 0
        last_target = last_yaw = last_counts = None
        selected_id = None
        rgb_seed = None
        rgb_seed_time = 0.0
        blind_start = None
        blind_distance = 0.0
        last_hull = None
        print("BR: tìm block đỏ.", flush=True)
        for color, depth in stream:
            now = time.monotonic()
            if link.fault:
                raise RuntimeError(link.fault)
            if now - phase_start > m["max_phase_seconds"]:
                raise RuntimeError(f"Hết thời gian ở bước {phase}")
            detector._set_frame_size(color.shape[1], color.shape[0])
            target = None
            yaw = None
            slot = None
            if phase in ("pregrasp", "approach"):
                dets = detector.detect(color, depth)
                red = [d for d in dets if d.locked and "red" in d.cls_name.lower()
                       and d.pose_src == "depth" and d.center_robot is not None
                       and not d.dist_held and d.dist_source == "depth"]
                if phase == "approach":
                    red = [d for d in red if d.track_id == selected_id]
                if red:
                    d = min(red, key=lambda item: item.dist_m)
                    target, yaw = d.center_robot, d.yaw_deg
                    if phase == "approach" and yaw is not None:
                        rgb_seed, rgb_seed_time = target, now
                        rgb_yaw = yaw
                elif phase == "approach" and rgb_seed is not None:
                    vcfg = cfg["vision"]
                    candidates = [d for d in dets if d.track_id == selected_id and d.locked
                                  and "red" in d.cls_name.lower()
                                  and d.conf >= vcfg["rgb_min_conf"]]
                    gap_at_seed = (rgb_seed[0] - face_half_extent(g["block_size_m"], rgb_yaw)
                                   - g["jaw_tip_x"])
                    if (vcfg["rgb_box_fallback"] and candidates and
                            gap_at_seed <= vcfg["rgb_max_gap_m"] and
                            now - rgb_seed_time <= vcfg["rgb_max_seconds"]):
                        d = max(candidates, key=lambda item: item.conf)
                        fitted = fit_rgb_box(d.bbox, rgb_seed, rgb_yaw, g["block_size_m"],
                                             detector.K, detector.R_mount, detector.t_mount,
                                             color.shape[1], color.shape[0], vcfg["rgb_max_error_px"])
                        if fitted:
                            target, yaw = fitted
                            rgb_seed = target
                            rgb_yaw = yaw
            else:
                slot = slots.detect(color, depth, detector.K, detector.R_mount,
                                    detector.t_mount, detector.depth_shift)
                if slot and slot["locked"] and slot["xyz_robot"] is not None:
                    target = slot["xyz_robot"]
            if phase == "place" and target is not None:
                hull = slot_polygon(slot, depth, detector.K, detector.R_mount,
                                    detector.t_mount, detector.depth_shift)
                if hull is None or hull is False:
                    target = None
                else:
                    last_hull = hull
            if phase == "place" and (target is not None or last_target is not None):
                counts = link.encoders()
                if target is not None:
                    last_target, last_yaw, last_counts = target, yaw or 0.0, counts
                    blind_start, blind_distance = None, 0.0
                elif last_target is not None and last_counts is not None:
                    if blind_start is None:
                        blind_start = now
                    before = last_counts
                    last_target, last_yaw, travelled = propagate_target(
                        last_target, last_yaw, before, counts, cfg["odometry"])
                    if phase == "place" and last_hull is not None:
                        last_hull = propagate_polygon(last_hull, before, counts, cfg["odometry"])
                    last_counts = counts
                    blind_distance += travelled
                    if (blind_distance > cfg["odometry"]["max_blind_m"] or
                            now - blind_start > cfg["odometry"]["max_blind_seconds"]):
                        raise RuntimeError("Vượt giới hạn tiếp cận bằng encoder")
                    target, yaw = last_target, last_yaw
            if target is None:
                link.stop_drive()
                stable = 0
                if phase == "approach":
                    raise RuntimeError("Camera mất block khi tiếp cận; đã dừng xe")
                if now - last_seen > 0.6 and now - last_scan > 0.8:
                    angle_index = (angle_index + 1) % len(angles)
                    set_camera(angles[angle_index])
                    last_scan = time.monotonic()
                continue
            last_seen = now
            gx, gy = g["grip_center_x"], g["grip_center_y"]
            if phase in ("pregrasp", "approach"):
                if target[2] < -0.05 or target[2] > 0.32:
                    raise RuntimeError("Độ cao block không phù hợp với block trên sàn")
                if yaw is None:
                    link.stop_drive()
                    stable = 0
                    continue
                gx = g["jaw_tip_x"]
                half = face_half_extent(g["block_size_m"], yaw)
                gap = m["pregrasp_gap_m"] if phase == "pregrasp" else 0.0
                tx, ty = target[0] - half - gap, target[1]
                ex, ey = tx - gx, ty - gy
                if phase == "pregrasp" and math.hypot(ex, ey) <= m["position_tolerance_m"]:
                    stable += 1
                    link.stop_drive()
                    if stable >= 3:
                        selected_id = d.track_id
                        rgb_seed, rgb_yaw, rgb_seed_time = target, yaw, time.monotonic()
                        link.earth("prep")
                        phase = "approach"
                        phase_start = time.monotonic()
                        stable = 0
                        print("BR: kẹp đã hạ và mở, tiến đến tiếp xúc.", flush=True)
                    continue
                if phase == "approach":
                    tol = m["visual_contact_tolerance_m"]
                    if visual_contact_ready(ex, ey, tol):
                        link.stop_drive()
                        stable += 1
                        if stable >= m["visual_contact_frames"]:
                            link.earth("grab")
                            phase = "place"
                            last_target = last_yaw = last_counts = last_hull = None
                            blind_start, blind_distance = None, 0.0
                            phase_start = last_seen = time.monotonic()
                            stable = 0
                            print("BR: camera xác nhận vị trí gắp, đã đóng và nâng theo thời gian.", flush=True)
                        continue
                    if ex <= tol:
                        link.stop_drive()
                        raise RuntimeError("Mặt block đã sát kẹp nhưng chưa căn ngang bằng camera")
            else:
                gx, gy = g["held_block_center_x"], g["held_block_center_y"]
                tx, ty = target[0], target[1]
                ex, ey = tx - gx, ty - gy
                fits = footprint_fits(last_hull, target, g["block_size_m"], g["held_block_yaw_deg"])
                actual_fits = footprint_fits(last_hull, (gx, gy), g["block_size_m"], g["held_block_yaw_deg"])
                if math.hypot(ex, ey) <= m["position_tolerance_m"]:
                    link.stop_drive()
                    stable = stable + 1 if fits and actual_fits else 0
                    if stable >= 3:
                        link.earth("place")
                        success = True
                        print("BR: đã kết thúc chu trình thả theo thời gian.", flush=True)
                        return 0
                    continue
                if not fits:
                    link.stop_drive()
                    stable = 0
                    continue
            stable = 0
            v, w = gripper_control(tx, ty, gx, gy, m["max_linear_mm_s"] / 1000,
                                    m["max_angular_mrad_s"] / 1000)
            if abs(v) < 0.0005 and abs(w) < 0.0005:
                link.stop_drive()
                continue
            link.drive(v, w)
        raise RuntimeError("Luồng camera đã dừng")
    finally:
        link.close(success)
        if stream is not None:
            stream.close()
