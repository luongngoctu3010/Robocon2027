#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
BR Robot: YOLO nhan dien khoi do + gui tham so chay xuong STM32 qua UDP (1 file).

Goi lenh chay (giong struct HoverboardPacket trong node C++), little-endian, 8 byte:
    uint16 start=0xABCD | int16 angular_mrad_s | int16 linear_mm_s | uint16 checksum = (start+angular+linear)&0xFFFF

Chi can file nay + best.pt.
    pip install ultralytics opencv-python numpy openni

CHAY THU (khong gui UDP):      python3 robot_vision_stm32.py --dry-run
CHAY THAT:                     python3 robot_vision_stm32.py
Webcam thuong (khong depth):   python3 robot_vision_stm32.py --no-depth --focal-px 800 --real-height 0.35

Phim (bam trong cua so camera):
    SPACE = bat / tat cho robot chay (mac dinh TAT)
    Q / ESC = dung xe va thoat

KHONG chay cung luc voi hoverboard_node (ROS2): hai chuong trinh se gui de lenh nhau.
Chuong trinh KHONG tranh vat can.
"""
import argparse
import os
import socket
import struct
import sys
import threading
import time

import cv2
import numpy as np

START_FRAME = 0xABCD
DEFAULT_SDK = (
    "~/Downloads/Orbbec_OpenNI_v2.3.0.86-beta6_linux_release/"
    "OpenNI_2.3.0.86_202210111154_4c8f5aa4_beta6_linux/tools/NiViewer"
)


# ============================================================
# UDP
# ============================================================

def build_packet(speed_mm_s, angular_mrad_s):
    speed_mm_s = int(np.clip(speed_mm_s, -600, 600))
    angular_mrad_s = int(np.clip(angular_mrad_s, -1500, 1500))
    checksum = (START_FRAME + angular_mrad_s + speed_mm_s) & 0xFFFF
    return struct.pack("<HhhH", START_FRAME, angular_mrad_s, speed_mm_s, checksum)


class DriveSender:
    """Gui lenh moi `period` giay o luong rieng.

    Watchdog: neu vong lap nhan dien khong cap nhat lenh qua `stale` giay
    (camera treo, YOLO dung...) thi tu gui 0, 0.
    """

    def __init__(self, ip, port, period=0.02, stale=0.5, dry_run=False):
        self.addr = (ip, port)
        self.period, self.stale, self.dry_run = period, stale, dry_run
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._lock = threading.Lock()
        self._cmd = (0, 0)
        self._stamp = 0.0
        self._stop = threading.Event()
        self._last_error = 0.0
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def set(self, speed, steer):
        with self._lock:
            self._cmd = (int(speed), int(steer))
            self._stamp = time.monotonic()

    def current(self):
        """Lenh thuc su se duoc gui (da tinh watchdog)."""
        with self._lock:
            if time.monotonic() - self._stamp > self.stale:
                return 0, 0
            return self._cmd

    def send_raw(self, payload, addr):
        if self.dry_run:
            return True
        try:
            self.sock.sendto(payload, addr)
            return True
        except OSError as exc:
            if time.monotonic() - self._last_error > 2.0:
                print("[UDP ERROR]", exc)
                self._last_error = time.monotonic()
            return False

    def _run(self):
        while not self._stop.is_set():
            self.send_raw(build_packet(*self.current()), self.addr)
            time.sleep(self.period)

    def close(self):
        self._stop.set()
        self._thread.join(timeout=1.0)
        for _ in range(5):                      # gui lenh dung nhieu lan phong mat goi
            self.send_raw(build_packet(0, 0), self.addr)
            time.sleep(self.period)
        self.sock.close()


# ============================================================
# CAMERA
# ============================================================

class LatestFrame:
    """Doc camera o luong rieng, moi khung chi tra ve 1 lan (khong dung lai anh cu)."""

    def __init__(self, index, width, height):
        backend = cv2.CAP_DSHOW if sys.platform.startswith("win") else cv2.CAP_V4L2
        self.cap = cv2.VideoCapture(index, backend)
        if not self.cap.isOpened():
            raise RuntimeError(f"Khong mo duoc camera so {index}. Thu --camera 0 / 1 / 2.")
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.frame = None
        self.running = True
        self.lock = threading.Lock()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        while self.running:
            ok, frame = self.cap.read()
            if ok:
                with self.lock:
                    self.frame = frame
            else:
                time.sleep(0.005)

    def read(self, timeout=0.3):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                frame, self.frame = self.frame, None
            if frame is not None:
                return frame
            time.sleep(0.002)
        return None

    def release(self):
        self.running = False
        self.thread.join(timeout=1.0)
        if not self.thread.is_alive():
            self.cap.release()


class AstraDepth:
    """Depth cua Astra Pro qua OpenNI2, thu bat registration depth -> color."""

    def __init__(self, sdk_path):
        from openni import openni2
        openni2.initialize(os.path.expanduser(sdk_path))
        self.device = openni2.Device.open_any()
        self.stream = self.device.create_depth_stream()
        self.stream.set_video_mode(openni2.c_api.OniVideoMode(
            pixelFormat=openni2.c_api.OniPixelFormat.ONI_PIXEL_FORMAT_DEPTH_1_MM,
            resolutionX=640, resolutionY=480, fps=30))
        self.stream.set_mirroring_enabled(False)
        self.registered = False
        try:
            mode = openni2.IMAGE_REGISTRATION_DEPTH_TO_COLOR
            if self.device.is_image_registration_mode_supported(mode):
                self.device.set_image_registration_mode(mode)
                self.registered = True
        except Exception as exc:
            print("[ASTRA] Khong bat duoc registration:", exc)
        self.stream.start()
        if self.registered:
            print("[ASTRA] Da bat registration depth -> color (van nen kiem tra bang thuoc)")
        else:
            print("[ASTRA] CANH BAO: khong co registration, ghep depth bang cach co gian -> chi gan dung")

    def read(self):
        frame = self.stream.read_frame()
        try:
            w, h = frame.width, frame.height
            mm = np.frombuffer(frame.get_buffer_as_uint16(), dtype=np.uint16,
                               count=w * h).reshape(h, w).copy()
        finally:
            close = getattr(frame, "close", None)
            if callable(close):
                close()
        return mm.astype(np.float32) / 1000.0


# ============================================================
# NHAN DIEN + KHOANG CACH + DIEU KHIEN
# ============================================================

def distance_from_depth(depth_m, box, color_shape):
    """Trung vi depth o vung giua khung (met). box theo pixel anh mau."""
    ch, cw = color_shape[:2]
    dh, dw = depth_m.shape[:2]
    x1, y1, x2, y2 = box
    w, h = x2 - x1, y2 - y1
    xa, xb = int((x1 + 0.3 * w) * dw / cw), int((x2 - 0.3 * w) * dw / cw)
    ya, yb = int((y1 + 0.3 * h) * dh / ch), int((y2 - 0.3 * h) * dh / ch)
    patch = depth_m[max(ya, 0):max(yb, 0), max(xa, 0):max(xb, 0)]
    valid = patch[(patch > 0.3) & (patch < 5.0)]
    if valid.size < 20 or valid.size < 0.3 * patch.size:
        return None
    return float(np.median(valid))


def distance_from_size(box, frame_w, focal_px, real_height, calib_width):
    h = box[3] - box[1]
    if h < 8:
        return None
    return focal_px * (frame_w / calib_width) * real_height / h


def pick_target(candidates, last_center, gate_px):
    """candidates: list (box, conf). Uu tien khoi dang bam, neu chua co thi lay khoi to nhat."""
    if not candidates:
        return None
    if last_center is None:
        return max(candidates, key=lambda c: (c[0][2] - c[0][0]) * (c[0][3] - c[0][1]))

    def offset(c):
        box = c[0]
        return np.hypot((box[0] + box[2]) / 2 - last_center[0], (box[1] + box[3]) / 2 - last_center[1])

    best = min(candidates, key=offset)
    return best if offset(best) <= gate_px else None


class Follower:
    """Tinh (speed, steer) tu vi tri khoi trong anh va khoang cach."""

    def __init__(self, args):
        self.a = args
        self.reset()

    def reset(self):
        self.hits = 0
        self.near = 0
        self.dist = None
        self.arrived = False

    def update(self, err_x, dist):
        """err_x: -1 (mep trai) .. +1 (mep phai); None neu mat khoi. Tra ve (speed, steer, trang_thai)."""
        a = self.a
        if err_x is None:
            self.reset()
            return 0, 0, "TIM KHOI"
        self.hits += 1
        if dist is None:
            self.dist, self.near = None, 0
            return 0, 0, "KHONG CO KHOANG CACH -> DUNG"
        self.dist = dist if self.dist is None else 0.6 * self.dist + 0.4 * dist
        if self.hits < a.confirm_frames:
            return 0, 0, f"XAC NHAN {self.hits}/{a.confirm_frames}"

        # Dung ngay khi so do tho hoac so da loc nam trong tam dung
        close = min(dist, self.dist) <= a.stop_dist
        self.near = self.near + 1 if close else 0
        if self.near >= 3:
            self.arrived = True
        if self.arrived:
            return 0, 0, "DA DEN"
        if close:
            return 0, 0, "GAN DICH"

        # Positive STM32/UART steer turns right; target right -> steer right.
        steer = 0
        if abs(err_x) > a.deadband:
            steer = a.steer_sign * err_x * a.max_steer

        # Giam toc khi gan dich; lech tam nhieu thi quay tai cho
        ratio = np.clip((self.dist - a.stop_dist) / a.slow_range, 0.0, 1.0)
        speed = a.min_speed + (a.max_speed - a.min_speed) * ratio
        if abs(err_x) > a.turn_only:
            speed = 0
        return int(round(speed)), int(round(steer)), "BAM KHOI"


# ============================================================
# MAIN
# ============================================================

def parse_args(argv=None):
    p = argparse.ArgumentParser(description="YOLO + gui lenh chay cho STM32 qua UDP")
    here = os.path.dirname(os.path.abspath(__file__))
    p.add_argument("--weights", default=os.path.join(here, "best.pt"))
    p.add_argument("--target", default="earth_red", help="ten class trong model")
    p.add_argument("--conf", type=float, default=0.65)
    p.add_argument("--imgsz", type=int, default=320)
    p.add_argument("--device", default="cpu", help="cpu hoac 0 (GPU)")

    p.add_argument("--camera", type=int, default=0)
    p.add_argument("--width", type=int, default=640, help="640x480 cung ty le voi depth")
    p.add_argument("--height", type=int, default=480)
    p.add_argument("--openni-path", default=DEFAULT_SDK)
    p.add_argument("--no-depth", action="store_true")
    p.add_argument("--focal-px", type=float, help="dung voi --no-depth (lay tu calibrate_distance.py)")
    p.add_argument("--calib-width", type=float, help="chieu rong anh luc hieu chuan (mac dinh = --width)")
    p.add_argument("--real-height", type=float, default=0.35)

    p.add_argument("--stm32-ip", default="192.168.10.1")
    p.add_argument("--stm32-port", type=int, default=5005)
    p.add_argument("--earth-ip", default="192.168.1.100", help="dich cua goi b'EARTH' (servo)")
    p.add_argument("--earth-port", type=int, default=5001)
    p.add_argument("--no-earth", action="store_true")
    p.add_argument("--dry-run", action="store_true", help="khong gui UDP")

    # Gia tri UDP theo giao thuc STM32: mm/s va mrad/s.
    p.add_argument("--max-speed", type=int, default=60, help="toc do toi da, mm/s (gioi han firmware: 600)")
    p.add_argument("--min-speed", type=int, default=30)
    p.add_argument("--max-steer", type=int, default=45, help="van toc goc toi da, mrad/s (gioi han firmware: 1500)")
    p.add_argument("--steer-sign", type=int, choices=(1, -1), default=1, help="doi -1 neu xe quay nguoc")
    p.add_argument("--stop-dist", type=float, default=0.8, help="Astra Pro mat depth khi qua gan (~0.6 m)")
    p.add_argument("--slow-range", type=float, default=0.8)
    # The downstream motor controller already applies its PWM start threshold.
    # Keep the software steering deadzone at zero to avoid stacking thresholds.
    p.add_argument("--deadband", type=float, default=0.0)
    p.add_argument("--turn-only", type=float, default=0.45)
    p.add_argument("--confirm-frames", type=int, default=3)
    p.add_argument("--gate-px", type=float, default=120)

    a = p.parse_args(argv)
    if a.no_depth and not a.focal_px:
        p.error("--no-depth can them --focal-px")
    if not 0 <= a.min_speed <= a.max_speed <= 600 or not 0 <= a.max_steer <= 1500:
        p.error("can 0 <= min-speed <= max-speed <= 600 mm/s va 0 <= max-steer <= 1500 mrad/s")
    if a.slow_range <= 0:
        p.error("--slow-range phai > 0")
    return a


def main():
    args = parse_args()

    from ultralytics import YOLO
    if not os.path.isfile(args.weights):
        raise SystemExit(f"Khong tim thay model: {args.weights}")
    model = YOLO(args.weights)
    print("[YOLO] Cac class:", model.names)
    wanted = args.target.strip().lower().replace(" ", "_")
    class_ids = [i for i, n in model.names.items() if str(n).strip().lower().replace(" ", "_") == wanted]
    if not class_ids:
        raise SystemExit(f"Model khong co class '{args.target}'. Chon bang --target.")
    device = int(args.device) if args.device.isdigit() else args.device
    model.predict(np.zeros((args.height, args.width, 3), np.uint8),
                  imgsz=args.imgsz, device=device, verbose=False)      # warm-up

    camera = sender = None
    exit_code = 0
    try:
        depth_cam = None if args.no_depth else AstraDepth(args.openni_path)
        camera = LatestFrame(args.camera, args.width, args.height)
        sender = DriveSender(args.stm32_ip, args.stm32_port, dry_run=args.dry_run)
        print(f"[UDP] Lenh chay -> {args.stm32_ip}:{args.stm32_port}"
              + ("  (DRY-RUN, khong gui)" if args.dry_run else ""))

        follower = Follower(args)
        armed = False
        earth_sent = False
        last_center = None
        last_frame_time = time.monotonic()
        last_print = 0.0
        window = "BR Robot"

        while True:
            color = camera.read()
            if color is None:
                sender.set(0, 0)
                armed = False                      # mat camera -> phai bam SPACE lai
                follower.reset()
                last_center = None
                if time.monotonic() - last_frame_time > 3.0:
                    raise RuntimeError("Mat hinh camera qua 3 giay")
                cv2.waitKey(1)
                continue
            last_frame_time = time.monotonic()
            depth = depth_cam.read() if depth_cam else None
            started = time.monotonic()

            result = model.predict(color, imgsz=args.imgsz, conf=args.conf, classes=class_ids,
                                   device=device, verbose=False)[0]
            candidates = [(tuple(float(v) for v in b.xyxy[0].tolist()), float(b.conf[0]))
                          for b in result.boxes]
            target = pick_target(candidates, last_center, args.gate_px)

            err_x = dist = None
            if target is None:
                last_center = None
            else:
                box = target[0]
                last_center = ((box[0] + box[2]) / 2, (box[1] + box[3]) / 2)
                err_x = (last_center[0] - color.shape[1] / 2) / (color.shape[1] / 2)
                if depth is not None:
                    dist = distance_from_depth(depth, box, color.shape)
                elif args.no_depth:
                    dist = distance_from_size(box, color.shape[1], args.focal_px, args.real_height,
                                              args.calib_width or args.width)

            speed, steer, state = follower.update(err_x, dist)

            if (not args.no_earth and not earth_sent and follower.hits >= args.confirm_frames):
                if sender.send_raw(b"EARTH", (args.earth_ip, args.earth_port)):
                    earth_sent = True
                    print(f"[EARTH] {'(dry-run) ' if args.dry_run else ''}-> {args.earth_ip}:{args.earth_port}")

            # Xu ly qua lau thi lenh da cu -> khong cho chay
            if time.monotonic() - started > sender.stale:
                speed, steer, state = 0, 0, "XU LY CHAM -> DUNG"
            out = (speed, steer) if armed else (0, 0)
            sender.set(*out)

            if time.monotonic() - last_print > 0.5:
                dist_text = f"{follower.dist:.2f} m" if follower.dist is not None else "-"
                print(f"[{'CHAY' if armed else 'TAT '}] {state:<28} dist={dist_text:<7} "
                      f"speed={out[0]:4d} steer={out[1]:4d}")
                last_print = time.monotonic()

            view = color.copy()
            if target is not None:
                x1, y1, x2, y2 = (int(v) for v in target[0])
                cv2.rectangle(view, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.putText(view, f"{args.target} {target[1]:.2f}", (x1, max(y1 - 6, 12)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            lines = [
                ("DANG CHAY (SPACE=tat)" if armed else "DA TAT (SPACE=bat)"),
                state,
                "dist -" if follower.dist is None else f"dist {follower.dist:.2f} m",
                f"gui: speed {out[0]} steer {out[1]}",
                f"tinh: speed {speed} steer {steer}",
            ]
            for i, text in enumerate(lines):
                cv2.putText(view, text, (10, 25 + 24 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                            (0, 255, 255), 2)
            cv2.imshow(window, view)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord(" "):
                armed = not armed
                follower.arrived, follower.near = False, 0
                if not armed:
                    sender.set(0, 0)
            if cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                break

    except KeyboardInterrupt:
        print("\nNhan Ctrl+C, dung xe...")
    except Exception as exc:
        print("[LOI]", exc)
        exit_code = 1
    finally:
        if sender is not None:
            sender.close()                      # dung xe TRUOC khi dong camera
        if camera is not None:
            camera.release()
        cv2.destroyAllWindows()
        print("Da dung.")
        sys.stdout.flush()
        # Cleanup native cua OpenNI tung gay segfault tren may nay -> thoat truc tiep
        os._exit(exit_code)


if __name__ == "__main__":
    main()
