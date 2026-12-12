#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""BR robot: nhan dien khoi do (YOLO + depth) VA quay / chay banh theo khoi (UDP -> STM32).

  ./run_robot.sh --dry-run          # chay thu, khong gui UDP
  ./run_robot.sh                    # che do "turn": chi xoay tai cho cho thang vao khoi
  ./run_robot.sh --mode follow      # xoay + tien den khoi roi dung
  ./run_robot.sh --search-steer 20  # mat khoi thi xoay cham de tim (toi da --search-timeout giay)

Phim (trong cua so camera):  SPACE = bat/tat banh (mac dinh TAT),  Q/ESC = dung va thoat.

Dung lai: nhan dien/pose tu block_detector.py, doc depth tu run_demo.py (tien trinh depth_dump),
goi UDP tu robot_vision_stm32.py. KHONG chay cung luc voi hoverboard_node. KHONG tranh vat can.
"""
import argparse
import math
import os
import sys
import threading
import time

import cv2
import yaml

from block_detector import BlockDetector
from robot_vision_stm32 import DriveSender
from run_demo import DepthProc, find_openni, open_camera

HERE = os.path.dirname(os.path.abspath(__file__))


class FreshCamera:
    """Doc anh mau o luong rieng. Anh cu qua max_age giay thi coi nhu mat camera (khong lai xe theo anh cu)."""

    def __init__(self, cap, max_age=0.5):
        self.cap, self.max_age = cap, max_age
        self.frame, self.stamp, self.running = None, 0.0, True
        self.lock = threading.Lock()
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()

    def _run(self):
        while self.running:
            ok, f = self.cap.read()
            if ok:
                with self.lock:
                    self.frame, self.stamp = f, time.monotonic()
            else:
                time.sleep(0.005)

    def read(self, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                if self.frame is not None and time.monotonic() - self.stamp <= self.max_age:
                    return self.frame.copy()
            time.sleep(0.002)
        return None

    def release(self):
        self.running = False
        self.th.join(1.0)
        if not self.th.is_alive():
            self.cap.release()


def astra_frames(cam_index, openni_path):
    """(mau 640x480, depth met). Ket thuc khi mat camera mau hoac depth."""
    depth_proc = DepthProc(openni_path)
    cam = None
    try:
        cam = FreshCamera(open_camera(cam_index, 640, 480))
        last, wait = 0, 15.0                       # lan dau cho lau (driver co the phai khoi dong lai)
        while True:
            d, last = depth_proc.read(last, timeout=wait)
            if d is None:
                print("[LOI] mat tin hieu depth")
                return
            color = cam.read(timeout=3.0 if wait > 1 else 0.5)
            if color is None:
                print("[LOI] mat tin hieu anh mau")
                return
            wait = 1.0
            if d.shape != color.shape[:2]:
                if color.shape[1] * 3 != color.shape[0] * 4:
                    print(f"[LOI] anh mau {color.shape[1]}x{color.shape[0]} khong phai 4:3, kiem tra --source")
                    return
                d = cv2.resize(d, (color.shape[1], color.shape[0]), interpolation=cv2.INTER_NEAREST)
            yield color, d.astype("float32") / 1000.0
    finally:
        if cam is not None:
            cam.release()
        depth_proc.close()


class Controller:
    """Chon 1 khoi de bam va tinh (speed, steer).

    bearing: goc tu truc tien cua robot den khoi (do), duong = khoi ben TRAI.
    """

    def __init__(self, args):
        self.a = args
        self.reset()

    def reset(self):
        self.target_id = None
        self.near = 0
        self.arrived = False
        self.last_seen = None
        self.search_start = None

    def pick(self, dets):
        """Giu nguyen khoi dang bam; mat khoi do thi chon khoi LOCK gan nhat."""
        locked = [d for d in dets if d.locked]
        for d in locked:
            if d.track_id == self.target_id:
                return d
        if not locked:
            return None
        best = min(locked, key=lambda d: d.dist_m if d.dist_m is not None else 99.0)
        self.target_id, self.near, self.arrived = best.track_id, 0, False
        return best

    @staticmethod
    def measure(d, det):
        """(goc do, khoang cach ngang tu goc robot toi be mat khoi hoac None)."""
        if d.xyz_robot is not None and d.dist_source == "depth":
            x, y = d.xyz_robot[0], d.xyz_robot[1]
            return math.degrees(math.atan2(y, x)), math.hypot(x, y)
        yaw_mount = float(det.cfg["mount"]["yaw"])          # khong co depth: goc tu pixel
        return math.degrees(math.atan2(det.cx - d.center_px[0], det.fx)) + yaw_mount, None

    def update(self, dets, det, now):
        """Tra ve (speed, steer, trang_thai, khoi_dang_bam)."""
        a = self.a
        d = self.pick(dets)
        if d is None:
            if self.arrived:                                # da den noi -> dung yen, khong xoay tim nua
                return 0, 0, "DA DEN", None
            self.near = 0
            if self.last_seen is None:
                self.last_seen = now
            if not a.search_steer or now - self.last_seen < a.search_delay or dets:
                return 0, 0, "CHO KHOI", None
            if self.search_start is None:
                self.search_start = now
            if now - self.search_start > a.search_timeout:
                return 0, 0, "TIM QUA LAU -> DUNG", None
            return 0, a.steer_sign * a.search_steer, "XOAY TIM KHOI", None

        self.last_seen, self.search_start = now, None
        bearing, dist = self.measure(d, det)

        steer = 0
        if abs(bearing) > a.deadband_deg:
            k = min(abs(bearing) / a.full_steer_deg, 1.0)
            mag = a.min_steer + (a.max_steer - a.min_steer) * k
            steer = int(round(a.steer_sign * math.copysign(mag, bearing)))

        if a.mode == "turn":
            return 0, steer, "XOAY VAO KHOI" if steer else "DA THANG KHOI", d

        if dist is None:
            self.near = 0
            return 0, 0, "KHONG CO DEPTH -> DUNG", d
        close = dist <= a.stop_dist
        self.near = self.near + 1 if close else 0
        self.arrived = self.arrived or self.near >= 3
        if self.arrived:
            return 0, 0, "DA DEN", d
        if close:
            return 0, 0, "GAN DICH", d
        if abs(bearing) > a.turn_only_deg:
            return 0, steer, "LECH NHIEU -> XOAY", d
        ratio = min(max((dist - a.stop_dist) / a.slow_range, 0.0), 1.0)
        speed = a.min_speed + (a.max_speed - a.min_speed) * ratio
        return int(round(a.speed_sign * speed)), steer, "TIEN DEN KHOI", d


def parse_args(argv=None):
    p = argparse.ArgumentParser(description="BR robot: nhan dien khoi + dieu khien banh")
    p.add_argument("--config", default=os.path.join(HERE, "config.yaml"))
    p.add_argument("--source", default="0", help="so camera mau cua Astra")
    p.add_argument("--openni-path", default=None)
    p.add_argument("--stm32-ip", default="192.168.10.1")
    p.add_argument("--stm32-port", type=int, default=5005)
    p.add_argument("--earth-ip", default="192.168.1.100")
    p.add_argument("--earth-port", type=int, default=5001)
    p.add_argument("--no-earth", action="store_true")
    p.add_argument("--dry-run", action="store_true", help="khong gui UDP")
    p.add_argument("--mode", choices=("turn", "follow"), default="turn")
    p.add_argument("--max-speed", type=int, default=45, help="toc do toi da, mm/s (gioi han firmware: 600)")
    p.add_argument("--min-speed", type=int, default=25, help="toc do toi thieu, mm/s")
    p.add_argument("--max-steer", type=int, default=35, help="van toc goc toi da, mrad/s (gioi han firmware: 1500)")
    p.add_argument("--min-steer", type=int, default=15, help="van toc goc toi thieu, mrad/s")
    p.add_argument("--speed-sign", type=int, choices=(1, -1), default=1, help="-1 neu xe chay lui")
    p.add_argument("--steer-sign", type=int, choices=(1, -1), default=1, help="-1 neu xe xoay nguoc")
    p.add_argument("--deadband-deg", type=float, default=4.0)
    p.add_argument("--full-steer-deg", type=float, default=25.0)
    p.add_argument("--turn-only-deg", type=float, default=15.0)
    p.add_argument("--stop-dist", type=float, default=0.8)
    p.add_argument("--slow-range", type=float, default=0.8)
    p.add_argument("--search-steer", type=int, default=0, help="0 = khong tu xoay tim")
    p.add_argument("--search-delay", type=float, default=1.0)
    p.add_argument("--search-timeout", type=float, default=10.0)
    a = p.parse_args(argv)
    if not 0 <= a.min_speed <= a.max_speed <= 600:
        p.error("can 0 <= min-speed <= max-speed <= 600 mm/s")
    if not 0 <= a.min_steer <= a.max_steer <= 1500 or not 0 <= a.search_steer <= 1500:
        p.error("can 0 <= min-steer <= max-steer <= 1500 va 0 <= search-steer <= 1500 mrad/s")
    if a.slow_range <= 0 or a.full_steer_deg <= 0:
        p.error("--slow-range va --full-steer-deg phai > 0")
    return a


def main(argv=None, frames=None):
    args = parse_args(argv)
    with open(args.config, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    det = BlockDetector(args.config)
    if frames is None:
        frames = astra_frames(int(args.source), find_openni(args.openni_path, cfg.get("openni_path")))

    sender = DriveSender(args.stm32_ip, args.stm32_port, dry_run=args.dry_run)
    print(f"[UDP] -> {args.stm32_ip}:{args.stm32_port}  che do {args.mode}" + ("  (DRY-RUN)" if args.dry_run else ""))
    ctrl = Controller(args)
    armed = earth_sent = False
    fps, last, last_print = 0.0, time.monotonic(), 0.0
    window, code = "BR robot", 0
    try:
        for color, depth in frames:
            started = time.monotonic()
            dets = det.detect(color, depth)
            speed, steer, state, target = ctrl.update(dets, det, started)
            if target is not None and not earth_sent and not args.no_earth:
                if sender.send_raw(b"EARTH", (args.earth_ip, args.earth_port)):
                    earth_sent = True
                    print("[EARTH] da gui")
            now = time.monotonic()
            if now - started > sender.stale:                # ket qua da cu
                speed, steer, state = 0, 0, "XU LY CHAM -> DUNG"
            out = (speed, steer) if armed else (0, 0)
            sender.set(*out)

            inst = 1.0 / max(now - last, 1e-6)
            fps = 0.9 * fps + 0.1 * inst if fps else inst
            last = now
            if now - last_print > 0.5:
                print(f"[{'CHAY' if armed else 'TAT '}] {state:<24} speed={out[0]:4d} steer={out[1]:4d} {fps:4.1f} FPS")
                last_print = now

            view = det.draw(color, dets)
            if target is not None:
                cv2.circle(view, (int(target.center_px[0]), int(target.center_px[1])), 8, (255, 0, 255), -1)
            lines = ["DANG CHAY (SPACE=tat)" if armed else "DA TAT (SPACE=bat)", f"{args.mode}: {state}",
                     f"gui speed {out[0]} steer {out[1]} | tinh {speed} {steer}", f"{fps:.1f} FPS"]
            for i, text in enumerate(lines):
                cv2.putText(view, text, (10, view.shape[0] - 80 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                            (0, 255, 255), 2)
            cv2.imshow(window, view)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord(" "):
                armed = not armed
                ctrl.reset()
                if not armed:
                    sender.set(0, 0)
            if cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                break
        else:
            code = 1                                        # luong camera tu ket thuc = loi
    except KeyboardInterrupt:
        print("\nCtrl+C -> dung xe")
    except Exception as exc:                                # moi loi deu phai dung xe
        import traceback
        traceback.print_exc()
        print("[LOI]", exc)
        code = 1
    finally:
        sender.close()                                      # DUNG XE truoc, dong camera sau
        if hasattr(frames, "close"):
            frames.close()
        cv2.destroyAllWindows()
        print("Da dung.")
    return code


if __name__ == "__main__":
    rc = main()
    sys.stdout.flush()
    os._exit(rc)                                            # tranh crash luc don dep OpenNI2 tren Linux
