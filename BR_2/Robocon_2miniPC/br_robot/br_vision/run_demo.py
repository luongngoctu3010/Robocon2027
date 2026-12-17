"""Chay BR block detector: anh, video, webcam, Astra Pro (mau + depth) hoac Intel RealSense.

Vi du:
  python run_demo.py --astra --source 2         # Astra Pro: mau (UVC) + depth (OpenNI2)  <- cach chinh
  python run_demo.py --source 1                 # chi anh mau (uoc luong khoang cach theo kich thuoc khung)
  python run_demo.py --source test.jpg | video.mp4
  python run_demo.py --realsense
"""
import argparse
import json
import os
import struct
import subprocess
import sys
import threading
import time
import warnings

warnings.filterwarnings("ignore", category=FutureWarning)

import cv2
import numpy as np
import yaml

from block_detector import BlockDetector

VERSION = "3.0"
HERE = os.path.dirname(os.path.abspath(__file__))
BITS = 64 if sys.maxsize > 2 ** 32 else 32
DLL_NAMES = ("OpenNI2.dll", "libOpenNI2.so")


# --------------------------------------------------------------------------- camera
class LatestFrame:
    """Doc camera o luong rieng, luon giu khung MOI NHAT -> khong bi tre hinh khi YOLO xu ly cham."""

    def __init__(self, cap):
        self.cap, self.frame, self.stop = cap, None, False
        self.lock = threading.Lock()
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()

    def _run(self):
        while not self.stop:
            ok, f = self.cap.read()
            if not ok:
                time.sleep(0.005)
                continue
            with self.lock:
                self.frame = f

    def read(self, new_only=True, timeout=3.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            with self.lock:
                f = self.frame
                if new_only:
                    self.frame = None
            if f is not None:
                return f
            time.sleep(0.002)
        return None

    def release(self):
        self.stop = True
        self.th.join(1.0)
        self.cap.release()


def open_camera(src, width, height):
    backend = cv2.CAP_DSHOW if sys.platform.startswith("win") else cv2.CAP_ANY
    cap = cv2.VideoCapture(int(src), backend)
    if not cap.isOpened():
        raise SystemExit(f"Khong mo duoc camera so {src}. Thu --source 0 / 1 / 2 (so thu tu tuy may).")
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    aw, ah = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print(f"Camera dang chay {aw}x{ah}" + ("" if (aw, ah) == (width, height)
          else f"  (CANH BAO: yeu cau {width}x{height} - khac voi luc hieu chuan!)"))
    return cap


# --------------------------------------------------------------------------- OpenNI2
def _openni_ok(p):
    return bool(p) and any(os.path.isfile(os.path.join(p, n)) for n in DLL_NAMES) \
        and os.path.isdir(os.path.join(p, "OpenNI2", "Drivers"))


def _astra_driver_ok(p):
    drivers = os.path.join(p, "OpenNI2", "Drivers")
    return os.path.isfile(os.path.join(drivers, "liborbbec.so")) and \
        os.path.isfile(os.path.join(drivers, "orbbec.ini"))


# Chi loai bo cac thu muc sai he dieu hanh/kien truc; Linux hop le co ten "linux".
if sys.platform.startswith("win"):
    _WRONG_ARCH = ({"win32-release", "win32", "x86"} if BITS == 64
                   else {"win64-release", "x64-release", "x64"})
else:
    _WRONG_ARCH = {"win32-release", "win64-release", "win32", "win64"}


def _rank(p):
    """Cang nho cang uu tien. None = khong dung duoc."""
    comps = {c.lower() for c in os.path.normpath(p).split(os.sep)}
    if comps & _WRONG_ARCH:
        return None
    s = 5
    if "niviewer" in comps:
        s = 0
    elif "samples" in comps and "bin" in comps:
        s = 1
    elif "win64-release" in comps or "x64-release" in comps:
        s = 2
    if "thirdparty" in comps:
        s += 5
    return s


def _scan(root, deadline, max_depth=7):
    skip = {"site-packages", "appdata", "node_modules", ".git", "windows", "$recycle.bin"}
    found = []
    root = os.path.abspath(root)
    base = root.count(os.sep)
    for cur, dirs, files in os.walk(root):
        if time.time() > deadline:
            break
        if cur.count(os.sep) - base >= max_depth:
            dirs[:] = []
        dirs[:] = [d for d in dirs if d.lower() not in skip]
        if any(n in files for n in DLL_NAMES) and _openni_ok(cur) and \
                (not sys.platform.startswith("linux") or _astra_driver_ok(cur)):
            found.append(cur)
    return found


def find_openni(cli_path, cfg_path):
    """Thu tu: --openni-path > config.yaml (openni_path) > bien moi truong OPENNI2_REDIST > tu dong tim."""
    for p in (cli_path, cfg_path, os.environ.get("OPENNI2_REDIST")):
        if p:
            if _openni_ok(p):
                if sys.platform.startswith("linux") and not _astra_driver_ok(p):
                    raise SystemExit(f"OpenNI2 co tai {p} nhung thieu driver Astra Pro.\n"
                                     "Can OpenNI2/Drivers/liborbbec.so va orbbec.ini.\n"
                                     "OpenNI2 he thong voi PS1080/PSLink khong dieu khien duoc Astra (USB 2bc5:0403).")
                return p
            if sys.platform.startswith("linux"):
                raise SystemExit(f"Duong dan OpenNI2 khong hop le: {p}\n"
                                 "Can libOpenNI2.so va thu muc OpenNI2/Drivers.")
            raise SystemExit(f"Duong dan OpenNI2 khong dung: {p}\n"
                             "Can OpenNI2.dll va thu muc OpenNI2\\Drivers.")
    home = os.path.expanduser("~")
    system_roots = ["/usr/lib/x86_64-linux-gnu", "/usr/lib/aarch64-linux-gnu",
                    "/usr/lib/arm-linux-gnueabihf", "/usr/local/lib"]
    for p in system_roots:
        if _openni_ok(p) and _astra_driver_ok(p):
            print(f"Tu dung OpenNI2 he thong tai: {p}")
            return p
    roots = system_roots + [HERE, r"C:\OpenNI", r"C:\Program Files\OpenNI2", os.path.join(home, "Downloads"),
             os.path.join(home, "Desktop"), os.path.join(home, "Documents"), home]
    deadline = time.time() + 25                      # tim toi da 25 giay
    cands = []
    for root in roots:
        if time.time() > deadline:
            break
        if os.path.isdir(root):
            for p in _scan(root, deadline):
                r = _rank(p)
                if r is not None and p not in [c[1] for c in cands]:
                    cands.append((r, p))
            if cands and min(cands)[0] <= 1:         # da thay thu muc rat hop ly -> dung luon
                break
    if cands:
        best = min(cands)[1]
        print(f"Tu tim thay OpenNI2 tai: {best}")
        return best
    if sys.platform.startswith("linux"):
        raise SystemExit("Khong tim thay OpenNI2 kem driver Astra Pro. Can OpenNI2/Drivers/liborbbec.so va orbbec.ini.\n"
                         "Tai OpenNI SDK Linux cua Orbbec, giai nen, roi chay lai run_robot.sh.")
    raise SystemExit("Khong tu tim thay OpenNI2 (ban 64-bit). Hay cai/giai nen Orbbec OpenNI SDK roi chay lai voi\n"
                     '  --openni-path "<thu muc co OpenNI2.dll va thu muc OpenNI2\\Drivers>"\n'
                     "Goi y: chay  python check_setup.py  hoac xem HUONG_DAN.md muc 7.")


class DepthProc:
    """Chay depth_worker.py trong tien trinh rieng, giu khung depth MOI NHAT.
    Neu tien trinh phu chet truoc khi co khung dau tien (loi bo nho ngau nhien cua driver) -> chay lai toi 6 lan."""

    def __init__(self, openni_path, worker=None, retries=6):
        self.worker = worker or os.path.join(HERE, "depth_worker.py")
        self.path, self.retries = openni_path, retries
        self.proc = None
        self.frame, self.count, self.dead = None, 0, False
        self.cv = threading.Condition()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        try:
            for attempt in range(self.retries):
                env = dict(os.environ)       # uu tien libOpenNI2.so cua SDK Orbbec, tranh ban /usr/lib (apt) bi lan vao
                env["LD_LIBRARY_PATH"] = self.path + (":" + env["LD_LIBRARY_PATH"] if env.get("LD_LIBRARY_PATH") else "")
                native = os.path.join(HERE, "depth_dump")     # ban C++ (on dinh) uu tien hon ban Python
                cmd = [native] if os.path.isfile(native) else [sys.executable, self.worker, self.path]
                self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, env=env)
                self._pump(self.proc.stdout)
                self.proc.wait()
                if self.count > 0 or self.dead:          # da chay duoc roi -> khong tu chay lai
                    break
                print(f"[depth] tien trinh depth chet luc khoi dong, thu lai ({attempt + 1}/{self.retries})...")
                time.sleep(0.5)
        finally:
            with self.cv:
                self.dead = True
                self.cv.notify_all()

    def _pump(self, rd):
        while True:
            h = rd.read(8)
            if len(h) < 8:
                return
            w, hh = struct.unpack("<II", h)
            buf = rd.read(w * hh * 2)
            if len(buf) < w * hh * 2:
                return
            d = np.frombuffer(buf, dtype=np.uint16).reshape(hh, w)
            with self.cv:
                self.frame, self.count = d, self.count + 1
                self.cv.notify_all()

    def read(self, last=0, timeout=10.0):
        """Cho khung depth moi hon `last`. Tra (khung, so_thu_tu) hoac (None, last) neu loi/het gio."""
        with self.cv:
            self.cv.wait_for(lambda: self.count > last or self.dead, timeout)
            if self.count > last:
                return self.frame, self.count
        return None, last

    def close(self):
        self.dead = True
        try:
            self.proc.kill()
            self.proc.wait(2)
        except Exception:
            pass


def astra_stream(cam_index, width, height, openni_path):
    """Astra Pro: anh mau qua UVC (OpenCV) + depth qua OpenNI2 (trong tien trinh phu)."""
    dp = DepthProc(openni_path)
    cam = LatestFrame(open_camera(cam_index, width, height))
    last = 0
    try:
        while True:
            d, last = dp.read(last)                      # cho khung depth moi (~30 Hz)
            if d is None:
                print("Khong nhan duoc depth (tien trinh depth_worker da dung, xem loi o tren).")
                break
            color = cam.read(new_only=False)             # khung mau moi nhat
            if color is None:
                print("Khong nhan duoc anh mau tu camera.")
                break
            d = cv2.resize(d, (color.shape[1], color.shape[0]), interpolation=cv2.INTER_NEAREST)
            yield color, d.astype(np.float32) / 1000.0   # mm -> m
    finally:
        cam.release()
        dp.close()


def realsense_stream():
    import pyrealsense2 as rs

    pipe, cfg = rs.pipeline(), rs.config()
    cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    prof = pipe.start(cfg)
    scale = prof.get_device().first_depth_sensor().get_depth_scale()
    align = rs.align(rs.stream.color)
    try:
        while True:
            fr = align.process(pipe.wait_for_frames())
            c, d = fr.get_color_frame(), fr.get_depth_frame()
            if not c or not d:
                continue
            yield np.asanyarray(c.get_data()), np.asanyarray(d.get_data()).astype(np.float32) * scale
    finally:
        pipe.stop()


def opencv_stream(src, width, height):
    if isinstance(src, str) and src.lower().endswith((".jpg", ".jpeg", ".png", ".bmp")):
        img = cv2.imread(src)
        if img is None:
            raise SystemExit(f"Khong doc duoc anh: {src}")
        while True:
            yield img.copy(), None
    if str(src).isdigit():                                # webcam: doc o luong rieng
        cam = LatestFrame(open_camera(src, width, height))
        try:
            while True:
                f = cam.read()
                if f is None:
                    break
                yield f, None
        finally:
            cam.release()
    else:                                                 # file video: doc tuan tu
        cap = cv2.VideoCapture(src)
        while cap.isOpened():
            ok, frame = cap.read()
            if not ok:
                break
            yield frame, None
        cap.release()


# --------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=f"BR vision v{VERSION}")
    ap.add_argument("--config", default=os.path.join(HERE, "config.yaml"))
    ap.add_argument("--source", default="0", help="so thu tu camera / duong dan anh / video")
    ap.add_argument("--realsense", action="store_true")
    ap.add_argument("--astra", action="store_true", help="Astra Pro: mau (UVC) + depth (OpenNI2)")
    ap.add_argument("--openni-path", default=None, help="thu muc chua OpenNI2.dll (mac dinh: tu dong tim)")
    ap.add_argument("--width", type=int, default=640, help="phai giong do phan giai khai bao intrinsics")
    ap.add_argument("--height", type=int, default=480)
    args = ap.parse_args()
    print(f"BR vision v{VERSION}")

    with open(args.config, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    det = BlockDetector(args.config)
    if args.astra:
        stream = astra_stream(int(args.source), args.width, args.height,
                              find_openni(args.openni_path, cfg.get("openni_path")))
    elif args.realsense:
        stream = realsense_stream()
    else:
        stream = opencv_stream(args.source, args.width, args.height)

    fps, last = 0.0, time.time()
    for color, depth in stream:
        dets = det.detect(color, depth)
        # Thong diep cho khau dieu huong: chi gui muc tieu da LOCK va co toa do 3D
        msg = [{"id": d.track_id, "cls": d.cls_name, "conf": round(d.conf, 3),
                "dist_m": round(d.dist_m, 3) if d.dist_m is not None else None,
                "xyz_robot": d.xyz_robot,
                "yaw_deg": round(d.yaw_deg, 1) if d.yaw_deg is not None else None,
                "center_robot": [round(v, 3) for v in d.center_robot] if d.center_robot else None,
                "size_m": [round(v, 3) for v in d.size_m] if d.size_m else None,
                "pose_src": d.pose_src or "2d", "dist_source": d.dist_source}
               for d in dets if d.locked and d.xyz_robot is not None]
        if msg:
            print(json.dumps(msg))
        now = time.time()
        fps = 0.9 * fps + 0.1 / max(now - last, 1e-6) if fps else 1.0 / max(now - last, 1e-6)
        last = now
        out = det.draw(color, dets)
        cv2.putText(out, f"{fps:.1f} FPS", (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
        cv2.imshow("BR vision", out)
        if cv2.waitKey(1) & 0xFF == 27:  # ESC
            break
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
    sys.stdout.flush()
    os._exit(0)   # thoat thang, tranh crash luc don dep thu vien OpenNI2 tren Linux
