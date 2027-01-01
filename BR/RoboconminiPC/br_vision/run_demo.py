"""BR Vision v4.0 (Khong ROS 2): Astra Pro (UVC mau + OpenNI2 depth) -> YOLO ONNX/PT + HSV Green Slot -> UDP STM32F767.

Vi du chay:
  python run_demo.py --astra --source 2                                       # test hien thi tren MiniPC
  python run_demo.py --astra --source 2 --udp 192.168.1.100:5005              # gui JSON xuong STM32
  python run_demo.py --astra --source 2 --udp 192.168.1.100:5005 --udp-format csv --udp-listen 5006
  python run_demo.py --source 0                                               # test nhanh bang webcam laptop

Phim tat tren cua so hien thi:
  [1] PICK_EARTH : chay earth_blocks (tat HSV)
  [2] PICK_SKY   : chay sky_cube (tat HSV)
  [3] PLACE      : tat YOLO -> chi chay HSV + Depth quet o xanh la (FPS toi da khi quay xe)
  [4] BOTH       : chay ca YOLO + o xanh la (de demo/kiem tra)
  [r] Reload nguong mau o xanh tu hsv_green.json
  [ESC] hoac [q] : Thoat an toan

Lenh UDP tu STM32 gui len (neu bat --udp-listen PORT):
  MODE,PICK_EARTH  |  MODE,PICK_SKY  |  MODE,PLACE  |  MODE,BOTH  |  MODE,IDLE
"""
from __future__ import annotations

import argparse
import json
import os
import socket
import sys
import threading
import time
import warnings
from typing import Optional

warnings.filterwarnings("ignore", category=FutureWarning)

import cv2
import numpy as np
import yaml

from block_detector import BlockDetector
from slot_detector import SlotDetector

VERSION = "4.0"
HERE = os.path.dirname(os.path.abspath(__file__))
BITS = 64 if sys.maxsize > 2 ** 32 else 32
DLL_NAMES = ("OpenNI2.dll", "libOpenNI2.so")
VALID_MODES = ("pick_earth", "pick_sky", "place", "both", "idle")


# --------------------------------------------------------------------------- camera
class LatestFrame:
    """Doc camera o luong rieng, luon giu khung MOI NHAT -> khong bi tre hinh khi YOLO xu ly cham."""

    def __init__(self, cap, max_age=0.5):
        self.cap, self.frame, self.stop = cap, None, False
        self.stamp, self.seq, self._last_seq = 0.0, 0, 0
        self.max_age = max_age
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
                self.frame, self.stamp, self.seq = f, time.monotonic(), self.seq + 1

    def read(self, new_only=True, timeout=3.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            with self.lock:
                if self.frame is not None:
                    fresh = time.monotonic() - self.stamp <= self.max_age
                    if fresh and (not new_only or self.seq != self._last_seq):
                        self._last_seq = self.seq
                        return self.frame.copy()
                    if not fresh and not new_only:
                        return None
            time.sleep(0.002)
        return None

    def release(self):
        self.stop = True
        self.th.join(1.0)
        if not self.th.is_alive():
            self.cap.release()


def open_camera(src, width, height):
    backend = cv2.CAP_DSHOW if sys.platform.startswith("win") else cv2.CAP_ANY
    cap = cv2.VideoCapture(int(src), backend)
    if not cap.isOpened():
        raise SystemExit(f"Khong mo duoc camera so {src}. Thu --source 0 / 1 / 2.")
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
    return bool(p) and any(os.path.isfile(os.path.join(p, n)) for n in DLL_NAMES)         and os.path.isdir(os.path.join(p, "OpenNI2", "Drivers"))


_WRONG_ARCH = ({"win32-release", "win32", "x86", "arm", "arm64", "linux"} if BITS == 64
               else {"win64-release", "x64-release", "x64", "arm", "arm64", "linux"})


def _rank(p):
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
        if any(n in files for n in DLL_NAMES) and _openni_ok(cur):
            found.append(cur)
    return found


def find_openni(cli_path, cfg_path):
    for p in (cli_path, cfg_path, os.environ.get("OPENNI2_REDIST")):
        if p:
            if _openni_ok(p):
                return p
            raise SystemExit(f"Duong dan OpenNI2 khong dung: {p}\n"
                             "Thu muc phai chua OpenNI2.dll VA thu muc con OpenNI2\\Drivers.")
    home = os.path.expanduser("~")
    roots = [HERE, r"C:\OpenNI", r"C:\Program Files\OpenNI2", os.path.join(home, "Downloads"),
             os.path.join(home, "Desktop"), os.path.join(home, "Documents"), home]
    deadline = time.time() + 25
    cands = []
    for root in roots:
        if time.time() > deadline:
            break
        if os.path.isdir(root):
            for p in _scan(root, deadline):
                r = _rank(p)
                if r is not None and p not in [c[1] for c in cands]:
                    cands.append((r, p))
            if cands and min(cands)[0] <= 1:
                break
    if cands:
        best = min(cands)[1]
        print(f"Tu tim thay OpenNI2 tai: {best}")
        return best
    raise SystemExit("Khong tu tim thay OpenNI2 (ban 64-bit). Hay cai Orbbec OpenNI SDK hoac truyen --openni-path.")


def astra_stream(cam_index, width, height, openni_path, show_align=False):
    """Astra Pro: anh mau qua UVC (OpenCV) + depth qua OpenNI2, bat D2C neu ho tro."""
    from openni import openni2

    if width * 3 != height * 4:
        raise SystemExit(f"--astra can anh mau ti le 4:3 (vd 640x480) de khop depth, dang yeu cau {width}x{height}.")
    openni2.initialize(openni_path)
    cam = ds = None
    try:
        dev = openni2.Device.open_any()
        ds = dev.create_depth_stream()
        ds.set_video_mode(openni2.c_api.OniVideoMode(
            pixelFormat=openni2.c_api.OniPixelFormat.ONI_PIXEL_FORMAT_DEPTH_1_MM,
            resolutionX=640, resolutionY=480, fps=30))
        ds.set_mirroring_enabled(False)
        try:
            mode = openni2.IMAGE_REGISTRATION_DEPTH_TO_COLOR
            if dev.is_image_registration_mode_supported(mode):
                dev.set_image_registration_mode(mode)
                print("D2C (can depth theo mau): BAT - nen kiem tra lai bang --show-align")
            else:
                print("CANH BAO: thiet bi khong ho tro D2C -> kiem tra --show-align va chinh depth_shift_px.")
        except Exception as e:
            print(f"CANH BAO: khong bat duoc D2C ({e}) -> kiem tra --show-align va chinh depth_shift_px.")
        ds.start()
        cam = LatestFrame(open_camera(cam_index, width, height))
        wait = 3.0
        while True:
            if openni2.wait_for_any_stream([ds], wait) is None:
                print("LOI: mat tin hieu depth.")
                break
            f = ds.read_frame()
            color = cam.read(new_only=False, timeout=wait)
            if color is None:
                print("LOI: mat tin hieu anh mau.")
                break
            wait = 1.0
            d = np.frombuffer(f.get_buffer_as_uint16(), dtype=np.uint16).reshape(f.height, f.width)
            if color.shape[1] * 3 != color.shape[0] * 4:
                raise SystemExit(f"Camera tra anh {color.shape[1]}x{color.shape[0]} (khong phai 4:3). Kiem tra --source.")
            if d.shape != color.shape[:2]:
                d = cv2.resize(d, (color.shape[1], color.shape[0]), interpolation=cv2.INTER_NEAREST)
            d = d.astype(np.float32) * 0.001
            if show_align:
                vis = cv2.applyColorMap(cv2.convertScaleAbs(d, alpha=255 / 3.0), cv2.COLORMAP_JET)
                vis[d <= 0] = 0
                cv2.imshow("align", cv2.addWeighted(color, 0.6, vis, 0.4, 0))
            yield color, d
    finally:
        if cam is not None:
            cam.release()
        if ds is not None:
            ds.stop()
        openni2.unload()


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
    if str(src).isdigit():
        cam = LatestFrame(open_camera(src, width, height))
        try:
            while True:
                f = cam.read()
                if f is None:
                    break
                yield f, None
        finally:
            cam.release()
    else:
        cap = cv2.VideoCapture(src)
        while cap.isOpened():
            ok, frame = cap.read()
            if not ok:
                break
            yield frame, None
        cap.release()


# --------------------------------------------------------------------------- dau ra cho STM32
def pick_target(dets):
    cands = [d for d in dets if d.locked and d.xyz_robot is not None]
    return min(cands, key=lambda d: (d.dist_source != "depth", d.dist_held, d.dist_m)) if cands else None


def _r(values, n=3):
    return [round(float(v), n) for v in values] if values is not None else None


def to_dict(d):
    return {"id": d.track_id, "cls": d.cls_name, "conf": round(d.conf, 3),
            "dist_m": round(d.dist_m, 3), "xyz_robot": _r(d.xyz_robot),
            "yaw_deg": round(d.yaw_deg, 1) if d.yaw_deg is not None else None,
            "center_robot": _r(d.center_robot), "size_m": _r(d.size_m),
            "pose_src": d.pose_src or "none", "dist_source": d.dist_source, "dist_held": d.dist_held}


def build_message(dets, seq, status="ok", mode="pick_earth", slot=None):
    best = pick_target(dets)
    slot_pub = {k: v for k, v in slot.items() if not k.startswith("_")} if slot else None
    return {
        "t": round(time.time(), 3),
        "seq": seq,
        "status": status,
        "mode": mode,
        "target": to_dict(best) if best else None,
        "slot": slot_pub,
        "blocks": [to_dict(d) for d in dets if d.locked and d.xyz_robot is not None],
    }


def format_csv_packet(msg: dict) -> str:
    """Dinh dang ASCII ngan cho STM32 doc truc tiep bang sscanf (khong can thu vien JSON).

    Cac mau goi:
      STOPPED
      PICK,1,earth_red,x,y,z,yaw      (1 = LOCKED; 0 = khong thay -> quay tim)
      PLACE,1,in_center,x,y,z,err_x   (1 = LOCKED; 0 = chua khoa -> quay tim)
      IDLE,0
    """
    if msg["status"] != "ok":
        return "STOPPED\n"
    m = msg["mode"]
    if m == "idle":
        return "IDLE,0\n"
    if m == "place":
        s = msg["slot"]
        if s and s["locked"] and s["xyz_place"] is not None:
            x, y, z = s["xyz_place"]
            ic = 1 if s["in_center"] else 0
            return f"PLACE,1,{ic},{x:.3f},{y:.3f},{z:.3f},{s['err_x_norm']:.3f}\n"
        err = s["err_x_norm"] if s else 0.0
        seen = 1 if s else 0
        return f"PLACE,0,{seen},0.000,0.000,0.000,{err:.3f}\n"
    t = msg["target"]
    if t and t["xyz_robot"] is not None:
        pos = t["center_robot"] or t["xyz_robot"]
        yaw = t["yaw_deg"] if t["yaw_deg"] is not None else 0.0
        return f"PICK,1,{t['cls']},{pos[0]:.3f},{pos[1]:.3f},{pos[2]:.3f},{yaw:.1f}\n"
    return "PICK,0,none,0.000,0.000,0.000,0.0\n"


def poll_stm32_mode(rx_sock: Optional[socket.socket]) -> Optional[str]:
    """Doc lenh chuyen mode tu STM32 qua UDP (non-blocking). VD: 'MODE,PLACE' hoac 'PLACE'."""
    if rx_sock is None:
        return None
    new_mode = None
    while True:
        try:
            data, _ = rx_sock.recvfrom(256)
        except BlockingIOError:
            break
        except OSError:
            break
        txt = data.decode("utf-8", errors="ignore").strip().lower()
        if txt.startswith("mode,"):
            txt = txt.split(",", 1)[1].strip()
        if txt in VALID_MODES:
            new_mode = txt
    return new_mode


def main():
    ap = argparse.ArgumentParser(description=f"BR vision v{VERSION} (No-ROS2)")
    ap.add_argument("--config", default=os.path.join(HERE, "config.yaml"))
    ap.add_argument("--source", default="0", help="so thu tu camera / duong dan anh / video")
    ap.add_argument("--realsense", action="store_true")
    ap.add_argument("--astra", action="store_true", help="Astra Pro: mau (UVC) + depth (OpenNI2)")
    ap.add_argument("--openni-path", default=None, help="thu muc chua OpenNI2.dll (mac dinh: tu dong tim)")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--mode", default="pick_earth", choices=VALID_MODES, help="che do khoi dong")
    ap.add_argument("--udp", default=None, metavar="IP:PORT", help="gui goi tin moi khung qua UDP, vd 192.168.1.100:5005")
    ap.add_argument("--udp-format", default="json", choices=("json", "csv"), help="json (day du) hoac csv (sscanf STM32)")
    ap.add_argument("--udp-listen", type=int, default=None, metavar="PORT", help="cong UDP nhan lenh chuyen mode tu STM32")
    ap.add_argument("--no-show", action="store_true", help="khong ve/hien cua so (nhanh hon khi chay tren robot)")
    ap.add_argument("--show-align", action="store_true", help="--astra: hien anh chong depth len mau de kiem tra")
    ap.add_argument("--print-hz", type=float, default=5.0, help="so lan in ket qua ra terminal moi giay (0 = tat)")
    args = ap.parse_args()
    print(f"BR vision v{VERSION} | mode={args.mode} | udp_format={args.udp_format}")

    udp = addr = None
    if args.udp:
        host, _, port = args.udp.rpartition(":")
        if not host or not port.isdigit():
            raise SystemExit("--udp phai co dang IP:PORT, vd 192.168.1.100:5005")
        udp, addr = socket.socket(socket.AF_INET, socket.SOCK_DGRAM), (host, int(port))

    rx_sock = None
    if args.udp_listen:
        rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        rx_sock.bind(("0.0.0.0", args.udp_listen))
        rx_sock.setblocking(False)
        print(f"Dang lang nghe lenh chuyen mode tu STM32 tai UDP port {args.udp_listen}")

    with open(args.config, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)

    init_model = "sky" if args.mode == "pick_sky" else "earth"
    det = BlockDetector(args.config, initial_model=init_model)
    slot_det = SlotDetector(cfg, base_dir=os.path.dirname(os.path.abspath(args.config)))

    if args.astra:
        stream = astra_stream(int(args.source), args.width, args.height,
                              find_openni(args.openni_path, cfg.get("openni_path")), args.show_align)
    elif args.realsense:
        stream = realsense_stream()
    else:
        stream = opencv_stream(args.source, args.width, args.height)

    def send(msg):
        if udp:
            try:
                payload = format_csv_packet(msg).encode() if args.udp_format == "csv"                     else json.dumps(msg, separators=(",", ":")).encode()
                udp.sendto(payload, addr)
            except OSError as e:
                print(f"Loi gui UDP: {e}")

    mode = args.mode

    def switch_mode(new_mode: str):
        nonlocal mode
        if new_mode == mode:
            return
        if new_mode == "pick_earth":
            if not det.set_active_model("earth"):
                return
            slot_det.reset()
        elif new_mode == "pick_sky":
            if not det.set_active_model("sky"):
                return
            slot_det.reset()
        elif new_mode in ("place", "both", "idle"):
            slot_det.reset()
        mode = new_mode
        print(f"--> Chuyen mode: {mode.upper()}")

    seq, fps, last, last_print = 0, 0.0, time.monotonic(), 0.0
    try:
        for color, depth in stream:
            remote_mode = poll_stm32_mode(rx_sock)
            if remote_mode:
                switch_mode(remote_mode)

            det._set_frame_size(color.shape[1], color.shape[0])
            dets = det.detect(color, depth) if mode in ("pick_earth", "pick_sky", "both") else []
            slot = slot_det.detect(color, depth, det.K, det.R_mount, det.t_mount, det.depth_shift)                 if mode in ("place", "both") else None

            seq += 1
            msg = build_message(dets, seq, mode=mode, slot=slot)
            send(msg)

            now = time.monotonic()
            has_info = bool(msg["target"]) or bool(msg["slot"])
            if args.print_hz > 0 and has_info and now - last_print >= 1.0 / args.print_hz:
                if args.udp_format == "csv":
                    print(format_csv_packet(msg).strip())
                else:
                    print(json.dumps({"mode": mode, "target": msg["target"], "slot": msg["slot"]}))
                last_print = now

            inst = 1.0 / max(now - last, 1e-6)
            fps = 0.9 * fps + 0.1 * inst if fps else inst
            last = now
            if args.no_show:
                if seq % 60 == 0:
                    print(f"{fps:.1f} FPS | mode={mode}")
                continue

            out = det.draw(color.copy(), dets)
            if mode in ("place", "both"):
                out = slot_det.draw(out, slot)
            cv2.putText(out, f"{fps:.1f} FPS | {mode.upper()} [1:Earth 2:Sky 3:Slot 4:Both r:Reload]",
                        (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (255, 255, 0), 2)
            cv2.imshow("BR vision v4.0", out)

            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q")):
                break
            elif key == ord("1"):
                switch_mode("pick_earth")
            elif key == ord("2"):
                switch_mode("pick_sky")
            elif key == ord("3"):
                switch_mode("place")
            elif key == ord("4"):
                switch_mode("both")
            elif key == ord("r"):
                slot_det.reload_hsv(quiet=False)
    except KeyboardInterrupt:
        pass
    finally:
        send(build_message([], seq + 1, status="stopped", mode=mode))
        if rx_sock:
            rx_sock.close()
        if udp:
            udp.close()
        stream.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
