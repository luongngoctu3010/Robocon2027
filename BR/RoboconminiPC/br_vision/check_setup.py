"""Kiem tra nhanh moi truong truoc khi chay BR vision v4.0.

  python check_setup.py

Kiem tra: Python, thu vien (gom onnxruntime), cac file ma nguon + model earth_blocks/sky_cube,
driver OpenNI2, thiet bi depth (Astra Pro) va quet camera mau UVC.
"""
import importlib
import os
import platform
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
problems = []


def ok(msg):
    print(f"  [OK]    {msg}")


def bad(msg, fix=""):
    problems.append(msg)
    print(f"  [LOI]   {msg}" + (f"\n          -> {fix}" if fix else ""))


def warn(msg):
    print(f"  [CHU Y] {msg}")


def section(t):
    print(f"\n== {t}")


section("1. Python")
v = sys.version_info
bits = 64 if sys.maxsize > 2 ** 32 else 32
print(f"  Python {v.major}.{v.minor}.{v.micro} ({bits}-bit) tren {platform.system()} {platform.release()}")
if bits != 64:
    bad("Python 32-bit", "cai Python 64-bit (driver OpenNI ban Win64 chi chay voi Python 64-bit)")
elif not (3, 9) <= (v.major, v.minor) <= (3, 12):
    warn("Khuyen dung Python 3.10 - 3.12")
else:
    ok("Python 64-bit phu hop")

section("2. Thu vien")
for mod, pip in (("cv2", "opencv-python"), ("numpy", "numpy"), ("yaml", "pyyaml"),
                 ("ultralytics", "ultralytics"), ("onnxruntime", "onnxruntime"),
                 ("torch", "ultralytics (di kem torch)"), ("openni", "openni")):
    try:
        m = importlib.import_module(mod)
        ok(f"{mod} {getattr(m, '__version__', '')}")
    except Exception as e:
        bad(f"thieu/loi thu vien {mod}: {type(e).__name__}", f"pip install {pip}")
try:
    import torch
    print("  GPU CUDA:", "CO - " + torch.cuda.get_device_name(0) if torch.cuda.is_available()
          else "khong co (uu tien chay .onnx bang onnxruntime tren CPU)")
except Exception:
    pass

section("3. File ma nguon & model trong thu muc chuong trinh")
print(f"  Thu muc: {HERE}")
for f in ("run_demo.py", "block_detector.py", "slot_detector.py", "tune_hsv.py", "cuboid.py", "config.yaml"):
    (ok if os.path.isfile(os.path.join(HERE, f)) else bad)(
        f"{f}" + ("" if os.path.isfile(os.path.join(HERE, f)) else " bi thieu")
    )

for stem in ("earth_blocks", "sky_cube"):
    found = [f"{stem}{ext}" for ext in (".onnx", ".pt") if os.path.isfile(os.path.join(HERE, f"{stem}{ext}"))]
    if found:
        ok(f"Model {stem}: {', '.join(found)}")
    else:
        if stem == "earth_blocks":
            bad(f"thieu {stem}.onnx (hoac {stem}.pt)", f"chep tu C:\\Users\\nhatm\\final_models\\ vao {HERE}")
        else:
            warn(f"chua thay {stem}.onnx/.pt (neu chi gap Earth thi khong sao)")

try:
    import run_demo
    print(f"  Phien ban run_demo.py: v{run_demo.VERSION}")
except Exception as e:
    run_demo = None
    bad(f"khong nap duoc run_demo.py ({type(e).__name__}: {e})")

section("4. Driver OpenNI2 (lay depth Astra Pro)")
openni_dir = None
if run_demo is not None:
    try:
        import yaml
        cfg = yaml.safe_load(open(os.path.join(HERE, "config.yaml"), encoding="utf-8"))
        print("  Dang tim OpenNI2 (toi da ~25 giay)...")
        openni_dir = run_demo.find_openni(None, cfg.get("openni_path"))
        ok(f"OpenNI2 tai: {openni_dir}")
    except SystemExit as e:
        bad("khong tim thay thu muc OpenNI2 hop le", str(e).replace("\n", "\n          "))
    except Exception as e:
        bad(f"loi khi tim OpenNI2: {e}")

section("5. Thiet bi depth (Astra Pro phai cam USB 3.0, dong NiViewer)")
if openni_dir:
    try:
        from openni import openni2
        openni2.initialize(openni_dir)
        try:
            dev = openni2.Device.open_any()
            ok("Da ket noi duoc thiet bi depth")
            try:
                dev.close()
            except Exception:
                pass
        finally:
            openni2.unload()
    except Exception as e:
        bad(f"khong mo duoc thiet bi depth: {e}",
            "cam Astra Pro vao cong USB 3.0, dong NiViewer, kiem tra Device Manager")
else:
    warn("bo qua (chua co thu muc OpenNI2)")

section("6. Camera mau (UVC) - tim so --source dung")
try:
    import cv2
    backend = cv2.CAP_DSHOW if sys.platform.startswith("win") else cv2.CAP_ANY
    out = os.path.join(HERE, "check_cameras")
    os.makedirs(out, exist_ok=True)
    n = 0
    for i in range(6):
        cap = cv2.VideoCapture(i, backend)
        if not cap.isOpened():
            cap.release()
            continue
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        frame = None
        for _ in range(15):
            good, fr = cap.read()
            if good:
                frame = fr
        cap.release()
        if frame is None:
            warn(f"camera {i}: mo duoc nhung khong doc duoc anh")
            continue
        h, w = frame.shape[:2]
        path = os.path.join(out, f"cam_{i}.jpg")
        cv2.imwrite(path, frame)
        n += 1
        ok(f"--source {i}: {w}x{h}  -> anh thu: {path}")
    if n == 0:
        bad("khong mo duoc camera nao", "kiem tra cap USB, quyen camera cua Windows")
    else:
        print("  Mo cac anh cam_*.jpg trong check_cameras/: anh nao la Astra Pro thi dien vao CAM trong run_astra.bat.")
except Exception as e:
    bad(f"loi khi quet camera: {e}")

print("\n" + "=" * 60)
if problems:
    print(f"CO {len(problems)} VAN DE - xem cac dong [LOI] o tren.")
else:
    print("MOI THU DEU ON. Chay: run_tune_hsv.bat (chinh o xanh) roi run_astra.bat")
