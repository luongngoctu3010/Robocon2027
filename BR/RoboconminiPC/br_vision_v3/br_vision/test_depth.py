"""Kiem tra tung buoc depth Astra tren Linux (khong chay YOLO) de biet crash o buoc nao.

  python test_depth.py /duong/dan/toi/Redist
(Redist = thu muc co libOpenNI2.so va thu muc con OpenNI2/Drivers/liborbbec.so)
"""
import faulthandler
import os
import sys

faulthandler.enable()
from openni import openni2

path = sys.argv[1] if len(sys.argv) > 1 else os.environ.get("OPENNI2_REDIST")
print("1. Redist:", path)
print("   libOpenNI2.so:", os.path.isfile(os.path.join(path, "libOpenNI2.so")))
drv = os.path.join(path, "OpenNI2", "Drivers")
print("   Drivers:", sorted(os.listdir(drv)) if os.path.isdir(drv) else "KHONG CO")

openni2.initialize(path)
print("2. initialize OK, version:", openni2.get_version())
uris = openni2.Device.enumerate_uris()
print("3. thiet bi tim thay:", uris)
if not uris:
    sys.exit("Khong thay thiet bi -> kiem tra udev/cap USB/driver liborbbec.so")

dev = openni2.Device.open_file(uris[0]) if False else openni2.Device(uris[0])
info = dev.get_device_info()
print("4. mo thiet bi OK:", info.vendor, info.name, info.uri)
print("   co sensor depth:", dev.has_sensor(openni2.SENSOR_DEPTH))

print("5. tao depth stream (buoc bi crash)...", flush=True)
ds = dev.create_depth_stream()
print("   OK. cac che do ho tro:")
for m in ds.get_sensor_info().videoModes:
    print("    ", m.resolutionX, "x", m.resolutionY, "@", m.fps, "fps, fmt", m.pixelFormat)
ds.start()
f = ds.read_frame()
print("6. doc 1 khung depth OK:", f.width, "x", f.height)
ds.stop()
openni2.unload()
print("XONG - depth hoat dong.")
