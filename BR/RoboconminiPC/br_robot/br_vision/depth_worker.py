"""Tien trinh phu CHI doc depth Astra (OpenNI2) va day khung ra stdout.

Chay rieng de thu vien OpenNI2/liborbbec khong dung do bo nho voi torch/cv2 trong tien trinh chinh
(nguyen nhan gay 'corrupted double-linked list' tren Linux). Khong chay tay; run_demo.py tu goi.
Giao thuc moi khung: <II (width, height) + width*height*2 byte uint16 (mm).
"""
import os
import struct
import sys

out = os.fdopen(os.dup(1), "wb", buffering=0)   # giu stdout that de gui khung
os.dup2(2, 1)                                   # moi thu in cua thu vien C -> stderr

import numpy as np                              # noqa: E402
from openni import openni2                      # noqa: E402


FLIP = os.environ.get("BR_DEPTH_FLIP") == "1"   # dat =1 neu depth bi lat guong so voi anh mau


def main():
    # Lam DUNG THEO test_depth.py (da chay on): enumerate_uris + Device(uri) thay cho open_any(),
    # va khong goi set_video_mode / set_mirroring_enabled.
    openni2.initialize(sys.argv[1])
    uris = openni2.Device.enumerate_uris()
    if not uris:
        print("depth_worker: khong thay thiet bi", file=sys.stderr, flush=True)
        return
    dev = openni2.Device(uris[0])
    dev.get_device_info()
    dev.has_sensor(openni2.SENSOR_DEPTH)
    ds = dev.create_depth_stream()
    ds.get_sensor_info()
    ds.start()
    print("depth_worker: bat dau doc depth", file=sys.stderr, flush=True)
    first = True
    while True:
        f = ds.read_frame()
        a = np.frombuffer(f.get_buffer_as_uint16(), dtype=np.uint16)
        if first:
            first = False
            print(f"depth_worker: khung dau {f.width}x{f.height}, pixelFormat={f.videoMode.pixelFormat}",
                  file=sys.stderr, flush=True)
        if FLIP:
            a = a.reshape(f.height, f.width)[:, ::-1]
        out.write(struct.pack("<II", f.width, f.height))
        out.write(a.tobytes())


if __name__ == "__main__":
    try:
        main()
    except (BrokenPipeError, KeyboardInterrupt):
        pass
    finally:
        os._exit(0)                              # bo qua don dep (de gay crash)
