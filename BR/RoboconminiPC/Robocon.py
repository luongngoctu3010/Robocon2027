#!/usr/bin/env python3
"""MiniPC bench controller for STM32F767 motors, sensors and Earth valves.

Examples:
  python3 Robocon.py                         # stream sensor values only
  python3 Robocon.py --earth pick             # timed Earth pickup
  python3 Robocon.py --earth place            # timed Earth placement
  python3 Robocon.py --stop                   # stop motors and disable Earth coils
  python3 Robocon.py --mission --enable-motion  # calibrated Earth mission
  python3 Robocon.py --linear-mm-s 30        # slow forward until Ctrl+C
  python3 Robocon.py --linear-mm-s -30 --duration 2
  python3 Robocon.py --turn-mrad-s 150 --duration 2

The Earth mission requires explicit enablement and a commissioned configuration.
Ctrl+C sends STOP several times; the STM32 also stops on command timeout.
"""
from __future__ import annotations

import argparse
import os
import socket
import struct
import time

STM32_IP = os.environ.get("BR_STM32_IP", "192.168.10.1")
MINIPC_IP = os.environ.get("BR_MINIPC_IP", "192.168.10.2")
CONTROL_PORT = 5005
STATUS_PORT = 5002
COMMAND_START = 0xABCD
MAX_LINEAR_MM_S = 60
MAX_ANGULAR_MRAD_S = 300
SEND_PERIOD_S = 0.02
SENSOR_PERIOD_S = 0.5


def build_motion_packet(angular_mrad_s: int, linear_mm_s: int) -> bytes:
    checksum = (COMMAND_START + angular_mrad_s + linear_mm_s) & 0xFFFF
    return struct.pack("<HhhH", COMMAND_START, angular_mrad_s,
                       linear_mm_s, checksum)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--mission", action="store_true", help="run the Earth vision mission")
    parser.add_argument("--enable-motion", action="store_true", help="allow commissioned mission motion")
    parser.add_argument("--mission-config", default=os.path.join(os.path.dirname(__file__), "earth_mission.yaml"))
    parser.add_argument("--stop", action="store_true", help="stop motors and disable Earth coils")
    parser.add_argument("--earth", choices=("pick", "place"),
                        help="run one timed Earth valve sequence")
    parser.add_argument("--linear-mm-s", type=int, default=0,
                        help="forward/reverse command, limited to +/-60 mm/s")
    parser.add_argument("--turn-mrad-s", type=int, default=0,
                        help="turn command, limited to +/-300 mrad/s")
    parser.add_argument("--duration", type=float, default=0.0,
                        help="run a motor command for N seconds; 0 means until Ctrl+C")
    parser.add_argument("--local-ip", default=MINIPC_IP,
                        help="MiniPC Ethernet address used for STM32 link")
    parser.add_argument("--stm32-ip", default=STM32_IP,
                        help="STM32 Ethernet address")
    args = parser.parse_args()
    if not -MAX_LINEAR_MM_S <= args.linear_mm_s <= MAX_LINEAR_MM_S:
        parser.error(f"--linear-mm-s must be between {-MAX_LINEAR_MM_S} and {MAX_LINEAR_MM_S}")
    if not -MAX_ANGULAR_MRAD_S <= args.turn_mrad_s <= MAX_ANGULAR_MRAD_S:
        parser.error(f"--turn-mrad-s must be between {-MAX_ANGULAR_MRAD_S} and {MAX_ANGULAR_MRAD_S}")
    if args.mission and (args.stop or args.earth or args.linear_mm_s or args.turn_mrad_s):
        parser.error("--mission cannot be combined with other actions")
    if args.mission and not args.enable_motion:
        parser.error("--mission requires --enable-motion")
    if args.enable_motion and not args.mission:
        parser.error("--enable-motion requires --mission")
    if args.stop and (args.earth or args.linear_mm_s or args.turn_mrad_s):
        parser.error("--stop cannot be combined with another action")
    if args.earth and (args.linear_mm_s or args.turn_mrad_s):
        parser.error("--earth cannot be combined with motor motion")
    if args.duration < 0:
        parser.error("--duration must be zero or positive")
    return args


def receive_status(sock: socket.socket) -> None:
    while True:
        try:
            payload, address = sock.recvfrom(512)
        except BlockingIOError:
            return
        except socket.timeout:
            return
        message = payload.decode("ascii", errors="replace").strip("\x00\r\n ")
        if message:
            print(f"[{address[0]}] {message}", flush=True)


def run_earth(sock: socket.socket, destination: tuple[str, int], operation: str) -> int:
    """Start once, then poll status as a heartbeat. Never retry a start command."""
    import select

    expected = operation.upper()
    started = False
    complete = False
    deadline = time.monotonic() + 7.0
    next_poll = time.monotonic() + 0.1
    print(f"EARTH {expected}: bắt đầu chu trình van, mỗi bước 1 giây.", flush=True)
    try:
        sock.sendto(f"EARTH_{expected}".encode("ascii"), destination)
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_poll:
                sock.sendto(b"EARTH_STATUS", destination)
                next_poll = now + 0.1
            readable, _, _ = select.select([sock], [], [], 0.05)
            if not readable:
                continue
            payload, address = sock.recvfrom(512)
            if address[0] != socket.gethostbyname(destination[0]):
                continue
            message = payload.decode("ascii", errors="replace").strip()
            if message.startswith(f"EARTH_BUSY:{expected}:"):
                if not started:
                    print(message, flush=True)
                started = True
            elif message.startswith(f"EARTH_DONE:{expected}:") and started:
                print(message, flush=True)
                complete = True
                return 0
            elif message.startswith(("EARTH_REJECTED:", "EARTH_ABORTED:")):
                print(message, flush=True)
                return 1
        print("EARTH: hết thời gian chờ xác nhận.", flush=True)
        return 1
    except KeyboardInterrupt:
        print("\nEARTH: đã hủy.", flush=True)
        return 130
    finally:
        if not complete:
            for _ in range(5):
                sock.sendto(b"STOP", destination)
                time.sleep(0.02)


def run() -> int:
    args = parse_args()
    moving = bool(args.linear_mm_s or args.turn_mrad_s)
    destination = (args.stm32_ip, CONTROL_PORT)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.bind((args.local_ip, STATUS_PORT))
    except OSError as exc:
        sock.close()
        raise SystemExit(f"Không bind được {args.local_ip}:{STATUS_PORT}: {exc}") from exc
    sock.setblocking(False)

    if args.mission:
        try:
            from earth_mission import run_mission
            return run_mission(sock, destination, args.mission_config)
        except KeyboardInterrupt:
            print("\nBR: đã hủy.")
            return 130
        except (OSError, ValueError, RuntimeError, ImportError) as exc:
            print(f"BR: {exc}")
            return 1
        finally:
            sock.close()

    if args.stop:
        try:
            for _ in range(5):
                sock.sendto(b"STOP", destination)
                time.sleep(0.02)
            receive_status(sock)
            return 0
        finally:
            sock.close()

    if args.earth:
        try:
            return run_earth(sock, destination, args.earth)
        finally:
            sock.close()

    if moving:
        print(f"TEST MOTOR: linear={args.linear_mm_s} mm/s, "
              f"turn={args.turn_mrad_s} mrad/s -> {destination}; Ctrl+C để dừng.")
    else:
        print(f"TEST CẢM BIẾN: đang đọc STM32 {args.stm32_ip}; Ctrl+C để thoát.")

    start = time.monotonic()
    next_send = start
    next_sensors = start
    try:
        while True:
            now = time.monotonic()
            if moving and args.duration and now - start >= args.duration:
                break
            if moving and now >= next_send:
                sock.sendto(build_motion_packet(args.turn_mrad_s,
                                                args.linear_mm_s), destination)
                next_send = now + SEND_PERIOD_S
            if now >= next_sensors:
                sock.sendto(b"SENSORS", destination)
                next_sensors = now + SENSOR_PERIOD_S
            receive_status(sock)
            time.sleep(0.005)
    except KeyboardInterrupt:
        print("\nĐang gửi STOP.")
    finally:
        if moving:
            stop_packet = build_motion_packet(0, 0)
            for _ in range(5):
                sock.sendto(stop_packet, destination)
                time.sleep(0.02)
        sock.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(run())
