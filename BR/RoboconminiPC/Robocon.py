#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""BR Robocon2027: tự quét MG995, tìm earth_red, rồi tiếp cận cách 80 cm.

Chạy trong br_env:
    source ~/br_env/bin/activate
    python3 /home/codientu/Robocon/Robocon.py

Q/ESC hoặc Ctrl+C: dừng bánh và thoát.
"""
from __future__ import annotations

import argparse
import math
import os
from pathlib import Path
import socket
import sys
import time

ROOT = Path(__file__).resolve().parent
VISION_DIR = ROOT / "br_robot" / "br_vision"
sys.path.insert(0, str(VISION_DIR))

import cv2
import yaml

from block_detector import BlockDetector
from robot_br import astra_frames
from robot_vision_stm32 import DriveSender
from run_demo import find_openni


STM32_IP = "192.168.10.1"
MOTION_PORT = 5005
SERVO_PORT = 5006
STATUS_PORT = 5002
SERVO_HEADER = (0x53, 0x56)

SERVO_MIN_DEG = 30
SERVO_MAX_DEG = 150
SERVO_STEP_DEG = 5
SERVO_CENTER_DEG = 90
SERVO_SETTLE_SECONDS = 0.15
SERVO_TRACK_DEADBAND_PX = 10.0
SERVO_TRACK_GAIN = 0.5
SERVO_TRACK_PERIOD_SECONDS = 0.12
SERVO_ACK_TIMEOUT_SECONDS = 0.35
SERVO_MAX_RETRIES = 3
FRAMES_PER_SCAN_STEP = 5

# Set to -1 if increasing the servo command points the camera to the robot's right.
PAN_SIGN = 1

TARGET_CLASS = "earth_red"
STOP_DISTANCE_M = 0.40
ARRIVAL_FRAMES = 3
MIN_SPEED_MM_S = 25
MAX_SPEED_MM_S = 45
# Hoverboard steering input below roughly 50/1000 may not overcome its deadband.
MIN_STEER_MRAD_S = 150
MAX_STEER_MRAD_S = 300
STEER_SIGN = -1  # positive target bearing is left; hoverboard positive steer pivots right
DEADBAND_DEG = 4.0
FULL_STEER_DEG = 25.0
TURN_ONLY_DEG = 15.0
SLOW_RANGE_M = 0.8
VISION_MAX_AGE_SECONDS = 0.5

CMD_GAP_EARTH = b"GAP_EARTH"
CMD_GAP_SKY = b"GAP_SKY"
CMD_GAP_MUSTIKA = b"GAP_MUSTIKA"
CMD_THA_EARTH = b"THA_EARTH"
CMD_THA_SKY = b"THA_SKY"
CMD_THA_MUSTIKA = b"THA_MUSTIKA"
CMD_NANG_THAN = b"NANG_THAN"
CMD_LEO_CAU_THANG = b"LEO_CAU_THANG"


def send_stm32_command(
    drive: DriveSender,
    command: bytes,
    stm32_ip: str = STM32_IP,
    motion_port: int = MOTION_PORT,
) -> bool:
    """Gui lenh chuoi ky tu toi STM32 qua UDP port dieu khien."""
    return drive.send_raw(command, (stm32_ip, motion_port))


def gap_earth(drive: DriveSender, stm32_ip: str = STM32_IP, motion_port: int = MOTION_PORT) -> bool:
    """Gui lenh gap earth sang STM32."""
    return send_stm32_command(drive, CMD_GAP_EARTH, stm32_ip, motion_port)


def gap_sky(drive: DriveSender, stm32_ip: str = STM32_IP, motion_port: int = MOTION_PORT) -> bool:
    """Gui lenh gap sky sang STM32."""
    return send_stm32_command(drive, CMD_GAP_SKY, stm32_ip, motion_port)


def gap_mustika(drive: DriveSender, stm32_ip: str = STM32_IP, motion_port: int = MOTION_PORT) -> bool:
    """Gui lenh gap mustika sang STM32."""
    return send_stm32_command(drive, CMD_GAP_MUSTIKA, stm32_ip, motion_port)


def tha_earth(drive: DriveSender, stm32_ip: str = STM32_IP, motion_port: int = MOTION_PORT) -> bool:
    """Gui lenh tha earth sang STM32."""
    return send_stm32_command(drive, CMD_THA_EARTH, stm32_ip, motion_port)


def tha_sky(drive: DriveSender, stm32_ip: str = STM32_IP, motion_port: int = MOTION_PORT) -> bool:
    """Gui lenh tha sky sang STM32."""
    return send_stm32_command(drive, CMD_THA_SKY, stm32_ip, motion_port)


def tha_mustika(drive: DriveSender, stm32_ip: str = STM32_IP, motion_port: int = MOTION_PORT) -> bool:
    """Gui lenh tha mustika sang STM32."""
    return send_stm32_command(drive, CMD_THA_MUSTIKA, stm32_ip, motion_port)


def nang_than(drive: DriveSender, stm32_ip: str = STM32_IP, motion_port: int = MOTION_PORT) -> bool:
    """Gui lenh nang than (khong bat HC-SR04) sang STM32."""
    return send_stm32_command(drive, CMD_NANG_THAN, stm32_ip, motion_port)


def leo_cau_thang(drive: DriveSender, stm32_ip: str = STM32_IP, motion_port: int = MOTION_PORT) -> bool:
    """Gui lenh leo cau thang (stepper + HC-SR04) sang STM32."""
    return send_stm32_command(drive, CMD_LEO_CAU_THANG, stm32_ip, motion_port)


def build_servo_packet(angle_deg: int) -> bytes:
    angle_deg = max(0, min(180, int(angle_deg)))
    payload = [SERVO_HEADER[0], SERVO_HEADER[1], angle_deg]
    payload.append(sum(payload) & 0xFF)
    return bytes(payload)


def drain_status(status_socket: socket.socket | None, counters: dict) -> None:
    if status_socket is None:
        return
    while True:
        try:
            payload, _ = status_socket.recvfrom(256)
        except BlockingIOError:
            return
        message = payload.decode("utf-8", errors="replace")
        now = time.monotonic()
        if message.startswith("MOTION_APPLIED:"):
            counters["motion"] += 1
            if counters["motion"] == 1 or now - counters["last_motion_log"] >= 1.0:
                print(f"[STM32] {message} (phan hoi {counters['motion']})")
                counters["last_motion_log"] = now
        elif message.startswith("SERVO_APPLIED:"):
            angle = message.partition(":")[2]
            counters["last_servo_angle"] = angle
            counters["last_servo_ack_time"] = now
            print("[STM32]", message)
        else:
            print("[STM32]", message)


def next_scan_angle(angle: int, direction: int) -> tuple[int, int]:
    next_angle = angle + direction * SERVO_STEP_DEG
    if next_angle >= SERVO_MAX_DEG:
        return SERVO_MAX_DEG, -1
    if next_angle <= SERVO_MIN_DEG:
        return SERVO_MIN_DEG, 1
    return next_angle, direction


def track_servo_angle(detection, current_angle: int, center_x: float, focal_x: float) -> int:
    """Pan the camera to keep the selected block near the image center.

    Increasing MG995 angle points the camera left; a target right of center
    therefore requires decreasing the commanded angle.
    """
    pixel_error = float(detection.center_px[0]) - float(center_x)
    if abs(pixel_error) <= SERVO_TRACK_DEADBAND_PX:
        return current_angle

    error_deg = math.degrees(math.atan2(pixel_error, max(float(focal_x), 1.0)))
    correction = int(round(error_deg * SERVO_TRACK_GAIN))
    if correction == 0:
        correction = 1 if pixel_error > 0 else -1
    return max(SERVO_MIN_DEG, min(SERVO_MAX_DEG, current_angle - correction))


def locked_earth(detections, preferred_id=None):
    candidates = [
        item for item in detections
        if item.cls_name.lower() == TARGET_CLASS and item.locked
    ]
    if preferred_id is not None:
        for item in candidates:
            if item.track_id == preferred_id:
                return item
    if not candidates:
        return None
    return min(candidates, key=lambda item: item.dist_m if item.dist_m is not None else 99.0)


def target_bearing_and_distance(detection, pan_angle_deg: int):
    if (detection.xyz_robot is None or detection.dist_source != "depth"
            or detection.dist_held or detection.dist_m is None):
        return None, None

    x, y = float(detection.xyz_robot[0]), float(detection.xyz_robot[1])
    theta = math.radians(PAN_SIGN * (pan_angle_deg - SERVO_CENTER_DEG))
    cos_theta, sin_theta = math.cos(theta), math.sin(theta)
    x_robot = x * cos_theta - y * sin_theta
    y_robot = x * sin_theta + y * cos_theta
    return math.degrees(math.atan2(y_robot, x_robot)), math.hypot(x_robot, y_robot)


def motion_for_target(detection, pan_angle_deg: int, near_frames: int):
    bearing, distance = target_bearing_and_distance(detection, pan_angle_deg)
    if bearing is None or distance is None:
        return 0, 0, "DEPTH MAT/CU -> DUNG", near_frames, False

    if distance <= STOP_DISTANCE_M:
        near_frames += 1
        if near_frames >= ARRIVAL_FRAMES:
            return 0, 0, "DA DEN 40 CM", near_frames, True
        return 0, 0, "GAN DICH -> DUNG", near_frames, False
    near_frames = 0

    steer = 0
    if abs(bearing) > DEADBAND_DEG:
        scale = min(abs(bearing) / FULL_STEER_DEG, 1.0)
        magnitude = MIN_STEER_MRAD_S + (MAX_STEER_MRAD_S - MIN_STEER_MRAD_S) * scale
        steer = int(round(STEER_SIGN * math.copysign(magnitude, bearing)))

    if abs(bearing) > TURN_ONLY_DEG:
        return 0, steer, "XOAY VE EARTH", near_frames, False

    speed_ratio = min(max((distance - STOP_DISTANCE_M) / SLOW_RANGE_M, 0.0), 1.0)
    speed = int(round(MIN_SPEED_MM_S + (MAX_SPEED_MM_S - MIN_SPEED_MM_S) * speed_ratio))
    return speed, steer, "TIEN DEN EARTH", near_frames, False


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description="BR Robocon2027: quet MG995, tim earth_red, tu dong den cach 80 cm")
    parser.add_argument("--config", default=str(VISION_DIR / "config.yaml"))
    parser.add_argument("--source", default="0", help="so camera mau Astra")
    parser.add_argument("--openni-path", default=None)
    parser.add_argument("--stm32-ip", default=STM32_IP)
    parser.add_argument("--motion-port", type=int, default=MOTION_PORT)
    parser.add_argument("--servo-port", type=int, default=SERVO_PORT)
    parser.add_argument("--status-port", type=int, default=STATUS_PORT)
    parser.add_argument("--dry-run", action="store_true", help="khong gui lenh servo hoac banh")
    return parser.parse_args(argv)


def open_status_socket(port: int):
    status_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        status_socket.bind(("", port))
        status_socket.setblocking(False)
        return status_socket
    except OSError as exc:
        status_socket.close()
        raise RuntimeError(f"Khong the mo kenh trang thai UDP/{port}: {exc}") from exc


def main(argv=None) -> int:
    args = parse_args(argv)
    drive = DriveSender(
        args.stm32_ip,
        args.motion_port,
        stale=VISION_MAX_AGE_SECONDS,
        dry_run=args.dry_run,
    )
    status_socket = None
    frames = None
    result_code = 0

    try:
        config_path = Path(args.config).resolve()
        with config_path.open("r", encoding="utf-8") as config_file:
            config = yaml.safe_load(config_file) or {}

        print("[START] Khoi tao detector; robot se tu quet va tu tiep can Earth den 40 cm.")
        detector = BlockDetector(str(config_path))
        openni_path = find_openni(args.openni_path, config.get("openni_path"))
        frames = astra_frames(int(args.source), openni_path)
        status_socket = None if args.dry_run else open_status_socket(args.status_port)
        status_counters = {
            "motion": 0,
            "last_motion_log": 0.0,
            "last_servo_angle": None,
            "last_servo_ack_time": 0.0,
        }
        window = "BR Robocon2027 - Earth Auto"
        scan_angle = SERVO_MIN_DEG
        scan_direction = 1
        scan_frames = 0
        scanning = True
        locked_angle = None
        target_id = None
        near_frames = 0
        arrived = False
        last_log = 0.0

        if not args.dry_run:
            status_counters["last_servo_angle"] = None
            if not drive.send_raw(build_servo_packet(scan_angle),
                                  (args.stm32_ip, args.servo_port)):
                raise RuntimeError("Khong gui duoc goc servo dau tien")
        servo_command_time = time.monotonic()
        servo_retries = 0
        print(f"[SCAN] MG995 bat dau quet {SERVO_MIN_DEG}-{SERVO_MAX_DEG} do")
        print("[AUTO] Banh dung khi tim; se tu chay sau khi khoa earth_red.")

        for color, depth in frames:
            frame_started = time.monotonic()
            detections = detector.detect(color, depth)
            now = time.monotonic()
            drain_status(status_socket, status_counters)

            if scanning:
                drive.set(0, 0)
                acknowledged = (
                    args.dry_run
                    or status_counters["last_servo_angle"] == str(scan_angle)
                )
                if not acknowledged:
                    target = None
                    state = f"CHO XAC NHAN SERVO {scan_angle}"
                    scan_frames = 0
                    if now - servo_command_time >= 0.35:
                        if servo_retries >= SERVO_MAX_RETRIES:
                            raise RuntimeError(f"Khong nhan duoc xac nhan MG995 goc {scan_angle}")
                        status_counters["last_servo_angle"] = None
                        if not drive.send_raw(build_servo_packet(scan_angle),
                                              (args.stm32_ip, args.servo_port)):
                            raise RuntimeError("Mat ket noi khi gui goc MG995")
                        servo_command_time = now
                        servo_retries += 1
                else:
                    ack_time = servo_command_time if args.dry_run else status_counters["last_servo_ack_time"]
                    if now - ack_time < SERVO_SETTLE_SECONDS:
                        target = None
                        state = f"CHO SERVO ON DINH {scan_angle}"
                        scan_frames = 0
                    else:
                        target = locked_earth(detections)
                        if target is not None:
                            scanning = False
                            locked_angle = scan_angle
                            target_id = target.track_id
                            near_frames = 0
                            print(f"[LOCK] earth_red id={target_id} goc lenh MG995={locked_angle} do")
                            state = "DA KHOA EARTH"
                        else:
                            state = "QUET TIM EARTH"
                            scan_frames += 1
                            if scan_frames >= FRAMES_PER_SCAN_STEP:
                                scan_angle, scan_direction = next_scan_angle(scan_angle, scan_direction)
                                status_counters["last_servo_angle"] = None
                                if not drive.send_raw(build_servo_packet(scan_angle),
                                                      (args.stm32_ip, args.servo_port)):
                                    raise RuntimeError("Mat ket noi khi gui goc MG995")
                                servo_command_time = now
                                servo_retries = 0
                                scan_frames = 0
            else:
                target = locked_earth(detections, target_id)
                if target is None:
                    drive.set(0, 0)
                    near_frames = 0
                    state = "MAT EARTH -> DUNG, CHO NHAN LAI"
                elif now - frame_started > VISION_MAX_AGE_SECONDS:
                    drive.set(0, 0)
                    near_frames = 0
                    state = "XU LY ANH CHAM -> DUNG"
                else:
                    target_id = target.track_id
                    servo_acknowledged = (
                        args.dry_run
                        or status_counters["last_servo_angle"] == str(scan_angle)
                    )
                    servo_state = ""
                    servo_wait_timed_out = False
                    if servo_acknowledged:
                        locked_angle = scan_angle
                        servo_retries = 0
                        desired_angle = track_servo_angle(
                            target,
                            locked_angle,
                            center_x=detector.K[2],
                            focal_x=detector.K[0],
                        )
                        if (desired_angle != scan_angle and
                                now - servo_command_time >= SERVO_TRACK_PERIOD_SECONDS):
                            scan_angle = desired_angle
                            status_counters["last_servo_angle"] = None
                            if not drive.send_raw(
                                build_servo_packet(scan_angle),
                                (args.stm32_ip, args.servo_port),
                            ):
                                raise RuntimeError("Mat ket noi khi gui goc MG995")
                            servo_command_time = now
                            servo_retries = 0
                            servo_state = f"CAN GIUA EARTH -> SERVO {scan_angle}"
                    else:
                        servo_state = f"CHO ACK SERVO {scan_angle}"
                        if now - servo_command_time >= SERVO_ACK_TIMEOUT_SECONDS:
                            servo_wait_timed_out = True
                            drive.set(0, 0)
                            if servo_retries >= SERVO_MAX_RETRIES:
                                raise RuntimeError(
                                    f"Khong nhan duoc xac nhan MG995 goc {scan_angle}"
                                )
                            status_counters["last_servo_angle"] = None
                            if not drive.send_raw(
                                build_servo_packet(scan_angle),
                                (args.stm32_ip, args.servo_port),
                            ):
                                raise RuntimeError("Mat ket noi khi gui goc MG995")
                            servo_command_time = now
                            servo_retries += 1

                    # Keep the base turning/advancing from the last acknowledged
                    # pan angle while a small camera correction is in flight.
                    if servo_wait_timed_out:
                        speed, steer, state, near_frames, reached = (
                            0, 0, f"CHO ACK SERVO {scan_angle}", near_frames, False
                        )
                    else:
                        speed, steer, state, near_frames, reached = motion_for_target(
                            target, locked_angle, near_frames
                        )
                    drive.set(speed, steer)
                    if servo_state:
                        state = f"{state} | {servo_state}"
                    if reached:
                        arrived = True
                        drive.set(0, 0)
                if arrived:
                    drive.set(0, 0)
                    state = "DA DEN 40 CM"

            if now - last_log >= 0.5:
                command = drive.current()
                print(f"[{'DRY' if args.dry_run else 'AUTO'}] {state} "
                      f"speed={command[0]} mm/s steer={command[1]} mrad/s "
                      f"servo={locked_angle if locked_angle is not None else scan_angle} deg")
                last_log = now

            view = detector.draw(color, detections)
            label = "AUTO: QUET EARTH" if scanning else f"AUTO: {state}"
            cv2.putText(view, label, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                        (0, 255, 255), 2)
            cv2.putText(view, f"servo={locked_angle if locked_angle is not None else scan_angle} deg",
                        (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            cv2.putText(view, "Q/ESC: STOP", (10, 90), cv2.FONT_HERSHEY_SIMPLEX,
                        0.6, (0, 255, 255), 2)
            cv2.imshow(window, view)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                break
        else:
            result_code = 1
    except KeyboardInterrupt:
        print("\nCtrl+C -> DUNG XE")
    except Exception as exc:
        import traceback
        traceback.print_exc()
        print("[LOI]", exc)
        result_code = 1
    finally:
        drive.set(0, 0)
        drive.close()
        if status_socket is not None:
            status_socket.close()
        if frames is not None and hasattr(frames, "close"):
            frames.close()
        cv2.destroyAllWindows()
        print("Da dung.")

    return result_code


if __name__ == "__main__":
    sys.stdout.flush()
    os._exit(main())
