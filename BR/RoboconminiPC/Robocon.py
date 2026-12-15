#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""BR Robocon2027 mission entry point.

Edit ``STRATEGY`` below to change the match order. Runtime setup and readiness
checks are kept outside the editable tactic list.

Q/ESC hoặc Ctrl+C: dừng bánh và thoát.
"""
from __future__ import annotations

import argparse
import copy
import json
import os
from pathlib import Path
import math
import shlex
import socket
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parent
VISION_DIR = ROOT / "br_robot" / "br_vision"
LOCAL_AI_ROOT = Path(os.environ.get(
    "BR_AI_CORE_ROOT", ROOT / "br_robot" / "ai_local"
)).expanduser().resolve()
LOCAL_AI_SRC = LOCAL_AI_ROOT / "src"
LOCAL_AI_PROFILE = LOCAL_AI_ROOT / "configs" / "local_robot_brain.json"
if LOCAL_AI_SRC.is_dir():
    sys.path.insert(0, str(LOCAL_AI_SRC))
sys.path.insert(0, str(VISION_DIR))

# Heavy vision dependencies are loaded only after CLI-only and preflight paths.
yaml = None
BlockDetector = None


STM32_IP = "192.168.10.1"
MOTION_PORT = 5005
SERVO_PORT = 5006
STATUS_PORT = 5002
SERVO_HEADER = (0x53, 0x56)
# STM32 servo is positional and limited to 0..180 degrees. Sweep 0->180->0
# (360 degrees cumulative travel) and repeat until current target is confirmed.
# A physically continuous 360-degree heading requires different hardware.
CAMERA_SCAN_ANGLES_DEG = tuple(range(0, 181, 10)) + tuple(range(180, -1, -10))
CAMERA_SCAN_SETTLE_SECONDS = 0.25
MINIPC_IP = "192.168.10.2"
CAMERA_CONFIG = VISION_DIR / "config.yaml"
ASSET_REGISTRY = VISION_DIR / "strategy_assets.yaml"
# Set only after measuring the red-face-up angle on the actual Sky servo.
SKY_RED_UP_ANGLE_DEG: int | None = None
# Firmware currently accepts neither independent front/rear lift sequencing nor
# a confirmed L1<->L2 down sequence. Keep this false until that path is commissioned.
STEPPER_LEVEL_TRANSITION_COMMISSIONED = False
CAMERA_SCAN_LIMITS_CONFIRMED = False
MUSTIKA_HEIGHT_800MM_CONFIRMED = False

BR_ROS_ROOT = ROOT / "ros2_ws"
BR_WAYPOINTS = BR_ROS_ROOT / "src" / "br_navigation" / "config" / "waypoints.yaml"
BR_NAV2_PARAMS = BR_ROS_ROOT / "src" / "br_navigation" / "config" / "nav2_params.yaml"
STM32_PROJECT = Path(os.environ.get(
    "BR_STM32_PROJECT",
    ROOT.parent / "STM32CubeIDE" / "workspace_2.2.0" / "Robocon",
)).expanduser().resolve()
STM32_ACTUATOR_HEADER = STM32_PROJECT / "Core" / "Inc" / "actuator.h"
STM32_PROTOCOL_SOURCE = STM32_PROJECT / "Core" / "Src" / "protocol.c"


def resolve_openni_lib_dir(value: str | Path | None = None) -> Path | None:
    """Find the x86-64 Orbbec OpenNI runtime from env or the extracted SDK."""
    raw = value or os.environ.get("BR_OPENNI2_PATH") or os.environ.get("BR_SDK")
    roots = [Path(raw).expanduser()] if raw else []
    roots.extend(Path.home().glob(
        "Downloads/Orbbec_OpenNI*/OpenNI_*linux_x64/OpenNI_*linux/sdk/libs"))
    for root in roots:
        for candidate in (root, root / "libs", root / "sdk" / "libs"):
            driver = candidate / "OpenNI2" / "Drivers"
            if ((candidate / "libOpenNI2.so").is_file() and
                    (driver / "liborbbec.so").is_file() and
                    (driver / "orbbec.ini").is_file()):
                return candidate.resolve()
    return None


def resolve_depth_dump(value: str | Path | None = None) -> Path | None:
    """Find the built depth reader in this checkout, env override, or Downloads."""
    raw = value or os.environ.get("BR_DEPTH_DUMP")
    candidates = [Path(raw).expanduser()] if raw else []
    candidates.extend((VISION_DIR / "depth_dump",
                      Path.home() / "Downloads" / "br_robot" / "br_vision" / "depth_dump"))
    for candidate in candidates:
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return candidate.resolve()
    return None


def _bootstrap_ros_environment(args) -> None:
    """Make the normal `python3 Robocon.py` entry load ROS and this overlay."""
    if args.show_strategy or args.preflight_only or args.dry_run:
        return
    if os.environ.get("BR_ROS_BOOTSTRAPPED") == "1":
        return
    ros_setup = Path(os.environ.get("BR_ROS_SETUP", "/opt/ros/lyrical/setup.bash"))
    overlay_setup = BR_ROS_ROOT / "install" / "setup.bash"
    if not ros_setup.is_file():
        raise RuntimeError("ROS 2 setup not found: %s" % ros_setup)
    if not overlay_setup.is_file():
        raise RuntimeError("ROS workspace is not built: run colcon build once in %s" % BR_ROS_ROOT)
    shell = "set -e; source %s; source %s; export BR_ROS_BOOTSTRAPPED=1; exec %s %s %s" % (
        shlex.quote(str(ros_setup)), shlex.quote(str(overlay_setup)),
        shlex.quote(sys.executable), shlex.quote(str(ROOT / "Robocon.py")),
        " ".join(shlex.quote(arg) for arg in sys.argv[1:]),
    )
    os.execvpe("bash", ["bash", "-lc", shell], os.environ.copy())

# ============================================================================
# KE HOACH CHIEN THUAT DE DOC/IN RA
# Trinh tu runtime duoc dieu phoi boi br_task_manager/mission.py va xu ly boi
# FullMissionExecutorNode ben duoi; danh sach nay giup doi chieu nhanh tung chang.
#
# CU PHAP LENH THAM KHAO:
#   NAV2:waypoint_ramp_entry       -> Nav2/A* di toi dau doc len L1
#   NAV2:waypoint_transfer         -> Nav2/A* di den Transfer Area
#   NAV2:waypoint_l1_earth_staging -> di toi diem dat Earth L1
#   STM32:GAP_EARTH                -> gui lenh gap Earth qua UDP/5005
#   STM32:GAP_SKY                  -> gui lenh gap Sky qua UDP/5005
#   STM32:GAP_MUSTIKA              -> gui lenh gap Mustika qua UDP/5005
#   STM32:THA_EARTH              -> tha Earth xuong nen; khong nang than
#   STM32:THA_EARTH_STACK       -> nang than, tha Earth len Earth, ha than
#   STM32:THA_SKY_HIGH / THA_MUSTIKA_HIGH -> mo kep o do cao, sau do thu xy lanh nang
#   STM32:NANG_THAN / LEO_CAU_THANG -> lenh stepper; chi dung sau khi commissioning
#   WAIT:...                       -> cho vision/limit/feedback xac nhan, khong phai lenh UDP
# ============================================================================
STRATEGY = [
    ("Nav2 den dau doc L0-L1", "NAV2:waypoint_ramp_entry"),
    ("Len doc den Transfer tren L1", "NAV2:waypoint_transfer_up_ramp"),
    ("Quet camera tim Earth o Transfer", "WAIT:earth_red"),
    ("Gap Earth thu 1", "STM32:GAP_EARTH"),
    ("Nav2 den khu dat block L1", "NAV2:waypoint_l1_earth_staging"),
    ("Quet camera xac nhan khu dat L1 va tha Earth 1", "WAIT:block_placement_area"),
    ("Quay ve Transfer", "NAV2:waypoint_transfer"),
    ("Quet va gap Earth thu 2, Sky thu 1", "WAIT:earth_red+sky_blue"),
    ("Dat Earth 2 len Earth 1: STM32 nang than den cong tac tren, tha Earth, ha than den cong tac duoi", "NAV2:waypoint_tower1+STM32:THA_EARTH_STACK"),
    ("Nang than 400 mm, giu xy lanh Sky mo 300 mm, tha o cao 700 mm, Nav2 lui 30 cm, thu xy lanh Sky va ha than", "STM32:NANG_THAN+SERVO_SKY_RED_UP+THA_SKY_HIGH+NAV2:retreat_sky_30cm+STM32:HA_SKY+HA_THAN"),
    ("Quay ve Transfer", "NAV2:waypoint_transfer"),
    ("Quet va gap Earth thu 3", "WAIT:earth_red"),
    ("Nav2 toi mep L1 duoc chon de leo vach L2 300 mm", "NAV2:waypoint_stairs_l1+WAIT:l2_edge"),
    ("Nang than bang hai step motor va leo tu L1 len L2; cho limit xac nhan", "STM32:LEO_CAU_THANG"),
    ("Nav2 den khu dat block L2, xac nhan va tha Earth 3", "NAV2:waypoint_l2_earth_staging+WAIT:block_placement_area"),
    ("Nav2 toi mep L2; HCSR04 xac nhan khoang rong truoc khi ha ve L1", "NAV2:waypoint_stairs_l2+WAIT:l2_edge+STM32:XUONG"),
    ("Quet va gap Earth thu 4, Sky thu 2", "WAIT:earth_red+sky_blue"),
    ("Leo vach 300 mm tu L1 len L2; dat Earth 4 len Earth 3 bang limit stepper", "NAV2:waypoint_stairs_l1+WAIT:l2_edge+STM32:LEO_CAU_THANG+THA_EARTH_STACK"),
    ("Nang than 400 mm, giu xy lanh Sky mo 300 mm, tha o cao 700 mm, Nav2 lui 30 cm, thu xy lanh Sky va ha than", "STM32:NANG_THAN+SERVO_SKY_RED_UP+THA_SKY_HIGH+NAV2:retreat_sky_30cm+STM32:HA_SKY+HA_THAN"),
    ("Ha stepper va xuong tu L2 ve L1 qua vach", "NAV2:waypoint_stairs_l2+WAIT:l2_edge+STM32:XUONG"),
    ("Quet va gap Mustika tai Transfer", "WAIT:mustika"),
    ("Leo vach tu L1 len L2; Nav2 toi tru trung tam", "NAV2:waypoint_stairs_l1+WAIT:l2_edge+STM32:LEO_CAU_THANG+NAV2:waypoint_central_pillar"),
    ("Mustika dang cao 500 mm, xy lanh nang them len 800 mm, tha o do cao roi thu xy lanh; khong nang than", "WAIT:central_pillar+STM32:THA_MUSTIKA_HIGH"),
    ("Sau Mustika, ha stepper tu L2 ve L1; tai spot moi nhan Earth thu nhat va dat lam de", "NAV2:waypoint_stairs_l2+STM32:XUONG+NAV2:waypoint_transfer+STM32:GAP_EARTH+NAV2:waypoint_extra_tower_spot_N+STM32:THA_EARTH"),
    ("Quay lai Transfer; gap Earth thu hai va Sky dong thoi bang hai tay gap, tro lai spot", "NAV2:waypoint_transfer+STM32:GAP_EARTH+STM32:GAP_SKY+NAV2:waypoint_extra_tower_spot_N"),
    ("Dat Earth thu hai len de, sau do dat Sky len cap Earth va lui 30 cm", "STM32:THA_EARTH_STACK+STM32:NANG_THAN+STM32:THA_SKY_HIGH+NAV2:retreat_sky_30cm"),
    ("Lap lai voi spot tiep theo da do; khi het spot hoac het 180 giay thi dung an toan", "WAIT:post_mustika_loop"),
]

# Cau hinh model dung cho preflight, tach khoi danh sach chien thuat.
VISION_ASSETS = {
    "earth": {"class": "earth_red", "weights": "br_robot/br_vision/best.pt"},
    "sky": {"class": "sky_blue", "weights": "br_robot/br_vision/models/sky.pt"},
    "mustika": {"class": "mustika", "weights": "br_robot/br_vision/models/mustika.pt"},
    "block_placement": {"class": "block_placement_area",
                         "weights": "br_robot/br_vision/models/block_placement.pt"},
    "central_pillar": {"class": "central_pillar",
                        "weights": "br_robot/br_vision/models/central_pillar.pt"},
}

FULL_MISSION_EXECUTOR_IMPLEMENTED = True
MULTI_MODEL_INFERENCE_IMPLEMENTED = True


def configure_local_ai_compute() -> dict[str, int | str]:
    """Give local inference every allowed logical CPU unless explicitly capped."""
    try:
        profile = json.loads(LOCAL_AI_PROFILE.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        profile = {}
    try:
        affinity_count = len(os.sched_getaffinity(0))
    except (AttributeError, OSError):
        affinity_count = os.cpu_count() or 1
    reserve = max(0, int(profile.get("reserve_logical_cpus", 0)))
    available_for_ai = max(1, affinity_count - reserve)
    requested = int(os.environ.get(
        "BR_AI_CPU_THREADS", profile.get("cpu_threads", affinity_count)))
    threads = max(1, min(requested, available_for_ai))
    interop_requested = int(os.environ.get(
        "BR_AI_INTEROP_THREADS", profile.get("cpu_interop_threads", 4)))
    interop = max(1, min(interop_requested, threads))
    os.environ.setdefault("BR_AI_CPU_THREADS", str(threads))
    os.environ.setdefault("OMP_NUM_THREADS", str(threads))
    os.environ.setdefault("MKL_NUM_THREADS", str(threads))
    os.environ.setdefault("OPENBLAS_NUM_THREADS", str(threads))
    return {"cpu_threads": threads, "interop_threads": interop,
            "device": os.environ.get("BR_AI_DEVICE", profile.get("vision_backend", "auto"))}


def print_strategy() -> None:
    """Print only the simple editable tactic list; no hardware is contacted."""
    for index, (description, command) in enumerate(STRATEGY, start=1):
        print(f"{index:02d}. {description} -> {command}")


def print_local_ai_status() -> int:
    """Report local AI assets without opening ROS, camera, network, or actuators."""
    print("AI LOCAL BR — kiểm tra ngoại tuyến")
    profile_ok = LOCAL_AI_PROFILE.is_file()
    print("[OK] cấu hình local brain: %s" % LOCAL_AI_PROFILE if profile_ok else
          "[THIẾU] cấu hình local brain: %s" % LOCAL_AI_PROFILE)
    try:
        from br_ai_core.robot_brain_v1 import LocalRobotBrain
        brain = LocalRobotBrain()
        print("[OK] lõi quyết định: LocalRobotBrain, 13 lớp phân xử")
        print("[OK] local-only; không gửi lệnh cơ cấu trực tiếp")
    except Exception as exc:
        print("[LỖI] không nạp được lõi AI: %s" % exc)
        brain = None

    total_bytes = 0
    missing = []
    for name, asset in VISION_ASSETS.items():
        path = ROOT / asset["weights"]
        if path.is_file():
            size = path.stat().st_size
            total_bytes += size
            print("[OK] model %-14s %s (%d bytes)" % (name, path, size))
        else:
            missing.append(name)
            print("[THIẾU] model %-11s %s" % (name, path))
    print("[INFO] tổng dung lượng checkpoint hiện có: %d bytes" % total_bytes)

    rl_report = LOCAL_AI_ROOT / "rl" / "evaluation_report.json"
    if rl_report.is_file():
        try:
            result = json.loads(rl_report.read_text(encoding="utf-8"))
            episodes = result.get("evaluation_episodes", "?")
            print("[RL] PPO thử nghiệm: %s/%s đích, va chạm %s/%s; phạm vi: %s" % (
                result.get("successes", "?"), episodes, result.get("collisions", "?"),
                episodes, result.get("policy_scope", "chưa ghi")))
            if float(result.get("success_rate", 0.0)) < 0.80:
                print("[BLOCK] checkpoint PPO chưa đạt tiêu chí để dùng điều khiển robot")
        except (OSError, json.JSONDecodeError, TypeError, ValueError) as exc:
            print("[CẢNH BÁO] không đọc được kết quả PPO: %s" % exc)
    else:
        print("[THIẾU] báo cáo đánh giá PPO: %s" % rl_report)

    compute = configure_local_ai_compute()
    print("[INFO] CPU AI: %s luồng; thiết bị ưu tiên: %s" % (
        compute["cpu_threads"], compute["device"]))
    if brain is not None and not missing:
        print("[INFO] model assets đầy đủ; preflight phần cứng/hiệu chuẩn vẫn cần chạy riêng")
    else:
        print("[BLOCK] chưa thể chạy full mission local AI")
    return 0 if brain is not None else 2


def validate_strategy_plan() -> list[str]:
    """Check editable strategy data before any device or camera is opened."""
    errors = []
    if not STRATEGY:
        return ["Danh sach chien thuat dang rong"]
    for index, step in enumerate(STRATEGY, start=1):
        if not isinstance(step, tuple) or len(step) != 2:
            errors.append(f"Buoc {index}: can co dang (mo ta, lenh)")
            continue
        description, command = step
        if not isinstance(description, str) or not description.strip():
            errors.append(f"Buoc {index}: thieu mo ta")
        if not isinstance(command, str) or not command.startswith(("NAV2:", "STM32:", "WAIT:")):
            errors.append(f"Buoc {index}: lenh phai bat dau NAV2:, STM32: hoac WAIT:")
    return errors


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description="BR Robocon2027 strategy plan")
    parser.add_argument("--config", default=str(VISION_DIR / "config.yaml"))
    parser.add_argument("--show-strategy", action="store_true",
                        help="in danh sach chien thuat; khong mo camera/network")
    parser.add_argument("--preflight-only", action="store_true",
                        help="kiem tra dieu kien offline; khong mo camera/network")
    return parser.parse_args(argv)


class MultiModelDetector:
    """Run each independently trained checkpoint and merge typed detections."""

    def __init__(self, config_path: Path, assets: dict[str, dict[str, str]]):
        base = yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
        missing = [
            f"{key}: {(ROOT / asset['weights']).resolve()}"
            for key, asset in assets.items()
            if not (ROOT / asset["weights"]).is_file()
        ]
        if missing:
            raise FileNotFoundError("checkpoint .pt chua co:\n  " + "\n  ".join(missing))
        self._temp_paths: list[str] = []
        self.detectors = []
        self.expected_classes = {}
        self.active_classes: set[str] = set()
        try:
            for model_index, (model_key, asset) in enumerate(assets.items(), start=1):
                weights = (ROOT / asset["weights"]).resolve()
                expected = str(asset["class"]).strip().lower()
                if not weights.is_file():
                    raise FileNotFoundError(f"thieu checkpoint {model_key}: {weights}")
                cfg = copy.deepcopy(base)
                cfg["weights"] = str(weights)
                cfg["required_classes"] = [expected]
                with tempfile.NamedTemporaryFile("w", suffix=".yaml", encoding="utf-8", delete=False) as handle:
                    yaml.safe_dump(cfg, handle, allow_unicode=True)
                    cfg_path = handle.name
                self._temp_paths.append(cfg_path)
                detector = BlockDetector(cfg_path)
                names = detector.names.values() if isinstance(detector.names, dict) else detector.names
                normalized_names = {str(value).strip().lower() for value in names}
                if expected not in normalized_names:
                    raise ValueError(f"checkpoint {model_key} khong co class '{expected}' (co: {sorted(normalized_names)})")
                self.detectors.append((model_index, model_key, expected, detector))
                self.expected_classes[model_key] = expected
        except Exception:
            self.close()
            raise
        if not self.detectors:
            raise ValueError("khong co model nao de infer")
        self.geometry_calibrated = all(det.geometry_calibrated for _, _, _, det in self.detectors)
        self.active_classes = set(self.expected_classes.values())

    def set_active_classes(self, class_names):
        selected = {str(name).strip().lower() for name in class_names}
        valid = set(self.expected_classes.values())
        unknown = selected - valid
        if unknown:
            raise ValueError("no checkpoint registered for class(es): " + ", ".join(sorted(unknown)))
        self.active_classes = selected

    def detect(self, color_bgr, depth_m):
        merged = []
        for model_index, _, expected, detector in self.detectors:
            if expected not in self.active_classes:
                continue
            for detection in detector.detect(color_bgr, depth_m):
                if detection.cls_name.strip().lower() != expected:
                    continue
                # Track IDs from separate models are disjoint in the merged frame.
                detection.track_id = (model_index << 24) | (int(detection.track_id) & 0xFFFFFF)
                merged.append(detection)
        return merged

    def draw(self, color_bgr, detections):
        return self.detectors[0][3].draw(color_bgr, detections)

    def close(self):
        for path in getattr(self, "_temp_paths", []):
            try:
                os.unlink(path)
            except OSError:
                pass
        self._temp_paths = []


def full_strategy_blockers(detector: MultiModelDetector | None = None) -> list[str]:
    """Collect static conditions that must pass before any robot output is armed."""
    blockers = list(validate_strategy_plan())
    missing_weights = [
        f"{name}: {ROOT / asset['weights']}"
        for name, asset in VISION_ASSETS.items()
        if not (ROOT / asset["weights"]).is_file()
    ]
    if missing_weights:
        blockers.append("Thieu checkpoint .pt da train: " + "; ".join(missing_weights))
    if not MULTI_MODEL_INFERENCE_IMPLEMENTED:
        blockers.append("Chua co multi-model inference")
    if detector is not None and not detector.geometry_calibrated:
        blockers.append("Camera/depth calibration chua duoc xac nhan")
    if not CAMERA_CONFIG.is_file():
        blockers.append(f"Thieu camera config: {CAMERA_CONFIG}")
    else:
        try:
            camera_cfg = yaml.safe_load(CAMERA_CONFIG.read_text(encoding="utf-8")) or {}
            if (camera_cfg.get("calibration") or {}).get("confirmed") is not True:
                blockers.append("Camera/depth extrinsic, intrinsics va registration chua commissioning")
        except (OSError, yaml.YAMLError) as exc:
            blockers.append(f"Khong doc duoc camera config: {exc}")

    if not BR_WAYPOINTS.is_file():
        blockers.append(f"Thieu waypoint file: {BR_WAYPOINTS}")
    else:
        try:
            waypoint_doc = yaml.safe_load(BR_WAYPOINTS.read_text(encoding="utf-8")) or {}
            parameters = waypoint_doc.get("br_waypoint_navigator", {}).get("ros__parameters", {})
            required = (
                "waypoint_ramp_entry", "waypoint_transfer", "waypoint_l1_earth_staging",
                "waypoint_tower1", "waypoint_stairs_l1", "waypoint_stairs_l2",
                "waypoint_l2_earth_staging", "waypoint_tower2", "waypoint_central_pillar",
            )
            unset = [key for key in required if len(parameters.get(key, [])) != 3]
            if unset:
                blockers.append("Waypoint map-frame chua do: " + ", ".join(unset))
            extra_count = 0
            for index in range(16):
                pose = parameters.get("waypoint_extra_tower_spot_%d" % index, [])
                if len(pose) != 3:
                    break
                extra_count += 1
            if extra_count == 0:
                blockers.append("Chua do waypoint Building Spot trong khu tiep theo Mustika")
        except (OSError, ValueError, TypeError, AttributeError) as exc:
            blockers.append(f"Khong doc duoc waypoint file: {exc}")
    if not BR_NAV2_PARAMS.is_file():
        blockers.append(f"Thieu Nav2 params: {BR_NAV2_PARAMS}")
    else:
        try:
            nav2_doc = yaml.safe_load(BR_NAV2_PARAMS.read_text(encoding="utf-8")) or {}
            planner = (nav2_doc.get("planner_server", {}).get("ros__parameters", {})
                       .get("GridBased", {}).get("plugin"))
            if planner != "nav2_smac_planner::SmacPlanner2D":
                blockers.append("Nav2 planner chua la SmacPlanner2D/A*")
            safety = nav2_doc.get("br_navigation_safety", {}).get("ros__parameters", {})
            required_safety = ("robot_footprint_confirmed", "localization_and_tf_confirmed",
                               "lidar_scan_confirmed", "velocity_bridge_and_estop_confirmed")
            unconfirmed = [name for name in required_safety if safety.get(name) is not True]
            if unconfirmed:
                blockers.append("Nav2 chua commissioning: " + ", ".join(unconfirmed))
        except (OSError, yaml.YAMLError, TypeError, AttributeError) as exc:
            blockers.append(f"Khong doc duoc Nav2 params: {exc}")

    if not FULL_MISSION_EXECUTOR_IMPLEMENTED:
        blockers.append("Chua co mission action dispatcher")
    if not (LOCAL_AI_SRC / "br_ai_core" / "strategy_v1" / "planner.py").is_file():
        blockers.append("Thieu AI local StrategicPlanner: " + str(LOCAL_AI_SRC))
    else:
        try:
            from br_ai_core.robot_brain_v1 import LocalRobotBrain as _LocalRobotBrain
            _LocalRobotBrain()
        except Exception as exc:
            blockers.append("Khong nap duoc local AI StrategicPlanner: " + str(exc))
    if not STEPPER_LEVEL_TRANSITION_COMMISSIONED:
        blockers.append("Chua commissioning trinh tu stepper/bánh phụ L1<->L2; firmware chua co ha than duoc xac nhan")
    if not CAMERA_SCAN_LIMITS_CONFIRMED:
        blockers.append("Chua xac nhan gioi han co khi camera servo khi quet 0..180 do")
    if not MUSTIKA_HEIGHT_800MM_CONFIRMED:
        blockers.append("Chua xac nhan hanh trinh nang Mustika dat cao do 800 mm")
    if SKY_RED_UP_ANGLE_DEG is None:
        blockers.append("Chua hieu chuan goc MG995 de mat do Sky huong len")
    elif not 0 <= SKY_RED_UP_ANGLE_DEG <= 180:
        blockers.append("SKY_RED_UP_ANGLE_DEG phai trong 0..180")

    if not STM32_ACTUATOR_HEADER.is_file():
        blockers.append("Khong tim thay firmware actuator gate")
    else:
        firmware = STM32_ACTUATOR_HEADER.read_text(encoding="utf-8", errors="replace")
        if "#define PNEUMATIC_IO_COMMISSIONED 0U" in firmware:
            blockers.append("Firmware dang khoa van (PNEUMATIC_IO_COMMISSIONED=0U)")
    if not STM32_PROTOCOL_SOURCE.is_file():
        blockers.append("Khong tim thay firmware command table")
    else:
        protocol_source = STM32_PROTOCOL_SOURCE.read_text(encoding="utf-8", errors="replace")
        if '{"XUONG", ROBOT_CMD_UNSUPPORTED_ACTION}' in protocol_source:
            blockers.append("Firmware dang danh dau XUONG la UNSUPPORTED; chua the chay chu trinh xuong tang")
    if not ASSET_REGISTRY.is_file():
        blockers.append(f"Thieu registry model: {ASSET_REGISTRY}")
    if not STM32_ACTUATOR_HEADER.is_file() or not STM32_PROTOCOL_SOURCE.is_file():
        blockers.append(
            "Khong tim thay source STM32; dat BR_STM32_PROJECT den thu muc project firmware "
            "(hien tai: " + str(STM32_PROJECT) + ")")
    if resolve_openni_lib_dir() is None:
        blockers.append("Thieu OpenNI2 Orbbec runtime; dat BR_OPENNI2_PATH den SDK Orbbec")
    if resolve_depth_dump() is None:
        blockers.append(
            "Thieu depth_dump; dat BR_DEPTH_DUMP hoac build br_robot/br_vision/depth_dump")
    return blockers


class FullMissionExecutorNode:
    """ROS action executor: bridge task FSM, scene inference and STM32 completion."""

    def __new__(cls, detector, args):
        import rclpy
        from cv_bridge import CvBridge
        from rclpy.node import Node
        from rclpy.action import ActionClient
        from action_msgs.msg import GoalStatus
        from geometry_msgs.msg import PoseStamped
        from nav2_msgs.action import NavigateToPose
        from nav2_msgs.msg import SpeedLimit
        from sensor_msgs.msg import Image, LaserScan
        from nav_msgs.msg import OccupancyGrid
        from std_msgs.msg import Bool, String, UInt8
        from tf2_ros import Buffer, TransformListener
        from rclpy.time import Time
        from br_interfaces.msg import MissionAction, MissionEvent, MissionState, RobotTelemetry
        from br_ai_core.strategy_v1.domain import (
            DecisionStatus, MatchState, RobotZone, TaskKind,
        )
        from br_ai_core.robot_brain_v1 import LocalRobotBrain

        class _Node(Node):
            def __init__(self):
                super().__init__("br_full_mission_executor")
                self.detector = detector
                self.args = args
                self.bridge = CvBridge()
                self.event_pub = self.create_publisher(MissionEvent, "/br/task/event", 20)
                self.ai_event_sub = self.create_subscription(
                    MissionEvent, "/br/task/event", self.on_ai_event, 20)
                self.action_forward_pub = self.create_publisher(MissionAction, "/br/task/action", 5)
                self.enable_pub = self.create_publisher(Bool, "/br/enable", 5)
                self.sky_servo_pub = self.create_publisher(UInt8, "/br/servo/sky/angle", 5)
                self.speed_limit_pub = self.create_publisher(SpeedLimit, "/speed_limit", 10)
                self.retreat_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
                self.action_sub = self.create_subscription(MissionAction, "/br/task/action", self.on_action, 20)
                self.state_sub = self.create_subscription(MissionState, "/br/task/state", self.on_state, 10)
                self.telemetry_sub = self.create_subscription(RobotTelemetry, "/br/stm32/telemetry", self.on_telemetry, 20)
                self.status_sub = self.create_subscription(String, "/br/stm32/packet", self.on_status, 30)
                self.fault_sub = self.create_subscription(String, "/br/stm32/fault", self.on_fault, 10)
                self.scan_sub = self.create_subscription(LaserScan, "/scan", self.on_scan, 10)
                self.map_sub = self.create_subscription(OccupancyGrid, "/map", self.on_map, 1)
                self.color_sub = self.create_subscription(Image, "/camera/color/image_raw", self.on_color, 5)
                self.depth_sub = self.create_subscription(Image, "/camera/depth/image_raw", self.on_depth, 5)
                self.tf_buffer = Buffer()
                self.tf_listener = TransformListener(self.tf_buffer, self)
                waypoint_doc = yaml.safe_load(BR_WAYPOINTS.read_text(encoding="utf-8")) or {}
                waypoint_parameters = waypoint_doc["br_waypoint_navigator"]["ros__parameters"]
                self.transfer_pose = waypoint_parameters["waypoint_transfer"]
                if len(self.transfer_pose) != 3:
                    raise RuntimeError("waypoint_transfer must be surveyed [x,y,yaw]")
                self.ai_extra_spots = []
                for index in range(16):
                    pose = waypoint_parameters.get("waypoint_extra_tower_spot_%d" % index, [])
                    if len(pose) != 3:
                        break
                    self.ai_extra_spots.append("extra_tower_spot_%d" % index)
                self.ai_planner = LocalRobotBrain()
                self.ai_extra_spot_index = 0
                self.ai_extra_stage = 0
                self.ai_mustika_verified = False
                self.match_started_monotonic = None
                self.scan_stamp = 0.0
                self.scan_valid = False
                self.mustika_transfer_pending = False
                self.transfer_pose_frames = 0
                self.timer = self.create_timer(0.05, self.on_tick)
                self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                self.stm32 = (args.stm32_ip, args.motion_port)
                self.state = None
                self._latest_mission_state = None
                self.round = 0
                self.last_telemetry = 0.0
                self.last_range_sample_at = 0.0
                self.telemetry = None
                self.color = self.depth = None
                self.color_stamp = self.depth_stamp = 0.0
                self.detections = []
                self.last_infer = 0.0
                self.scene_frames = 0
                self.waiting = None
                self.pending = None
                self.command_queue = []
                self.last_event_action = None
                self.failed = False
                self.auto_start_due = 0.0
                self.selfcheck_started = 0.0
                self.enable_sent = False
                self._last_scene = None
                self.camera_scan_active = False
                self.camera_scan_angles = []
                self.camera_scan_settle_until = 0.0
                self.transfer_pick_queue = []
                self._last_verification = None
                self.get_logger().info(
                    "Local BR 13-layer brain loaded (%d configured extra spots); "
                    "strategy, sensing, map, route, motion, actuator, rules, safety, "
                    "deadline and arbitration layers are active." % len(self.ai_extra_spots))
                self.get_logger().info("Mission executor online; waiting for gated Task Manager actions")

            def on_ai_event(self, msg):
                try:
                    payload = json.loads(msg.payload_json) if msg.payload_json else {}
                except json.JSONDecodeError:
                    return
                if msg.name == "START_SIGNAL" and self.match_started_monotonic is None:
                    self.match_started_monotonic = time.monotonic()
                elif msg.name == "MUSTIKA_ENSHRINED":
                    self.ai_mustika_verified = True
                    self.ai_extra_spot_index = 0
                    self.ai_extra_stage = 0
                elif msg.name == "POST_MUSTIKA_EARTH_BASE_PLACED":
                    self.ai_extra_stage = 1
                elif msg.name == "POST_MUSTIKA_EARTH_MIDDLE_PLACED":
                    self.ai_extra_stage = 2
                elif msg.name == "POST_MUSTIKA_TOWER_COMPLETE":
                    self.ai_extra_spot_index = min(
                        self.ai_extra_spot_index + 1, len(self.ai_extra_spots))
                    self.ai_extra_stage = 0

            def _ai_match_state(self, action_name):
                mission = self._latest_mission_state
                telemetry = self.telemetry
                if mission is None or self.match_started_monotonic is None:
                    raise RuntimeError("AI brain has no active mission snapshot")
                if action_name in ("wait_direct_block_handover",
                                   "wait_post_mustika_earth_handover",
                                   "wait_post_mustika_earth_sky_handover",
                                   "support_mustika_for_direct_handover"):
                    zone = RobotZone.TRANSFER
                    location = "transfer"
                elif action_name in ("stage_earth_at_l1", "build_tower1_next_layer",
                                     "place_tower1_earth_middle", "place_tower1_sky"):
                    zone = RobotZone.L1
                    location = "l1"
                elif action_name in ("stage_earth_at_l2", "build_tower2_next_layer",
                                     "place_tower2_earth_middle", "place_tower2_sky"):
                    zone = RobotZone.L2
                    location = "l2"
                elif action_name == "verify_two_complete_towers_and_shared_area":
                    zone = RobotZone.SANCTUARY
                    location = "sanctuary"
                elif action_name == "place_mustika":
                    zone = RobotZone.CENTRAL_PILLAR
                    location = "central_pillar"
                elif action_name in ("place_post_mustika_earth_base",
                                     "place_post_mustika_earth_middle",
                                     "place_post_mustika_sky"):
                    zone = RobotZone.L1
                    location = self.ai_extra_spots[self.ai_extra_spot_index]                         if self.ai_extra_spot_index < len(self.ai_extra_spots) else None
                else:
                    zone = RobotZone.UNKNOWN
                    location = None

                carried = ["earth"] * int(mission.earth_carried)
                carried.extend(["sky"] * int(mission.sky_carried))
                # The tower is one planner-level task with several verified
                # placement actions. Preserve its original Earth+Sky intent
                # while the task manager consumes each gripper in sequence.
                tower1_continuation = action_name in (
                    "build_tower1_next_layer", "place_tower1_earth_middle",
                    "place_tower1_sky")
                tower2_continuation = action_name in (
                    "build_tower2_next_layer", "place_tower2_earth_middle",
                    "place_tower2_sky")
                if tower1_continuation or tower2_continuation:
                    carried = ["earth", "sky"]
                if bool(mission.mustika_carried):
                    carried.append("mustika")
                fresh = bool(telemetry and time.monotonic() - self.last_telemetry <= 0.30)
                safety_ok = bool(
                    fresh and self.enable_sent and not self.failed and
                    (int(telemetry.safety_flags) & 0x10) == 0)
                elapsed = (time.monotonic() - self.match_started_monotonic)
                return MatchState(
                    elapsed_s=max(0.0, elapsed),
                    state_age_s=(time.monotonic() - self.last_telemetry) if fresh else 999.0,
                    robot_zone=zone,
                    robot_location=location,
                    safety_ok=safety_ok,
                    localization_valid=self._localization_valid(),
                    emergency_stop=self.failed or self.state in (
                        "ERROR", "EMERGENCY_STOP", "MATCH_ENDED"),
                    controller_connected=bool(
                        fresh and telemetry.accepted_command_seq_valid and
                        telemetry.cylinder_limits_valid and telemetry.stepper_limits_valid),
                    carried_blocks=tuple(carried),
                    earth_staged_l1=bool(mission.earth_staged_l1 or tower1_continuation),
                    tower1_built=bool(mission.tower1_complete),
                    tower1_verified=bool(mission.tower1_complete),
                    earth_staged_l2=bool(mission.earth_staged_l2 or tower2_continuation),
                    tower2_built=bool(mission.tower2_complete),
                    tower2_verified=bool(mission.tower2_complete),
                    sanctuary_completed=bool(mission.sanctuary_achieved),
                    mustika_received=bool(mission.mustika_carried or self.ai_mustika_verified),
                    mustika_placed=self.ai_mustika_verified,
                    mustika_verified=self.ai_mustika_verified,
                    extra_spots=tuple(self.ai_extra_spots),
                    extra_spot_index=self.ai_extra_spot_index,
                    extra_stage=self.ai_extra_stage,
                )

            def _localization_valid(self):
                try:
                    tf = self.tf_buffer.lookup_transform("map", "base_link", Time())
                    tr = tf.transform.translation
                    q = tf.transform.rotation
                    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                     1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                    self.ai_planner.observe_world("localization",
                        {"x": float(tr.x), "y": float(tr.y), "z": float(tr.z),
                         "yaw": yaw, "valid": True})
                    return True
                except Exception:
                    self.ai_planner.observe_world("localization", {"valid": False})
                    return False

            def _ai_authorize_action(self, action_name):
                expected_tasks = {
                    "wait_direct_block_handover": TaskKind.RECEIVE_BLOCKS,
                    "wait_post_mustika_earth_handover": TaskKind.RECEIVE_BLOCKS,
                    "wait_post_mustika_earth_sky_handover": TaskKind.RECEIVE_BLOCKS,
                    "stage_earth_at_l1": TaskKind.STAGE_EARTH,
                    "stage_earth_at_l2": TaskKind.STAGE_EARTH,
                    "build_tower1_next_layer": TaskKind.BUILD_TOWER,
                    "place_tower1_earth_middle": TaskKind.BUILD_TOWER,
                    "place_tower1_sky": TaskKind.BUILD_TOWER,
                    "build_tower2_next_layer": TaskKind.BUILD_TOWER,
                    "place_tower2_earth_middle": TaskKind.BUILD_TOWER,
                    "place_tower2_sky": TaskKind.BUILD_TOWER,
                    "verify_two_complete_towers_and_shared_area": TaskKind.ENTER_SANCTUARY,
                    "support_mustika_for_direct_handover": TaskKind.RECEIVE_MUSTIKA,
                    "place_mustika": TaskKind.PLACE_MUSTIKA,
                    "place_post_mustika_earth_base": TaskKind.PLACE_EXTRA_BASE,
                    "place_post_mustika_earth_middle": TaskKind.PLACE_EXTRA_MIDDLE,
                    "place_post_mustika_sky": TaskKind.PLACE_EXTRA_TOP,
                }
                expected = expected_tasks.get(action_name)
                if expected is None:
                    return True
                try:
                    decision = self.ai_planner.decide(self._ai_match_state(action_name))
                except Exception as exc:
                    self.fail("Local AI could not construct a mission decision: " + str(exc))
                    return False
                world = self.ai_planner.world_snapshot()
                fresh_sources = sorted(name for name, source in world["sources"].items()
                                       if source["healthy"])
                agent_trace = ",".join(
                    "%s:%s" % (vote.agent, "allow" if vote.approved else "veto")
                    for vote in self.ai_planner.last_agent_trace)
                self.get_logger().info(
                    "[AI-AGENTS] task=%s status=%s world=%.2f/1 degraded=%s "
                    "sources=%s votes=%s reason=%s" % (
                        decision.task.value, decision.status.value, world["confidence"],
                        ",".join(world["degraded_sources"]), ",".join(fresh_sources),
                        agent_trace, decision.reason))
                if not self.ai_planner.authorizes(decision, expected):
                    self.fail("Local AI vetoed %s: proposed %s/%s (%s)" % (
                        action_name, decision.task.value, decision.status.value,
                        decision.reason))
                    return False
                required_blocks = {
                    "wait_direct_block_handover": {
                        0: ("earth",), 1: ("earth", "sky"),
                        2: ("earth",), 3: ("earth", "sky"),
                    }.get(self.round),
                    "wait_post_mustika_earth_handover": ("earth",),
                    "wait_post_mustika_earth_sky_handover": ("earth", "sky"),
                    "stage_earth_at_l1": ("earth",),
                    "stage_earth_at_l2": ("earth",),
                    "support_mustika_for_direct_handover": ("mustika",),
                    "place_mustika": ("mustika",),
                    "place_post_mustika_earth_base": ("earth",),
                    "place_post_mustika_earth_middle": ("earth",),
                    "place_post_mustika_sky": ("sky",),
                }.get(action_name)
                if required_blocks is not None and tuple(decision.blocks) != required_blocks:
                    self.fail("Local AI block-inventory veto for %s: expected %s, planned %s" % (
                        action_name, required_blocks, tuple(decision.blocks)))
                    return False
                return True

            def _set_verification_evidence(self, source, samples, details=None):
                self._last_verification = {
                    "source": source, "samples": int(samples), "at": time.monotonic(),
                    "details": details or {},
                }

            def publish_event(self, name, payload=None):
                accepted, explanation = self.ai_planner.confirm_result(
                    name, self._last_verification)
                if not accepted:
                    self.fail("AI rejected unverified result %s: %s" % (name, explanation))
                    return
                if name in self.ai_planner.verified_results:
                    self.get_logger().info("[AI-VERIFY] %s: %s" % (name, explanation))
                    self._last_verification = None
                msg = MissionEvent()
                msg.name = name
                msg.payload_json = json.dumps(payload or {}, separators=(",", ":"))
                self.event_pub.publish(msg)
                self.get_logger().info("Mission event %s %s" % (name, msg.payload_json))

            def on_state(self, msg):
                self._latest_mission_state = msg
                self.ai_planner.observe_world("mission", {
                    "state": str(msg.state), "round": int(msg.transfer_round),
                    "earth_carried": int(msg.earth_carried),
                    "sky_carried": int(msg.sky_carried),
                    "valid": True,
                    "mustika_carried": bool(msg.mustika_carried),
                    "tower1_complete": bool(msg.tower1_complete),
                    "tower2_complete": bool(msg.tower2_complete),
                })
                self.state = msg.state
                self.round = int(msg.transfer_round)
                if msg.state in ("ERROR", "EMERGENCY_STOP", "MATCH_ENDED"):
                    self.disable_motion()

            def on_telemetry(self, msg):
                self.telemetry = msg
                self.last_telemetry = time.monotonic()
                self.last_range_sample_at = self.last_telemetry
                self.ai_planner.observe_world("stm32", {
                    "safety_flags": int(msg.safety_flags),
                    "encoders_valid": bool(msg.encoders_valid),
                    "imu_yaw_valid": bool(msg.imu_yaw_valid),
                    "cylinder_limits_valid": bool(msg.cylinder_limits_valid),
                    "stepper_limits_valid": bool(msg.stepper_limits_valid),
                    "object_presence_valid": bool(msg.object_presence_valid),
                    "object_presence_mask": int(msg.object_presence_mask),
                    "accepted_command_seq_valid": bool(msg.accepted_command_seq_valid),
                    "valid": bool(msg.encoders_valid and msg.imu_yaw_valid and
                                  msg.cylinder_limits_valid and msg.stepper_limits_valid and
                                  msg.object_presence_valid),
                }, self.last_telemetry)
                self.ai_planner.observe_world("motion", {
                    # Firmware exposes encoder/IMU validity; its optional
                    # body_velocity estimate is not populated yet.
                    "valid": bool(msg.encoders_valid and msg.imu_yaw_valid),
                    "encoders_valid": bool(msg.encoders_valid),
                    "imu_yaw_valid": bool(msg.imu_yaw_valid),
                    "body_velocity_valid": bool(msg.body_velocity_valid),
                }, self.last_telemetry)
                self.ai_planner.observe_world("actuator", {
                    "valid": bool(msg.cylinder_limits_valid and msg.stepper_limits_valid and
                                  msg.object_presence_valid),
                    "cylinder_limits_valid": bool(msg.cylinder_limits_valid),
                    "stepper_limits_valid": bool(msg.stepper_limits_valid),
                    "object_presence_valid": bool(msg.object_presence_valid),
                }, self.last_telemetry)

            def on_map(self, msg):
                cells = int(msg.info.width) * int(msg.info.height)
                known = sum(value >= 0 for value in msg.data)
                self.ai_planner.observe_world("map", {
                    "width": int(msg.info.width), "height": int(msg.info.height),
                    "resolution": float(msg.info.resolution),
                    "known_cells": int(known),
                    "valid": bool(cells > 0 and len(msg.data) == cells and known >= 20 and
                                  math.isfinite(float(msg.info.resolution)) and
                                  float(msg.info.resolution) > 0.0),
                })

            def on_scan(self, msg):
                good = [r for r in msg.ranges if msg.range_min <= r <= msg.range_max]
                self.scan_valid = len(good) >= 20
                self.scan_stamp = time.monotonic()
                self.ai_planner.observe_world("lidar", {
                    "valid": self.scan_valid,
                    "valid_rays": len(good), "valid": self.scan_valid,
                    "nearest_obstacle_m": min(good) if good else None,
                }, self.scan_stamp)
                self._update_navigation_speed(min(good) if good else None)

            def _update_navigation_speed(self, nearest_obstacle_m):
                """Cap Nav2 speed using live clearance, carried load and match time."""
                message = SpeedLimit()
                message.percentage = False
                mission = self._latest_mission_state
                navigation_active = bool(self.state and str(self.state).startswith("NAVIGATE_"))
                if not navigation_active:
                    message.speed_limit = 0.0  # Nav2 convention: remove temporary limit.
                    self.speed_limit_pub.publish(message)
                    return
                if nearest_obstacle_m is None:
                    message.speed_limit = 0.10
                elif nearest_obstacle_m <= 0.45:
                    message.speed_limit = 0.08
                elif nearest_obstacle_m < 1.50:
                    ratio = (nearest_obstacle_m - 0.45) / (1.50 - 0.45)
                    message.speed_limit = 0.08 + ratio * (0.45 - 0.08)
                else:
                    message.speed_limit = 0.45
                carrying = bool(mission and (mission.earth_carried or mission.sky_carried))
                if carrying:
                    message.speed_limit = min(message.speed_limit, 0.28)
                remaining = 180.0
                if self.match_started_monotonic is not None:
                    remaining = max(0.0, 180.0 -
                                    (time.monotonic() - self.match_started_monotonic))
                if remaining <= 45.0 and not carrying and nearest_obstacle_m is not None and \
                        nearest_obstacle_m >= 1.50:
                    message.speed_limit = 0.50  # Never exceed the configured Nav2 maximum.
                self.speed_limit_pub.publish(message)

            def _at_transfer_pose(self):
                try:
                    transform = self.tf_buffer.lookup_transform("map", "base_link", Time())
                    x = transform.transform.translation.x
                    y = transform.transform.translation.y
                    dx = x - float(self.transfer_pose[0])
                    dy = y - float(self.transfer_pose[1])
                    return dx * dx + dy * dy <= 0.20 * 0.20
                except Exception:
                    return False

            def on_color(self, msg):
                try:
                    self.color = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
                    self.color_stamp = time.monotonic()
                    self.ai_planner.observe_world("rgb", {
                        "width": int(self.color.shape[1]), "height": int(self.color.shape[0]),
                        "valid": bool(self.color.shape[0] > 0 and self.color.shape[1] > 0)
                    }, self.color_stamp)
                except Exception as exc:
                    self.get_logger().error("RGB frame rejected: %s" % exc)

            def on_depth(self, msg):
                try:
                    raw = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
                    if str(msg.encoding).lower() in ("16uc1", "mono16"):
                        self.depth = raw.astype("float32") / 1000.0
                    else:
                        self.depth = raw.astype("float32")
                    self.depth_stamp = time.monotonic()
                    self.ai_planner.observe_world("depth", {
                        "width": int(self.depth.shape[1]), "height": int(self.depth.shape[0]),
                        "valid_depth_pixels": int((self.depth > 0.1).sum()),
                        "valid": bool(int((self.depth > 0.1).sum()) >= 20),
                    }, self.depth_stamp)
                except Exception as exc:
                    self.get_logger().error("Depth frame rejected: %s" % exc)

            def _infer(self):
                now = time.monotonic()
                if (self.color is None or self.depth is None or
                        now - self.color_stamp > 0.25 or now - self.depth_stamp > 0.25 or
                        abs(self.color_stamp - self.depth_stamp) > 0.10 or now - self.last_infer < 0.10):
                    return
                self.last_infer = now
                self.detections = self.detector.detect(self.color, self.depth)
                self.ai_planner.observe_world("vision", {
                    "objects": [{
                        "class": d.cls_name, "confidence": float(d.conf),
                        "locked": bool(d.locked), "track_id": int(d.track_id),
                        "xyz_robot": list(d.xyz_robot) if d.xyz_robot is not None else None,
                        "pose_source": d.pose_src,
                    } for d in self.detections],
                    "active_classes": sorted(self.detector.active_classes),
                    "valid": True,
                }, now)
                if self.waiting is not None and self.waiting.get("vision", True):
                    if self.waiting["predicate"](self.detections):
                        self.scene_frames += 1
                    else:
                        self.scene_frames = 0

            def _scan_for_scene(self, label, predicate, callback, timeout=20.0,
                                target_classes=None):
                if self.waiting is not None or self.pending is not None:
                    self.fail("cannot start camera scan while another action is pending")
                    return
                if target_classes is not None:
                    self.detector.set_active_classes(target_classes)
                self.waiting = {"label": label, "predicate": predicate, "vision": True,
                                "callback": callback, "deadline": time.monotonic() + timeout,
                                "target_classes": tuple(target_classes or ()),
                                "recovery_attempts": 0}
                self.scene_frames = 0
                self.camera_scan_angles = list(CAMERA_SCAN_ANGLES_DEG)
                self.camera_scan_active = True
                self.camera_scan_settle_until = 0.0
                self._send_next_camera_angle()

            def _wait_for_ground_gap(self, callback, label):
                """Require five fresh HCSR04 readings above 35 cm at an L1/L2 edge."""
                if self.waiting is not None or self.pending is not None:
                    self.fail("cannot check an L2 edge while another action is pending")
                    return
                self.waiting = {
                    "label": label,
                    "predicate": lambda _detections: bool(
                        self.telemetry and self.telemetry.range_valid and
                        time.monotonic() - self.last_range_sample_at <= 0.30 and
                        int(self.telemetry.range_mm) > 350),
                    "vision": False,
                    "evidence_source": "range_sensor",
                    "last_sample_at": self.last_range_sample_at,
                    "callback": callback,
                    "deadline": time.monotonic() + 30.0,
                    "recovery_attempts": 0,
                }
                self.scene_frames = 0

            def _send_next_camera_angle(self):
                if not self.camera_scan_active or self.pending is not None:
                    return
                if not self.camera_scan_angles:
                    # Keep searching for the current target until it locks or the
                    # scene deadline expires; only the mission callback changes target.
                    self.camera_scan_angles = list(CAMERA_SCAN_ANGLES_DEG)
                angle = self.camera_scan_angles.pop(0)
                packet = bytes((SERVO_HEADER[0], SERVO_HEADER[1], angle,
                                (SERVO_HEADER[0] + SERVO_HEADER[1] + angle) & 0xFF))
                try:
                    self.tx.sendto(packet, (self.args.stm32_ip, SERVO_PORT))
                except OSError as exc:
                    self.fail("camera servo UDP send failed: " + str(exc))
                    return
                self.pending = {"expected": {"kind": "camera_scan_ack", "angle": angle},
                                "deadline": time.monotonic() + 3.0}
                self.get_logger().info("Camera scan angle %d degrees" % angle)

            def _retreat_sky_30cm(self, callback):
                """Navigate 30 cm behind the current pose before retracting Sky/body."""
                if self.pending is not None or not self.retreat_client.wait_for_server(timeout_sec=0.0):
                    self.fail("Nav2 unavailable for the 30 cm Sky retreat")
                    return
                try:
                    tf = self.tf_buffer.lookup_transform("map", "base_link", Time())
                except Exception as exc:
                    self.fail("cannot read map pose for Sky retreat: " + str(exc))
                    return
                tr = tf.transform.translation
                q = tf.transform.rotation
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                goal = NavigateToPose.Goal()
                goal.pose = PoseStamped()
                goal.pose.header.frame_id = "map"
                goal.pose.header.stamp = self.get_clock().now().to_msg()
                goal.pose.pose.position.x = tr.x - 0.30 * math.cos(yaw)
                goal.pose.pose.position.y = tr.y - 0.30 * math.sin(yaw)
                goal.pose.pose.position.z = tr.z
                goal.pose.pose.orientation = q
                self.pending = {"expected": {"kind": "sky_retreat"},
                                "deadline": time.monotonic() + 25.0}
                future = self.retreat_client.send_goal_async(goal)

                def goal_response(done):
                    if self.failed or self.pending is None:
                        return
                    try:
                        handle = done.result()
                    except Exception as exc:
                        self.fail("Sky retreat goal failed: " + str(exc))
                        return
                    if not handle.accepted:
                        self.fail("Nav2 rejected the 30 cm Sky retreat")
                        return
                    result_future = handle.get_result_async()

                    def goal_result(result_done):
                        if self.failed or self.pending is None:
                            return
                        try:
                            result = result_done.result()
                        except Exception as exc:
                            self.fail("Sky retreat result failed: " + str(exc))
                            return
                        if result.status != GoalStatus.STATUS_SUCCEEDED:
                            self.fail("Nav2 did not complete the 30 cm Sky retreat")
                            return
                        self.pending = None
                        callback()

                    result_future.add_done_callback(goal_result)

                future.add_done_callback(goal_response)

            def _wait_for_object_presence(self, class_name, callback):
                bits = {"earth_red": 0x01, "sky_blue": 0x02, "mustika": 0x04}
                bit = bits.get(class_name)
                if bit is None:
                    self.fail("no possession switch mapping for " + str(class_name))
                    return
                self.waiting = {
                    "label": class_name + " object-in-gripper switch",
                    "vision": False,
                    "predicate": lambda _: bool(
                        self.telemetry and self.telemetry.object_presence_valid and
                        (self.telemetry.object_presence_mask & bit)),
                    "callback": callback,
                    "deadline": time.monotonic() + 2.0,
                    "recovery_attempts": 0,
                }
                self.scene_frames = 0
                self.get_logger().info("Waiting for STM32 gripper switch: " + class_name)

            def _start_transfer_pick(self):
                if not self.transfer_pick_queue:
                    self.publish_event("BLOCKS_SECURED", {
                        "earth": self._transfer_expected[0], "sky": self._transfer_expected[1]})
                    return
                class_name, command = self.transfer_pick_queue.pop(0)
                def visible(detections):
                    return any(d.cls_name == class_name and d.locked and
                               d.pose_src == "depth" for d in detections)
                def pick():
                    self._begin_commands([command], lambda: self._wait_for_object_presence(
                        class_name, self._start_transfer_pick))
                self._scan_for_scene("transfer target " + class_name, visible, pick,
                                     timeout=20.0, target_classes=(class_name,))

            def _scene_classes_in_area(self, detections):
                areas = [d for d in detections if d.cls_name == "block_placement_area" and d.locked]
                earths = [d for d in detections if d.cls_name == "earth_red" and d.locked]
                skies = [d for d in detections if d.cls_name == "sky_blue" and d.locked]
                mustikas = [d for d in detections if d.cls_name == "mustika" and d.locked]
                def inside(item, area):
                    x1, y1, x2, y2 = area.bbox
                    x, y = item.center_px
                    return x1 <= x <= x2 and y1 <= y <= y2
                return areas, earths, skies, mustikas, inside

            def _wait_scene(self, label, predicate, callback, timeout=12.0,
                            target_classes=None):
                if target_classes is not None:
                    self.detector.set_active_classes(target_classes)
                self.waiting = {"label": label, "predicate": predicate, "vision": True,
                                "callback": callback, "deadline": time.monotonic() + timeout,
                                "target_classes": tuple(target_classes or ()),
                                "recovery_attempts": 0}
                self.scene_frames = 0
                self.get_logger().info("Waiting for vision proof: " + label)

            def _begin_commands(self, commands, callback):
                if self.pending is not None:
                    self.fail("overlapping actuator command sequence")
                    return
                self.command_queue = list(commands)
                self.pending = {"callback": callback}
                self._send_next_command()

            def _send_next_command(self):
                if not self.command_queue:
                    callback = self.pending["callback"] if self.pending else None
                    self.pending = None
                    if callback:
                        callback()
                    return
                command = self.command_queue.pop(0)
                if isinstance(command, tuple) and command[0] == "sky_servo":
                    angle = int(command[1])
                    msg = UInt8()
                    msg.data = angle
                    self.sky_servo_pub.publish(msg)
                    expected = {"kind": "sky_servo_ack", "sequence": None}
                else:
                    raw = command.encode("ascii") if isinstance(command, str) else command
                    try:
                        self.tx.sendto(raw, self.stm32)
                    except OSError as exc:
                        self.fail("UDP command send failed: " + str(exc))
                        return
                    command_name = raw.decode("ascii")
                    expected = ("ACT_DONE:VALVE_4_RETRACT" if command_name == "HA_SKY"
                                else "ACT_DONE:" + command_name)
                self.pending["expected"] = expected
                timeout_seconds = 5.0 if isinstance(expected, dict) else 15.0
                if not isinstance(expected, dict):
                    command_name = raw.decode("ascii")
                    if command_name in ("LEO_CAU_THANG", "XUONG", "THA_EARTH_STACK"):
                        timeout_seconds = 55.0
                    elif command_name in ("NANG_THAN", "HA_THAN"):
                        timeout_seconds = 25.0
                self.pending["deadline"] = time.monotonic() + timeout_seconds
                self.get_logger().info("Waiting STM32 completion: " + str(expected))

            def on_status(self, msg):
                try:
                    record = json.loads(msg.data)
                    text = str(record.get("text", ""))
                except (json.JSONDecodeError, AttributeError):
                    return
                expected = self.pending.get("expected") if self.pending else None
                if (isinstance(expected, dict) and expected.get("kind") == "camera_scan_ack" and
                        text == "SERVO_APPLIED:%d" % expected["angle"]):
                    self.pending = None
                    self.camera_scan_settle_until = time.monotonic() + CAMERA_SCAN_SETTLE_SECONDS
                    return
                if text.startswith("ACT_FAULT:"):
                    self.fail("STM32 actuator fault: " + text)
                    return
                if text.startswith(("ACT_REJECTED:", "COMMAND_REJECTED:", "SERVO_REJECTED:")) or text == "ACTION_NOT_IMPLEMENTED":
                    self.fail("STM32 rejected mission command: " + text)
                    return
                if self.pending and text == self.pending.get("expected"):
                    self._set_verification_evidence("stm32_command_ack", 1,
                                                    {"status": text})
                    self._send_next_command()
                    return
                expected = self.pending.get("expected") if self.pending else None
                if expected and isinstance(expected, dict) and expected.get("kind") == "sky_servo_ack":
                    if record.get("type") == "COMMAND_SENT" and record.get("command_id") == 4:
                        expected["sequence"] = record.get("sequence")
                    elif (record.get("type") == "ACK" and expected.get("sequence") is not None and
                          record.get("acknowledged_sequence") == expected["sequence"]):
                        if record.get("result_code") != 0:
                            self.fail("STM32 rejected Sky servo command")
                        else:
                            self._send_next_command()

            def on_fault(self, msg):
                self.fail("STM32/bridge fault: " + msg.data)

            def disable_motion(self):
                try:
                    self.tx.sendto(b"STOP", self.stm32)
                except OSError:
                    pass
                msg = Bool()
                msg.data = False
                self.enable_pub.publish(msg)

            def fail(self, reason):
                if self.failed:
                    return
                self.failed = True
                self.get_logger().error("Full mission stopped: " + reason)
                self.waiting = None
                self.pending = None
                self.camera_scan_active = False
                self.camera_scan_angles = []
                self.command_queue.clear()
                self.disable_motion()
                self.publish_event("EMERGENCY_STOP", {"detail": reason})

            def _recovery_safety_ok(self):
                t = self.telemetry
                return bool(t and time.monotonic() - self.last_telemetry <= 0.30 and
                            self.enable_sent and not self.failed and
                            (int(t.safety_flags) & 0x10) == 0)

            def _telemetry_ready(self):
                t = self.telemetry
                now = time.monotonic()
                if (t is None or now - self.last_telemetry > 0.30 or
                        now - self.scan_stamp > 0.50 or not self.scan_valid or
                        not t.object_presence_valid):
                    return False
                # Validity masks must report fresh wheel, IMU and all limit inputs.
                return bool(t.encoders_valid and t.imu_yaw_valid and
                            t.cylinder_limits_valid and t.stepper_limits_valid)

            def on_action(self, msg):
                if self.failed:
                    return
                try:
                    payload = json.loads(msg.payload_json) if msg.payload_json else {}
                except json.JSONDecodeError:
                    self.fail("malformed MissionAction payload")
                    return
                name = msg.name
                self.get_logger().info("Mission action: " + name)
                if not self._ai_authorize_action(name):
                    return
                if name == "stop_and_self_check":
                    self.disable_motion()
                    self.selfcheck_started = time.monotonic()
                    self.waiting = {"label": "fresh sensors/limits", "predicate": lambda _: self._telemetry_ready(),
                                    "vision": False, "callback": self._selfcheck_ok,
                                    "deadline": time.monotonic() + 15.0}
                    return
                if name.startswith("stop_") or name == "stop_all_and_latch":
                    self.disable_motion()
                    return
                if name == "initialize_mission":
                    if not self._telemetry_ready():
                        self.fail("telemetry/limits not fresh during initialize")
                        return
                    enabled = Bool()
                    enabled.data = True
                    self.enable_pub.publish(enabled)
                    self.enable_sent = True
                    self.waiting = {"label": "fresh STM32 command ACK", "vision": False,
                                    "predicate": lambda _: bool(self.telemetry and
                                        self.telemetry.accepted_command_seq_valid and
                                        time.monotonic() - self.last_telemetry < 0.30),
                                    "callback": lambda: self.publish_event("INITIALIZED"),
                                    "deadline": time.monotonic() + 5.0}
                    self.scene_frames = 0
                    return
                if name == "wait_for_physical_start_switch":
                    # The user-selected run mode starts automatically after the verified self-check.
                    return
                if name == "descend_or_return_transfer_for_round2":
                    # This transition stays on L1; translate the task-manager action to its known waypoint alias.
                    nav = MissionAction()
                    nav.name = "navigate_transfer_for_round2"
                    nav.payload_json = msg.payload_json
                    self.action_forward_pub.publish(nav)
                    return
                if name == "navigate_transfer_and_wait_for_tr_handover":
                    # The waypoint navigator drives to Transfer; use fresh map pose
                    # confirmation before camera-scanning the Mustika handover.
                    self.mustika_transfer_pending = True
                    self.transfer_pose_frames = 0
                    return
                if name.startswith("navigate_"):
                    # Existing br_navigation waypoint navigator owns Nav2 goals and arrival events.
                    return
                if name == "wait_direct_block_handover":
                    self._wait_for_block_handover()
                    return
                if name in ("wait_post_mustika_earth_handover",
                            "wait_post_mustika_earth_sky_handover"):
                    expected = (1, 0) if name.endswith("earth_handover") else (1, 1)
                    self._transfer_expected = expected
                    self.transfer_pick_queue = ([ ("earth_red", "GAP_EARTH") ] * expected[0] +
                                                [ ("sky_blue", "GAP_SKY") ] * expected[1])
                    self._start_transfer_pick()
                    return
                if name in ("stage_earth_at_l1", "stage_earth_at_l2"):
                    event = "EARTH_STAGED_L1" if name.endswith("l1") else "EARTH_STAGED_L2"
                    def area_ready(dets):
                        return any(d.cls_name == "block_placement_area" and d.locked for d in dets)
                    def drop_staged_earth():
                        self._begin_commands(["THA_EARTH"], lambda: self._scan_for_scene(
                            "Earth released in staging area", lambda dets: self._object_in_area("earth_red", dets),
                            lambda: self.publish_event(event), timeout=20.0,
                            target_classes=("earth_red", "block_placement_area")))
                    self._scan_for_scene("block placement area", area_ready, drop_staged_earth,
                                         target_classes=("block_placement_area",))
                    return
                if name == "build_tower1_next_layer":
                    self._publish_staged_base("TOWER1_EARTH_BOTTOM_PLACED")
                    return
                if name == "build_tower2_next_layer":
                    self._publish_staged_base("TOWER2_EARTH_BASE_PLACED")
                    return
                if name in ("place_tower1_earth_middle", "place_tower2_earth_middle"):
                    tower1 = "tower1" in name
                    event = "TOWER1_EARTH_MIDDLE_PLACED" if tower1 else "TOWER2_EARTH_MIDDLE_PLACED"
                    base_number = 1 if tower1 else 3

                    def place_on_recognized_base():
                        self._begin_commands(["THA_EARTH_STACK"],
                                             lambda: self._confirm_earth_layers(
                                                 2, lambda: self.publish_event(event), base_number))

                    self._scan_for_scene("recognize Earth #%d as stack base" % base_number,
                                         lambda dets: any(d.cls_name == "earth_red" and d.locked and
                                                          d.pose_src == "depth" and
                                                          d.center_robot is not None for d in dets),
                                         place_on_recognized_base, timeout=25.0,
                                         target_classes=("earth_red",))
                    return
                if name in ("place_tower1_sky", "place_tower2_sky"):
                    if SKY_RED_UP_ANGLE_DEG is None:
                        self.fail("Sky red-up servo angle is not calibrated")
                        return
                    event = "TOWER1_COMPLETE" if "tower1" in name else "TOWER2_COMPLETE"

                    def place_sky_after_pair_proof():
                        def retreat_then_lower():
                            self._retreat_sky_30cm(lambda: self._begin_commands(
                                ["HA_SKY", "HA_THAN"],
                                lambda: self._confirm_tower(lambda: self.publish_event(event))))
                        self._begin_commands(["NANG_THAN", ("sky_servo", SKY_RED_UP_ANGLE_DEG),
                                              "THA_SKY_HIGH"], retreat_then_lower)

                    self._confirm_earth_layers(2, place_sky_after_pair_proof,
                                               1 if "tower1" in name else 3)
                    return
                if name == "verify_two_complete_towers_and_shared_area":
                    self._scan_for_scene("two complete towers incl. shared area", self._two_towers_visible,
                                         lambda: self.publish_event("SANCTUARY_VERIFIED", {
                                             "complete_towers": 2, "complete_tower_in_shared_area": True}),
                                         timeout=30.0,
                                         target_classes=("earth_red", "sky_blue"))
                    return
                if name == "support_mustika_for_direct_handover":
                    self._begin_commands(["GAP_MUSTIKA"], lambda: self._wait_for_object_presence(
                        "mustika", lambda: self.publish_event(
                            "MUSTIKA_SECURED", {"stable_grip": True})))
                    return
                if name == "place_post_mustika_earth_base":
                    def area_ready(dets):
                        return any(d.cls_name == "block_placement_area" and d.locked for d in dets)
                    def place_base():
                        self._begin_commands(["THA_EARTH"], lambda: self._scan_for_scene(
                            "Earth base placed at next empty Building Spot",
                            lambda dets: self._object_in_area("earth_red", dets),
                            lambda: self.publish_event("POST_MUSTIKA_EARTH_BASE_PLACED"),
                            timeout=25.0, target_classes=("earth_red", "block_placement_area")))
                    self._scan_for_scene("next empty Building Spot", area_ready, place_base,
                                         timeout=25.0, target_classes=("block_placement_area",))
                    return
                if name == "place_post_mustika_earth_middle":
                    spot = int(payload.get("spot_index", 0))
                    self._begin_commands(["THA_EARTH_STACK"], lambda: self._confirm_earth_layers(
                        2, lambda: self.publish_event("POST_MUSTIKA_EARTH_MIDDLE_PLACED"),
                        100 + 2 * spot))
                    return
                if name == "wait_for_match_end_after_all_configured_spots_used":
                    self.disable_motion()
                    self.get_logger().info("All configured empty Building Spots are used; holding safe until 180 s.")
                    return
                if name == "place_post_mustika_sky":
                    if SKY_RED_UP_ANGLE_DEG is None:
                        self.fail("Sky red-up servo angle is not calibrated")
                        return
                    spot = int(payload.get("spot_index", 0))
                    def finish_post_mustika_tower():
                        def retreat_then_lower():
                            self._retreat_sky_30cm(lambda: self._begin_commands(
                                ["HA_SKY", "HA_THAN"], lambda: self._confirm_tower(
                                    lambda: self.publish_event("POST_MUSTIKA_TOWER_COMPLETE"))))
                        self._begin_commands(["NANG_THAN", ("sky_servo", SKY_RED_UP_ANGLE_DEG),
                                              "THA_SKY_HIGH"], retreat_then_lower)
                    self._confirm_earth_layers(2, finish_post_mustika_tower, 100 + 2 * spot)
                    return
                if name == "place_mustika":
                    def pillar_visible(dets):
                        return any(d.cls_name == "central_pillar" and d.locked and
                                   d.pose_src == "depth" for d in dets)
                    def place_on_pillar():
                        self._begin_commands(["THA_MUSTIKA_HIGH"],
                                             lambda: self._scan_for_scene("Mustika stable in Central Pillar",
                                                 self._mustika_on_pillar,
                                                 lambda: self.publish_event("MUSTIKA_ENSHRINED",
                                                                            {"stable_in_receptacle": True}),
                                                 target_classes=("mustika", "central_pillar")))
                    self._scan_for_scene("Central Pillar", pillar_visible, place_on_pillar,
                                         target_classes=("central_pillar",))
                    return
                if name in ("climb_to_l2_for_earth_stage", "climb_to_l2_for_tower2",
                            "climb_to_l2_for_mustika"):
                    def start_climb():
                        self._begin_commands(["LEO_CAU_THANG"],
                                             lambda: self.publish_event("L2_REACHED"))
                    self._wait_for_ground_gap(start_climb,
                                              "HCSR04 confirms the L2 edge")
                    return
                if name in ("descend_to_l1_for_round4", "descend_to_l1_for_mustika",
                            "descend_to_l1_for_post_mustika_transfer"):
                    def start_descent():
                        self._begin_commands(["XUONG"],
                                             lambda: self.publish_event("L1_REACHED"))
                    self._wait_for_ground_gap(start_descent,
                                              "HCSR04 confirms the L1 edge for descent")
                    return
                if name == "stop_and_report_error":
                    self.fail(str(payload.get("detail", "task manager error")))
                    return
                self.fail("no executor mapping for MissionAction: " + name)

            def _selfcheck_ok(self):
                self._set_verification_evidence("sensor_fleet", 5,
                                                {"telemetry": True, "lidar": True})
                self.waiting = None
                self.publish_event("SELF_CHECK_OK")
                # Fully automatic start after successful preflight; no Space key.
                self.auto_start_due = time.monotonic() + 0.25

            def _wait_for_block_handover(self):
                expected = {0: (1, 0), 1: (1, 1), 2: (1, 0), 3: (1, 1)}.get(self.round)
                if expected is None:
                    self.fail("invalid transfer round for block handover")
                    return
                self._transfer_expected = expected
                self.transfer_pick_queue = ([ ("earth_red", "GAP_EARTH") ] * expected[0] +
                                             [ ("sky_blue", "GAP_SKY") ] * expected[1])
                self._start_transfer_pick()

            def _publish_staged_base(self, event):
                # The first/third Earth now occludes the placement-area marker.
                ready = lambda dets: any(d.cls_name == "earth_red" and d.locked and
                                         d.pose_src == "depth" and d.center_robot is not None
                                         for d in dets)
                self._scan_for_scene(event + " base Earth proof", ready,
                                     lambda: self.publish_event(event), timeout=25.0,
                                     target_classes=("earth_red",))

            @staticmethod
            def _earth_detections(detections):
                return [d for d in detections if d.cls_name == "earth_red" and d.locked and
                        d.pose_src == "depth" and d.center_robot is not None]

            def _stacked_earth_pair(self, detections):
                earths = self._earth_detections(detections)
                for i, first in enumerate(earths):
                    for second in earths[i + 1:]:
                        ax1, ay1, ax2, ay2 = first.bbox
                        bx1, by1, bx2, by2 = second.bbox
                        aw, ah = max(1.0, ax2 - ax1), max(1.0, ay2 - ay1)
                        bw, bh = max(1.0, bx2 - bx1), max(1.0, by2 - by1)
                        acx, acy = first.center_px
                        bcx, bcy = second.center_px
                        mean_w, mean_h = (aw + bw) / 2.0, (ah + bh) / 2.0
                        if (abs(acx - bcx) <= 0.40 * mean_w and
                                0.50 * mean_h <= abs(acy - bcy) <= 1.75 * mean_h):
                            return (first, second)
                return None

            def _confirm_earth_layers(self, count, callback, base_number):
                def ready(dets):
                    # Vision must see the base Earth and the new Earth stacked;
                    # the placement-area model is intentionally not required here.
                    return len(self._earth_detections(dets)) >= count and \
                        self._stacked_earth_pair(dets) is not None
                self._scan_for_scene("recognize Earth #%d and Earth #%d as a vertical pair" %
                                     (base_number, base_number + 1), ready, callback,
                                     timeout=25.0, target_classes=("earth_red",))

            def _tower_visible(self, detections):
                pair = self._stacked_earth_pair(detections)
                if pair is None:
                    return False
                first, second = pair
                upper_earth = first if first.center_px[1] < second.center_px[1] else second
                earth_x1, earth_y1, earth_x2, earth_y2 = upper_earth.bbox
                earth_w, earth_h = earth_x2 - earth_x1, earth_y2 - earth_y1
                for sky in detections:
                    if (sky.cls_name != "sky_blue" or not sky.locked or
                            sky.pose_src != "depth" or sky.center_robot is None):
                        continue
                    sx1, sy1, sx2, sy2 = sky.bbox
                    sky_w, sky_h = sx2 - sx1, sy2 - sy1
                    mean_w, mean_h = (earth_w + sky_w) / 2.0, (earth_h + sky_h) / 2.0
                    if (abs(sky.center_px[0] - upper_earth.center_px[0]) <= 0.45 * mean_w and
                            0.45 * mean_h <= upper_earth.center_px[1] - sky.center_px[1] <= 1.8 * mean_h):
                        return True
                return False

            def _confirm_tower(self, callback):
                self._scan_for_scene("recognize Earth pair and Sky on top", self._tower_visible,
                                     callback, timeout=25.0,
                                     target_classes=("earth_red", "sky_blue"))

            def _two_towers_visible(self, dets):
                earths = self._earth_detections(dets)
                skies = [d for d in dets if d.cls_name == "sky_blue" and d.locked and
                         d.pose_src == "depth" and d.center_robot is not None]
                groups = []
                for i, first in enumerate(earths):
                    for second in earths[i + 1:]:
                        ax1, ay1, ax2, ay2 = first.bbox
                        bx1, by1, bx2, by2 = second.bbox
                        aw, ah = max(1.0, ax2 - ax1), max(1.0, ay2 - ay1)
                        bw, bh = max(1.0, bx2 - bx1), max(1.0, by2 - by1)
                        mean_w, mean_h = (aw + bw) / 2.0, (ah + bh) / 2.0
                        if (abs(first.center_px[0] - second.center_px[0]) > 0.40 * mean_w or
                                abs(first.center_px[1] - second.center_px[1]) < 0.50 * mean_h or
                                abs(first.center_px[1] - second.center_px[1]) > 1.75 * mean_h):
                            continue
                        upper = first if first.center_px[1] < second.center_px[1] else second
                        lower = second if upper is first else first
                        ux1, uy1, ux2, uy2 = upper.bbox
                        lx1, ly1, lx2, ly2 = lower.bbox
                        uw, uh = max(1.0, ux2 - ux1), max(1.0, uy2 - uy1)
                        matched_sky = None
                        for sky in skies:
                            sx1, sy1, sx2, sy2 = sky.bbox
                            sky_w, sky_h = max(1.0, sx2 - sx1), max(1.0, sy2 - sy1)
                            if (abs(sky.center_px[0] - upper.center_px[0]) <=
                                    0.45 * ((uw + sky_w) / 2.0) and
                                    0.45 * ((uh + sky_h) / 2.0) <=
                                    upper.center_px[1] - sky.center_px[1] <=
                                    1.8 * ((uh + sky_h) / 2.0)):
                                matched_sky = sky
                                break
                        if matched_sky is None:
                            continue
                        sx1, sy1, sx2, sy2 = matched_sky.bbox
                        group = (min(ux1, lx1, sx1), min(uy1, sy1),
                                 max(ux2, lx2, sx2), max(ly2, sy2))
                        cx = (group[0] + group[2]) / 2.0
                        if all(abs(cx - (g[0] + g[2]) / 2.0) >
                               0.65 * max(1.0, (group[2] - group[0] + g[2] - g[0]) / 2.0)
                               for g in groups):
                            groups.append(group)
                # Count two complete Earth-Earth-Sky groups without relying on
                # the placement-area marker hidden behind the blocks.
                return len(groups) >= 2

            def _mustika_visible(self, dets):
                _, _, _, mustikas, _ = self._scene_classes_in_area(dets)
                return any(d.locked and d.pose_src == "depth" for d in mustikas)

            def _mustika_on_pillar(self, dets):
                mustikas = [d for d in dets if d.cls_name == "mustika" and d.locked and
                            d.pose_src == "depth"]
                pillars = [d for d in dets if d.cls_name == "central_pillar" and d.locked]
                for mustika in mustikas:
                    x, y = mustika.center_px
                    for pillar in pillars:
                        x1, y1, x2, y2 = pillar.bbox
                        if x1 <= x <= x2 and y1 <= y <= y2:
                            return True
                return False

            def _object_in_area(self, class_name, dets):
                areas, earths, skies, mustikas, inside = self._scene_classes_in_area(dets)
                objects = {"earth_red": earths, "sky_blue": skies, "mustika": mustikas}.get(class_name, [])
                return any(inside(obj, area) and obj.pose_src == "depth"
                           for area in areas for obj in objects if obj.locked)

            def on_tick(self):
                if self.failed:
                    return
                self.ai_planner.observe_world("route", {
                    "valid": bool(self.retreat_client.server_is_ready()),
                    "navigate_to_pose_ready": bool(self.retreat_client.server_is_ready()),
                })
                self._infer()
                now = time.monotonic()
                if self.auto_start_due and now >= self.auto_start_due:
                    self.auto_start_due = 0.0
                    self.publish_event("START_SIGNAL")
                if self.mustika_transfer_pending:
                    self.transfer_pose_frames = self.transfer_pose_frames + 1 if self._at_transfer_pose() else 0
                    if self.transfer_pose_frames >= 5:
                        self.mustika_transfer_pending = False
                        self._scan_for_scene("Mustika handover visible", self._mustika_visible,
                                             lambda: self.publish_event("MUSTIKA_HANDOVER_READY"),
                                             timeout=60.0, target_classes=("mustika",))
                if self.waiting is not None:
                    if not self.waiting.get("vision", True):
                        if self.waiting.get("evidence_source") == "range_sensor":
                            sample_at = self.last_range_sample_at
                            fresh_sample = (sample_at > self.waiting.get("last_sample_at", 0.0) and
                                            now - sample_at <= 0.30)
                            if fresh_sample:
                                self.waiting["last_sample_at"] = sample_at
                                self.scene_frames = self.scene_frames + 1 if \
                                    self.waiting["predicate"](self.detections) else 0
                        else:
                            self.scene_frames = self.scene_frames + 1 if \
                                self.waiting["predicate"](self.detections) else 0
                    if self.scene_frames >= 5:
                        completed_wait = self.waiting
                        callback = completed_wait["callback"]
                        if completed_wait.get("vision", True):
                            self._set_verification_evidence("rgbd_scene", self.scene_frames, {
                                "label": completed_wait["label"],
                                "target_classes": list(completed_wait.get("target_classes", ())),
                                "objects": [d.cls_name for d in self.detections if d.locked],
                            })
                        else:
                            evidence_source = completed_wait.get(
                                "evidence_source", "stm32_object_switch")
                            details = {
                                "label": completed_wait["label"],
                                "presence_mask": int(self.telemetry.object_presence_mask)
                                    if self.telemetry else 0,
                            }
                            if evidence_source == "range_sensor":
                                details["range_mm"] = int(self.telemetry.range_mm)
                            self._set_verification_evidence(evidence_source,
                                                            self.scene_frames, details)
                        self.waiting = None
                        self.camera_scan_active = False
                        self.camera_scan_angles = []
                        callback()
                    elif now >= self.waiting["deadline"]:
                        waiting = self.waiting
                        recovery = self.ai_planner.recover(
                            "verification_timeout", int(waiting.get("recovery_attempts", 0)),
                            command_in_flight=self.pending is not None,
                            safety_ok=self._recovery_safety_ok())
                        if recovery.retry_observation_only:
                            waiting["recovery_attempts"] += 1
                            waiting["deadline"] = now + (8.0 if waiting.get("vision", True) else 1.0)
                            self.scene_frames = 0
                            if waiting.get("vision", True):
                                classes = waiting.get("target_classes", ())
                                if classes:
                                    self.detector.set_active_classes(classes)
                                self.camera_scan_angles = list(CAMERA_SCAN_ANGLES_DEG)
                                self.camera_scan_active = True
                                self.camera_scan_settle_until = 0.0
                                self._send_next_camera_angle()
                            self.get_logger().warning(
                                "[AI-RECOVERY] %s; retrying observation only (1/1)" %
                                recovery.reason)
                        else:
                            label = waiting["label"]
                            self.waiting = None
                            self.get_logger().error("[AI-RECOVERY] stop: " + recovery.reason)
                            self.fail("verification timeout: " + label)
                if (self.camera_scan_active and self.pending is None and
                        now >= self.camera_scan_settle_until):
                    self._send_next_camera_angle()
                if self.pending is not None and now >= self.pending.get("deadline", now + 1):
                    self.fail("timeout waiting for STM32 " + str(self.pending.get("expected", "completion")))

            def destroy_node(self):
                self.disable_motion()
                self.tx.close()
                super().destroy_node()

        return _Node()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description="BR Robocon2027 full mission executor")
    parser.add_argument("--config", default=str(CAMERA_CONFIG))
    parser.add_argument("--stm32-ip", default=STM32_IP)
    parser.add_argument("--motion-port", type=int, default=MOTION_PORT)
    parser.add_argument("--show-strategy", action="store_true")
    parser.add_argument("--ai-status", action="store_true",
                        help="bao cao local AI offline; khong mo ROS/camera/network")
    parser.add_argument("--preflight-only", action="store_true")
    parser.add_argument("--dry-run", action="store_true", help="khong arm /br/enable; chi chay preflight")
    parser.add_argument("--no-bringup", action="store_true", help="ket noi ROS 2 da chay san")
    return parser.parse_args(argv)


def _start_bringup() -> subprocess.Popen | None:
    waypoints = yaml.safe_load(BR_WAYPOINTS.read_text(encoding="utf-8")) or {}
    parameters = waypoints.get("br_waypoint_navigator", {}).get("ros__parameters", {})
    extra_spot_count = 0
    for index in range(16):
        if len(parameters.get("waypoint_extra_tower_spot_%d" % index, [])) != 3:
            break
        extra_spot_count += 1
    command = ["ros2", "launch", "br_bringup", "bringup.launch.py",
               "post_mustika_spot_count:=%d" % extra_spot_count,
               "enable_udp_bridge:=true", "enable_task_manager:=true",
               "enable_camera:=true", "enable_vision:=false",
               "enable_lidar_monitor:=true", "enable_localization:=true",
               "enable_navigation:=true", "enable_slam:=true"]
    try:
        env = os.environ.copy()
        env["BR_VISION_DIR"] = str(VISION_DIR)
        env["BR_VISION_CONFIG"] = str(CAMERA_CONFIG)
        depth_dump = resolve_depth_dump()
        if depth_dump is None:
            raise RuntimeError("BR_DEPTH_DUMP/depth_dump binary was not found")
        env["BR_DEPTH_DUMP"] = str(depth_dump)
        openni_lib_dir = resolve_openni_lib_dir()
        if openni_lib_dir is not None:
            env["BR_OPENNI2_PATH"] = str(openni_lib_dir)
        # The shell loads ROS even when the operator ran only `python3 Robocon.py`.
        shell = "source %s && source %s && exec %s" % (
            shlex.quote(str(Path(os.environ.get("BR_ROS_SETUP", "/opt/ros/lyrical/setup.bash")))),
            shlex.quote(str(BR_ROS_ROOT / "install" / "setup.bash")),
            " ".join(shlex.quote(part) for part in command),
        )
        return subprocess.Popen(["bash", "-lc", shell], cwd=ROOT, env=env)
    except OSError as exc:
        raise RuntimeError("khong khoi dong duoc ROS bringup; hay source ROS 2 va ros2_ws/install truoc: " + str(exc)) from exc


def main(argv=None) -> int:
    global yaml, BlockDetector
    args = parse_args(argv)
    ai_compute = configure_local_ai_compute()
    if args.show_strategy:
        print_strategy()
        return 0
    if args.ai_status:
        return print_local_ai_status()
    try:
        _bootstrap_ros_environment(args)
    except RuntimeError as exc:
        print("[STARTUP BLOCKED]", exc)
        return 2
    try:
        import yaml as yaml_module
    except Exception as exc:
        print("[PREFLIGHT BLOCKED] Thieu PyYAML; khong the doc config: " + str(exc))
        return 2
    yaml = yaml_module
    errors = validate_strategy_plan()
    if errors:
        print("[LOI CHIEN THUAT]")
        for error in errors:
            print(" -", error)
        return 2
    print("[AI-LOCAL] brain=robot_brain_v1 device=%s torch_threads=%s interop=%s" %
          (ai_compute["device"], ai_compute["cpu_threads"], ai_compute["interop_threads"]))
    blockers = full_strategy_blockers()
    if blockers:
        print("[PREFLIGHT BLOCKED] Chua gui lenh dieu khien:")
        for blocker in blockers:
            print(" -", blocker)
        return 2
    try:
        from block_detector import BlockDetector as block_detector_class
        BlockDetector = block_detector_class
        config_path = Path(args.config).expanduser()
        if not config_path.is_absolute():
            config_path = ROOT / config_path
        detector = MultiModelDetector(config_path.resolve(), VISION_ASSETS)
    except Exception as exc:
        print("[PREFLIGHT BLOCKED] Vision/model dependency hoac checkpoint khong san sang:", exc)
        return 2
    blockers = full_strategy_blockers(detector)
    if blockers:
        detector.close()
        print("[PREFLIGHT BLOCKED] Chua gui lenh dieu khien:")
        for blocker in blockers:
            print(" -", blocker)
        return 2
    if args.preflight_only or args.dry_run:
        detector.close()
        print("[PREFLIGHT OK] Model va cac gate tinh da dat; dry-run khong arm robot.")
        return 0

    bringup = None
    node = None
    try:
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        rclpy.init(args=None)
        node = FullMissionExecutorNode(detector, args)
        # Subscribe before launch so the initial Task Manager action cannot be missed.
        if not args.no_bringup:
            bringup = _start_bringup()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        print("[READY] Mission executor dang cho self-check ROS/STM32; startup se tu dong.")
        try:
            executor.spin()
        except KeyboardInterrupt:
            print("Ctrl+C -> STOP va dung mission")
        finally:
            executor.remove_node(node)
            node.destroy_node()
            rclpy.shutdown()
    except Exception as exc:
        print("[MISSION ERROR]", exc)
        if node is not None:
            node.disable_motion()
            node.destroy_node()
        return 1
    finally:
        detector.close()
        if bringup is not None and bringup.poll() is None:
            bringup.terminate()
            try:
                bringup.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                bringup.kill()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
