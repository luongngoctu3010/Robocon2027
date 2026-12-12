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
import socket
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parent
VISION_DIR = ROOT / "br_robot" / "br_vision"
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
    """Resolve BR_OPENNI2_PATH whether it names an SDK root or its runtime dir."""
    raw = value or os.environ.get("BR_OPENNI2_PATH") or os.environ.get("BR_SDK")
    if not raw:
        return None
    root = Path(raw).expanduser()
    for candidate in (root, root / "libs", root / "sdk" / "libs"):
        driver = candidate / "OpenNI2" / "Drivers"
        if ((candidate / "libOpenNI2.so").is_file() and
                (driver / "liborbbec.so").is_file() and
                (driver / "orbbec.ini").is_file()):
            return candidate.resolve()
    return None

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
#   STM32:THA_EARTH / THA_SKY / THA_MUSTIKA -> lenh tha vat tuong ung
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
    ("Nav2 den Tower 1; ha than dat Earth 2 len Earth 1, xac nhan hanh trinh roi ha than ve vi tri di chuyen", "NAV2:waypoint_tower1+NANG_THAN+THA_EARTH+HA_THAN"),
    ("Nang than, xoay Sky den goc mat do len da hieu chuan, dat len hai Earth va ha than", "STM32:NANG_THAN+SERVO_SKY_RED_UP+THA_SKY+HA_THAN"),
    ("Quay ve Transfer", "NAV2:waypoint_transfer"),
    ("Quet va gap Earth thu 3", "WAIT:earth_red"),
    ("Tai Transfer tren L1, chuyen den diem tiep can len L2 da khao sat", "NAV2:waypoint_level_transition_l1"),
    ("Chuyen L1 len L2 theo bien phap co khi da commissioning; dung neu chua xac nhan", "STM32:LEO_CAU_THANG+WAIT:L2_LIMITS"),
    ("Nav2 den khu dat block L2, xac nhan va tha Earth 3", "NAV2:waypoint_l2_earth_staging+WAIT:block_placement_area"),
    ("Tai L2, den diem tiep can xuong da khao sat va ve L1 theo bien phap da commissioning", "NAV2:waypoint_level_transition_l2+STM32:XUONG+WAIT:L1_LIMITS"),
    ("Quet va gap Earth thu 4, Sky thu 2", "WAIT:earth_red+sky_blue"),
    ("Tai Transfer, len L2 qua diem tiep can da khao sat; den Tower 2, ha than dat Earth 4 len Earth 3", "NAV2:waypoint_level_transition_l1+STM32:LEO_CAU_THANG+NAV2:waypoint_tower2+NANG_THAN+THA_EARTH+HA_THAN"),
    ("Nang than, xoay Sky 2 den goc mat do len da hieu chuan, dat len hai Earth va ha than", "STM32:NANG_THAN+SERVO_SKY_RED_UP+THA_SKY+HA_THAN"),
    ("Xac nhan hai tower dung; xuong L1 tai diem tiep can da khao sat", "NAV2:waypoint_level_transition_l2+STM32:XUONG+WAIT:L1_LIMITS"),
    ("Quet va gap Mustika tai Transfer", "WAIT:mustika"),
    ("Tu Transfer len L2, den Central Pillar theo waypoint da do", "NAV2:waypoint_level_transition_l1+STM32:LEO_CAU_THANG+NAV2:waypoint_central_pillar"),
    ("Nang Mustika den 800 mm chi sau khi du hanh trinh da duoc hieu chuan; tha va xac nhan vat dung on dinh", "WAIT:central_pillar+STM32:NANG_THAN+THA_MUSTIKA+WAIT:MUSTIKA_STABLE"),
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


def print_strategy() -> None:
    """Print only the simple editable tactic list; no hardware is contacted."""
    for index, (description, command) in enumerate(STRATEGY, start=1):
        print(f"{index:02d}. {description} -> {command}")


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
                "waypoint_tower1", "waypoint_level_transition_l1", "waypoint_level_transition_l2",
                "waypoint_l2_earth_staging", "waypoint_tower2", "waypoint_central_pillar",
            )
            unset = [key for key in required if len(parameters.get(key, [])) != 3]
            if unset:
                blockers.append("Waypoint map-frame chua do: " + ", ".join(unset))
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
    depth_dump = VISION_DIR / "depth_dump"
    if not depth_dump.is_file() or not os.access(depth_dump, os.X_OK):
        blockers.append(
            "Thieu depth_dump; chay br_robot/br_vision/build_depth_dump.sh voi SDK Orbbec")
    return blockers


class FullMissionExecutorNode:
    """ROS action executor: bridge task FSM, scene inference and STM32 completion."""

    def __new__(cls, detector, args):
        import rclpy
        from cv_bridge import CvBridge
        from rclpy.node import Node
        from sensor_msgs.msg import Image, LaserScan
        from std_msgs.msg import Bool, String, UInt8
        from tf2_ros import Buffer, TransformListener
        from rclpy.time import Time
        from br_interfaces.msg import MissionAction, MissionEvent, MissionState, RobotTelemetry

        class _Node(Node):
            def __init__(self):
                super().__init__("br_full_mission_executor")
                self.detector = detector
                self.args = args
                self.bridge = CvBridge()
                self.event_pub = self.create_publisher(MissionEvent, "/br/task/event", 20)
                self.action_forward_pub = self.create_publisher(MissionAction, "/br/task/action", 5)
                self.enable_pub = self.create_publisher(Bool, "/br/enable", 5)
                self.sky_servo_pub = self.create_publisher(UInt8, "/br/servo/sky/angle", 5)
                self.action_sub = self.create_subscription(MissionAction, "/br/task/action", self.on_action, 20)
                self.state_sub = self.create_subscription(MissionState, "/br/task/state", self.on_state, 10)
                self.telemetry_sub = self.create_subscription(RobotTelemetry, "/br/stm32/telemetry", self.on_telemetry, 20)
                self.status_sub = self.create_subscription(String, "/br/stm32/packet", self.on_status, 30)
                self.fault_sub = self.create_subscription(String, "/br/stm32/fault", self.on_fault, 10)
                self.scan_sub = self.create_subscription(LaserScan, "/scan", self.on_scan, 10)
                self.color_sub = self.create_subscription(Image, "/camera/color/image_raw", self.on_color, 5)
                self.depth_sub = self.create_subscription(Image, "/camera/depth/image_raw", self.on_depth, 5)
                self.tf_buffer = Buffer()
                self.tf_listener = TransformListener(self.tf_buffer, self)
                waypoint_doc = yaml.safe_load(BR_WAYPOINTS.read_text(encoding="utf-8")) or {}
                self.transfer_pose = waypoint_doc["br_waypoint_navigator"]["ros__parameters"]["waypoint_transfer"]
                if len(self.transfer_pose) != 3:
                    raise RuntimeError("waypoint_transfer must be surveyed [x,y,yaw]")
                self.scan_stamp = 0.0
                self.scan_valid = False
                self.mustika_transfer_pending = False
                self.transfer_pose_frames = 0
                self.timer = self.create_timer(0.05, self.on_tick)
                self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                self.stm32 = (args.stm32_ip, args.motion_port)
                self.state = None
                self.round = 0
                self.last_telemetry = 0.0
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
                self.get_logger().info("Mission executor online; waiting for gated Task Manager actions")

            def publish_event(self, name, payload=None):
                msg = MissionEvent()
                msg.name = name
                msg.payload_json = json.dumps(payload or {}, separators=(",", ":"))
                self.event_pub.publish(msg)
                self.get_logger().info("Mission event %s %s" % (name, msg.payload_json))

            def on_state(self, msg):
                self.state = msg.state
                self.round = int(msg.transfer_round)
                if msg.state in ("ERROR", "EMERGENCY_STOP", "MATCH_ENDED", "MISSION_COMPLETE"):
                    self.disable_motion()

            def on_telemetry(self, msg):
                self.telemetry = msg
                self.last_telemetry = time.monotonic()

            def on_scan(self, msg):
                good = [r for r in msg.ranges if msg.range_min <= r <= msg.range_max]
                self.scan_valid = len(good) >= 20
                self.scan_stamp = time.monotonic()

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
                                "callback": callback, "deadline": time.monotonic() + timeout}
                self.scene_frames = 0
                self.camera_scan_angles = list(CAMERA_SCAN_ANGLES_DEG)
                self.camera_scan_active = True
                self.camera_scan_settle_until = 0.0
                self._send_next_camera_angle()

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
                    self._begin_commands([command], lambda: self._start_transfer_pick())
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
                                "callback": callback, "deadline": time.monotonic() + timeout}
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
                    expected = "ACT_DONE:" + raw.decode("ascii")
                self.pending["expected"] = expected
                timeout_seconds = 5.0 if isinstance(expected, dict) else 15.0
                if not isinstance(expected, dict):
                    command_name = raw.decode("ascii")
                    if command_name in ("LEO_CAU_THANG", "XUONG"):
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

            def _telemetry_ready(self):
                t = self.telemetry
                now = time.monotonic()
                if (t is None or now - self.last_telemetry > 0.30 or
                        now - self.scan_stamp > 0.50 or not self.scan_valid):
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
                    event = "TOWER1_EARTH_MIDDLE_PLACED" if "tower1" in name else "TOWER2_EARTH_MIDDLE_PLACED"
                    self._begin_commands(["NANG_THAN", "THA_EARTH", "HA_THAN"],
                                         lambda: self._confirm_earth_layers(2, lambda: self.publish_event(event)))
                    return
                if name in ("place_tower1_sky", "place_tower2_sky"):
                    if SKY_RED_UP_ANGLE_DEG is None:
                        self.fail("Sky red-up servo angle is not calibrated")
                        return
                    event = "TOWER1_COMPLETE" if "tower1" in name else "TOWER2_COMPLETE"
                    self._begin_commands(["NANG_THAN", ("sky_servo", SKY_RED_UP_ANGLE_DEG),
                                          "THA_SKY", "HA_THAN"],
                                         lambda: self._confirm_tower(lambda: self.publish_event(event)))
                    return
                if name == "verify_two_complete_towers_and_shared_area":
                    self._scan_for_scene("two complete towers incl. shared area", self._two_towers_visible,
                                         lambda: self.publish_event("SANCTUARY_VERIFIED", {
                                             "complete_towers": 2, "complete_tower_in_shared_area": True}),
                                         timeout=30.0,
                                         target_classes=("earth_red", "sky_blue", "block_placement_area"))
                    return
                if name == "support_mustika_for_direct_handover":
                    self._begin_commands(["GAP_MUSTIKA"], lambda: self.publish_event(
                        "MUSTIKA_SECURED", {"stable_grip": True}))
                    return
                if name == "place_mustika":
                    def pillar_visible(dets):
                        return any(d.cls_name == "central_pillar" and d.locked and
                                   d.pose_src == "depth" for d in dets)
                    def place_on_pillar():
                        self._begin_commands(["NANG_THAN", "THA_MUSTIKA", "HA_THAN"],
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
                    if not STEPPER_LEVEL_TRANSITION_COMMISSIONED:
                        self.fail("L1-L2 transition hardware/route is not commissioned")
                        return
                    start_climb()
                    return
                if name in ("descend_to_l1_for_round4", "descend_to_l1_for_mustika"):
                    def start_descent():
                        self._begin_commands(["XUONG"],
                                             lambda: self.publish_event("L1_REACHED"))
                    if not STEPPER_LEVEL_TRANSITION_COMMISSIONED:
                        self.fail("L2-L1 transition hardware/route is not commissioned")
                        return
                    start_descent()
                    return
                if name == "mission_complete_continue_safe_until_match_end":
                    self.disable_motion()
                    return
                if name == "stop_and_report_error":
                    self.fail(str(payload.get("detail", "task manager error")))
                    return
                self.fail("no executor mapping for MissionAction: " + name)

            def _selfcheck_ok(self):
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
                def ready(dets):
                    areas, earths, _, _, inside = self._scene_classes_in_area(dets)
                    return any(any(inside(earth, area) for earth in earths) for area in areas)
                self._scan_for_scene(event + " scene proof", ready,
                                     lambda: self.publish_event(event), timeout=20.0,
                                     target_classes=("earth_red", "block_placement_area"))

            def _confirm_earth_layers(self, count, callback):
                def ready(dets):
                    areas, earths, _, _, inside = self._scene_classes_in_area(dets)
                    return any(sum(inside(earth, area) for earth in earths) >= count for area in areas)
                self._scan_for_scene("%d Earth in placement area" % count, ready, callback,
                                     timeout=20.0,
                                     target_classes=("earth_red", "block_placement_area"))

            def _confirm_tower(self, callback):
                def ready(dets):
                    areas, earths, skies, _, inside = self._scene_classes_in_area(dets)
                    return any(sum(inside(item, area) for item in earths) >= 2 and
                               any(inside(item, area) for item in skies) for area in areas)
                self._scan_for_scene("Earth-Earth-Sky tower proof", ready, callback,
                                     timeout=20.0,
                                     target_classes=("earth_red", "sky_blue", "block_placement_area"))

            def _two_towers_visible(self, dets):
                areas, earths, skies, _, inside = self._scene_classes_in_area(dets)
                complete = [area for area in areas if sum(inside(item, area) for item in earths) >= 2 and
                            any(inside(item, area) for item in skies)]
                # At least two independently detected placement regions are needed.
                return len(complete) >= 2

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
                        self.scene_frames = self.scene_frames + 1 if self.waiting["predicate"](self.detections) else 0
                    if self.scene_frames >= 5:
                        callback = self.waiting["callback"]
                        self.waiting = None
                        self.camera_scan_active = False
                        self.camera_scan_angles = []
                        callback()
                    elif now >= self.waiting["deadline"]:
                        label = self.waiting["label"]
                        self.waiting = None
                        self.fail("timeout waiting for verified " + label)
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
    parser.add_argument("--preflight-only", action="store_true")
    parser.add_argument("--dry-run", action="store_true", help="khong arm /br/enable; chi chay preflight")
    parser.add_argument("--no-bringup", action="store_true", help="ket noi ROS 2 da chay san")
    return parser.parse_args(argv)


def _start_bringup() -> subprocess.Popen | None:
    command = ["ros2", "launch", "br_bringup", "bringup.launch.py",
               "enable_udp_bridge:=true", "enable_task_manager:=true",
               "enable_camera:=true", "enable_vision:=false",
               "enable_lidar_monitor:=true", "enable_localization:=true",
               "enable_navigation:=true", "enable_slam:=false"]
    try:
        env = os.environ.copy()
        env["BR_VISION_DIR"] = str(VISION_DIR)
        env["BR_VISION_CONFIG"] = str(CAMERA_CONFIG)
        env["BR_DEPTH_DUMP"] = str(VISION_DIR / "depth_dump")
        openni_lib_dir = resolve_openni_lib_dir()
        if openni_lib_dir is not None:
            env["BR_OPENNI2_PATH"] = str(openni_lib_dir)
        return subprocess.Popen(command, cwd=ROOT, env=env)
    except OSError as exc:
        raise RuntimeError("khong khoi dong duoc ROS bringup; hay source ROS 2 va ros2_ws/install truoc: " + str(exc)) from exc


def main(argv=None) -> int:
    global yaml, BlockDetector
    args = parse_args(argv)
    if args.show_strategy:
        print_strategy()
        return 0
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
