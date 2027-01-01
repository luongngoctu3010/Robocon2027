"""ROS 2 Astra RGB-D source: OpenCV UVC color + isolated Orbbec depth_dump."""
import os
from pathlib import Path
import subprocess
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from .depth_stream import read_depth_frame

DEFAULT_OPENNI = os.environ.get("BR_OPENNI2_PATH", "")
DEFAULT_DEPTH_DUMP = os.environ.get("BR_DEPTH_DUMP", "")


class BrCameraNode(Node):
    def __init__(self):
        super().__init__("br_camera")
        self.declare_parameter("color_source", 0)
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("fps", 30.0)
        self.declare_parameter("openni_path", os.environ.get("BR_OPENNI2_PATH", DEFAULT_OPENNI))
        self.declare_parameter("depth_dump", DEFAULT_DEPTH_DUMP)
        self.declare_parameter("max_pair_skew_sec", 0.08)
        self.declare_parameter("color_frame_id", "astra_color_optical_frame")
        self.declare_parameter("depth_frame_id", "astra_depth_optical_frame")
        self.width = int(self.get_parameter("width").value)
        self.height = int(self.get_parameter("height").value)
        self.fps = float(self.get_parameter("fps").value)
        self.max_skew = float(self.get_parameter("max_pair_skew_sec").value)
        if self.width <= 0 or self.height <= 0 or self.fps <= 0 or self.max_skew <= 0:
            raise ValueError("camera width/height/fps/skew must be positive")
        self.color_frame_id = str(self.get_parameter("color_frame_id").value)
        self.depth_frame_id = str(self.get_parameter("depth_frame_id").value)
        self._lock = threading.Lock()
        self._color = self._depth = None
        self._color_seq = self._depth_seq = 0
        self._published_color_seq = self._published_depth_seq = 0
        self._last_skew_log = 0.0
        self._stop = threading.Event()
        self.color_pub = self.create_publisher(Image, "/camera/color/image_raw", qos_profile_sensor_data)
        self.depth_pub = self.create_publisher(Image, "/camera/depth/image_raw", qos_profile_sensor_data)
        self.cap = None
        self.depth_proc = None
        try:
            self._open_color()
            self._start_depth()
        except Exception:
            if self.cap is not None:
                self.cap.release()
            if self.depth_proc is not None:
                self.depth_proc.terminate()
                try:
                    self.depth_proc.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    self.depth_proc.kill()
            raise
        self._color_thread = threading.Thread(target=self._color_loop, daemon=True)
        self._depth_thread = threading.Thread(target=self._depth_loop, daemon=True)
        self._color_thread.start()
        self._depth_thread.start()
        self._timer = self.create_timer(1.0 / min(self.fps, 60.0), self._publish_pair)
        self.get_logger().info("Astra source started; publishing approximate RGB/depth pairs")

    def _open_color(self):
        source = int(self.get_parameter("color_source").value)
        self.cap = cv2.VideoCapture(source, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError("cannot open Astra UVC color camera index %d (check /dev/video* and permissions)" % source)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        self.cap.set(cv2.CAP_PROP_FPS, self.fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        actual = (int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        if actual != (self.width, self.height):
            self.get_logger().warning("UVC reports %dx%d (requested %dx%d)" % (*actual, self.width, self.height))

    def _start_depth(self):
        openni_root = Path(str(self.get_parameter("openni_path").value)).expanduser()
        candidates = (openni_root, openni_root / "libs", openni_root / "sdk" / "libs")
        openni = next((str(path.resolve()) for path in candidates
                       if (path / "libOpenNI2.so").is_file()), "")
        if not openni:
            raise RuntimeError(
                "OpenNI2 runtime is unset or missing; set BR_OPENNI2_PATH to the "
                "Orbbec SDK root or directory containing libOpenNI2.so")
        if not os.path.isfile(os.path.join(openni, "OpenNI2", "Drivers", "liborbbec.so")):
            raise RuntimeError("Orbbec Astra driver missing under %s/OpenNI2/Drivers" % openni)
        binary = str(Path(str(self.get_parameter("depth_dump").value)).expanduser())
        if not binary:
            raise RuntimeError("BR_DEPTH_DUMP is unset; start with python3 Robocon.py")
        if not os.path.isfile(binary) or not os.access(binary, os.X_OK):
            raise RuntimeError("depth_dump binary missing or not executable: %s" % binary)
        env = dict(os.environ)
        env["LD_LIBRARY_PATH"] = openni + (":" + env["LD_LIBRARY_PATH"] if env.get("LD_LIBRARY_PATH") else "")
        self.depth_proc = subprocess.Popen([binary], stdout=subprocess.PIPE, stderr=None, env=env, bufsize=0)

    def _color_loop(self):
        while not self._stop.is_set():
            ok, frame = self.cap.read()
            stamp = time.monotonic()
            if not ok:
                time.sleep(0.01)
                continue
            if frame.shape[:2] != (self.height, self.width):
                frame = cv2.resize(frame, (self.width, self.height), interpolation=cv2.INTER_AREA)
            with self._lock:
                self._color = (frame, stamp)
                self._color_seq += 1

    def _depth_loop(self):
        try:
            while not self._stop.is_set() and self.depth_proc.poll() is None:
                item = read_depth_frame(self.depth_proc.stdout)
                if item is None:
                    break
                width, height, payload = item
                frame = np.frombuffer(payload, dtype="<u2").reshape(height, width).copy()
                if frame.shape != (self.height, self.width):
                    frame = cv2.resize(frame, (self.width, self.height), interpolation=cv2.INTER_NEAREST)
                with self._lock:
                    self._depth = (frame, time.monotonic())
                    self._depth_seq += 1
        except (OSError, EOFError, ValueError) as exc:
            if not self._stop.is_set():
                self.get_logger().error("Depth stream ended: %s" % exc)

    def _publish_pair(self):
        with self._lock:
            color = self._color
            depth = self._depth
            color_seq, depth_seq = self._color_seq, self._depth_seq
        if (color is None or depth is None or
                color_seq == self._published_color_seq or depth_seq == self._published_depth_seq):
            return
        skew = abs(color[1] - depth[1])
        if skew > self.max_skew:
            now = time.monotonic()
            if now - self._last_skew_log > 2.0:
                self.get_logger().warning("dropping RGB-D pair: arrival skew %.3f s exceeds %.3f s" % (skew, self.max_skew))
                self._last_skew_log = now
            # Advance only the older stream, allowing its latest counterpart to be replaced.
            if color[1] < depth[1]:
                self._published_color_seq = color_seq
            else:
                self._published_depth_seq = depth_seq
            return
        stamp = self.get_clock().now().to_msg()
        color_msg = Image()
        color_msg.header.stamp = stamp
        color_msg.header.frame_id = self.color_frame_id
        color_msg.height, color_msg.width = color[0].shape[:2]
        color_msg.encoding = "bgr8"
        color_msg.is_bigendian = 0
        color_msg.step = color_msg.width * 3
        color_msg.data = color[0].tobytes()
        depth_msg = Image()
        depth_msg.header.stamp = stamp
        depth_msg.header.frame_id = self.depth_frame_id
        depth_msg.height, depth_msg.width = depth[0].shape
        depth_msg.encoding = "16UC1"
        depth_msg.is_bigendian = 0
        depth_msg.step = depth_msg.width * 2
        depth_msg.data = depth[0].astype("<u2", copy=False).tobytes()
        self.color_pub.publish(color_msg)
        self.depth_pub.publish(depth_msg)
        self._published_color_seq, self._published_depth_seq = color_seq, depth_seq

    def destroy_node(self):
        self._stop.set()
        try:
            self.cap.release()
        except Exception:
            pass
        try:
            self.depth_proc.terminate()
            self.depth_proc.wait(timeout=2.0)
        except Exception:
            try:
                self.depth_proc.kill()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = BrCameraNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, RuntimeError, ValueError) as exc:
        print("[br_camera] stopped: %s" % exc)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
