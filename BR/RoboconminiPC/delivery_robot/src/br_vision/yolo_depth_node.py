```python
#!/usr/bin/env python3

import os
import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32MultiArray

from cv_bridge import CvBridge
from message_filters import Subscriber, ApproximateTimeSynchronizer

from ultralytics import YOLO


class YoloDepthNode(Node):

    def __init__(self):
        super().__init__('yolo_depth_node')

        # =========================================
        # PARAMETERS
        # =========================================

        self.declare_parameter(
            'model_path',
            os.path.expanduser('~/delivery_robot/best.pt')
        )

        self.declare_parameter(
            'rgb_topic',
            '/camera/rgb/image_raw'
        )

        self.declare_parameter(
            'depth_topic',
            '/camera/depth_registered/image_raw'
        )

        self.declare_parameter(
            'camera_info_topic',
            '/camera/rgb/camera_info'
        )

        self.declare_parameter(
            'target_class',
            'earth_block'
        )

        self.declare_parameter('confidence', 0.45)

        self.declare_parameter('depth_min', 0.15)

        self.declare_parameter('depth_max', 5.0)

        self.declare_parameter('depth_scale', 0.001)

        # =========================================
        # READ PARAMETERS
        # =========================================

        model_path = self.get_parameter(
            'model_path').value

        self.rgb_topic = self.get_parameter(
            'rgb_topic').value

        self.depth_topic = self.get_parameter(
            'depth_topic').value

        camera_info_topic = self.get_parameter(
            'camera_info_topic').value

        self.target_class = self.get_parameter(
            'target_class').value

        self.confidence = self.get_parameter(
            'confidence').value

        self.depth_min = self.get_parameter(
            'depth_min').value

        self.depth_max = self.get_parameter(
            'depth_max').value

        self.depth_scale = self.get_parameter(
            'depth_scale').value

        # =========================================
        # LOAD YOLO MODEL
        # =========================================

        self.get_logger().info(
            f'Loading YOLO model: {model_path}'
        )

        self.model = YOLO(model_path)

        self.get_logger().info(
            f'Model classes: {self.model.names}'
        )

        self.get_logger().info(
            f'Target class: {self.target_class}'
        )

        # =========================================
        # CAMERA PARAMETERS
        # =========================================

        self.bridge = CvBridge()

        self.fx = None
        self.fy = None
        self.cx = None
        self.cy = None

        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            camera_info_topic,
            self.camera_info_callback,
            10
        )

        # =========================================
        # SYNCHRONIZED RGB + DEPTH
        # =========================================

        self.rgb_sub = Subscriber(
            self,
            Image,
            self.rgb_topic
        )

        self.depth_sub = Subscriber(
            self,
            Image,
            self.depth_topic
        )

        self.sync = ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub],
            queue_size=10,
            slop=0.08
        )

        self.sync.registerCallback(
            self.image_callback
        )

        # =========================================
        # ROS PUBLISHERS
        # =========================================

        self.target_pub = self.create_publisher(
            PoseStamped,
            '/br_vision/target_pose',
            10
        )

        self.detection_pub = self.create_publisher(
            Float32MultiArray,
            '/br_vision/detections_3d',
            10
        )

        self.image_pub = self.create_publisher(
            Image,
            '/br_vision/annotated_image',
            10
        )

        self.get_logger().info(
            'BR YOLO + DEPTH NODE STARTED'
        )

    # =============================================
    # CAMERA INFO
    # =============================================

    def camera_info_callback(self, msg):

        self.fx = msg.k[0]
        self.fy = msg.k[4]

        self.cx = msg.k[2]
        self.cy = msg.k[5]

    # =============================================
    # DEPTH PROCESSING
    # =============================================

    def get_depth(self, depth, u, v):

        h, w = depth.shape

        x1 = max(0, u - 3)
        x2 = min(w, u + 4)

        y1 = max(0, v - 3)
        y2 = min(h, v + 4)

        patch = depth[y1:y2, x1:x2]

        valid = patch[np.isfinite(patch)]

        valid = valid[valid > 0]

        if len(valid) == 0:
            return None

        z = float(np.median(valid)) * self.depth_scale

        if z < self.depth_min or z > self.depth_max:
            return None

        return z

    # =============================================
    # RGB + DEPTH CALLBACK
    # =============================================

    def image_callback(self, rgb_msg, depth_msg):

        if self.fx is None:
            self.get_logger().warning(
                'Waiting for CameraInfo...'
            )
            return

        try:

            # RGB IMAGE

            frame = self.bridge.imgmsg_to_cv2(
                rgb_msg,
                desired_encoding='bgr8'
            )

            # DEPTH IMAGE

            depth = self.bridge.imgmsg_to_cv2(
                depth_msg,
                desired_encoding='passthrough'
            )

            if frame.shape[:2] != depth.shape[:2]:
                self.get_logger().error(
                    'RGB and DEPTH resolutions differ. '
                    'Use aligned depth image.'
                )
                return

            # =====================================
            # YOLO DETECTION
            # =====================================

            results = self.model.predict(
                source=frame,
                conf=self.confidence,
                imgsz=640,
                device='cpu',
                verbose=False
            )

            result = results[0]

            annotated = frame.copy()

            detections = []

            best_target = None

            for box in result.boxes:

                class_id = int(box.cls[0])

                conf = float(box.conf[0])

                class_name = self.model.names[class_id]

                # BOUNDING BOX

                x1, y1, x2, y2 = map(
                    int,
                    box.xyxy[0].tolist()
                )

                # CENTER POINT

                u = int((x1 + x2) / 2)

                v = int((y1 + y2) / 2)

                # =================================
                # GET DEPTH
                # =================================

                z = self.get_depth(depth, u, v)

                if z is None:
                    continue

                # =================================
                # 3D COORDINATES
                # CAMERA OPTICAL FRAME
                # =================================

                x = (u - self.cx) * z / self.fx

                y = (v - self.cy) * z / self.fy

                # =================================
                # STORE DETECTION
                # =================================

                detections.extend([
                    float(class_id),
                    conf,
                    float(u),
                    float(v),
                    x,
                    y,
                    z
                ])

                # DRAW BOUNDING BOX

                label = (
                    f'{class_name} '
                    f'{conf:.2f} '
                    f'{z:.2f}m'
                )

                cv2.rectangle(
                    annotated,
                    (x1, y1),
                    (x2, y2),
                    (0, 255, 0),
                    2
                )

                cv2.circle(
                    annotated,
                    (u, v),
                    5,
                    (0, 0, 255),
                    -1
                )

                cv2.putText(
                    annotated,
                    label,
                    (x1, max(20, y1 - 10)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 255, 0),
                    2
                )

                # =================================
                # TARGET CLASS
                # =================================

                if class_name == self.target_class:

                    if (
                        best_target is None
                        or conf > best_target['conf']
                    ):

                        best_target = {
                            'conf': conf,
                            'x': x,
                            'y': y,
                            'z': z
                        }

            # =====================================
            # PUBLISH ALL 3D DETECTIONS
            # =====================================

            detection_msg = Float32MultiArray()

            detection_msg.data = detections

            self.detection_pub.publish(
                detection_msg
            )

            # =====================================
            # PUBLISH TARGET POSE
            # =====================================

            if best_target is not None:

                pose = PoseStamped()

                pose.header = rgb_msg.header

                pose.pose.position.x = best_target['x']
                pose.pose.position.y = best_target['y']
                pose.pose.position.z = best_target['z']

                pose.pose.orientation.w = 1.0

                self.target_pub.publish(pose)

                self.get_logger().info(
                    'TARGET DETECTED: '
                    f"X={best_target['x']:.3f}m "
                    f"Y={best_target['y']:.3f}m "
                    f"Z={best_target['z']:.3f}m"
                )

            # =====================================
            # PUBLISH ANNOTATED IMAGE
            # =====================================

            output_msg = self.bridge.cv2_to_imgmsg(
                annotated,
                encoding='bgr8'
            )

            output_msg.header = rgb_msg.header

            self.image_pub.publish(output_msg)

        except Exception as e:

            self.get_logger().error(
                f'Vision error: {str(e)}'
            )


def main(args=None):

    rclpy.init(args=args)

    node = YoloDepthNode()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':

    main()
```
