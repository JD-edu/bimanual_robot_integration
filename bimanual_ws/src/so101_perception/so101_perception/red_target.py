"""Locate a red RGBD target and publish its point in arm_base_link."""

import math
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener


def red_target_point(color, depth, info, min_area=60):
    """Return an optical-frame XYZ point, or None for an invalid detection."""
    if color.shape[:2] != depth.shape[:2] or color.shape[:2] != (info.height, info.width):
        return None
    fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
    if not all(math.isfinite(v) for v in (fx, fy, cx, cy)) or fx <= 0 or fy <= 0:
        return None
    hsv = cv2.cvtColor(color, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 120, 80), (10, 255, 255))
    mask |= cv2.inRange(hsv, (170, 120, 80), (179, 255, 255))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)
    if cv2.contourArea(contour) < min_area:
        return None
    region = np.zeros(mask.shape, np.uint8)
    cv2.drawContours(region, [contour], -1, 255, cv2.FILLED)
    region = cv2.erode(region, np.ones((3, 3), np.uint8))
    valid = (region != 0) & np.isfinite(depth) & (depth > 0.15) & (depth < 3.0)
    if np.count_nonzero(valid) < 10:
        return None
    ys, xs = np.nonzero(valid)
    z = float(np.median(depth[valid]))
    u, v = float(np.median(xs)), float(np.median(ys))
    return ((u - cx) * z / fx, (v - cy) * z / fy, z)


class RedTargetDetector(Node):
    def __init__(self):
        super().__init__('so101_red_target_detector')
        self.declare_parameter('target_frame', 'arm_base_link')
        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.depth = None
        self.info = None
        self.last_log = 0.0
        self.point_pub = self.create_publisher(PointStamped, '/perception/red_target/point', 10)
        self.found_pub = self.create_publisher(Bool, '/perception/red_target/found', 10)
        self.create_subscription(Image, '/camera/color/image_raw', self._on_color,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/depth/image_raw', self._on_depth,
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/depth/camera_info', self._on_info,
                                 qos_profile_sensor_data)

    def _on_depth(self, message):
        self.depth = message

    def _on_info(self, message):
        self.info = message

    def _on_color(self, message):
        found = Bool()
        try:
            if self.depth is None or self.info is None:
                return
            color_time = Time.from_msg(message.header.stamp)
            depth_time = Time.from_msg(self.depth.header.stamp)
            if abs((color_time - depth_time).nanoseconds) > 150_000_000:
                return
            if message.header.frame_id != self.depth.header.frame_id:
                return
            color = self.bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
            depth = self.bridge.imgmsg_to_cv2(self.depth, desired_encoding='passthrough')
            if self.depth.encoding == '16UC1':
                depth = depth.astype(np.float32) / 1000.0
            elif self.depth.encoding != '32FC1':
                return
            xyz = red_target_point(color, depth, self.info)
            if xyz is None:
                return
            source = PointStamped()
            source.header = message.header
            source.point.x, source.point.y, source.point.z = xyz
            target_frame = self.get_parameter('target_frame').value
            transform = self.tf_buffer.lookup_transform(
                target_frame, source.header.frame_id, color_time,
                timeout=Duration(seconds=0.1))
            point = do_transform_point(source, transform)
            point.header.frame_id = target_frame
            point.header.stamp = message.header.stamp
            self.point_pub.publish(point)
            found.data = True
            now = time.monotonic()
            if now - self.last_log > 2.0:
                self.get_logger().info(
                    f'Red target in {target_frame}: '
                    f'({point.point.x:.2f}, {point.point.y:.2f}, {point.point.z:.2f}) m')
                self.last_log = now
        except (CvBridgeError, TransformException, ValueError) as error:
            self.get_logger().debug(f'Detection unavailable: {error}')
        finally:
            self.found_pub.publish(found)


def main():
    rclpy.init()
    node = RedTargetDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
