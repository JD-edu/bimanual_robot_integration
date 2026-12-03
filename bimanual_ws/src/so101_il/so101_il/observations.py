"""Cache a fresh robot state, target point, and optional RGBD images."""

import time

import numpy as np
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool

from .schema import ordered_positions


class ObservationCache:
    def __init__(self, node):
        self.node = node
        self.bridge = CvBridge()
        self.messages = {}
        for name, message_type, topic in (
            ('color', Image, '/camera/color/image_raw'),
            ('depth', Image, '/camera/depth/image_raw'),
            ('joints', JointState, '/joint_states'),
            ('point', PointStamped, '/perception/red_target/point'),
            ('found', Bool, '/perception/red_target/found'),
        ):
            node.create_subscription(message_type, topic, self._callback(name),
                                     qos_profile_sensor_data)

    def _callback(self, name):
        def receive(message):
            self.messages[name] = (message, time.monotonic())
        return receive

    def snapshot(self, include_images=False, max_age=1.0):
        names = ['joints', 'point', 'found']
        if include_images:
            names += ['color', 'depth']
        now = time.monotonic()
        if any(name not in self.messages or now - self.messages[name][1] > max_age
               for name in names):
            raise ValueError('Observation topic missing or stale')
        if not self.messages['found'][0].data:
            raise ValueError('Target is not detected')
        point = self.messages['point'][0]
        if point.header.frame_id != 'arm_base_link':
            raise ValueError('Target point must be in arm_base_link')
        xyz = np.array([point.point.x, point.point.y, point.point.z], dtype=np.float64)
        if not np.all(np.isfinite(xyz)):
            raise ValueError('Target point is not finite')
        joints = ordered_positions(self.messages['joints'][0])
        sample = {'observation': np.concatenate((joints, xyz))}
        if include_images:
            color_msg = self.messages['color'][0]
            depth_msg = self.messages['depth'][0]
            color = self.bridge.imgmsg_to_cv2(color_msg, desired_encoding='rgb8')
            depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
            if depth_msg.encoding == '16UC1':
                depth = depth.astype(np.float32) / 1000.0
            elif depth_msg.encoding != '32FC1':
                raise ValueError(f'Unsupported depth encoding {depth_msg.encoding}')
            if color.shape[:2] != depth.shape[:2]:
                raise ValueError('RGB and depth dimensions differ')
            if abs((color_msg.header.stamp.sec + color_msg.header.stamp.nanosec * 1e-9)
                   - (depth_msg.header.stamp.sec + depth_msg.header.stamp.nanosec * 1e-9)) > 0.15:
                raise ValueError('RGB and depth stamps are not synchronized')
            sample['color'] = color
            sample['depth'] = depth.astype(np.float32)
            sample['stamp_ns'] = (color_msg.header.stamp.sec * 1_000_000_000
                                  + color_msg.header.stamp.nanosec)
        return sample
