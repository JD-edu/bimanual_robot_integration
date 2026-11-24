"""ROS 2 velocity command bridge. The node owns one MuJoCo simulation instance."""
import argparse
import math
import sys
import time
from pathlib import Path

# Resolve the project root from either src/ or colcon build/ layout.
ROBOT_ROOT = next(parent for parent in Path(__file__).resolve().parents
                  if (parent / '101_robot_loading.py').exists())
sys.path.insert(0, str(ROBOT_ROOT / 'mujoco_ws/vendor'))
sys.path.insert(0, str(ROBOT_ROOT))

import mujoco as mj
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState, LaserScan, Imu
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster

import importlib.util
spec = importlib.util.spec_from_file_location('robot_loading', ROBOT_ROOT / '101_robot_loading.py')
robot_loading = importlib.util.module_from_spec(spec)
spec.loader.exec_module(robot_loading)

WHEEL_RADIUS = 0.035
WHEEL_SEPARATION = 0.375
COMMAND_TIMEOUT = 0.5
MAX_WHEEL_ACCEL = 25.0  # rad/s^2, limits abrupt cmd_vel changes


def wheel_speeds(linear, angular):
    return ((linear - angular * WHEEL_SEPARATION / 2) / WHEEL_RADIUS,
            (linear + angular * WHEEL_SEPARATION / 2) / WHEEL_RADIUS)


class Bridge(Node):
    def __init__(self, model, data):
        super().__init__('so101_mujoco_bridge')
        self.model, self.data = model, data
        self.command = (0.0, 0.0)
        self.last_command = None
        self.drive_ids = {
            side: [mj.mj_name2id(model, mj.mjtObj.mjOBJ_ACTUATOR, f'{axle}_{side}_drive')
                   for axle in ('front', 'rear')]
            for side in ('left', 'right')
        }
        self.base_id = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, 'mobile_base')
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 10)
        self.lidar_adrs = [model.sensor_adr[mj.mj_name2id(model, mj.mjtObj.mjOBJ_SENSOR,
                            f'lidar_ray_{i:03d}')] for i in range(120)]
        self.gyro_adr = model.sensor_adr[mj.mj_name2id(model, mj.mjtObj.mjOBJ_SENSOR, 'imu_gyro')]
        self.accel_adr = model.sensor_adr[mj.mj_name2id(model, mj.mjtObj.mjOBJ_SENSOR, 'imu_accel')]
        self.imu_body_id = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, 'imu_link')
        self.tf_pub = TransformBroadcaster(self)
        static_pub = StaticTransformBroadcaster(self)
        fixed = []
        for parent, child, xyz in (('base_footprint', 'base_link', (-0.08, 0.0, 0.035)),
                                   ('base_link', 'top_offset_link', (0.18, -0.14, 0.615)),
                                   ('base_link', 'lidar_link', (0.08, 0.0, 0.115)),
                                   ('base_link', 'imu_link', (0.08, 0.0, 0.155))):
            transform = TransformStamped()
            transform.header.stamp = self.get_clock().now().to_msg()
            transform.header.frame_id, transform.child_frame_id = parent, child
            transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = xyz
            transform.transform.rotation.w = 1.0
            fixed.append(transform)
        static_pub.sendTransform(fixed)
        self.static_pub = static_pub
        self.last_publish = -1.0
        self.get_logger().info('Ready: /cmd_vel, /odom, /joint_states, /scan, /imu/data, /tf')

    def on_command(self, msg):
        self.command = (float(msg.linear.x), float(msg.angular.z))
        self.last_command = time.monotonic()

    def tick(self):
        rclpy.spin_once(self, timeout_sec=0)
        fresh = self.last_command is not None and time.monotonic() - self.last_command < COMMAND_TIMEOUT
        linear, angular = self.command if fresh else (0.0, 0.0)
        targets = wheel_speeds(linear, angular)
        limit = MAX_WHEEL_ACCEL * self.model.opt.timestep
        for side, target in zip(('left', 'right'), targets):
            for actuator in self.drive_ids[side]:
                previous = float(self.data.ctrl[actuator])
                self.data.ctrl[actuator] = previous + max(-limit, min(limit, target - previous))
        if self.data.time - self.last_publish >= 0.05:
            self.publish_state()
            self.last_publish = self.data.time

    def publish_state(self):
        stamp = self.get_clock().now().to_msg()
        pos = self.data.xpos[self.base_id]
        quat = self.data.xquat[self.base_id]  # w, x, y, z
        yaw = math.atan2(2 * (quat[0]*quat[3] + quat[1]*quat[2]),
                         1 - 2 * (quat[2]**2 + quat[3]**2))
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, 'odom', 'base_footprint'
        tf.transform.translation.x, tf.transform.translation.y = float(pos[0]), float(pos[1])
        tf.transform.rotation.z = math.sin(yaw/2)
        tf.transform.rotation.w = math.cos(yaw/2)
        self.tf_pub.sendTransform(tf)
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, 'odom', 'base_footprint'
        odom.pose.pose.position.x, odom.pose.pose.position.y = float(pos[0]), float(pos[1])
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = tf.transform.rotation.z, tf.transform.rotation.w
        odom.twist.twist.linear.x = float(self.data.qvel[0]*math.cos(yaw) + self.data.qvel[1]*math.sin(yaw))
        odom.twist.twist.angular.z = float(self.data.qvel[5])
        self.odom_pub.publish(odom)
        joints = JointState()
        joints.header.stamp = stamp
        for joint_id in range(self.model.njnt):
            if self.model.jnt_type[joint_id] == mj.mjtJoint.mjJNT_FREE:
                continue
            joints.name.append(mj.mj_id2name(self.model, mj.mjtObj.mjOBJ_JOINT, joint_id))
            joints.position.append(float(self.data.qpos[self.model.jnt_qposadr[joint_id]]))
            joints.velocity.append(float(self.data.qvel[self.model.jnt_dofadr[joint_id]]))
        self.joint_pub.publish(joints)
        scan = LaserScan()
        scan.header.stamp, scan.header.frame_id = stamp, 'lidar_link'
        scan.angle_min, scan.angle_increment = -math.pi, 2 * math.pi / len(self.lidar_adrs)
        scan.angle_max = scan.angle_min + (len(self.lidar_adrs) - 1) * scan.angle_increment
        scan.scan_time, scan.time_increment = 0.05, 0.05 / len(self.lidar_adrs)
        scan.range_min, scan.range_max = 0.05, 8.0
        scan.ranges = [float(self.data.sensordata[adr]) if self.data.sensordata[adr] > 0
                       else float('inf') for adr in self.lidar_adrs]
        self.scan_pub.publish(scan)
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, 'imu_link'
        q = self.data.xquat[self.imu_body_id]
        imu.orientation.w, imu.orientation.x, imu.orientation.y, imu.orientation.z = map(float, q)
        gyro = self.data.sensordata[self.gyro_adr:self.gyro_adr+3]
        accel = self.data.sensordata[self.accel_adr:self.accel_adr+3]
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = map(float, gyro)
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = map(float, accel)
        self.imu_pub.publish(imu)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--seconds', type=float, default=0.0)
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    model = mj.MjModel.from_xml_path(str(robot_loading.build_scene()))
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    node = Bridge(model, data)
    try:
        if args.headless:
            start = time.monotonic()
            while rclpy.ok() and (args.seconds <= 0 or time.monotonic() - start < args.seconds):
                loop = time.monotonic()
                node.tick()
                mj.mj_step(model, data)
                time.sleep(max(0, model.opt.timestep - (time.monotonic()-loop)))
        else:
            robot_loading.run_glfw(model, data, node.tick)
    finally:
        for ids in node.drive_ids.values():
            for actuator in ids:
                data.ctrl[actuator] = 0
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
