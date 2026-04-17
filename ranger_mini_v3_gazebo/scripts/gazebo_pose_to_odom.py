#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node

from tf2_msgs.msg import TFMessage
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


def yaw_from_quaternion(x, y, z, w):
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class GazeboPoseToOdom(Node):
    def __init__(self):
        super().__init__('gazebo_pose_to_odom')

        self.declare_parameter('pose_topic', '/world/empty/dynamic_pose/info')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('model_name', 'ranger_mini_v3')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('print_distance', True)

        pose_topic = self.get_parameter('pose_topic').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.model_name = self.get_parameter('model_name').value
        self.publish_tf = self.get_parameter('publish_tf').value
        self.print_distance = self.get_parameter('print_distance').value

        self.sub = self.create_subscription(
            TFMessage,
            pose_topic,
            self.pose_callback,
            10
        )

        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.last_x = None
        self.last_y = None
        self.last_yaw = None
        self.last_time = None
        self.total_distance = 0.0
        self.last_print_time = self.get_clock().now()

        self.get_logger().info('gazebo_pose_to_odom started')

    def match_model_pose(self, child_frame_id: str) -> bool:
        if child_frame_id == self.model_frame:
            return True
        if child_frame_id.endswith('/' + self.model_frame):
            return True
        if child_frame_id.endswith('::' + self.model_frame):
            return True
        return False

    def pose_callback(self, msg: TFMessage):
        target_tf = None
        for tf_msg in msg.transforms:
            if tf_msg.child_frame_id == self.model_name:
                target_tf = tf_msg
                break

        if target_tf is None:
            return

        now = self.get_clock().now()
        current_time = now.nanoseconds / 1e9

        x = target_tf.transform.translation.x
        y = target_tf.transform.translation.y
        z = target_tf.transform.translation.z

        qx = target_tf.transform.rotation.x
        qy = target_tf.transform.rotation.y
        qz = target_tf.transform.rotation.z
        qw = target_tf.transform.rotation.w

        yaw = yaw_from_quaternion(qx, qy, qz, qw)

        vx = 0.0
        vy = 0.0
        wz = 0.0

        if self.last_x is not None and self.last_time is not None:
            dt = current_time - self.last_time
            if dt > 1e-6:
                dx = x - self.last_x
                dy = y - self.last_y
                ds = math.sqrt(dx * dx + dy * dy)
                self.total_distance += ds

                vx = dx / dt
                vy = dy / dt

                dyaw = yaw - self.last_yaw
                while dyaw > math.pi:
                    dyaw -= 2.0 * math.pi
                while dyaw < -math.pi:
                    dyaw += 2.0 * math.pi
                wz = dyaw / dt

        odom_msg = Odometry()
        odom_msg.header.stamp = now.to_msg()
        odom_msg.header.frame_id = self.odom_frame
        odom_msg.child_frame_id = self.base_frame

        odom_msg.pose.pose.position.x = x
        odom_msg.pose.pose.position.y = y
        odom_msg.pose.pose.position.z = z
        odom_msg.pose.pose.orientation.x = qx
        odom_msg.pose.pose.orientation.y = qy
        odom_msg.pose.pose.orientation.z = qz
        odom_msg.pose.pose.orientation.w = qw

        odom_msg.twist.twist.linear.x = vx
        odom_msg.twist.twist.linear.y = vy
        odom_msg.twist.twist.angular.z = wz

        self.odom_pub.publish(odom_msg)

        if self.publish_tf:
            tf = TransformStamped()
            tf.header.stamp = now.to_msg()
            tf.header.frame_id = self.odom_frame
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x = x
            tf.transform.translation.y = y
            tf.transform.translation.z = z
            tf.transform.rotation.x = qx
            tf.transform.rotation.y = qy
            tf.transform.rotation.z = qz
            tf.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf)

        if self.print_distance:
            if (now - self.last_print_time).nanoseconds / 1e9 > 1.0:
                self.get_logger().info(
                    f'total_distance = {self.total_distance:.3f} m, '
                    f'pose = ({x:.3f}, {y:.3f}), yaw = {yaw:.3f} rad'
                )
                self.last_print_time = now

        self.last_x = x
        self.last_y = y
        self.last_yaw = yaw
        self.last_time = current_time


def main(args=None):
    rclpy.init(args=args)
    node = GazeboPoseToOdom()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
if __name__ == '__main__':
    main()