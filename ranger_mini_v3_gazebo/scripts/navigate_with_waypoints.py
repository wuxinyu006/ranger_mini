#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose


class NavigateToXYYaw(Node):
    def __init__(self):
        super().__init__('navigate_to_xyyaw')

        # 通过参数传入目标点
        self.declare_parameter('x', 0.0)
        self.declare_parameter('y', 0.0)
        self.declare_parameter('yaw', 0.0)
        self.declare_parameter('frame_id', 'map')

        self.x = float(self.get_parameter('x').value)
        self.y = float(self.get_parameter('y').value)
        self.yaw = float(self.get_parameter('yaw').value)
        self.frame_id = self.get_parameter('frame_id').value

        self.nav_client = ActionClient(
            self,
            NavigateToPose,
            'navigate_to_pose'
        )

        self.get_logger().info('Navigate to x y yaw node started.')
        self.get_logger().info(
            f'Target: x={self.x:.3f}, y={self.y:.3f}, yaw={self.yaw:.3f}, frame={self.frame_id}'
        )

        self.send_goal()

    def send_goal(self):
        self.get_logger().info('Waiting for Nav2 action server /navigate_to_pose...')

        if not self.nav_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('Nav2 action server /navigate_to_pose not available.')
            return

        goal_msg = NavigateToPose.Goal()

        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = self.frame_id
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()

        goal_msg.pose.pose.position.x = self.x
        goal_msg.pose.pose.position.y = self.y
        goal_msg.pose.pose.position.z = 0.0

        goal_msg.pose.pose.orientation.x = 0.0
        goal_msg.pose.pose.orientation.y = 0.0
        goal_msg.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(self.yaw / 2.0)

        self.get_logger().info(
            f'Sending goal: x={self.x:.3f}, y={self.y:.3f}, yaw={self.yaw:.3f}'
        )

        send_goal_future = self.nav_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback
        )

        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error('Goal was rejected by Nav2.')
            return

        self.get_logger().info('Goal accepted by Nav2.')

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_callback)

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        distance = feedback.distance_remaining

        self.get_logger().info(
            f'Distance remaining: {distance:.3f} m'
        )

    def result_callback(self, future):
        result = future.result().result
        status = future.result().status

        if status == 4:
            self.get_logger().info('Navigation succeeded.')
        else:
            self.get_logger().warn(f'Navigation finished with status: {status}')

        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = NavigateToXYYaw()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    if rclpy.ok():
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()