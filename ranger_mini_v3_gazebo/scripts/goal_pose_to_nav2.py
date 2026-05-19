#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose


class GoalPoseToNav2(Node):
    def __init__(self):
        super().__init__('goal_pose_to_nav2')

        self.declare_parameter('goal_topic', '/goal_pose')
        self.declare_parameter('action_name', '/navigate_to_pose')

        goal_topic = self.get_parameter('goal_topic').value
        action_name = self.get_parameter('action_name').value

        self._action_client = ActionClient(
            self,
            NavigateToPose,
            action_name
        )

        self._subscription = self.create_subscription(
            PoseStamped,
            goal_topic,
            self.goal_callback,
            10
        )

        self.get_logger().info(
            f'Listening to {goal_topic}, forwarding goals to {action_name}'
        )

    def goal_callback(self, msg: PoseStamped):
        if msg.header.frame_id == '':
            msg.header.frame_id = 'map'

        self.get_logger().info(
            f'Received goal_pose: frame={msg.header.frame_id}, '
            f'x={msg.pose.position.x:.3f}, y={msg.pose.position.y:.3f}'
        )

        if not self._action_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error('NavigateToPose action server not available')
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = msg

        send_future = self._action_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback
        )
        send_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().warn('NavigateToPose goal was rejected')
            return

        self.get_logger().info('NavigateToPose goal accepted')

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_callback)

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.get_logger().info(
            f'Distance remaining: {feedback.distance_remaining:.3f}'
        )

    def result_callback(self, future):
        result = future.result()
        self.get_logger().info(
            f'NavigateToPose finished with status: {result.status}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = GoalPoseToNav2()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()