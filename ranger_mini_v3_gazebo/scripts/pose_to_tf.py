#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped


class PoseToTF(Node):
    def __init__(self):
        super().__init__('pose_to_tf')

        if not self.has_parameter('use_sim_time'):
              self.declare_parameter('use_sim_time', True)

        self.br = TransformBroadcaster(self)

        self.sub = self.create_subscription(
            TFMessage,
            '/world/empty/dynamic_pose/info',
            self.callback,
            10
        )

        self.get_logger().info('pose_to_tf started, listening on /world/empty/dynamic_pose/info')

    def callback(self, msg: TFMessage):
        self.get_logger().info(f"received TFMessage with {len(msg.transforms)} transforms", throttle_duration_sec=2.0)

        for t in msg.transforms:
            self.get_logger().info(
                f"raw tf: parent='{t.header.frame_id}' child='{t.child_frame_id}'",
                throttle_duration_sec=2.0
            )

            # 只要消息里出现 base_link，就把它修成 world -> base_link
            if t.child_frame_id == 'base_link':
                out = TransformStamped()
                out.header.stamp = self.get_clock().now().to_msg()
                out.header.frame_id = 'world'
                out.child_frame_id = 'base_link'

                out.transform.translation.x = t.transform.translation.x
                out.transform.translation.y = t.transform.translation.y
                out.transform.translation.z = t.transform.translation.z

                out.transform.rotation.x = t.transform.rotation.x
                out.transform.rotation.y = t.transform.rotation.y
                out.transform.rotation.z = t.transform.rotation.z
                out.transform.rotation.w = t.transform.rotation.w

                self.br.sendTransform(out)
                self.get_logger().info('published world -> base_link', throttle_duration_sec=1.0)
                return


def main(args=None):
    rclpy.init(args=args)
    node = PoseToTF()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()