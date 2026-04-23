#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2


class PointCloudFrameFixer(Node):
    def __init__(self):
        super().__init__('pointcloud_frame_fixer')

        # ❗不要再 declare use_sim_time
        self.declare_parameter('input_topic', '/lidar/points/points')
        self.declare_parameter('output_topic', '/points')
        self.declare_parameter('target_frame', 'lidar_link')

        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value
        self.target_frame = self.get_parameter('target_frame').value

        self.sub = self.create_subscription(
            PointCloud2,
            input_topic,
            self.callback,
            10
        )

        self.pub = self.create_publisher(PointCloud2, output_topic, 10)

        self.get_logger().info(
            f'PointCloud fixer started: {input_topic} -> {output_topic}, frame={self.target_frame}'
        )

    def callback(self, msg):
        msg.header.frame_id = self.target_frame
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PointCloudFrameFixer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()