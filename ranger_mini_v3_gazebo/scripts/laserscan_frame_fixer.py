#!/usr/bin/env python3  仅修正坐标系名称
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy


class LaserScanFrameFixer(Node):
    def __init__(self):
        super().__init__('laserscan_frame_fixer')

        self.declare_parameter('input_topic', '/lidar/points')
        self.declare_parameter('output_topic', '/scan')
        self.declare_parameter('target_frame', 'lidar_link')

        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value
        self.target_frame = self.get_parameter('target_frame').value

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.sub = self.create_subscription(
            LaserScan,
            input_topic,
            self.callback,
            qos
        )

        self.pub = self.create_publisher(
            LaserScan,
            output_topic,
            qos
        )

        self.get_logger().info(
            f'LaserScan frame fixer started: {input_topic} -> {output_topic}, frame={self.target_frame}'
        )

    def callback(self, msg: LaserScan):
        msg.header.frame_id = self.target_frame
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = LaserScanFrameFixer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()