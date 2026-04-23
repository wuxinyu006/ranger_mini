#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy


class MapRelay(Node):
    def __init__(self):
        super().__init__('map_relay')

        # 订阅 /map（transient_local）
        qos_sub = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        # 发布 /map_fixed（普通 QoS）
        qos_pub = QoSProfile(depth=10)

        self.sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.callback,
            qos_sub
        )

        self.pub = self.create_publisher(
            OccupancyGrid,
            '/map_fixed',
            qos_pub
        )

        self.get_logger().info("Map relay started")

    def callback(self, msg):
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = MapRelay()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()