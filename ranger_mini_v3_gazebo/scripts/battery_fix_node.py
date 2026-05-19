#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState


class BatteryFixNode(Node):
    def __init__(self):
        super().__init__('battery_fix_node')

        self.sub = self.create_subscription(
            BatteryState,
            '/battery_state',
            self.battery_callback,
            10
        )

        self.pub = self.create_publisher(
            BatteryState,
            '/battery_state_fixed',
            10
        )

        self.get_logger().info('Battery fix node started.')
        self.get_logger().info('Input : /battery_state')
        self.get_logger().info('Output: /battery_state_fixed')

    def battery_callback(self, msg):
        fixed_msg = BatteryState()

        # 保留原始 header
        fixed_msg.header = msg.header

        # 修正电压：494 -> 49.4
        if msg.voltage > 100.0:
            fixed_msg.voltage = msg.voltage / 10.0
        else:
            fixed_msg.voltage = msg.voltage

        # 其他字段原样复制
        fixed_msg.temperature = msg.temperature
        fixed_msg.current = msg.current
        fixed_msg.charge = msg.charge
        fixed_msg.capacity = msg.capacity
        fixed_msg.design_capacity = msg.design_capacity

        # 修正电量百分比：70 -> 0.70
        if msg.percentage > 1.0:
            fixed_msg.percentage = msg.percentage / 100.0
        else:
            fixed_msg.percentage = msg.percentage

        fixed_msg.power_supply_status = msg.power_supply_status
        fixed_msg.power_supply_health = msg.power_supply_health
        fixed_msg.power_supply_technology = msg.power_supply_technology
        fixed_msg.present = msg.present
        fixed_msg.cell_voltage = msg.cell_voltage
        fixed_msg.cell_temperature = msg.cell_temperature
        fixed_msg.location = msg.location
        fixed_msg.serial_number = msg.serial_number

        self.pub.publish(fixed_msg)


def main(args=None):
    rclpy.init(args=args)
    node = BatteryFixNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()