#!/usr/bin/env python3
"""
Keyboard teleop for Ranger robot via /cmd_vel
按住按键前进/后退/转向，松开停止
"""

import rclpy
import sys
import termios
import tty
import select
from rclpy.node import Node
from geometry_msgs.msg import Twist


class TeleopKeyboard(Node):
    def __init__(self):
        super().__init__('teleop_keyboard')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # 速度
        self.linear_speed = 0.3   # m/s
        self.angular_speed = 0.5  # rad/s

        self.twist = Twist()

    def publish_cmd(self):
        self.pub.publish(self.twist)

    def stop(self):
        self.twist.linear.x = 0.0
        self.twist.angular.z = 0.0
        self.publish_cmd()

    def set_motion(self, linear: float, angular: float):
        self.twist.linear.x = linear
        self.twist.angular.z = angular
        self.publish_cmd()


def print_help():
    print("\n=== Teleop Keyboard ===")
    print("  w - 前进 (按住)")
    print("  s - 后退 (按住)")
    print("  a - 左转 (按住)")
    print("  d - 右转 (按住)")
    print("  space - 停止")
    print("  h - 帮助")
    print("  Ctrl+C - 退出")
    print()


def main():
    rclpy.init()
    teleop = TeleopKeyboard()

    print_help()
    print(f"速度: linear={teleop.linear_speed} m/s, angular={teleop.angular_speed} rad/s")
    print("按住 w/s/a/d 移动，松开停止\n")

    # 保存终端设置
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    tty.setcbreak(fd)

    try:
        while rclpy.ok():
            # 检查是否有按键输入（非阻塞）
            if select.select([sys.stdin], [], [], 0.1)[0]:
                key = sys.stdin.read(1).lower()

                if key == 'w':
                    teleop.set_motion(teleop.linear_speed, 0.0)
                    print("前进")
                elif key == 's':
                    teleop.set_motion(-teleop.linear_speed, 0.0)
                    print("后退")
                elif key == 'a':
                    teleop.set_motion(0.0, teleop.angular_speed)
                    print("左转")
                elif key == 'd':
                    teleop.set_motion(0.0, -teleop.angular_speed)
                    print("右转")
                elif key == ' ':
                    teleop.stop()
                    print("停止")
                elif key == 'h':
                    print_help()
                elif key == '\x03':  # Ctrl+C
                    break
            else:
                # 没有按键输入，停止
                teleop.stop()

    except Exception as e:
        print(f"Error: {e}")

    finally:
        teleop.stop()
        # 恢复终端设置
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        teleop.destroy_node()
        rclpy.shutdown()
        print("\n[OK] 已退出")


if __name__ == '__main__':
    main()
