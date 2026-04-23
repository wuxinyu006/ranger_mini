#!/usr/bin/env python3

import sys
import termios
import tty
import select
import math
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class RangerMiniTeleop(Node):
    def __init__(self):
        super().__init__('ranger_mini_teleop')

        self.steer_pub = self.create_publisher(
            Float64MultiArray,
            '/steering_controller/commands',
            10
        )
        self.wheel_pub = self.create_publisher(
            Float64MultiArray,
            '/wheels_controller/commands',
            10
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        self.steer_joints = [
            'fl_steering_joint',
            'fr_steering_joint',
            'rl_steering_joint',
            'rr_steering_joint',
        ]

        self.wheel_joints = [
            'fl_wheel',
            'fr_wheel',
            'rl_wheel',
            'rr_wheel',
        ]

        self.current_yaw = 0.0
        self.has_odom = False

        # 基本速度
        self.drive_speed = 4.0
        self.rotate_wheel_speed = 1.5

        # 直行轮速符号
        # 顺序: [fl, fr, rl, rr]
        self.forward_signs = [1.0, -1.0, 1.0, -1.0]

        # 原地旋转时四个转向角
        # 顺序: [fl, fr, rl, rr]
        self.rotate_steer_angles = [
            math.radians(45.0),    # fl
            math.radians(-45.0),   # fr
            math.radians(-45.0),   # rl
            math.radians(45.0),    # rr
        ]

        # 原地旋转时四轮速度方向修正
        self.rotate_signs = [1.0, 1.0, 1.0, 1.0]

        # !!!!! 关键修正 !!!!! 
        # 你的车当前实际旋转方向和程序定义相反，所以整体乘以 -1
        # 这样可确保：正角度左转，负角度右转
        self.rotate_direction_correction = -1.0

        # 闭环旋转参数
        self.kp = 1.2
        self.max_speed_scale = 1.0
        self.min_speed_scale = 0.05
        self.stop_tolerance = math.radians(2.0)
        self.control_dt = 0.02
        self.turn_timeout = 15.0
        self.steer_settle_time = 1.0

        # 连续进入容差若干次再停，避免单次抖动误停
        self.stop_count_required = 3

    def odom_callback(self, msg):
        self.current_yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.has_odom = True

    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def publish_steer(self, angles):
        msg = Float64MultiArray()
        msg.data = [float(x) for x in angles]
        self.steer_pub.publish(msg)

    def publish_wheels(self, velocities):
        msg = Float64MultiArray()
        msg.data = [float(x) for x in velocities]
        self.wheel_pub.publish(msg)

    def stop_wheels(self):
        self.publish_wheels([0.0, 0.0, 0.0, 0.0])

    def steer_straight(self):
        self.publish_steer([0.0, 0.0, 0.0, 0.0])

    def stop_all(self):
        self.stop_wheels()

    def wait_for_odom(self, timeout_sec=3.0):
        start = time.time()
        while rclpy.ok() and (time.time() - start) < timeout_sec:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.has_odom:
                return True
        return False

    def get_key_nonblock(self):
        if select.select([sys.stdin], [], [], 0.0)[0]:
            return sys.stdin.read(1)
        return None

    def drive_forward(self):
        self.steer_straight()
        self.publish_wheels([
            self.forward_signs[0] * self.drive_speed,
            self.forward_signs[1] * self.drive_speed,
            self.forward_signs[2] * self.drive_speed,
            self.forward_signs[3] * self.drive_speed,
        ])

    def drive_backward(self):
        self.steer_straight()
        self.publish_wheels([
            -self.forward_signs[0] * self.drive_speed,
            -self.forward_signs[1] * self.drive_speed,
            -self.forward_signs[2] * self.drive_speed,
            -self.forward_signs[3] * self.drive_speed,
        ])

    def prepare_rotate_mode(self):
        self.stop_wheels()
        self.publish_steer(self.rotate_steer_angles)
        time.sleep(self.steer_settle_time)

    def rotate_with_scale(self, direction_sign, speed_scale):
        speed_scale = max(0.0, min(self.max_speed_scale, speed_scale))
        base_speed = (
            self.rotate_wheel_speed
            * speed_scale
            * direction_sign
            * self.rotate_direction_correction
        )

        self.publish_wheels([
            self.rotate_signs[0] * base_speed,
            self.rotate_signs[1] * base_speed,
            self.rotate_signs[2] * base_speed,
            self.rotate_signs[3] * base_speed,
        ])

    def turn_relative_deg(self, angle_deg):
        if not self.has_odom:
            self.get_logger().warn('还没有收到 /odom，无法执行旋转')
            return

        angle_rad = math.radians(angle_deg)
        start_yaw = self.current_yaw
        target_yaw = self.normalize_angle(start_yaw + angle_rad)

        print(f"\n开始旋转 {angle_deg:.2f}°，按 q 强制退出")
        print(
            f"起始 yaw = {math.degrees(start_yaw):.2f}°, "
            f"目标 yaw = {math.degrees(target_yaw):.2f}°"
        )

        self.prepare_rotate_mode()
        start_time = time.time()
        stop_count = 0

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=self.control_dt)

            key = self.get_key_nonblock()
            if key is not None and key.lower() == 'q':
                print("已强制退出旋转")
                self.stop_all()
                self.steer_straight()
                return

            error = self.normalize_angle(target_yaw - self.current_yaw)
            abs_error = abs(error)

            if abs_error < self.stop_tolerance:
                stop_count += 1
                if stop_count >= self.stop_count_required:
                    print(
                        f"接近目标角，提前停止：当前误差 = {math.degrees(error):.2f}°"
                    )
                    break
            else:
                stop_count = 0

            if time.time() - start_time > self.turn_timeout:
                print("旋转超时，自动停止")
                self.stop_all()
                self.steer_straight()
                return

            # 误差 > 0 表示目标在左边，应左转
            # 误差 < 0 表示目标在右边，应右转
            direction_sign = 1.0 if error > 0.0 else -1.0

            speed_scale = self.kp * abs_error
            if speed_scale > self.max_speed_scale:
                speed_scale = self.max_speed_scale
            elif speed_scale < self.min_speed_scale:
                speed_scale = self.min_speed_scale

            self.rotate_with_scale(direction_sign, speed_scale)

        self.stop_all()
        time.sleep(0.1)
        self.steer_straight()

        for _ in range(5):
            rclpy.spin_once(self, timeout_sec=0.02)

        final_error = self.normalize_angle(target_yaw - self.current_yaw)

        print(
            f"旋转完成，当前 yaw = {math.degrees(self.current_yaw):.2f}°, "
            f"目标 yaw = {math.degrees(target_yaw):.2f}°, "
            f"最终误差 = {math.degrees(final_error):.2f}°"
        )

    def print_help(self):
        print("\n=== 控制说明 ===")
        print("w      前进")
        print("s      后退")
        print("t      输入角度并原地旋转")
        print("q      强制退出当前旋转")
        print("space  停止")
        print("h      帮助")
        print("Ctrl+C 退出")
        print("\n角度说明：正数左转，负数右转")
        print("例如：90 表示左转90度，-45 表示右转45度\n")

        print("转向关节顺序:", self.steer_joints)
        print("驱动轮顺序:", self.wheel_joints)
        print("转向 topic: /steering_controller/commands")
        print("轮速 topic: /wheels_controller/commands\n")

    def print_debug_config(self):
        print("=== 当前关键参数 ===")
        print("forward_signs =", self.forward_signs)
        print(
            "rotate_steer_angles(deg) =",
            [round(math.degrees(a), 2) for a in self.rotate_steer_angles]
        )
        print("rotate_signs =", self.rotate_signs)
        print("rotate_direction_correction =", self.rotate_direction_correction)
        print(f"rotate_wheel_speed = {self.rotate_wheel_speed}")
        print(f"kp = {self.kp}")
        print(f"min_speed_scale = {self.min_speed_scale}")
        print(f"max_speed_scale = {self.max_speed_scale}")
        print(f"stop_tolerance(deg) = {math.degrees(self.stop_tolerance):.2f}")
        print(f"turn_timeout = {self.turn_timeout}\n")


def main():
    rclpy.init()
    node = RangerMiniTeleop()

    if not node.wait_for_odom():
        print("警告：未及时收到 /odom，角度旋转功能可能不可用")

    node.print_help()
    node.print_debug_config()

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    tty.setcbreak(fd)

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)

            if select.select([sys.stdin], [], [], 0.1)[0]:
                key = sys.stdin.read(1).lower()

                if key == 'w':
                    node.drive_forward()
                    print("前进")

                elif key == 's':
                    node.drive_backward()
                    print("后退")

                elif key == ' ':
                    node.stop_all()
                    node.steer_straight()
                    print("停止")

                elif key == 'h':
                    node.print_help()
                    node.print_debug_config()

                elif key == 't':
                    node.stop_all()

                    termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
                    try:
                        angle_str = input("请输入旋转角度（正左负右，单位度）: ").strip()
                        angle_deg = float(angle_str)
                    except ValueError:
                        print("输入无效，请输入数字，例如 90 或 -45")
                        tty.setcbreak(fd)
                        continue
                    except KeyboardInterrupt:
                        print("\n已取消输入")
                        tty.setcbreak(fd)
                        continue

                    tty.setcbreak(fd)
                    node.turn_relative_deg(angle_deg)

                elif key == '\x03':
                    break

            else:
                # 松开键自动停轮子，保持当前转向角
                node.stop_wheels()

    finally:
        node.stop_all()
        node.steer_straight()
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print("\n[OK] 已退出")


if __name__ == '__main__':
    main()