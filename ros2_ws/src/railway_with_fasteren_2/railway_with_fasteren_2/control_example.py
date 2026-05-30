#!/usr/bin/env python3
"""轨道小车 diff_drive 控制 —— 通过 /cmd_vel 发布速度指令."""
import time
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


class RailwayControlExample(Node):
    def __init__(self):
        super().__init__('railway_control_example')
        self.cmd_pub = self.create_publisher(Twist, '/cart_drive_controller/cmd_vel_unstamped', 10)
        self.odom_sub = self.create_subscription(Odometry, '/cart_drive_controller/odom', self.odom_cb, 10)
        self.cur_x = 0.0
        self.cur_y = 0.0
        self.start_x = None

    def odom_cb(self, msg: Odometry):
        self.cur_x = msg.pose.pose.position.x
        self.cur_y = msg.pose.pose.position.y
        if self.start_x is None:
            self.start_x = self.cur_x

    def publish_vel(self, linear_x, angular_z):
        cmd = Twist()
        cmd.linear.x = linear_x
        cmd.angular.z = angular_z
        self.cmd_pub.publish(cmd)

    def run(self):
        self.get_logger().info('Waiting for odometry...')
        while self.start_x is None:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().info(f'Start pos=({self.start_x:.3f}, {self.cur_y:.3f})')

        segments = [
            (0.6, 0.0, 10.0, '前进 0.6m/s'),
            (0.0, 0.0, 1.0,  '暂停'),
            (-0.4, 0.0, 3.0, '后退 0.4m/s'),
            (0.0, 0.0, 1.0,  '暂停'),
        ]

        for linear_x, angular_z, duration, label in segments:
            self.get_logger().info(f'--- {label} ({duration}s) ---')
            t0 = time.time()
            end = t0 + duration
            last_print = 0.0
            while time.time() < end:
                self.publish_vel(linear_x, angular_z)
                rclpy.spin_once(self, timeout_sec=0.005)
                time.sleep(0.005)
                elapsed = time.time() - t0
                if elapsed - last_print >= 1.0:
                    dx = self.cur_x - (self.start_x or 0)
                    dy = self.cur_y
                    dist = (dx**2 + dy**2)**0.5
                    self.get_logger().info(f'  t={elapsed:.0f}s  pos=({self.cur_x:.3f},{self.cur_y:.3f})  dist≈{dist:.3f}m')
                    last_print = elapsed

            dx = self.cur_x - (self.start_x or 0)
            dy = self.cur_y
            expected = abs(linear_x) * duration
            self.get_logger().info(f'>>> {label} 完成: 位移={((dx**2+dy**2)**0.5):.3f}m (期望={expected:.1f}m)')

        self.get_logger().info('Done.')
        self.publish_vel(0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = RailwayControlExample()
    node.run()
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
