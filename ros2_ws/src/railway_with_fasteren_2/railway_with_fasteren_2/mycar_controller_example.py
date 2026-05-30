#!/usr/bin/env python3
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class MycarControllerNode(Node):
    def __init__(self):
        super().__init__('mycar_controller_example')
        self.publisher = self.create_publisher(
            Twist,
            '/mycar_drive_controller/cmd_vel_unstamped',
            10,
        )

    def drive_forward_and_back(self):
        segments = [
            (0.5, 0.0, 4.0),
            (0.0, 0.0, 1.0),
            (-0.3, 0.0, 3.0),
            (0.0, 0.0, 1.0),
        ]
        for linear_x, angular_z, duration in segments:
            end_time = time.time() + duration
            while time.time() < end_time:
                msg = Twist()
                msg.linear.x = linear_x
                msg.angular.z = angular_z
                self.publisher.publish(msg)
                rclpy.spin_once(self, timeout_sec=0.05)
                time.sleep(0.05)

        stop = Twist()
        for _ in range(10):
            self.publisher.publish(stop)
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(0.05)

        self.get_logger().info('Published cmd_vel sequence to /mycar_drive_controller/cmd_vel_unstamped')


def main(args=None):
    rclpy.init(args=args)
    node = MycarControllerNode()
    time.sleep(1.0)
    node.drive_forward_and_back()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()