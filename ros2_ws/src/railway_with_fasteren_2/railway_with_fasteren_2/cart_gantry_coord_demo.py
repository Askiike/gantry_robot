#!/usr/bin/env python3
"""
协同控制演示：
1. 监听道钉 odom 坐标 (target_position_3d_odom)
2. 检测到道钉后，小车前进 + 龙门架同步运动
3. 当小车中心到达道钉位置时，龙门架恰好停在 (0.1, 0.1, 0.1)
"""
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import Odometry
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class CartGantryCoordDemo(Node):
    def __init__(self):
        super().__init__('cart_gantry_coord_demo')

        # ── Publishers ──
        self.cmd_pub = self.create_publisher(
            Twist, '/cart_drive_controller/cmd_vel_unstamped', 10)
        self.gantry_pub = self.create_publisher(
            JointTrajectory, '/gantry_controller/joint_trajectory', 10)

        # ── Subscribers ──
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.create_subscription(
            Odometry, '/cart_drive_controller/odom', self.odom_cb, 10)
        self.target_spike_x = None   # 最新道钉 odom X
        self.target_spike_y = None
        self.create_subscription(
            PointStamped, '/target_position_3d_odom', self.target_cb, 10)

        # 龙门架关节当前值（从 joint_states 获取）
        self.gantry_pos = {'gantry_x_axis_joint': 0.0,
                           'gantry_y_axis_joint': 0.0,
                           'gantry_z_axis_joint': 0.0}

        # 状态
        self.cycle_done = False

    def odom_cb(self, msg: Odometry):
        self.odom_x = msg.pose.pose.position.x
        self.odom_y = msg.pose.pose.position.y

    def target_cb(self, msg: PointStamped):
        if msg.header.frame_id == 'odom':
            self.target_spike_x = msg.point.x
            self.target_spike_y = msg.point.y

    def publish_cmd_vel(self, linear_x):
        cmd = Twist()
        cmd.linear.x = linear_x
        self.cmd_pub.publish(cmd)

    def publish_gantry(self, x, y, z, duration_sec):
        """发送龙门架轨迹，从当前位姿到目标，耗时 duration_sec"""
        traj = JointTrajectory()
        traj.joint_names = [
            'gantry_x_axis_joint',
            'gantry_y_axis_joint',
            'gantry_z_axis_joint',
        ]

        p = JointTrajectoryPoint()
        p.positions = [float(x), float(y), float(z)]
        p.velocities = [0.0, 0.0, 0.0]
        p.time_from_start.sec = int(duration_sec)
        p.time_from_start.nanosec = int((duration_sec % 1.0) * 1e9)
        traj.points.append(p)

        # 发多次确保收到
        for _ in range(3):
            self.gantry_pub.publish(traj)
            rclpy.spin_once(self, timeout_sec=0.05)

    def run(self):
        self.get_logger().info('等待道钉检测...')
        while self.target_spike_x is None:
            rclpy.spin_once(self, timeout_sec=0.1)

        # ── 拿到道钉坐标 ──
        spike_x = self.target_spike_x
        spike_y = self.target_spike_y or 0.0
        self.get_logger().info(
            f'检测到道钉 @ odom=({spike_x:.3f}, {spike_y:.3f})')
        self.get_logger().info(
            f'小车当前位置: odom=({self.odom_x:.3f}, {self.odom_y:.3f})')

        # ── 计算：小车需要前进多远 ──
        remaining = spike_x - self.odom_x
        if remaining <= 0:
            self.get_logger().warn(
                f'道钉在小车后方 ({remaining:.3f}m)，无法操作。跳过。')
            return

        # ── 选一个合理的车速 ──
        cart_speed = 0.05  # m/s
        cart_time = remaining / cart_speed

        # 龙门架行程时间（以最慢的轴为准）
        gantry_target = (0.1, 0.1, 0.1)
        gantry_max_vel = 0.2  # m/s per axis
        gantry_times = [
            abs(gantry_target[i] - self.gantry_pos[name]) / gantry_max_vel
            for i, name in enumerate(['gantry_x_axis_joint',
                                       'gantry_y_axis_joint',
                                       'gantry_z_axis_joint'])
        ]
        gantry_time = max(gantry_times)
        if gantry_time < 0.5:
            gantry_time = 0.5  # 最短 0.5 秒

        # ── 同步：取两者中较长的时间，调整车速 ──
        total_time = max(cart_time, gantry_time)
        cart_speed = remaining / total_time

        self.get_logger().info(
            f'协调规划: 小车速度={cart_speed:.3f} m/s, '
            f'总时间={total_time:.2f}s, '
            f'龙门架目标={gantry_target}')

        # ── 执行：小车前进 + 龙门架同步运动 ──
        self.publish_gantry(*gantry_target, total_time)

        t0 = time.time()
        while time.time() - t0 < total_time:
            self.publish_cmd_vel(cart_speed)
            rclpy.spin_once(self, timeout_sec=0.01)
            time.sleep(0.01)

            # 实时检查是否到达
            if self.odom_x >= spike_x - 0.02:
                self.get_logger().info('已到达道钉位置，停车。')
                break

        # 停车
        self.publish_cmd_vel(0.0)
        self.get_logger().info(
            f'协同运动完成。最终 odom=({self.odom_x:.3f}, {self.odom_y:.3f})')


def main(args=None):
    rclpy.init(args=args)
    node = CartGantryCoordDemo()
    try:
        node.run()
    finally:
        node.publish_cmd_vel(0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
