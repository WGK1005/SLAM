#!/usr/bin/env python3
"""
无真机联调神器：轻量化 Unitree Go2 虚拟全向运动学仿真节点（ROS 2）

功能：
  - 订阅 /cmd_vel (geometry_msgs/Twist)
  - 按真实 Go2 加减速惯性积分位姿，50Hz 发布 /Odometry (nav_msgs/Odometry)
  - 同步广播 TF: map -> base_link，方便在 RViz2 里直接点击 "2D Goal Pose" 闭环联调 my_nav_node

用法：
  python3 /home/wgk/my_nav_ws/tools/mock_go2_odom.py --ros-args -p start_x:=7.0 -p start_y:=3.0
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


class MockGo2OdomNode(Node):
    def __init__(self) -> None:
        super().__init__('mock_go2_odom')
        self.declare_parameter('start_x', 7.0)       # RC2027 启动区 1 中心
        self.declare_parameter('start_y', 3.0)
        self.declare_parameter('start_yaw', 0.0)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('odom_topic', '/Odometry')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('max_ax', 1.8)
        self.declare_parameter('max_ay', 1.5)
        self.declare_parameter('max_az', 3.5)
        self.declare_parameter('cmd_timeout_s', 0.5)

        self.x = float(self.get_parameter('start_x').value)
        self.y = float(self.get_parameter('start_y').value)
        self.yaw = float(self.get_parameter('start_yaw').value)
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0

        self.cmd_vx = 0.0
        self.cmd_vy = 0.0
        self.cmd_wz = 0.0
        self.last_cmd_time = self.get_clock().now()

        self.map_frame = str(self.get_parameter('map_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.max_ax = float(self.get_parameter('max_ax').value)
        self.max_ay = float(self.get_parameter('max_ay').value)
        self.max_az = float(self.get_parameter('max_az').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout_s').value)

        self.pub_odom = self.create_publisher(
            Odometry, str(self.get_parameter('odom_topic').value), 20
        )
        self.tf_broadcaster = TransformBroadcaster(self)
        self.sub_cmd = self.create_subscription(
            Twist, str(self.get_parameter('cmd_vel_topic').value), self.on_cmd, 10
        )

        self.dt = 0.02  # 50 Hz
        self.timer = self.create_timer(self.dt, self.on_timer)
        self.get_logger().info(
            f'mock_go2_odom started at ({self.x:.2f}, {self.y:.2f}, yaw={self.yaw:.2f})'
        )

    def on_cmd(self, msg: Twist) -> None:
        self.cmd_vx = float(msg.linear.x)
        self.cmd_vy = float(msg.linear.y)
        self.cmd_wz = float(msg.angular.z)
        self.last_cmd_time = self.get_clock().now()

    def on_timer(self) -> None:
        now = self.get_clock().now()
        dt_cmd = (now - self.last_cmd_time).nanoseconds * 1e-9
        tgt_vx = self.cmd_vx if dt_cmd <= self.cmd_timeout else 0.0
        tgt_vy = self.cmd_vy if dt_cmd <= self.cmd_timeout else 0.0
        tgt_wz = self.cmd_wz if dt_cmd <= self.cmd_timeout else 0.0

        self.vx += clamp(tgt_vx - self.vx, -self.max_ax * self.dt, self.max_ax * self.dt)
        self.vy += clamp(tgt_vy - self.vy, -self.max_ay * self.dt, self.max_ay * self.dt)
        self.wz += clamp(tgt_wz - self.wz, -self.max_az * self.dt, self.max_az * self.dt)

        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        self.x += (self.vx * cy - self.vy * sy) * self.dt
        self.y += (self.vx * sy + self.vy * cy) * self.dt
        self.yaw = math.atan2(math.sin(self.yaw + self.wz * self.dt),
                              math.cos(self.yaw + self.wz * self.dt))

        qz = math.sin(0.5 * self.yaw)
        qw = math.cos(0.5 * self.yaw)
        stamp = now.to_msg()

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.map_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = self.vx
        odom.twist.twist.linear.y = self.vy
        odom.twist.twist.angular.z = self.wz
        self.pub_odom.publish(odom)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = self.map_frame
        tf.child_frame_id = self.base_frame
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf)


def main() -> None:
    rclpy.init()
    node = MockGo2OdomNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
