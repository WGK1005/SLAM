#!/usr/bin/env python3
"""Stream /Odometry (50Hz) and local /cloud_registered (10Hz) from a static PCD
along the Mid-70 stairwell trajectory so stair_elevation_node can run live + RViz2."""

import math
import sys
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


def load_binary_pcd(path: str) -> np.ndarray:
    with open(path, 'rb') as f:
        while not f.readline().startswith(b'DATA'):
            pass
        pts = np.frombuffer(f.read(), dtype=np.float32).reshape(-1, 4)[:, :3]
    mask = np.isfinite(pts).all(axis=1)
    pts = pts[mask].copy()
    # Shuffle once so any frame subsampling is spatially uniform (no grid holes).
    rng = np.random.default_rng(42)
    rng.shuffle(pts)
    return pts


def estimate_floor_z(pts: np.ndarray, rx: float, ry: float, z_prev: float) -> float:
    m = (np.abs(pts[:, 0] - rx) < 0.15) & (np.abs(pts[:, 1] - ry) < 0.25) & (pts[:, 2] < z_prev + 0.50)
    zs = pts[m, 2]
    if len(zs) == 0:
        return z_prev
    return float(np.percentile(zs, 15))


class PcdStairPlayer(Node):
    def __init__(self, pcd_path: str):
        super().__init__('pcd_stair_player')
        self.pts = load_binary_pcd(pcd_path)
        self.get_logger().info(f'Loaded {len(self.pts)} shuffled points from {pcd_path}')

        # Keep trajectory inside scanned stairwell (x in [1.80, 5.50]) so 1.6m submap stays covered.
        xs_fwd = np.linspace(1.80, 5.50, 371)  # 7.4s at 0.5 m/s
        xs_bwd = np.linspace(5.50, 1.80, 371)
        xs = np.concatenate([xs_fwd, xs_bwd])
        self.traj = []
        z_floor = -0.26
        ry = -0.82
        for i, rx in enumerate(xs):
            z_floor = estimate_floor_z(self.pts, float(rx), ry, z_floor)
            pitch = -26.0 * math.pi / 180.0 if rx >= 3.05 else 0.0
            yaw = 0.0 if i < len(xs_fwd) else math.pi
            self.traj.append((float(rx), ry, z_floor + 0.42, pitch, yaw))
        self.idx = 0
        self.frame_cnt = 0

        self.odom_pub = self.create_publisher(Odometry, '/Odometry', 20)
        self.cloud_pub = self.create_publisher(PointCloud2, '/cloud_registered', 10)
        self.tf_br = TransformBroadcaster(self)

        self.odom_timer = self.create_timer(0.02, self.on_odom)   # 50 Hz
        self.cloud_timer = self.create_timer(0.10, self.on_cloud)  # 10 Hz

    def on_odom(self):
        rx, ry, bz, pitch, yaw = self.traj[self.idx]
        self.idx = (self.idx + 1) % len(self.traj)
        now = self.get_clock().now().to_msg()

        cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
        cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
        qx = -sp * sy
        qy = sp * cy
        qz = cp * sy
        qw = cp * cy

        msg = Odometry()
        msg.header.stamp = now
        msg.header.frame_id = 'camera_init'
        msg.child_frame_id = 'body'
        msg.pose.pose.position.x = rx
        msg.pose.pose.position.y = ry
        msg.pose.pose.position.z = bz
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        self.odom_pub.publish(msg)

        tf = TransformStamped()
        tf.header = msg.header
        tf.child_frame_id = 'body'
        tf.transform.translation.x = rx
        tf.transform.translation.y = ry
        tf.transform.translation.z = bz
        tf.transform.rotation = msg.pose.pose.orientation
        self.tf_br.sendTransform(tf)

    def on_cloud(self):
        rx, ry, bz, _, _ = self.traj[self.idx]
        dx = self.pts[:, 0] - rx
        dy = self.pts[:, 1] - ry
        dz = self.pts[:, 2] - bz
        r_xy = np.hypot(dx, dy)
        max_z = np.minimum(1.00, 0.50 + 0.42 * np.maximum(r_xy - 0.80, 0.0))
        m = (r_xy <= 3.0) & (dz >= -1.40) & (dz <= max_z)
        local_pts = self.pts[m]
        n = len(local_pts)
        if n == 0:
            return

        # Rotate contiguous window across pre-shuffled points so every 2cm cell fills rapidly.
        max_pts = 25000
        if n > max_pts:
            start = (self.frame_cnt * max_pts) % n
            if start + max_pts <= n:
                local_pts = local_pts[start:start + max_pts]
            else:
                rem = (start + max_pts) - n
                local_pts = np.concatenate([local_pts[start:], local_pts[:rem]], axis=0)
        self.frame_cnt += 1

        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_init'
        msg.height = 1
        msg.width = len(local_pts)
        msg.is_bigendian = False
        msg.is_dense = True
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.point_step = 12
        msg.row_step = 12 * len(local_pts)
        msg.data = local_pts.astype(np.float32).tobytes()
        self.cloud_pub.publish(msg)


def main():
    rclpy.init()
    pcd_path = sys.argv[1] if len(sys.argv) > 1 else '/home/wgk/maps/outdoor_1122_1949/all_clean_15mm.pcd'
    node = PcdStairPlayer(pcd_path)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
