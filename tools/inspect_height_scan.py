#!/usr/bin/env python3
"""Live terminal inspector for /locomotion/height_scan (17x11 = 187 points).
Displays the exact 17x11 numeric matrix sent to locomotion + centerline step jumps (dz)."""

import sys
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from stair_elevation_msgs.msg import HeightScan17x11


class HeightScanInspector(Node):
    def __init__(self, once: bool):
        super().__init__('height_scan_inspector')
        self.once = once
        self.done = False
        self.count = 0
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.create_subscription(HeightScan17x11, '/locomotion/height_scan', self.on_msg, qos)

    def on_msg(self, msg: HeightScan17x11):
        if self.done:
            return
        self.count += 1
        if not self.once and (self.count % 25 != 1):  # ~2Hz print when streaming 50Hz
            return

        nx, ny = msg.nx, msg.ny
        h = np.array(msg.heights, dtype=np.float32).reshape(nx, ny)
        sign_dir = -1.0 if msg.sign_convention == 'base_minus_map' else 1.0

        print("=" * 108)
        print(
            f"/locomotion/height_scan | shape={nx}x{ny} (187 pts) | "
            f"sign={msg.sign_convention} | valid_ratio={msg.valid_ratio*100:.1f}% | "
            f"base_z={msg.base_z:.3f}m | latency={msg.map_latency_ms:.2f}ms"
        )
        print("-" * 108)

        y_coords = [msg.y_min + iy * msg.resolution_y for iy in range(ny)]
        header = "  x\\y   |" + "".join(f"{y:7.2f}" for y in y_coords) + "  |  dz_center(m)"
        print(header)
        print("-" * len(header))

        mid_y = ny // 2
        prev_h = h[0, mid_y]
        for ix in range(nx):
            lx = msg.x_min + ix * msg.resolution_x
            row_vals = "".join(f"{h[ix, iy]:7.3f}" for iy in range(ny))
            dz = 0.0 if ix == 0 else sign_dir * (h[ix, mid_y] - prev_h)
            prev_h = h[ix, mid_y]
            flag = "  <-- STEP" if abs(dz) >= 0.06 else ""
            print(f" {lx:+5.2f}  |{row_vals}  |  {dz:+6.3f}{flag}")

        if self.once:
            self.done = True


def main():
    once = '--once' in sys.argv
    rclpy.init()
    node = HeightScanInspector(once=once)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
