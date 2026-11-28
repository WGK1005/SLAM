#!/usr/bin/env python3
"""Publish the exported 2 cm stairwell elevation map on /stair_elevation/grid_map
(grid_map_msgs/msg/GridMap) in frame_id "map" at 5~10 Hz with strict NaN void
semantics and pose-clock-synchronized timestamps.
"""

import argparse
import os
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray, MultiArrayDimension
from grid_map_msgs.msg import GridMap


DEFAULT_NPZ = "/home/wgk/maps/outdoor_1122_1949/stair_elevation_2cm_map/stair_elevation_2cm.npz"


def make_grid_map_layer_array(mat_row_major: np.ndarray) -> Float32MultiArray:
    """Convert row-major (ny, nx) grid where row=Y, col=X into grid_map column-major Eigen buffer.

    In grid_map::GridMap, x runs backward from row 0 (max_x) to row ny_gm-1 (min_x) and
    y runs backward from col 0 (max_y) to col nx_gm-1 (min_y). Keeping the matrix aligned with
    GridMapRosConverter avoids axis flips when C++ planners query gm.atPosition("elevation", pos).
    """
    # mat_row_major has shape (ny, nx): index [iy, ix] -> (X_min + (ix+0.5)*res, Y_min + (iy+0.5)*res).
    # In grid_map, row index r corresponds to decreasing X (top = +X), col index c to decreasing Y (left = +Y).
    # Eigen MatrixXf is column-major (col c contiguous along rows r):
    # gm_mat[r, c] = mat_row_major[ny - 1 - c, nx - 1 - r]
    ny, nx = mat_row_major.shape
    gm_mat = np.asfortranarray(np.flip(mat_row_major.T, axis=(0, 1)), dtype=np.float32)

    msg = Float32MultiArray()
    dim0 = MultiArrayDimension()
    dim0.label = "column_index"
    dim0.size = ny          # number of Y columns in grid_map
    dim0.stride = nx * ny
    dim1 = MultiArrayDimension()
    dim1.label = "row_index"
    dim1.size = nx          # number of X rows in grid_map
    dim1.stride = nx
    msg.layout.dim = [dim0, dim1]
    msg.layout.data_offset = 0
    msg.data = gm_mat.ravel(order="F").tolist()
    return msg


class StairElevationGridMapPublisher(Node):
    def __init__(self, args):
        super().__init__("stair_elevation_gridmap_publisher")
        d = np.load(args.npz)
        self.elev = d["elevation"].astype(np.float32)
        self.var = d["variance"].astype(np.float32)
        self.vmask = d["valid_mask"].astype(np.float32)
        self.icount = d["inlier_count"].astype(np.float32)
        self.res = float(d["resolution"])
        self.origin_x = float(d["origin_x"])
        self.origin_y = float(d["origin_y"])
        self.ny, self.nx = self.elev.shape
        self.frame_id = args.frame_id
        self.standalone_clock = args.standalone_clock

        # Strict NaN check on voids
        self.elev[self.vmask < 0.5] = np.nan
        self.var[self.vmask < 0.5] = np.nan

        self.latest_odom_stamp = None
        odom_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.sub_odom1 = self.create_subscription(
            Odometry, args.odom_topic, self._on_odom, odom_qos
        )
        self.sub_odom2 = self.create_subscription(
            Odometry, "/Odometry", self._on_odom, 10
        )

        self.pub = self.create_publisher(GridMap, args.topic, 1)

        # Prebuild static data layer buffers
        self.layers = ["elevation", "variance", "valid_mask", "inlier_count"]
        self.layer_arrays = [
            make_grid_map_layer_array(self.elev),
            make_grid_map_layer_array(self.var),
            make_grid_map_layer_array(self.vmask),
            make_grid_map_layer_array(self.icount),
        ]

        hz = max(5.0, min(10.0, float(args.hz)))
        if abs(hz - args.hz) > 1e-3:
            self.get_logger().warn(f"Clamped publish rate to 5~10 Hz range: {hz:.1f} Hz")
        self.timer = self.create_timer(1.0 / hz, self._on_timer)
        self.get_logger().info(
            f"Publishing 2cm GridMap on {args.topic} ({self.nx}x{self.ny}, frame={self.frame_id}, "
            f"hz={hz:.1f}, standalone_clock={self.standalone_clock})"
        )

    def _on_odom(self, msg: Odometry):
        self.latest_odom_stamp = msg.header.stamp

    def _on_timer(self):
        if self.latest_odom_stamp is not None:
            stamp = self.latest_odom_stamp
        elif self.standalone_clock:
            stamp = self.get_clock().now().to_msg()
        else:
            return

        gm = GridMap()
        gm.header.stamp = stamp
        gm.header.frame_id = self.frame_id
        gm.info.resolution = self.res
        gm.info.length_x = self.nx * self.res
        gm.info.length_y = self.ny * self.res
        gm.info.pose.position.x = self.origin_x + 0.5 * gm.info.length_x
        gm.info.pose.position.y = self.origin_y + 0.5 * gm.info.length_y
        gm.info.pose.position.z = 0.0
        gm.info.pose.orientation.w = 1.0
        gm.layers = self.layers
        gm.basic_layers = ["elevation"]
        gm.data = self.layer_arrays
        gm.outer_start_index = 0
        gm.inner_start_index = 0
        self.pub.publish(gm)


def main():
    parser = argparse.ArgumentParser(description="Publish 2cm stairwell GridMap at 5~10 Hz.")
    parser.add_argument("--npz", default=DEFAULT_NPZ)
    parser.add_argument("--topic", default="/stair_elevation/grid_map")
    parser.add_argument("--odom-topic", default="/odom")
    parser.add_argument("--frame-id", default="map")
    parser.add_argument("--hz", type=float, default=8.0)
    parser.add_argument(
        "--standalone-clock",
        action="store_true",
        help="Fallback to node clock when no /odom or /Odometry is running (RViz preview only)",
    )
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = StairElevationGridMapPublisher(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
