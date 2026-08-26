#!/usr/bin/env python3
"""
# Copyright 2026, Pick-It NV.
# All rights reserved.

PCD File to PointCloud2 Publisher for ROS 2

Publishes point cloud data from a PCD file to a ROS 2 topic with proper RGB color handling
and organized structure preservation. Serves as a reference publisher for validating the
path to a Pickit processor before wiring up a real simulator.

Features:
  - Supports ASCII, binary, and binary_compressed PCD formats
  - Preserves organized point cloud structure (width x height)
  - Handles RGB color data with PCL-compatible packing (FLOAT32 XYZRGB)
  - Minimal CPU usage (PCD loaded once, timestamp updated per publish)
  - Output format accepted as-is by Pickit over the zenoh bridge

Published Topics:
  Configurable via 'topic_name' parameter
  Type: sensor_msgs/PointCloud2

Parameters:
  pcd_file (string): Path to PCD file (required)
  topic_name (string): Topic to publish on (default: 'pointcloud')
  frame_id (string): TF frame for point cloud (default: 'map')
  frequency (float): Publishing frequency in Hz (default: 2.0)

Usage:
  ros2 run <package> pcd_publisher.py --ros-args \
    -p pcd_file:=/path/to/file.pcd \
    -p topic_name:=/points \
    -p frame_id:=/camera_frame \
    -p frequency:=2.0

Requirements:
  - open3d
  - numpy
  - rclpy
  - sensor_msgs_py

Author: Pickit Team
Date: 2026
Version: 1.1  — fixed publish rate to hard 2 Hz via timer (not Zivid-rate passthrough)
"""

import os
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from sensor_msgs_py import point_cloud2
import numpy as np
import open3d as o3d
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy


QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
    durability=QoSDurabilityPolicy.VOLATILE,
)


class PCDPublisher(Node):
    """
    ROS 2 node for publishing PCD files as PointCloud2 messages.

    Loads a PCD file once at initialization and publishes it at a fixed 2 Hz
    with updated timestamps. Preserves organized structure and RGB color information.
    """

    def __init__(self):
        super().__init__("pcd_publisher_node")

        self.declare_parameter("pcd_file",    "sample.pcd")
        self.declare_parameter("topic_name",  "pointcloud")
        self.declare_parameter("frame_id",    "map")
        self.declare_parameter("frequency",   2.0)          # default fixed at 2 Hz

        self.pcd_file   = self.get_parameter("pcd_file").value
        self.topic_name = self.get_parameter("topic_name").value
        self.frame_id   = self.get_parameter("frame_id").value
        self.frequency  = self.get_parameter("frequency").value

        self.cloud_msg = self.load_pcd_to_msg(self.pcd_file, self.frame_id)

        if self.cloud_msg:
            self.publisher_ = self.create_publisher(PointCloud2, self.topic_name, QOS)
            # Fixed-rate timer — period is always 1/frequency regardless of incoming data
            self.timer = self.create_timer(1.0 / self.frequency, self.timer_callback)
            self.get_logger().info(
                f"Successfully loaded {self.pcd_file}.\n"
                f"Publishing on '{self.topic_name}' at {self.frequency} Hz\n"
                f"Frame ID: '{self.frame_id}'"
            )
        else:
            self.get_logger().error("Shutting down node: Invalid or missing PCD file.")
            raise SystemExit

    def read_pcd_dimensions(self, file_path):
        """
        Read WIDTH and HEIGHT from PCD file header.

        Reads the PCD header in binary mode to handle binary_compressed files.
        This preserves the organized structure (width x height) of the point cloud.

        Args:
            file_path: Path to PCD file

        Returns:
            Tuple of (width, height) or (None, None) if not found
        """
        width, height = None, None
        try:
            with open(file_path, "rb") as f:
                for _ in range(100):
                    line = f.readline().decode("ascii", errors="ignore").strip()
                    if line.startswith("WIDTH"):
                        width = int(line.split()[1])
                    elif line.startswith("HEIGHT"):
                        height = int(line.split()[1])
                    elif line.startswith("DATA"):
                        break
        except Exception as e:
            self.get_logger().warn(f"Could not read PCD dimensions: {e}")
        return width, height

    def load_pcd_to_msg(self, file_path, frame_id):
        """
        Load PCD file and convert to ROS 2 PointCloud2 message.

        Handles both RGB and non-RGB point clouds. RGB colors are packed using
        PCL convention (FLOAT32 with RGB byte order: 0x00RRGGBB).

        Args:
            file_path: Path to PCD file
            frame_id:  TF frame ID for the point cloud

        Returns:
            PointCloud2 message or None on error
        """
        if not os.path.exists(file_path):
            self.get_logger().error(f"PCD file not found at path: {file_path}")
            return None

        try:
            orig_width, orig_height = self.read_pcd_dimensions(file_path)

            pcd = o3d.io.read_point_cloud(file_path)
            if pcd.is_empty():
                self.get_logger().error("PCD file is empty.")
                return None

            points = np.asarray(pcd.points, dtype=np.float32)

            header = Header()
            header.frame_id = frame_id

            if pcd.has_colors():
                colors   = np.asarray(pcd.colors, dtype=np.float32)
                rgb_uint8 = (colors * 255).astype(np.uint8)
                rgb_packed = (
                    rgb_uint8[:, 0].astype(np.uint32) << 16 |
                    rgb_uint8[:, 1].astype(np.uint32) << 8  |
                    rgb_uint8[:, 2].astype(np.uint32)
                )
                rgb_as_float = rgb_packed.view(np.float32)

                cloud_data = np.zeros(len(points), dtype=[
                    ("x",   np.float32),
                    ("y",   np.float32),
                    ("z",   np.float32),
                    ("rgb", np.float32),
                ])
                cloud_data["x"]   = points[:, 0]
                cloud_data["y"]   = points[:, 1]
                cloud_data["z"]   = points[:, 2]
                cloud_data["rgb"] = rgb_as_float

                cloud_msg = PointCloud2()
                cloud_msg.header = header
                cloud_msg.fields = [
                    PointField(name="x",   offset=0,  datatype=PointField.FLOAT32, count=1),
                    PointField(name="y",   offset=4,  datatype=PointField.FLOAT32, count=1),
                    PointField(name="z",   offset=8,  datatype=PointField.FLOAT32, count=1),
                    PointField(name="rgb", offset=12, datatype=PointField.FLOAT32, count=1),
                ]
                cloud_msg.is_bigendian = False
                cloud_msg.point_step   = 16
                cloud_msg.height       = orig_height if orig_height else 1
                cloud_msg.width        = orig_width  if orig_width  else len(points)
                cloud_msg.row_step     = cloud_msg.point_step * cloud_msg.width
                cloud_msg.is_dense     = False
                cloud_msg.data         = cloud_data.tobytes()

                self.get_logger().info(
                    f"Loaded organized PCD with RGB: {cloud_msg.width}x{cloud_msg.height} points"
                )

            else:
                cloud_msg = point_cloud2.create_cloud_xyz32(header, points)
                if orig_width and orig_height:
                    cloud_msg.width    = orig_width
                    cloud_msg.height   = orig_height
                    cloud_msg.row_step = cloud_msg.point_step * cloud_msg.width
                    self.get_logger().info(
                        f"Loaded organized PCD: {orig_width}x{orig_height} points"
                    )
                else:
                    self.get_logger().info(f"Loaded PCD without color: {len(points)} points")

            return cloud_msg

        except Exception as e:
            self.get_logger().error(f"Failed to parse PCD file: {e}")
            return None

    def timer_callback(self):
        """
        Publish point cloud at fixed rate with updated timestamp.

        Only the timestamp is updated each cycle — cloud data is unchanged
        from initialization, keeping CPU usage negligible at any publish rate.
        """
        if self.cloud_msg:
            self.cloud_msg.header.stamp = self.get_clock().now().to_msg()
            self.publisher_.publish(self.cloud_msg)


def main(args=None):
    rclpy.init(args=args)
    try:
        node = PCDPublisher()
        rclpy.spin(node)
    except SystemExit:
        pass
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
