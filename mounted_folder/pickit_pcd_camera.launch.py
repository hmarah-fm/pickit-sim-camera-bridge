#!/usr/bin/env python3
"""
# Copyright 2026, Pick-It NV.
# All rights reserved.

ROS 2 launch file for publishing PCD file as a virtual camera.

This launch file creates a simulated camera by publishing point cloud data from a PCD file,
along with camera registration and camera info messages for integration with Pickit.

Published Topics:
  1. /pickit/camera_registrations (pickit_camera_msgs/CameraMetaInfo)
     - Camera registration, republished continuously at 0.2 Hz
     - Identifies this as a virtual camera (camera_source: 1)

  2. /simulated_camera/depth_registered/points_3d_rectified (sensor_msgs/PointCloud2)
     - Point cloud data from PCD file at 2 Hz (hard-coded)
     - Preserves organized structure (width x height) if available
     - Supports RGB color data

  3. /simulated_camera/depth_registered/camera_info (sensor_msgs/CameraInfo)
     - Camera calibration info at 2 Hz
     - Auto-computed from PCD dimensions

Parameters:
  pcd_file (required): Absolute path to the PCD file to publish

Usage:
  ros2 launch pickit_pcd_camera.launch.py pcd_file:=/path/to/file.pcd

Author: Pickit Team
Date: 2026
Version: 1.2 — camera registration published periodically at 0.2 Hz instead of
               once. A one-shot message does not survive the zenoh bridge.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def extract_pcd_dimensions(pcd_file_path):
    """
    Extract WIDTH and HEIGHT from PCD file header.

    Args:
        pcd_file_path: Path to PCD file

    Returns:
        Tuple of (width, height). Defaults to (640, 480) if not found.
    """
    width, height = 640, 480
    try:
        with open(pcd_file_path, "rb") as f:
            for _ in range(20):
                line = f.readline().decode("ascii", errors="ignore").strip()
                if line.startswith("WIDTH"):
                    width = int(line.split()[1])
                elif line.startswith("HEIGHT"):
                    height = int(line.split()[1])
                elif line.startswith("DATA"):
                    break
    except Exception as e:
        print(f"Warning: Could not read PCD dimensions, using defaults: {e}")
    return width, height


def launch_setup(context, *args, **kwargs):
    """
    Setup function to access launch configuration values and start publishers.

    Creates three processes:
      1. PCD to PointCloud2 publisher at fixed 2 Hz (immediate)
      2. Camera info publisher at 2 Hz (immediate)
      3. Camera registration publisher — delayed 3 s so the bridge is
         already subscribed before the one-shot message is sent
    """
    pcd_file_path = LaunchConfiguration("pcd_file").perform(context)
    width, height = extract_pcd_dimensions(pcd_file_path)
    cx = width  / 2.0
    cy = height / 2.0

    # Topic 2: PCD to PointCloud2 publisher at fixed 2 Hz
    pcd_publisher = ExecuteProcess(
        cmd=[
            "python3", "/mounted_folder/pcd_publisher.py",
            "--ros-args",
            "-p", f"pcd_file:={pcd_file_path}",
            "-p", "frame_id:=simulated_camera/simulated_camera_rgb_optical_frame",
            "-p", "topic_name:=/simulated_camera/depth_registered/points_3d_rectified",
            "-p", "frequency:=2.0",
        ],
        output="screen",
    )

    # Topic 3: Camera info publisher at 2 Hz
    camera_info_pub = ExecuteProcess(
        cmd=[
            "ros2", "topic", "pub",
            "-r", "2.0",
            "/simulated_camera/depth_registered/camera_info",
            "sensor_msgs/msg/CameraInfo",
            f'{{header: {{frame_id: "simulated_camera/simulated_camera_rgb_optical_frame"}}, '
            f'height: {height}, width: {width}, distortion_model: "plumb_bob", '
            f'd: [0.0], '
            f'k: [500.0, 0.0, {cx}, 0.0, 500.0, {cy}, 0.0, 0.0, 1.0], '
            f'r: [0.0, 0.0, 1.0, 0.0, 1.0, 0.0, -1.0, 0.0, 0.0], '
            f'p: [500.0, 0.0, {cx}, 0.0, 0.0, 500.0, {cy}, 0.0, 0.0, 0.0, 1.0, 0.0], '
            f'binning_x: 0, binning_y: 0, '
            f'roi: {{x_offset: 0, y_offset: 0, height: {height}, width: {width}, do_rectify: false}}}}'
        ],
    )

    # Topic 1: Camera registration, published continuously at 0.2 Hz.
    #
    # Do NOT use `--once` here. A one-shot message is published and the node exits
    # before the zenoh bridge has discovered the topic, so Pickit never sees the
    # registration. `--qos-durability transient_local` does not survive the bridge
    # either. Publishing periodically is the only approach that works across it.
    camera_registration_pub = ExecuteProcess(
        cmd=[
            "ros2", "topic", "pub",
            "-r", "0.2",
            "/pickit/camera_registrations",
            "pickit_camera_msgs/msg/CameraMetaInfo",
            '{serial: "1-simulated_camera", camera_namespace: "/simulated_camera", ' +
            'camera_type: 1, camera_source: 1, ' +
            'rgb_optical_frame: "simulated_camera/simulated_camera_rgb_optical_frame", ' +
            'root_frame: "simulated_camera/simulated_camera_link", ' +
            'heartbeat_timeout_seconds: -1.0}'
        ],
        output="screen",
    )

    return [pcd_publisher, camera_info_pub, camera_registration_pub]


def generate_launch_description():
    """
    Generate the launch description for the virtual camera.
    """
    pcd_file_arg = DeclareLaunchArgument(
        "pcd_file",
        description=(
            "Absolute path to the PCD file to publish "
            "(supports ASCII, binary, and binary_compressed formats)"
        ),
    )

    return LaunchDescription([
        pcd_file_arg,
        OpaqueFunction(function=launch_setup),
    ])
