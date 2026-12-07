"""拉起一次性单帧视觉服务。

    ros2 launch lite_frame_service frame_server.launch.py
    ros2 launch lite_frame_service frame_server.launch.py params_file:=/path/to/frame_service.yaml

本服务只订阅图像话题，**不需要**停掉 usb_cam / RealSense——采集与取帧可以同时跑。
话题不通时先确认采集侧已启动：

    ros2 topic list | grep image_raw/compressed
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg = get_package_share_directory("lite_frame_service")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file", default_value=os.path.join(pkg, "config", "frame_service.yaml")
            ),
            Node(
                package="lite_frame_service",
                executable="frame_server",
                name="lite_frame_server",
                output="screen",
                parameters=[LaunchConfiguration("params_file")],
            ),
        ]
    )
