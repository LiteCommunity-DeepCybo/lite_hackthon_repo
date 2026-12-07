"""拉起头部 RealSense D435i（可选）+ lite_depth_server。

    ros2 launch lite_realsense realsense_head.launch.py
    ros2 launch lite_realsense realsense_head.launch.py start_realsense:=false   # 驱动已在别处

为什么不默认开 pointcloud：D435i 的 /camera/depth/color/points 是持续推流（约 5 MB/帧），
与"触发即取"的用法冲突。这里只开对齐深度，点云由 depth_server 在服务请求里反投影。

话题前缀的坑：realsense-ros 4.5x 的话题是 ``/<camera_namespace>/<camera_name>/...``，
两个参数默认都是 ``camera``，所以默认话题是 ``/camera/camera/aligned_depth_to_color/...``。
旧的 4.4/4.3 是 ``/camera/...`` 布局。因此本 launch 把 ns/name 与两个话题都显式声明，
换驱动版本时改这里即可（节点自己的默认值保持 ``/camera/...``）。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _maybe_realsense(context, *args, **kwargs):
    """驱动可能不在（例如已经单独起过），按参数与包是否存在决定要不要 include。"""
    if str(LaunchConfiguration("start_realsense").perform(context)).lower() not in ("1", "true", "yes"):
        return []
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

    try:
        share = get_package_share_directory("realsense2_camera")
    except PackageNotFoundError:
        raise RuntimeError(
            "找不到 realsense2_camera：sudo apt install ros-jazzy-realsense2-camera，"
            "或把 start_realsense:=false 并单独启动驱动"
        )
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(f"{share}/launch/rs_launch.py"),
            launch_arguments={
                "align_depth.enable": LaunchConfiguration("align_depth"),
                "pointcloud.enable": "false",  # 点云按需触发，不持续推流
                "depth_module.depth_profile": LaunchConfiguration("depth_profile"),
                "rgb_camera.color_profile": LaunchConfiguration("color_profile"),
                "enable_sync": "true",
                "initial_reset": "true",
                "camera_namespace": LaunchConfiguration("camera_namespace"),
                "camera_name": LaunchConfiguration("camera_name"),
            }.items(),
        )
    ]


def generate_launch_description() -> LaunchDescription:
    depth_topic = LaunchConfiguration("depth_topic")
    info_topic = LaunchConfiguration("depth_info_topic")
    return LaunchDescription(
        [
            DeclareLaunchArgument("start_realsense", default_value="true"),
            DeclareLaunchArgument("align_depth", default_value="true"),
            DeclareLaunchArgument("depth_profile", default_value="640x480x30"),
            DeclareLaunchArgument("color_profile", default_value="1280x720x30"),
            DeclareLaunchArgument("camera_namespace", default_value="camera"),
            DeclareLaunchArgument("camera_name", default_value="camera"),
            # 与上面两个参数保持一致：4.5x 的实际布局是 /<ns>/<name>/...
            DeclareLaunchArgument(
                "depth_topic", default_value="/camera/camera/aligned_depth_to_color/image_raw"
            ),
            DeclareLaunchArgument(
                "depth_info_topic", default_value="/camera/camera/aligned_depth_to_color/camera_info"
            ),
            DeclareLaunchArgument("points_topic", default_value=""),
            DeclareLaunchArgument("save_dir", default_value="~/.cache/lite_vision/depth"),
            DeclareLaunchArgument("timeout_s", default_value="2.0"),
            OpaqueFunction(function=_maybe_realsense),
            Node(
                package="lite_realsense",
                executable="depth_server",
                name="lite_depth_server",
                output="screen",
                parameters=[
                    {
                        "depth_topic": depth_topic,
                        "depth_info_topic": info_topic,
                        "points_topic": LaunchConfiguration("points_topic"),
                        "save_dir": LaunchConfiguration("save_dir"),
                        "timeout_s": LaunchConfiguration("timeout_s"),
                    }
                ],
            ),
        ]
    )
