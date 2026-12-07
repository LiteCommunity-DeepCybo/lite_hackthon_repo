"""拉起 MCP 运动服务，可选把 MoveIt 的 move_group 一起拉起来（方案 A）。

    # 默认：同时拉起 move_group（规划接口 ③ 立即可用）
    ros2 launch lite_mcp_server motion_server.launch.py
    # 只起 MCP，规划交给外部 / 由 MCP 自己拉起（方案 B：-p planner_autostart:=true）
    ros2 launch lite_mcp_server motion_server.launch.py planner:=none
    # 带自定义 ports
    ros2 launch lite_mcp_server motion_server.launch.py mcp_port:=9000 mcp_host:=0.0.0.0

``planner:=moveit`` 会 Include ``lite_moveit2/move_group.launch.py``：
该文件只起 ``move_group``（参数由 MoveItConfigsBuilder 装配），**不含** robot_state_publisher
与 rviz —— 控制栈已经在发 TF 时不要用 ``demo_planning.launch.py``，否则会有两个 RSP 抢同一批 frame。

⚠️ 本节点只负责"agent 指令 → 30 Hz 目标流"，不负责 enable 运控：
   先按 lite_move_controller 的 README 起运控，再 `ros2 service call /lite_move_controller/enable`。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _planner_include(context) -> list:
    """``planner:=moveit`` 时把 lite_moveit2 的 move_group 一起拉起来。"""
    choice = LaunchConfiguration("planner").perform(context)
    if choice != "moveit":
        return []
    try:
        moveit_share = get_package_share_directory("lite_moveit2")
    except Exception:
        # 没装 lite_moveit2 时不要静默降级：直接报清楚，避免又出现"看起来可用"
        raise RuntimeError(
            "planner:=moveit 需要 lite_moveit2（含 launch/move_group.launch.py）；"
            "请先构建/安装该包，或改用 planner:=none 并自行拉起 move_group"
        )
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(moveit_share, "launch", "move_group.launch.py")
            )
        )
    ]


def generate_launch_description() -> LaunchDescription:
    pkg = get_package_share_directory("lite_mcp_server")
    params_file = LaunchConfiguration("params_file")
    mcp_host = LaunchConfiguration("mcp_host")
    mcp_port = LaunchConfiguration("mcp_port")
    pose_frame = LaunchConfiguration("pose_frame")
    planner = LaunchConfiguration("planner")
    enable_moveit_planner = LaunchConfiguration("enable_moveit_planner")
    planner_autostart = LaunchConfiguration("planner_autostart")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file", default_value=os.path.join(pkg, "config", "motion_server.yaml")
            ),
            DeclareLaunchArgument("mcp_host", default_value="127.0.0.1"),
            DeclareLaunchArgument("mcp_port", default_value="8765"),
            DeclareLaunchArgument("pose_frame", default_value="world_root"),
            DeclareLaunchArgument(
                "planner",
                default_value="moveit",
                description="moveit = 同时拉起 lite_moveit2 的 move_group；none = 不由本 launch 拉起",
            ),
            DeclareLaunchArgument(
                "enable_moveit_planner",
                default_value="true",
                description="节点是否创建 MoveIt 规划客户端（false = ③ 接口整体不存在）",
            ),
            DeclareLaunchArgument(
                "planner_autostart",
                default_value="false",
                description="true = 由节点自己 spawn move_group（方案 B；与 planner:=moveit 二选一）",
            ),
            OpaqueFunction(function=_planner_include),
            Node(
                package="lite_mcp_server",
                executable="motion_server",
                name="motion_server",
                output="screen",
                parameters=[
                    params_file,
                    {
                        "mcp_host": mcp_host,
                        "mcp_port": mcp_port,
                        "pose_frame": pose_frame,
                        "enable_moveit_planner": enable_moveit_planner,
                        # 与 planner:=moveit 二选一：两处都开会出现两份 move_group
                        "planner_autostart": planner_autostart,
                    },
                ],
            ),
        ]
    )
