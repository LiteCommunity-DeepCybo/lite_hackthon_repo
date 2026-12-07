"""把 MoveIt 规划栈放进一个命名空间里拉起来（隔离 ``/robot_description`` 等全局话题）。

为什么需要：``demo_planning.launch.py`` / ``demo.launch.py`` 会额外 include
``rsp.launch.py``，于是出现**第二个** ``robot_state_publisher``，``/robot_description``
的发布者数变成 2（S100 实测 1 → 2），运控的重复发布者守卫会因此进 FAULT。

放进命名空间后：

* 相关节点的 ``/robot_description`` 变成 ``/<ns>/robot_description``，与根隔离；
* ``move_action`` 变成 ``/<ns>/move_action`` —— ``motion_server`` 的 ``planner_namespace``
  会自动把 action 名切到同一个值。

用法（一般由 ``motion_server -p planner_namespace:=planner`` 间接拉起）：

    ros2 launch lite_mcp_server planner_isolated.launch.py \\
        planner_namespace:=planner \\
        planner_package:=lite_moveit2 \\
        planner_launch:=demo_planning.launch.py \\
        planner_args:="use_rviz:=false"
"""
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch_ros.actions import PushRosNamespace  # 注意：在 launch_ros 里，不在 launch.actions
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def _include(context) -> list:
    namespace = LaunchConfiguration("planner_namespace").perform(context).strip("/")
    package = LaunchConfiguration("planner_package").perform(context)
    launch_file = LaunchConfiguration("planner_launch").perform(context)
    raw_args = LaunchConfiguration("planner_args").perform(context)
    args = [a for a in str(raw_args).split() if a]

    if not namespace:
        raise RuntimeError("planner_isolated.launch.py 需要非空的 planner_namespace")
    share = get_package_share_directory(package)
    path = os.path.join(share, "launch", launch_file)
    if not os.path.isfile(path):
        raise RuntimeError(
            f"找不到 {package}/launch/{launch_file}（解析为 {path}）；"
            "请确认 planner_package / planner_launch 配置正确"
        )
    # launch_arguments 必须是 (name, value) 的**可迭代对象**：直接传 dict 会被当成
    # 逐个 key 解包（ValueError: too many values to unpack）；用 .items()。
    pairs = {}
    for item in args:
        if ":=" not in item:
            raise RuntimeError(
                f"planner_args 里的 {item!r} 不是 name:=value 形式；"
                "例如 planner_args:=\"use_rviz:=false\""
            )
        name, value = item.split(":=", 1)
        pairs[name] = value
    include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments=pairs.items(),
    )
    return [GroupAction([PushRosNamespace(namespace), include])]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("planner_namespace", default_value="planner"),
            DeclareLaunchArgument("planner_package", default_value="lite_moveit2"),
            DeclareLaunchArgument("planner_launch", default_value="move_group.launch.py"),
            DeclareLaunchArgument("planner_args", default_value=""),
            OpaqueFunction(function=_include),
        ]
    )
