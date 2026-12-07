"""Lite 模型静态查看器（不需要机器人、不需要 CAN）。

启动：
  robot_state_publisher   —— 用 xacro 生成 URDF 并发布 /robot_description + TF
  joint_state_publisher_gui —— 提供滑块，手动拖动每个关节
  rviz2                   —— 显示模型

用途：核对模型、mesh、关节命名与行程是否符合预期。
本 launch **不连接任何硬件**，用 mock_components/GenericSystem，
不会向 CAN 发任何帧，可在任何机器上安全运行。

用法：
  ros2 launch lite_description view_lite.launch.py
  ros2 launch lite_description view_lite.launch.py mode:=arms   # 不含夹爪
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    description_pkg = FindPackageShare('lite_description')
    xacro_file = PathJoinSubstitution(
        [description_pkg, 'urdf', 'lite.urdf.xacro'])

    mode = LaunchConfiguration('mode')

    # 用假硬件 + 不发射 ros2_control 会对不上；这里保留 emit_ros2_control
    # 但走 mock 插件，作为纯可视化用途。
    robot_description = {
        'robot_description': ParameterValue(
            Command([
                FindExecutable(name='xacro'), ' ', xacro_file,
                ' emit_ros2_control:=true',
                ' use_fake_hardware:=true',
                ' mode:=', mode,
            ]),
            value_type=str,
        ),
    }

    return LaunchDescription([
        DeclareLaunchArgument(
            'mode', default_value='arms_grippers',
            description='关节集合：arms_grippers（默认）或 arms'),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=PathJoinSubstitution([
                description_pkg, 'config', 'view_lite.rviz',
            ]),
            description='RViz 配置文件路径。'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[robot_description],
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            output='screen',
            arguments=['-d', LaunchConfiguration('rviz_config')],
        ),
    ])
