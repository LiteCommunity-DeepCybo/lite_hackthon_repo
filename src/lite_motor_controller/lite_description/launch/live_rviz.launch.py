"""Lite 模型实时可视化（跟随真实机器人的关节状态）。

启动：
  robot_state_publisher  lite_description_state_publisher
                         —— 用 xacro 生成 URDF（**不含 ros2_control**，
                            因为硬件由驱动的 launch 负责）
  rviz2                  —— 显示模型

它订阅真实机器人的 /joint_states 并驱动模型动起来。
硬件/CAN 不归本 launch 管 —— 必须先由 bringup 或驱动 launch 启动节点。

用法：
  # 终端 1：启动硬件（本项目 CSP 驱动）
  ros2 launch lite_bringup lite_bringup.launch.py
  # 终端 2：实时可视化
  ros2 launch lite_description live_rviz.launch.py

  # 若你的驱动发布的 joint_states 话题名不同，显式指定：
  ros2 launch lite_description live_rviz.launch.py \
      joint_state_topic:=/joint_states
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
    model = LaunchConfiguration('model')
    joint_state_topic = LaunchConfiguration('joint_state_topic')
    robot_description_topic = LaunchConfiguration('robot_description_topic')
    mode = LaunchConfiguration('mode')

    # emit_ros2_control:=false —— 本 launch 只做可视化，
    # ros2_control 由驱动的 launch 单独加载，避免重复声明硬件组件。
    robot_description = {
        'robot_description': ParameterValue(
            Command([
                FindExecutable(name='xacro'), ' ', model,
                ' emit_ros2_control:=false',
                ' mode:=', mode,
            ]),
            value_type=str,
        ),
    }

    return LaunchDescription([
        DeclareLaunchArgument(
            'model',
            default_value=PathJoinSubstitution([
                description_pkg, 'urdf', 'lite.urdf.xacro',
            ]),
            description='要可视化的 Lite xacro 模型。'),
        DeclareLaunchArgument(
            'mode', default_value='arms_grippers',
            description='关节集合：arms_grippers（默认）或 arms'),
        DeclareLaunchArgument(
            # 本项目驱动的 joint_state_broadcaster 默认发 /joint_states；
            # 上游 lite 栈用的是 /lite/joint_states。这里默认跟随本项目。
            'joint_state_topic', default_value='/joint_states',
            description='真实机器人发布的关节状态话题。'),
        DeclareLaunchArgument(
            'robot_description_topic',
            default_value='/lite_description/robot_description',
            description='本 RViz 实例使用的描述话题（避免与驱动冲突）。'),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=PathJoinSubstitution([
                description_pkg, 'config', 'live_lite_urdf.rviz',
            ]),
            description='RViz 配置文件路径。'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='lite_description_state_publisher',
            output='screen',
            parameters=[robot_description],
            remappings=[
                ('joint_states', joint_state_topic),
                ('robot_description', robot_description_topic),
            ],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='lite_description_rviz2',
            output='screen',
            arguments=['-d', LaunchConfiguration('rviz_config')],
        ),
    ])
