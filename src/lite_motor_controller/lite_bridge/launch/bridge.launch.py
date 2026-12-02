"""lite_bridge 启动 —— 状态机层（多源仲裁 + 协议选择）

启动内容：
  lite_bridge   状态机节点（仲裁 + 语义转换 + 协议选择 + 整机模式聚合）

⚠️ 本节点**不启动驱动**。驱动由 lite_bringup 启动，两者可独立重启：
   驱动重启不会丢失仲裁状态机对"当前听谁的"的记忆。

用法：
  ros2 launch lite_bridge bridge.launch.py
  ros2 launch lite_bridge bridge.launch.py \\
      config_file:=$PWD/src/lite_bridge/config/bridge.yaml
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution(
        [FindPackageShare('lite_bridge'), 'config', 'bridge.yaml'])

    config_file = LaunchConfiguration('config_file')
    log_level = LaunchConfiguration('log_level')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file', default_value=default_config,
            description='状态机配置文件（关节列表与数据源定义）'),
        DeclareLaunchArgument(
            'log_level', default_value='info',
            description='日志级别（debug 可看到被丢弃命令的逐条原因）'),

        Node(
            package='lite_bridge',
            executable='bridge_node',
            name='lite_bridge',
            output='screen',
            parameters=[config_file],
            arguments=['--ros-args', '--log-level', log_level],
        ),
    ])
