"""
Single-actuator real-hardware bringup test for lite_driver.

Brings up the full ros2_control stack against ONE Robstride 02 on SocketCAN,
with only joint_state_broadcaster + zero_torque_controller active. The plugin
emits MIT(0,0,0,0,0) frames every tick (stiffness=0 / damping=0 / torque=0),
so the motor stays at zero commanded torque and can be back-driven by hand.

Launch args:
  can_interface : SocketCAN ifname        (default 'can0')
  can_id        : actuator node id        (default 32)
  model         : Robstride model string  (default 'rs-02')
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
    pkg_share = FindPackageShare('lite_driver')
    xacro_file = PathJoinSubstitution([pkg_share, 'test', 'single_robstride.urdf.xacro'])
    controllers_yaml = PathJoinSubstitution([
        pkg_share, 'test', 'single_robstride_controllers.yaml',
    ])

    can_interface = LaunchConfiguration('can_interface')
    can_id = LaunchConfiguration('can_id')
    model = LaunchConfiguration('model')

    robot_description = {
        'robot_description': ParameterValue(
            Command([
                FindExecutable(name='xacro'), ' ', xacro_file,
                ' can_interface:=', can_interface,
                ' can_id:=', can_id,
                ' model:=', model,
            ]),
            value_type=str,
        ),
    }

    controller_manager_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[robot_description, controllers_yaml],
        output='screen',
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[robot_description],
        output='screen',
    )

    jsb_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    forward_mit_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['forward_mit_controller', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'can_interface', default_value='can0',
            description='SocketCAN ifname for the motor bus.'),
        DeclareLaunchArgument(
            'can_id', default_value='32',
            description='Robstride device id on the bus (1..127).'),
        DeclareLaunchArgument(
            'model', default_value='rs-02',
            description='Robstride model code (rs-00..rs-04); selects '
                        'firmware limits in the URDF macro.'),
        controller_manager_node,
        robot_state_publisher_node,
        jsb_spawner,
        forward_mit_spawner,
    ])
