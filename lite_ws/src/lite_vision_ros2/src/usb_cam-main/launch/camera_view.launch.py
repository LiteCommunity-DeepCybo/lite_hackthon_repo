# Copyright 2026 TeamLite-DeepCybo
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
# DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
# FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
# DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
# SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
# OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


VIEWER_NODE_NAMES = [
    'camera_view_wrist_left',
    'camera_view_wrist_right',
    'camera_view_head',
]


def generate_launch_description():
    viewer_params_file = LaunchConfiguration('viewer_params_file')
    fullscreen = LaunchConfiguration('fullscreen')

    default_params_file = PathJoinSubstitution([
        FindPackageShare('usb_cam'),
        'config',
        'camera_view.yaml',
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'viewer_params_file',
            default_value=default_params_file,
            description='YAML file that configures compressed image viewer topics.',
        ),
        DeclareLaunchArgument(
            'fullscreen',
            default_value='false',
            choices=['true', 'false'],
            description='Show each camera in fullscreen on its configured display.',
        ),
        *[
            Node(
                package='usb_cam',
                executable='show_compressed_image.py',
                name=node_name,
                output='screen',
                parameters=[
                    viewer_params_file,
                    {
                        'fullscreen': ParameterValue(
                            fullscreen,
                            value_type=bool),
                    },
                ],
            )
            for node_name in VIEWER_NODE_NAMES
        ],
    ])
