"""RobotModel + TF(all frames/axes) in RViz, no hardware needed."""
import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
import pathlib as _pl
_p = _pl.Path(__file__).resolve()
_ws = next((q for q in (_p, *_p.parents)
            if (q / "src").is_dir() and (q / "scripts").is_dir()), _pl.Path("/root/lite_ws"))
URDF = os.environ.get("LITE_URDF") or str(_ws / "src/Lite_IK_node/config/model/lite_000_asm.urdf")
RVIZ = os.path.join(HERE, "all_frames.rviz")
POSE = os.path.join(HERE, "pose_publisher.py")


def generate_launch_description():
    with open(URDF) as fh:
        desc = fh.read()
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             name="robot_state_publisher", parameters=[{"robot_description": desc}]),
        ExecuteProcess(cmd=["python3", POSE], output="screen"),
        Node(package="rviz2", executable="rviz2", name="rviz2",
             arguments=["-d", RVIZ], output="screen"),
    ])
