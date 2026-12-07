#!/usr/bin/env python3
"""Publish the 16 URDF joints at a demo pose so RViz shows every link/frame."""
import sys
from pathlib import Path

_HERE = Path(__file__).resolve()
for _p in [_HERE.parent, *_HERE.parents]:
    for _rel in ("skills/skills/grasp", "skills/grasp"):
        if (_p / _rel).is_dir():
            sys.path.insert(0, str(_p / _rel))
            break
    else:
        continue
    break

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from grasp_skill import config

LEFT = ["left_shoulder_pitch", "left_shoulder_roll", "left_shoulder_yaw",
        "left_elbow_pitch", "left_wrist_yaw", "left_wrist_roll", "left_wrist_pitch"]
RIGHT = ["right_shoulder_pitch", "right_shoulder_roll", "right_shoulder_yaw",
         "right_elbow_pitch", "right_wrist_yaw", "right_wrist_roll", "right_wrist_pitch"]

NAMES = LEFT + ["left_gripper"] + RIGHT + ["right_gripper"]


def main():
    rclpy.init()
    n = Node("calib_pose_publisher")
    pub = n.create_publisher(JointState, "/joint_states", 10)
    q = list(config.ARM_DEMO["left"]) + [0.02] + list(config.ARM_DEMO["right"]) + [0.02]

    def tick():
        m = JointState()
        m.header.stamp = n.get_clock().now().to_msg()
        m.header.frame_id = "world_root"
        m.name = NAMES
        m.position = [float(v) for v in q]
        pub.publish(m)

    n.create_timer(0.1, tick)
    tick()
    rclpy.spin(n)
    return 0


if __name__ == "__main__":
    sys.exit(main())
