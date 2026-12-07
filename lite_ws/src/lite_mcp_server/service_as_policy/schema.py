"""本服务用到的两条动作契约（与下游 / 训练侧顺序严格一致）。

* 位姿模式：双臂 14 维，复用抽象层的 ``dcpolicy.source.pose_schema``；
* 关节模式：16 维，顺序 = 训练侧 ``JOINT_NAMES``（左臂 7 → 右臂 7 → 左爪 → 右爪），
  臂 rad、夹爪 m。
"""

from __future__ import annotations

from dcpolicy.schema import DEFAULT_CONTROL_PERIOD, ActionSchema, AxisKind, Dim, Semantics
from dcpolicy.source import pose_schema as _pose_schema

ARMS: tuple[str, ...] = ("left", "right")

JOINT_NAMES: tuple[str, ...] = (
    "left_shoulder_pitch",
    "left_shoulder_roll",
    "left_shoulder_yaw",
    "left_elbow_pitch",
    "left_wrist_yaw",
    "left_wrist_roll",
    "left_wrist_pitch",
    "right_shoulder_pitch",
    "right_shoulder_roll",
    "right_shoulder_yaw",
    "right_elbow_pitch",
    "right_wrist_yaw",
    "right_wrist_roll",
    "right_wrist_pitch",
    "left_gripper",
    "right_gripper",
)
GRIPPER_NAMES: tuple[str, ...] = ("left_gripper", "right_gripper")
ARM_JOINT_COUNT = 7


def pose_schema(*, frame: str = "world_root", control_period: float = DEFAULT_CONTROL_PERIOD) -> ActionSchema:
    return _pose_schema(frame=frame, control_period=control_period)


def joint_schema(*, control_period: float = DEFAULT_CONTROL_PERIOD) -> ActionSchema:
    dims = tuple(
        Dim(
            name,
            kind=AxisKind.GRIPPER if name in GRIPPER_NAMES else AxisKind.POSITION,
            unit="m" if name in GRIPPER_NAMES else "rad",
        )
        for name in JOINT_NAMES
    )
    return ActionSchema(
        dims=dims,
        semantics=Semantics.ABSOLUTE,
        frame="joints",
        control_period=control_period,
        group="lite_joints",
    )
