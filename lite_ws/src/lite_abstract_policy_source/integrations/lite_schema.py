"""从 dsh-ros2 机器人 profile 生成 schema（SI 单位）。

两条硬约束：
1. 关节顺序 = 训练侧 ``openpi/src/openpi/policies/deepcybo_lite_policy.py::JOINT_NAMES``
   （左臂 7 → 右臂 7 → 左爪 → 右爪）。顺序变了等于换 checkpoint 契约。
2. 单位一律 SI：臂 ``rad``，夹爪 ``m``（URDF 行程 0~0.047）。**不做 [0,1] 归一化**。

本模块只产出契约，不做限幅；限幅告警见 :mod:`integrations.lite_limits`。
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping

from dcpolicy.errors import SchemaError
from dcpolicy.schema import (
    DEFAULT_CONTROL_PERIOD,
    ActionSchema,
    AxisKind,
    CameraSpec,
    Dim,
    ObservationSchema,
)

ARM_ORDER: tuple[str, ...] = (
    "shoulder_pitch",
    "shoulder_roll",
    "shoulder_yaw",
    "elbow_pitch",
    "wrist_yaw",
    "wrist_roll",
    "wrist_pitch",
)
SIDES: tuple[str, ...] = ("left", "right")


@dataclass(frozen=True)
class SchemaBuild:
    """构建结果；``missing_limits`` 用于提示"告警钩子缺哪些关节的 URDF 限位"。"""

    action: ActionSchema
    observation: ObservationSchema
    missing_limits: tuple[str, ...]

    @property
    def complete(self) -> bool:
        return not self.missing_limits


def load_robot_profile(path: str | Path) -> dict[str, Any]:
    import yaml

    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(f"找不到机器人 profile：{path}")
    with path.open("r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle)
    if not isinstance(data, dict) or "robot" not in data:
        raise SchemaError(f"{path} 不是 dsh-ros2 机器人 profile（缺少 robot 段）")
    return data["robot"]


def _joint_entries(profile: Mapping[str, Any]) -> list[dict[str, Any]]:
    joints = profile.get("joints") or []
    if not isinstance(joints, list):
        raise SchemaError("profile.joints 应为列表")
    return [dict(j) for j in joints]


def _arm_joints(joints: list[dict[str, Any]], side: str) -> tuple[list[str], list[str]]:
    by_suffix: dict[str, str] = {}
    for joint in joints:
        name = str(joint.get("name", ""))
        if not name.startswith(f"{side}_"):
            continue
        suffix = name[len(side) + 1 :]
        if suffix not in ARM_ORDER:
            continue
        if joint.get("type") not in {"revolute", "continuous"}:
            continue
        by_suffix[suffix] = name
    ordered = [by_suffix[s] for s in ARM_ORDER if s in by_suffix]
    missing = [s for s in ARM_ORDER if s not in by_suffix]
    return ordered, missing


def _gripper_joint(joints: list[dict[str, Any]], side: str) -> str | None:
    for joint in joints:
        name = str(joint.get("name", ""))
        if name == f"{side}_gripper" and joint.get("type") == "prismatic":
            return name
    return None


def build_schemas(
    profile: Mapping[str, Any],
    *,
    control_period: float = DEFAULT_CONTROL_PERIOD,
    limits: Mapping[str, tuple[float, float]] | None = None,
    strict_limits: bool = False,
    group: str | None = None,
    cameras: tuple[CameraSpec, ...] = (),
) -> SchemaBuild:
    """生成 16 维契约（左臂 7 + 右臂 7 + 双爪）与观测契约。"""
    limits = dict(limits or {})
    joints = _joint_entries(profile)
    arm_dims: list[Dim] = []
    gripper_dims: list[Dim] = []
    missing: list[str] = []

    for side in SIDES:
        names, absent = _arm_joints(joints, side)
        if absent:
            raise SchemaError(f"{side} 臂缺少标准关节 {absent}，无法生成契约")
        for name in names:
            if name not in limits:
                missing.append(name)
            arm_dims.append(Dim(name=name, kind=AxisKind.POSITION, unit="rad"))
        gripper = _gripper_joint(joints, side)
        if gripper is not None:
            # 国际单位制：夹爪是 prismatic，单位 m；不做归一化。
            gripper_dims.append(Dim(name=gripper, kind=AxisKind.GRIPPER, unit="m"))

    if strict_limits and missing:
        raise SchemaError(f"缺少关节限位（URDF 里有，但本次未提供）：{missing}")

    dims = tuple(arm_dims + gripper_dims)  # 顺序 = 训练侧 JOINT_NAMES
    action = ActionSchema(dims=dims, frame="joints", control_period=control_period, group=group)
    observation = ObservationSchema(state_dims=dims, cameras=tuple(cameras), frame="joints")
    return SchemaBuild(action=action, observation=observation, missing_limits=tuple(missing))
