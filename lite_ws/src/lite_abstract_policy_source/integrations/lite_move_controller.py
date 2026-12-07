"""``lite_move_controller`` 的出口实现（不是抽象层的一部分）。

对着 ``move_msgs`` 与 ``move_controller_node.cpp`` 的真实契约：

* 一帧给全两条臂（``MoveTargetArray``），单臂时另一条自动保持；
* 两条 topic：``~/task_target``（位姿；``use_external_ik=true`` 时归 ``lite_ik_node``）
  与 ``~/joint_target``（关节，控制器始终消费）——所以注入两个发布口；
* 单位 SI：关节 ``rad``、位姿 ``m`` + 四元数、夹爪 **米**（不做归一化换算）；
* 超时链 ``tier_target 60 < tier_bridge 120 < command_timeout 250``，
  ``timeout_ms`` 必须落在下游 ``target_timeout_ms(200)`` 之内；
* 上行 ``MoveStatus`` 是权威：命令是否被接受、IK 是否打满、桥是否授权。
  ``send()`` 只代表"已发布"，真实生效情况通过 ``poll_feedback()`` 回来。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Callable, Mapping

import numpy as np

from dcpolicy.clock import Clock
from dcpolicy.schema import ActionSchema, ActionSpace, AxisKind, Dim, ObservationSchema, Semantics
from dcpolicy.sink.base import CommandSink
from dcpolicy.types import ActionPacket, AppliedAction, Observation, SinkFeedback

# --- move_msgs 常量 ---------------------------------------------------------
TARGET_POSE = 0
TARGET_JOINTS = 1

STATE_NAMES: Mapping[int, str] = {
    0: "IDLE",
    1: "LOADING",
    2: "STANDBY",
    3: "ARMING",
    4: "SWITCHING",
    5: "RUNNING",
    6: "SUSPENDED",
    7: "DWELL",
    8: "FAULT",
    9: "ERROR",
}

# --- 入口常量（与 launch / 节点保持一致）------------------------------------
TOPIC_TASK_TARGET = "/lite_move_controller/task_target"
TOPIC_JOINT_TARGET = "/lite_move_controller/joint_target"
TOPIC_STATUS = "/lite_move_controller/status"
TOPIC_EE_RESIDUAL = "/lite_move_controller/ee_residual"
SERVICE_ENABLE = "/lite_move_controller/enable"
SERVICE_DISABLE = "/lite_move_controller/disable"
SERVICE_CLEAR_FAULT = "/lite_move_controller/clear_fault"
SERVICE_GET_STATUS = "/lite_move_controller/get_status"

JOINT_MODES: tuple[str, ...] = ("arms", "arms_grippers")

ARMS: tuple[str, ...] = ("left", "right")
POSE_FIELDS: tuple[str, ...] = ("x", "y", "z", "qx", "qy", "qz", "qw")
ARM_JOINT_COUNT = 7
QUATERNION_TOL = 1e-3


# --- 下行消息 ---------------------------------------------------------------
@dataclass(frozen=True)
class MoveTarget:
    arm: str
    target_type: int
    frame_id: str = "world_root"
    joint_positions: tuple[float, ...] = ()
    position: tuple[float, float, float] | None = None
    orientation: tuple[float, float, float, float] | None = None
    gripper: float | None = None  # 米
    timeout_ms: float = 60.0
    sequence: int = 0

    def __post_init__(self) -> None:
        if self.arm not in ARMS:
            raise ValueError(f"arm 必须是 {ARMS} 之一（未知值下游整帧拒绝）")
        if self.target_type not in (TARGET_POSE, TARGET_JOINTS):
            raise ValueError(f"未知 target_type={self.target_type}")
        if not self.frame_id:
            raise ValueError("frame_id 不能为空（下游不认识就整帧拒绝）")
        if not (0 < self.timeout_ms <= 200.0):
            raise ValueError(f"timeout_ms={self.timeout_ms} 必须落在 (0, 200]（下游 target_timeout_ms=200）")
        if self.sequence < 0:
            raise ValueError("sequence 必须非负")
        if self.target_type is TARGET_JOINTS:
            if len(self.joint_positions) != ARM_JOINT_COUNT:
                raise ValueError(f"{self.arm}: joint_positions 长度必须为 {ARM_JOINT_COUNT}")
        else:
            if self.position is None or self.orientation is None:
                raise ValueError(f"{self.arm}: 位姿模式必须给 position 与 orientation")
            norm = math.sqrt(sum(q * q for q in self.orientation))
            if abs(norm - 1.0) > QUATERNION_TOL:
                raise ValueError(f"{self.arm}: 四元数模 {norm:.6f} 偏离 1 超过 {QUATERNION_TOL}")

    def to_dict(self) -> dict[str, Any]:
        return {
            "arm": self.arm,
            "target_type": self.target_type,
            "frame_id": self.frame_id,
            "joint_positions": list(self.joint_positions),
            "position": None if self.position is None else list(self.position),
            "orientation": None if self.orientation is None else list(self.orientation),
            "gripper": self.gripper,
            "timeout_ms": self.timeout_ms,
            "sequence": self.sequence,
        }


@dataclass(frozen=True)
class MoveTargetArray:
    targets: tuple[MoveTarget, ...]

    def __post_init__(self) -> None:
        object.__setattr__(self, "targets", tuple(self.targets))
        if not self.targets:
            raise ValueError("MoveTargetArray 至少一条臂")
        arms = [t.arm for t in self.targets]
        if len(set(arms)) != len(arms):
            raise ValueError(f"同帧内臂名必须互不相同，收到 {arms}")

    def to_dict(self) -> dict[str, Any]:
        return {"targets": [t.to_dict() for t in self.targets]}


def pose_schema(arm: str = "left", *, frame: str = "world_root", control_period: float = 1 / 30) -> ActionSchema:
    """单臂末端位姿契约：``position(m) + quaternion(x,y,z,w)``，与 MoveTarget 一致。"""
    if arm not in ARMS:
        raise ValueError(f"arm 必须是 {ARMS} 之一")
    dims = tuple(
        Dim(f"{arm}_{field}", kind=AxisKind.POSE, unit="m" if field in {"x", "y", "z"} else "1")
        for field in POSE_FIELDS
    )
    return ActionSchema(
        dims=dims,
        space=ActionSpace.CARTESIAN,
        semantics=Semantics.ABSOLUTE,
        frame=frame,
        control_period=control_period,
        group=f"{arm}_ee",
    )


def dual_pose_schema(*, frame: str = "world_root", control_period: float = 1 / 30) -> ActionSchema:
    left = pose_schema("left", frame=frame, control_period=control_period)
    right = pose_schema("right", frame=frame, control_period=control_period)
    return ActionSchema(
        dims=left.dims + right.dims,
        space=ActionSpace.CARTESIAN,
        semantics=Semantics.ABSOLUTE,
        frame=frame,
        control_period=control_period,
        group="dual_ee",
    )


# --- 上行消息 ---------------------------------------------------------------
def _gripper_for_arm(gripper: Any, arm: str, *, joint_mode: str) -> float | None:
    """位姿目标也可以带夹爪（``MoveTarget.gripper`` 是独立字段）。

    ``packet.meta["gripper"]`` 允许两种写法：``0.02``（两臂同值）或
    ``{"left": 0.02, "right": 0.0}``（米）。下游只有 ``joint_mode:=arms_grippers``
    时才会真正执行夹爪，其余模式整段跳过 —— 所以在错误的模式下宁可报错，不静默丢。
    """
    if gripper is None:
        return None
    value = gripper.get(arm) if isinstance(gripper, Mapping) else gripper
    if value is None:
        return None
    value = float(value)
    if not math.isfinite(value) or value < 0.0:
        raise ValueError(f"夹爪值必须是非负有限米制，收到 {value!r}")
    return value


def feedback_from_move_status(payload: Mapping[str, Any], t_received: float) -> SinkFeedback:
    state_code = int(payload.get("state", -1))
    state_name = str(payload.get("state_name") or STATE_NAMES.get(state_code, f"UNKNOWN({state_code})"))
    arms = tuple(payload.get("arms") or ())
    residuals_raw = payload.get("ik_residual_pos") or ()
    residuals_rot = payload.get("ik_residual_rot") or ()
    residuals = {}
    for i, arm in enumerate(arms):
        pos = float(residuals_raw[i]) if i < len(residuals_raw) else 0.0
        rot = float(residuals_rot[i]) if i < len(residuals_rot) else 0.0
        residuals[arm] = (pos, rot)
    counters = {
        key: int(payload.get(key, 0))
        for key in ("frames_published", "frames_rejected", "target_timeouts", "limit_clamped")
    }
    return SinkFeedback(
        t_received=t_received,
        state=state_name,
        detail=str(payload.get("state_detail", "")),
        authorized=bool(payload.get("bridge_authorized", True)),
        active_source=str(payload.get("bridge_active_source", "")),
        saturated_joints=tuple(payload.get("ik_saturated_joints") or ()),
        residuals=residuals,
        counters=counters,
    )


# --- sink -------------------------------------------------------------------
class MoveControllerSink(CommandSink):
    name = "lite-move-controller"

    def __init__(
        self,
        schema: ActionSchema,
        *,
        clock: Clock,
        publish_pose: Callable[[dict[str, Any]], None] | None = None,
        publish_joints: Callable[[dict[str, Any]], None] | None = None,
        publish: Callable[[dict[str, Any]], None] | None = None,
        read_state: Callable[[], np.ndarray | None],
        frame_id: str = "world_root",
        timeout_ms: float = 60.0,
        status_source: Callable[[], Mapping[str, Any] | None] | None = None,
        obs_schema: ObservationSchema | None = None,
        stop_fn: Callable[[], None] | None = None,
        joint_mode: str | None = None,
    ) -> None:
        if publish is None and publish_pose is None and publish_joints is None:
            raise ValueError("至少给一个下发通道：publish（通用）或 publish_pose / publish_joints")
        if not (0 < float(timeout_ms) <= 200.0):
            raise ValueError(
                f"timeout_ms={timeout_ms} 必须落在 (0, 200]：下游 target_timeout_ms=200、"
                "command_timeout_ms=250，超过会被先判死"
            )
        if not frame_id:
            raise ValueError("frame_id 不能为空：运控层对不认识的 frame 会整帧丢弃")
        for dim in schema.dims:
            if dim.kind is AxisKind.GRIPPER and dim.unit != "m":
                raise ValueError(
                    f"{dim.name}: 夹爪必须是米（SI），收到单位 {dim.unit!r}；"
                    "策略层不做 [0,1] 归一化换算"
                )
        has_gripper = any(d.kind is AxisKind.GRIPPER for d in schema.dims)
        if joint_mode is None:
            joint_mode = "arms_grippers" if has_gripper else "arms"
        if joint_mode not in JOINT_MODES:
            raise ValueError(f"joint_mode 必须是 {JOINT_MODES} 之一，收到 {joint_mode!r}")
        if joint_mode == "arms" and has_gripper:
            raise ValueError(
                "schema 含夹爪维度，但 joint_mode='arms'（canonical 14）："
                "运控层会整段跳过夹爪，夹爪值不会生效——请用 joint_mode='arms_grippers' "
                "或从动作契约里去掉夹爪"
            )
        self.joint_mode = joint_mode
        self._schema = schema
        self._clock = clock
        self._publish_pose = publish_pose or publish
        self._publish_joints = publish_joints or publish
        self._read_state = read_state
        self._frame_id = frame_id
        self._timeout_ms = float(timeout_ms)
        self._status_source = status_source
        self._stop_fn = stop_fn
        self._stopped = False
        self._sequence = 0
        self._sent = 0
        self._rejected = 0
        self._last_feedback: SinkFeedback | None = None
        if obs_schema is None:
            if schema.space is not ActionSpace.JOINT:
                raise ValueError("位姿 sink 无法从动作 schema 推导观测契约，请显式给 obs_schema")
            obs_schema = ObservationSchema(state_dims=schema.dims, frame=schema.frame)
        self._obs_schema = obs_schema
        self._group_names(schema)  # 构造期验证能分组

    # --- 契约 -----------------------------------------------------------
    @property
    def schema(self) -> ActionSchema:
        return self._schema

    def accepts(self, schema: ActionSchema) -> bool:
        try:
            self._group_names(schema)
        except ValueError:
            return False
        return True

    # --- 下行 -----------------------------------------------------------
    def send(self, packet: ActionPacket) -> AppliedAction:
        now = self._clock.now()
        if self._stopped:
            self._rejected += 1
            return AppliedAction.rejected_packet(packet, "stopped", now)
        self._sequence += 1
        if packet.meta.get("gripper") is not None and self.joint_mode != "arms_grippers":
            # 错误的关节集合下夹爪会被运控层整段跳过：宁可拒绝，不静默丢
            self._rejected += 1
            return AppliedAction.rejected_packet(
                packet,
                "invalid_target: 目标带夹爪，但 joint_mode != arms_grippers（运控会跳过夹爪）",
                now,
            )
        try:
            targets = self._build_targets(
                packet.schema,
                packet.values,
                sequence=self._sequence,
                gripper=packet.meta.get("gripper"),
            )
        except ValueError as exc:
            self._rejected += 1
            return AppliedAction.rejected_packet(packet, f"invalid_target: {exc}", now)

        channel = self._publish_pose if targets[0].target_type is TARGET_POSE else self._publish_joints
        if channel is None:
            self._rejected += 1
            kind = "pose" if targets[0].target_type is TARGET_POSE else "joints"
            return AppliedAction.rejected_packet(packet, f"no_channel: {kind}", now)
        channel(MoveTargetArray(tuple(targets)).to_dict())
        self._sent += 1
        return AppliedAction(
            requested=packet.values,
            applied=packet.values,
            schema=packet.schema,
            t_applied=now,
        )

    def hold(self) -> None:
        # 不发零：下游超时会自己进 DWELL；发零在 CSP 下等于"奔向零点"。
        return None

    def stop(self) -> None:
        """停止下发（幂等）；具体急停动作由部署侧通过 ``stop_fn`` 接入。"""
        self._stopped = True
        if self._stop_fn is not None:
            self._stop_fn()

    # --- 上行 -----------------------------------------------------------
    def read(self) -> Observation | None:
        state = self._read_state()
        if state is None:
            return None
        state = np.asarray(state, dtype=np.float64)
        if state.shape != (self._obs_schema.ndim,):
            raise ValueError(
                f"关节反馈维度 {state.shape} 与观测契约 ({self._obs_schema.ndim},) 不符；"
                "Lite 的 /joint_states 只有 14 个臂关节，训练用的 16 维要取含夹爪那一路"
            )
        return Observation(
            state=state,
            schema=self._obs_schema,
            t_capture=self._clock.now(),
            clock_domain=self._clock.domain,
        )

    def poll_feedback(self) -> SinkFeedback | None:
        if self._status_source is None:
            return None
        payload = self._status_source()
        if payload is None:
            return None
        self._last_feedback = feedback_from_move_status(payload, self._clock.now())
        return self._last_feedback

    def stats(self) -> dict[str, Any]:
        feedback = self._last_feedback
        return {
            "sent": self._sent,
            "rejected": self._rejected,
            "sequence": self._sequence,
            "joint_mode": self.joint_mode,
            "downstream_state": None if feedback is None else feedback.state,
            "downstream_authorized": None if feedback is None else feedback.authorized,
        }

    # --- 内部 -----------------------------------------------------------
    def _group_names(self, schema: ActionSchema) -> dict[str, dict[str, Any]]:
        groups: dict[str, dict[str, Any]] = {}
        for arm in ARMS:
            prefix = f"{arm}_"
            pairs = [(d.name, d) for d in schema.dims if d.name.startswith(prefix)]
            if not pairs:
                continue
            suffixes = [name[len(prefix) :] for name, _ in pairs]
            if schema.space is ActionSpace.JOINT:
                joints = [s for s, (_, d) in zip(suffixes, pairs) if d.kind is not AxisKind.GRIPPER]
                grippers = [s for s, (_, d) in zip(suffixes, pairs) if d.kind is AxisKind.GRIPPER]
                if len(joints) != ARM_JOINT_COUNT:
                    raise ValueError(f"{arm}: 关节数 {len(joints)} != {ARM_JOINT_COUNT}")
                if len(grippers) > 1:
                    raise ValueError(f"{arm}: 夹爪维度超过一个（{grippers}）")
                groups[arm] = {"joints": joints, "gripper": grippers[0] if grippers else None}
            else:
                missing = [f for f in POSE_FIELDS if f not in suffixes]
                if missing:
                    raise ValueError(f"{arm}: 位姿缺少字段 {missing}")
                groups[arm] = {"fields": list(POSE_FIELDS)}
        if not groups:
            raise ValueError(f"schema 无法按臂分组：名字需以 {'/'.join(ARMS)} 开头")
        return groups

    def _build_targets(
        self,
        schema: ActionSchema,
        values: np.ndarray,
        *,
        sequence: int,
        gripper: Any = None,
    ) -> list[MoveTarget]:
        groups = self._group_names(schema)
        by_name = dict(zip(schema.names, values))
        targets: list[MoveTarget] = []
        for arm, group in groups.items():
            if schema.space is ActionSpace.JOINT:
                joints = tuple(float(by_name[f"{arm}_{suffix}"]) for suffix in group["joints"])
                gripper = None
                suffix = group["gripper"]
                if suffix is not None and self.joint_mode == "arms_grippers":
                    gripper = float(by_name[f"{arm}_{suffix}"])  # 已经是米
                targets.append(
                    MoveTarget(
                        arm=arm,
                        target_type=TARGET_JOINTS,
                        frame_id=self._frame_id,
                        joint_positions=joints,
                        gripper=gripper,
                        timeout_ms=self._timeout_ms,
                        sequence=sequence,
                    )
                )
            else:
                field = {f: float(by_name[f"{arm}_{f}"]) for f in group["fields"]}
                targets.append(
                    MoveTarget(
                        arm=arm,
                        target_type=TARGET_POSE,
                        frame_id=self._frame_id,
                        position=(field["x"], field["y"], field["z"]),
                        orientation=(field["qx"], field["qy"], field["qz"], field["qw"]),
                        gripper=_gripper_for_arm(gripper, arm, joint_mode=self.joint_mode),
                        timeout_ms=self._timeout_ms,
                        sequence=sequence,
                    )
                )
        return targets
