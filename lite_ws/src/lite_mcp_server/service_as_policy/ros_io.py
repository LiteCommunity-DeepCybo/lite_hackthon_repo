"""ROS 侧 I/O：参数、话题、TF、状态缓存（都可注入，便于替换/测试）。

话题名默认用**绝对名**（与 ``lite_move_controller`` 的实际接口一致），
但全部走 ROS 参数，因此可以用 launch 参数或 remap 覆盖：

    ros2 run lite_mcp_server motion_server --ros-args \
        -p task_target_topic:=/lite_move_controller/task_target \
        -r /joint_states:=/lite/joint_states
"""

from __future__ import annotations

import json
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Any, Callable, Mapping

import numpy as np

from .schema import JOINT_NAMES
from .types import PoseTarget

DEFAULT_TIPS = {
    "left": "left_gripper_tip_middle_link",
    "right": "right_gripper_tip_middle_link",
}
STATUS_FIELDS = (
    "state",
    "state_name",
    "state_detail",
    "bridge_authorized",
    "bridge_active_source",
    "arms",
    "ik_residual_pos",
    "ik_residual_rot",
    "ik_saturated_joints",
    "frames_published",
    "frames_rejected",
    "target_timeouts",
    "limit_clamped",
)


@dataclass(frozen=True)
class RosConfig:
    pose_frame: str = "world_root"
    joint_states_topic: str = "/joint_states"
    moveit_status_topic: str = "/lite_move_controller/status"
    task_target_topic: str = "/lite_move_controller/task_target"
    joint_target_topic: str = "/lite_move_controller/joint_target"
    mcp_status_topic: str = "/lite_mcp/status"
    enable_service: str = "/lite_mcp/enable"
    stop_service: str = "/lite_mcp/stop"
    joint_mode: str = "arms_grippers"
    timeout_ms: float = 60.0
    rate_hz: float = 30.0
    status_rate_hz: float = 2.0
    enable_moveit_planner: bool = True
    move_action: str = "/move_action"
    plan_groups: Mapping[str, str] | None = None
    tip_frames: Mapping[str, str] | None = None

    @classmethod
    def from_node(cls, node: Any) -> RosConfig:
        """声明并读取 ROS 参数（一次读定；改动需重启节点）。"""
        node.declare_parameter("pose_frame", cls.pose_frame)
        node.declare_parameter("joint_states_topic", cls.joint_states_topic)
        node.declare_parameter("moveit_status_topic", cls.moveit_status_topic)
        node.declare_parameter("task_target_topic", cls.task_target_topic)
        node.declare_parameter("joint_target_topic", cls.joint_target_topic)
        node.declare_parameter("mcp_status_topic", cls.mcp_status_topic)
        node.declare_parameter("enable_service", cls.enable_service)
        node.declare_parameter("stop_service", cls.stop_service)
        node.declare_parameter("joint_mode", cls.joint_mode)
        node.declare_parameter("timeout_ms", cls.timeout_ms)
        node.declare_parameter("rate_hz", cls.rate_hz)
        node.declare_parameter("status_rate_hz", cls.status_rate_hz)
        node.declare_parameter("enable_moveit_planner", cls.enable_moveit_planner)
        node.declare_parameter("move_action", cls.move_action)
        node.declare_parameter("plan_group_left", "left_arm")
        node.declare_parameter("plan_group_right", "right_arm")
        node.declare_parameter("tip_frame_left", DEFAULT_TIPS["left"])
        node.declare_parameter("tip_frame_right", DEFAULT_TIPS["right"])

        g = node.get_parameter
        joint_mode = str(g("joint_mode").value)
        if joint_mode != "arms_grippers":
            raise ValueError(
                f"joint_mode={joint_mode!r} 不受支持：本服务的动作契约是 16 维（臂+夹爪），"
                "对应运控的 arms_grippers 模式；如需 14 关节模式请先在抽象层裁掉夹爪维度"
            )
        return cls(
            pose_frame=str(g("pose_frame").value),
            joint_states_topic=str(g("joint_states_topic").value),
            moveit_status_topic=str(g("moveit_status_topic").value),
            task_target_topic=str(g("task_target_topic").value),
            joint_target_topic=str(g("joint_target_topic").value),
            mcp_status_topic=str(g("mcp_status_topic").value),
            enable_service=str(g("enable_service").value),
            stop_service=str(g("stop_service").value),
            joint_mode=joint_mode,
            timeout_ms=float(g("timeout_ms").value),
            rate_hz=float(g("rate_hz").value),
            status_rate_hz=float(g("status_rate_hz").value),
            enable_moveit_planner=bool(g("enable_moveit_planner").value),
            move_action=str(g("move_action").value),
            plan_groups={
                "left": str(g("plan_group_left").value),
                "right": str(g("plan_group_right").value),
            },
            tip_frames={
                "left": str(g("tip_frame_left").value),
                "right": str(g("tip_frame_right").value),
            },
        )


class JointStateBuffer:
    """``sensor_msgs/JointState`` -> positions/velocities/efforts (SI, by joint name).

    Positions are required; velocity/effort are kept only when the broadcaster
    actually fills them (``lite`` currently publishes position only for some joints).
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._by_name: dict[str, tuple[float, float | None, float | None]] = {}
        self._stamp_s: float | None = None
        self._recv_mono: float | None = None

    def on_message(self, msg: Any) -> None:
        names = list(getattr(msg, "name", []))
        positions = list(getattr(msg, "position", []))
        velocities = list(getattr(msg, "velocity", []) or [])
        efforts = list(getattr(msg, "effort", []) or [])
        if not names or len(names) != len(positions):
            return
        by_name: dict[str, tuple[float, float | None, float | None]] = {}
        for i, name in enumerate(names):
            by_name[str(name)] = (
                float(positions[i]),
                float(velocities[i]) if i < len(velocities) else None,
                float(efforts[i]) if i < len(efforts) else None,
            )
        stamp = getattr(getattr(msg, "header", None), "stamp", None)
        stamp_s = None
        if stamp is not None:
            stamp_s = float(getattr(stamp, "sec", 0)) + float(getattr(stamp, "nanosec", 0)) * 1e-9
        with self._lock:
            self._by_name = by_name
            self._stamp_s = stamp_s
            self._recv_mono = time.monotonic()

    def values(self) -> np.ndarray | None:
        """Positions in the canonical 16- or 14-dim order (None when incomplete)."""
        with self._lock:
            by_name = dict(self._by_name)
        if all(name in by_name for name in JOINT_NAMES):
            return np.array([by_name[name][0] for name in JOINT_NAMES], dtype=np.float64)
        arms_only = [n for n in JOINT_NAMES if not n.endswith("_gripper")]
        if all(name in by_name for name in arms_only):
            return np.array([by_name[name][0] for name in arms_only], dtype=np.float64)
        return None

    def snapshot(self) -> JointStateSnapshot | None:
        from .state import JointStateSnapshot

        with self._lock:
            by_name = dict(self._by_name)
            stamp_s = self._stamp_s
            recv = self._recv_mono
        if not by_name:
            return None
        names = tuple(name for name in JOINT_NAMES if name in by_name)
        if not names:  # 只认识契约里的关节；全不认识就不返回
            return None
        positions = tuple(by_name[name][0] for name in names)
        velocities = tuple(by_name[name][1] for name in names)
        efforts = tuple(by_name[name][2] for name in names)
        age_s = None if recv is None else max(0.0, time.monotonic() - recv)
        return JointStateSnapshot(
            names=names,
            positions=positions,
            velocities=velocities,
            efforts=efforts,
            stamp_s=stamp_s,
            age_s=age_s,
        )


class StatusBuffer:
    """``move_msgs/MoveStatus`` → 字典（保持与抽象层 ``SinkFeedback`` 的字段一致）。"""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._snapshot: dict[str, Any] | None = None

    def on_message(self, msg: Any) -> None:
        snapshot = {f: getattr(msg, f) for f in STATUS_FIELDS if hasattr(msg, f)}
        with self._lock:
            self._snapshot = snapshot

    def snapshot(self) -> Mapping[str, Any] | None:
        with self._lock:
            return None if self._snapshot is None else dict(self._snapshot)


def move_target_array_to_payload(payload: Mapping[str, Any]) -> list[dict[str, Any]]:
    """把 ``MoveControllerSink`` 的 dict 载荷转成中性结构（方便单测/替换传输）。"""
    out = []
    for target in payload["targets"]:
        out.append(
            {
                "arm": target["arm"],
                "target_type": int(target["target_type"]),
                "frame_id": target["frame_id"],
                "joint_positions": list(target["joint_positions"]),
                "position": list(target["position"]) if target.get("position") else None,
                "orientation": list(target["orientation"]) if target.get("orientation") else None,
                "gripper": target.get("gripper"),
                "timeout_ms": float(target["timeout_ms"]),
                "sequence": int(target["sequence"]),
            }
        )
    return out


def status_json(status: Mapping[str, Any]) -> str:
    return json.dumps(status, ensure_ascii=False, default=str)


class PoseTracker:
    """TF2 end-effector poses plus a short history used to estimate the twist.

    Call :meth:`read` once per control tick; :meth:`states` then returns the pose
    together with a finite-difference linear/angular velocity (estimated, not
    measured by the hardware).
    """

    def __init__(
        self,
        node: Any,
        *,
        pose_frame: str,
        tip_frames: Mapping[str, str],
        history: int = 8,
    ) -> None:
        import rclpy
        from rclpy.time import Time
        from tf2_ros import Buffer, TransformListener

        self._node = node
        self._pose_frame = pose_frame
        self._tips = dict(tip_frames)
        self._buffer = Buffer(cache_time=rclpy.duration.Duration(seconds=2.0))
        TransformListener(self._buffer, node, spin_thread=False)
        self._history: dict[str, deque] = {arm: deque(maxlen=history) for arm in self._tips}
        self._Time = Time

    def read(self) -> dict[str, PoseTarget] | None:
        from tf2_ros import TransformException

        out: dict[str, PoseTarget] = {}
        now = self._node.get_clock().now()
        for arm, frame in self._tips.items():
            try:
                tf = self._buffer.lookup_transform(self._pose_frame, frame, self._Time())
            except TransformException:
                continue
            t, q = tf.transform.translation, tf.transform.rotation
            try:
                pose = PoseTarget(
                    arm=arm,
                    position=(float(t.x), float(t.y), float(t.z)),
                    orientation=(float(q.x), float(q.y), float(q.z), float(q.w)),
                )
            except Exception:
                continue
            stamp = tf.header.stamp
            stamp_s = float(getattr(stamp, "sec", 0)) + float(getattr(stamp, "nanosec", 0)) * 1e-9
            age_s = None
            try:
                age_s = max(0.0, (now - Time.from_msg(stamp)).nanoseconds * 1e-9)
            except Exception:
                pass
            self._history[arm].append((time.monotonic(), pose.position, pose.orientation, age_s))
            out[arm] = pose
        return out or None

    def states(self) -> tuple[Any, ...] | None:
        from .state import EeStateSnapshot, twist_from_poses

        out = []
        for arm, samples in self._history.items():
            if not samples:
                continue
            t1, p1, q1, age_s = samples[-1]
            linear = angular = None
            if len(samples) >= 2:
                t0, p0, q0, _ = samples[-2]
                twist = twist_from_poses(p0, q0, t0, p1, q1, t1)
                if twist is not None:
                    linear, angular = twist
            out.append(
                EeStateSnapshot(
                    arm=arm,
                    position=p1,
                    orientation=q1,
                    frame=self._pose_frame,
                    linear_velocity=linear,
                    angular_velocity=angular,
                    age_s=age_s,
                    velocity_estimated=True,
                )
            )
        return tuple(out) or None


class RosStateProvider:
    """Binds the ROS buffers to the pure ``RobotStateProvider`` protocol."""

    def __init__(self, joint_buffer: JointStateBuffer, pose_tracker: PoseTracker) -> None:
        self._joints = joint_buffer
        self._poses = pose_tracker

    def joint_state(self):
        return self._joints.snapshot()

    def ee_state(self):
        return self._poses.states()


def pose_reader(node: Any, *, pose_frame: str, tip_frames: Mapping[str, str]) -> Callable[[], dict[str, PoseTarget] | None]:
    """TF2 读 ``pose_frame → tip``（双臂）；缺失的臂不出现在结果里。"""
    import rclpy
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformException, TransformListener

    buffer = Buffer(cache_time=rclpy.duration.Duration(seconds=2.0))
    TransformListener(buffer, node, spin_thread=False)

    def read() -> dict[str, PoseTarget] | None:
        out: dict[str, PoseTarget] = {}
        for arm, frame in tip_frames.items():
            try:
                tf = buffer.lookup_transform(pose_frame, frame, Time())
            except TransformException:
                continue
            t, q = tf.transform.translation, tf.transform.rotation
            try:
                out[arm] = PoseTarget(
                    arm=arm,
                    position=(float(t.x), float(t.y), float(t.z)),
                    orientation=(float(q.x), float(q.y), float(q.z), float(q.w)),
                )
            except Exception:
                continue
        return out or None

    return read
