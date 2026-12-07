"""目标状态机：agent 的三条指令 → 30 Hz 位姿/关节流。

三条接口（对应三个工具）：

| 接口 | 输出 | 轨迹 | 适用 |
|---|---|---|---|
| ① 关节直通 ``move_joints_linear`` | 关节（16 维） | 关节空间**线性** | 大多数关节运动 |
| ② 位姿直通 ``move_pose_linear`` | 位姿（14 维） | 位置**线性** + 姿态 **slerp** | 小范围移动 |
| ③ 位姿全局 ``move_pose_global`` | 关节（16 维） | **IK + 经典 RRT** 路径 + **三次多项式**时间缩放 | 大范围移动 |

安全口径：服务端只做"平滑起步 + 拒绝离谱目标 + 时长上限"，不做限幅/急停；
真正的安全在运控层（``limit_guard`` + 四道闸）。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Callable, Mapping

import numpy as np

from dcpolicy.clock import Clock

from .errors import CommandRejected
from .gripper import GripperChannel, GripperLimits
from .planner_service import PlannerService, PlanResult
from .plans import (
    JointCubicPathPlan,
    JointLinearPlan,
    PoseLinearPlan,
    cubic_path_duration,
    joint_duration,
    pose_duration,
)
from .ramp import SpeedLimits, quat_angle
from .schema import ARMS, ARM_JOINT_COUNT, GRIPPER_NAMES, JOINT_NAMES, joint_schema, pose_schema
from .types import JointTarget, PoseTarget, clamp_scale, ensure_finite

POSE_DIM = len(ARMS) * 7
JOINT_DIM = len(JOINT_NAMES)
ARM_DIM = len(ARMS) * ARM_JOINT_COUNT


@dataclass
class MotionSession:
    clock: Clock
    read_state: Callable[[], np.ndarray | None] | None = None
    read_pose: Callable[[], Mapping[str, PoseTarget] | None] | None = None
    limits: SpeedLimits = field(default_factory=SpeedLimits)
    pose_frame: str = "world_root"
    pose_lead_m: float = 0.15
    pose_lead_rad: float = 0.60
    max_duration_s: float = 30.0
    plan_timeout_s: float = 10.0
    control_period: float = 1.0 / 30.0
    planner_service: PlannerService | None = None
    plan_groups: Mapping[str, str] | None = None
    # 夹爪：限速斜坡 + 接触守护（见 gripper.py）；反馈由部署侧注入，缺失就冻结
    gripper_limits: GripperLimits = field(default_factory=GripperLimits)
    read_gripper: Callable[[], Mapping[str, Any] | None] | None = None

    def __post_init__(self) -> None:
        self.armed = False
        self.stopped = False
        self._space: str = "pose"
        self._plan = None
        self._plan_started: float | None = None
        self._expires_at: float | None = None
        self._hold_sample: np.ndarray | None = None
        self.grippers = GripperChannel(self.gripper_limits, arms=ARMS)
        self._gripper: dict[str, float] = {arm: 0.0 for arm in ARMS}
        self._gripper_explicit = False
        self._last_sample: np.ndarray | None = None
        self.ticks = 0
        self.commands = 0
        self.gripper_ticks = 0
        self.rejects = 0
        self.expired = 0
        self.plan_attempts = 0
        self.plan_failures = 0
        self.space_switch_skips = 0  # 接入新计划的那一拍：space 变了，本拍不下发
        self.tick_errors = 0         # 节点 tick 里被吞掉的异常（诚实化：可见）
        self._pending_plan = None
        self._plan_seq = 0
        self.last_plan_error: str | None = None
        # precondition = 后端不在（本可同步发现）；planning = move_group 算失败；
        # timeout = 超时；bad_result = 结果解析失败。让 agent 不用猜。
        self.last_plan_error_kind: str | None = None
        # 部署侧注入：进程视角的活性 + supervisor 状态（动作图会滞后 20 s+，不够）
        self._planner_liveness: Callable[[], dict[str, Any]] | None = None
        self._planner_supervisor_status: Callable[[], dict[str, Any]] | None = None
        self.pose_schema = pose_schema(frame=self.pose_frame, control_period=self.control_period)
        self.joint_schema = joint_schema(control_period=self.control_period)

    # --- 规划后端可用性 -------------------------------------------------
    def set_planner_probes(
        self,
        *,
        liveness: Callable[[], dict[str, Any]] | None = None,
        supervisor: Callable[[], dict[str, Any]] | None = None,
    ) -> None:
        """注入"进程视角"的活性探针（由节点把 PlannerSupervisor 接进来）。

        ``liveness()`` 返回 ``{"managed": bool, "running": bool, "detail": str}``：
        只要"我们管着它、但它已经不在跑了"，就直接判不可用——不再等动作图追上来。
        """
        self._planner_liveness = liveness
        self._planner_supervisor_status = supervisor

    def planner_availability(self):
        """后端自称的可用性；没实现 ``availability()`` 的后端按 ``unknown`` 处理。"""
        from .planner_service import PlannerAvailability

        if self.planner_service is None:
            return PlannerAvailability(backend="none", state="disconnected", detail="未配置规划服务")
        liveness = self._planner_liveness_info()
        if liveness is not None and liveness.get("managed") and not liveness.get("running"):
            return PlannerAvailability(
                backend=getattr(self.planner_service, "backend", "moveit"),
                state="crashed",
                detail=liveness.get("detail") or "move_group 进程已退出（supervisor 拥有但不再存活）",
            )
        probe = getattr(self.planner_service, "availability", None)
        if probe is None:
            return PlannerAvailability(backend="unknown", state="unknown", detail="后端未实现可用性查询")
        try:
            return probe()
        except Exception as exc:  # 探测自身失败也不能让状态查询炸掉
            return PlannerAvailability(
                backend="unknown", state="unknown", detail=f"可用性探测失败：{exc}"
            )

    def _planner_liveness_info(self) -> dict[str, Any] | None:
        if self._planner_liveness is None:
            return None
        try:
            return self._planner_liveness()
        except Exception:
            return None

    def _planner_supervisor_info(self) -> dict[str, Any] | None:
        if self._planner_supervisor_status is None:
            return None
        try:
            return self._planner_supervisor_status()
        except Exception:
            return None

    @property
    def planner_ready(self) -> bool:
        return self.planner_availability().ready

    # --- 可用接口 -------------------------------------------------------
    @property
    def available_interfaces(self) -> tuple[str, ...]:
        """当前**真的能用**的接口。

        ``pose_global`` 只在规划后端就绪时出现：后端没起来时不列出来，agent 就不会
        去试一个注定失败的接口（对应 issue #21 的假可用）。
        """
        out = ["joint_linear", "pose_linear"]
        if self.planner_service is not None and self.planner_ready:
            out.append("pose_global")
        return tuple(out)

    @property
    def mode(self) -> str:
        return self._space

    def set_mode(self, space: str) -> dict[str, Any]:
        """Select which downstream channel the runtime drives.

        Normal motion commands set this implicitly (joint_linear -> joints,
        pose -> pose). It is public because a policy source replaces the agent's
        source on the joint channel and must pin the mode without issuing a command.
        """
        if space not in ("pose", "joints"):
            self.rejects += 1
            raise CommandRejected(f"mode 只能是 pose/joints，收到 {space!r}")
        self._space = space
        return self.status()

    # --- 状态机 ---------------------------------------------------------
    def arm(self, *, confirm: bool) -> dict[str, Any]:
        if not confirm:
            self.rejects += 1
            raise CommandRejected(
                "arm 需要显式 confirm=true：这是让机器人接受运动指令的开关，"
                "请先向操作员确认现场安全（人离开工作空间、急停在手边）"
            )
        missing = []
        if self.read_state is None:
            missing.append("read_state（关节反馈）")
        if self.read_pose is None:
            missing.append("read_pose（末端位姿反馈）")
        if missing:
            self.rejects += 1
            raise CommandRejected(f"缺少反馈通道，无法安全起步：{missing}")
        self.armed = True
        self.stopped = False
        return self.status()

    def disarm(self) -> dict[str, Any]:
        self.armed = False
        return self.status()

    def stop(self) -> dict[str, Any]:
        """停止下发（下游自行 DWELL/保持）；之后必须重新 arm。

        夹爪也要一起冻结：否则 re-arm 之后旧的开合斜坡会**自己继续跑**
        （真机复测 B4：stop 后 commanded 停在 42.1 mm，re-arm 后继续走到 39.1 mm）。
        """
        self._cancel_pending_plan()
        self.armed = False
        self.stopped = True
        self._plan = None
        self._hold_sample = None
        self.grippers.stop()          # 冻结两只夹爪的斜坡（阶段 -> held）
        self._gripper_explicit = False  # re-arm 后不续跑旧目标
        return self.status()

    def hold(self) -> dict[str, Any]:
        """冻结在当前输出（停止轨迹推进）。"""
        self._require_armed()
        self._cancel_pending_plan()
        self._hold_sample = self._last_sample.copy() if self._last_sample is not None else None
        self._plan = None
        self._plan_started = None
        return self.status()

    def set_gripper(
        self,
        arm: str,
        opening_m: float,
        *,
        mode: str = "position",
    ) -> dict[str, Any]:
        """设置夹爪目标（米/指）。**不会阶跃**：由 30 Hz 斜坡逐拍逼近并带接触守护。

        ``mode="position"`` 走到给定开度；``mode="contact"`` 是"闭到接触为止"，
        命中接触后只保留 ``preload_m`` 的预载。
        """
        self._require_armed()
        if arm not in ARMS:
            raise CommandRejected(f"arm 必须是 {ARMS} 之一")
        value = ensure_finite("opening_m", opening_m)
        if value < 0.0:
            raise CommandRejected("夹爪开合量必须非负（米）")
        if value > self.gripper_limits.travel_m + 1e-9:
            raise CommandRejected(
                f"gripper target {value:.4f} m exceeds the travel limit "
                f"{self.gripper_limits.travel_m:.4f} m"
            )
        try:
            self.grippers.command(arm, value, mode=mode)
        except ValueError as exc:
            raise CommandRejected(str(exc)) from exc
        self._gripper_explicit = True
        self._ensure_streaming()
        self.commands += 1
        return self.status()

    def open_gripper(self, arm: str) -> dict[str, Any]:
        self._require_armed()
        self.grippers.open(arm)
        self._gripper_explicit = True
        self._ensure_streaming()
        self.commands += 1
        return self.status()

    def close_gripper(self, arm: str, *, min_opening_m: float = 0.0) -> dict[str, Any]:
        self._require_armed()
        try:
            self.grippers.close(arm, min_opening_m=min_opening_m)
        except ValueError as exc:
            raise CommandRejected(str(exc)) from exc
        self._gripper_explicit = True
        self._ensure_streaming()
        self.commands += 1
        return self.status()

    def gripper_command(self) -> dict[str, Any]:
        """``/gripper/command`` 的载荷：归一化开度（0..1），由节点按 30 Hz 发布。

        只含收到过指令的臂（见 ``GripperChannel.downlink``）：0 是"闭合"，
        没被指挥过的夹爪出现在载荷里就会被关死。
        """
        return {"positions": self.grippers.downlink(), "travel_m": self.gripper_limits.travel_m}

    # --- ① 关节直通 -----------------------------------------------------
    def move_joints_linear(
        self,
        target: JointTarget,
        *,
        speed_scale: float = 1.0,
        duration_s: float | None = None,
        expires_s: float | None = None,
    ) -> dict[str, Any]:
        self._require_armed()
        self._cancel_pending_plan()
        scale = clamp_scale(speed_scale)
        start = self._current_joint_values()
        goal = self._joint_goal_with_gripper(np.asarray(target.positions, dtype=np.float64))
        computed = joint_duration(
            start, goal,
            joint_rad_s=self.limits.joint_rad_s,
            gripper_m_s=self.limits.gripper_m_s,
            speed_scale=scale,
        )
        duration = self._resolve_duration(computed, duration_s)
        plan = JointLinearPlan(start=start, goal=goal, duration_s=duration)
        self._start_plan(plan, expires_s=expires_s)
        self.commands += 1
        return self.status()

    # --- ② 位姿直通 -----------------------------------------------------
    def move_pose_linear(
        self,
        target: PoseTarget,
        *,
        speed_scale: float = 1.0,
        duration_s: float | None = None,
        expires_s: float | None = None,
    ) -> dict[str, Any]:
        """小范围位姿直达：直线 + slerp，远端 IK 由运控自己的 `max_command_lead` 兜底。"""
        self._require_armed()
        self._cancel_pending_plan()
        scale = clamp_scale(speed_scale)
        current = self._current_pose_map()
        measured = current.get(target.arm)
        if measured is not None:
            lead = float(np.linalg.norm(np.asarray(target.position) - np.asarray(measured.position)))
            angle = quat_angle(np.asarray(target.orientation), np.asarray(measured.orientation))
            if lead > self.pose_lead_m or angle > self.pose_lead_rad:
                self.rejects += 1
                raise CommandRejected(
                    f"位姿直通只适用于小范围：目标离当前末端 Δ={lead:.3f} m / {angle:.2f} rad，"
                    f"超过 {self.pose_lead_m} m / {self.pose_lead_rad} rad；"
                    "大范围请用 move_pose_global（IK+RRT 规划到关节）"
                )
        start = self._pose_vector(current)
        goal = start.copy()
        base = ARMS.index(target.arm) * 7
        goal[base : base + 3] = np.asarray(target.position, dtype=np.float64)
        goal[base + 3 : base + 7] = np.asarray(target.orientation, dtype=np.float64)
        computed = pose_duration(
            start, goal,
            linear_m_s=self.limits.linear_m_s,
            angular_rad_s=self.limits.angular_rad_s,
            speed_scale=scale,
        )
        duration = self._resolve_duration(computed, duration_s)
        plan = PoseLinearPlan(start=start, goal=goal, duration_s=duration)
        self._start_plan(plan, expires_s=expires_s)
        self.commands += 1
        return self.status()

    # --- ③ 位姿全局（MoveIt 规划，异步）--------------------------------
    def move_pose_global(
        self,
        target: PoseTarget,
        *,
        speed_scale: float = 1.0,
        duration_s: float | None = None,
        expires_s: float | None = None,
    ) -> dict[str, Any]:
        """大范围位姿：向 move_group 异步请求规划；结果在 tick 里非阻塞取用。

        拿到 waypoints 后按**关节空间三次多项式**重定时（不用 MoveIt 的 time_from_start），
        因此与 ①② 共用同一套限速。
        """
        self._require_armed()
        if self.planner_service is None:
            self.rejects += 1
            raise CommandRejected(
                "没有配置规划服务（MoveIt move_group），无法用全局位姿接口；"
                "请改用 move_pose_linear，或先拉起 lite_moveit2 的 move_group"
            )
        availability = self.planner_availability()
        if not availability.ready:
            self.rejects += 1
            raise CommandRejected(
                f"planner_unavailable: {availability.detail or availability.state}"
                "（全局位姿接口需要 move_group 的 /move_action；"
                "可先开 planner_autostart，或手动 ros2 launch lite_moveit2 move_group.launch.py）"
            )
        scale = clamp_scale(speed_scale)
        current = self._current_pose_map()
        if target.arm not in current:
            raise CommandRejected(
                f"{target.arm} 臂没有末端位姿反馈（read_pose），无法规划："
                "IK/规划需要真实的起始位姿"
            )
        start_q = self._current_joint_values()
        goal_pose = self._pose_vector(current)
        base = ARMS.index(target.arm) * 7
        goal_pose[base : base + 3] = np.asarray(target.position, dtype=np.float64)
        goal_pose[base + 3 : base + 7] = np.asarray(target.orientation, dtype=np.float64)

        self._cancel_pending_plan()
        self.plan_attempts += 1
        self._plan_seq += 1
        request_id = f"plan-{self._plan_seq}"
        groups = dict(self.plan_groups or {})
        group = groups.get(target.arm, f"{target.arm}_arm")
        self._pending_plan = {
            "request_id": request_id,
            "arm": target.arm,
            "goal_pose": goal_pose,
            "start_q": start_q,
            "requested_at": self.clock.now(),
            "speed_scale": scale,
            "duration_s": duration_s,
            "expires_s": expires_s,
        }
        # 规划期间不再推进旧轨迹（避免"规划和旧动作叠加"）：冻结在最后一拍
        self._plan = None
        self._plan_started = None
        self.planner_service.request(
            request_id,
            arm=target.arm,
            goal_pose=goal_pose,
            start_q=start_q,
            group=group,
            frame_id=self.pose_frame,
        )
        self.commands += 1
        return self.status()

    def poll_plan(self, now: float | None = None) -> PlanResult | None:
        """非阻塞取规划结果并接入轨迹（tick 每拍调用）。"""
        if self.planner_service is None:
            return None
        result = self.planner_service.poll()
        pending = self._pending_plan
        if result is None:
            if pending is not None:
                now = self.clock.now() if now is None else now
                if now - pending["requested_at"] > self.plan_timeout_s:
                    self.plan_failures += 1
                    self.last_plan_error = (
                        f"规划超时（>{self.plan_timeout_s:.0f} s）：{pending['request_id']}"
                    )
                    self.last_plan_error_kind = "timeout"
                    self.planner_service.cancel()
                    self._pending_plan = None
            return None
        if pending is None or result.request_id != pending["request_id"]:
            return result  # 过期结果：丢弃（可能来自被取消的请求）
        self._pending_plan = None
        if not result.ok or result.waypoints is None:
            self.plan_failures += 1
            self.last_plan_error = result.reason or "规划失败"
            # 后端在自己的 request() 里发现前置条件不满足 → 归为 precondition
            self.last_plan_error_kind = (
                "precondition" if not self.planner_availability().ready else "planning"
            )
            return result
        self.last_plan_error = None
        self.last_plan_error_kind = None
        waypoints = np.asarray(result.waypoints, dtype=np.float64)
        if waypoints.ndim != 2 or waypoints.shape[1] != ARM_DIM:
            self.plan_failures += 1
            self.last_plan_error = f"规划结果维度异常：{waypoints.shape}"
            self.last_plan_error_kind = "bad_result"
            return result
        full = self._extend_path_with_gripper(waypoints)
        computed = cubic_path_duration(
            full,
            joint_rad_s=self.limits.joint_rad_s,
            gripper_m_s=self.limits.gripper_m_s,
            speed_scale=pending["speed_scale"],
        )
        try:
            duration = self._resolve_duration(computed, pending["duration_s"])
        except CommandRejected as exc:
            self.plan_failures += 1
            self.last_plan_error = str(exc)
            self.last_plan_error_kind = "bad_result"
            return result
        self._start_plan(
            JointCubicPathPlan(waypoints=full, duration_s=duration),
            expires_s=pending["expires_s"],
        )
        return result

    # --- 每拍推进 -------------------------------------------------------
    def step_pose(self, now: float) -> np.ndarray | None:
        if self._space != "pose":
            return None
        return self._step(now, "pose", POSE_DIM)

    def step_joints(self, now: float) -> np.ndarray | None:
        if self._space != "joints":
            return None
        return self._step(now, "joints", JOINT_DIM)

    def pose_meta(self) -> dict[str, Any]:
        if self._space != "pose":
            return {}
        return {"gripper": {arm: self.grippers.commanded(arm) for arm in ARMS}}

    # --- 状态 -----------------------------------------------------------
    def status(self) -> dict[str, Any]:
        now = self.clock.now()
        plan = self._plan
        progress = None
        remaining = None
        if plan is not None and self._plan_started is not None:
            elapsed = max(0.0, now - self._plan_started)
            progress = min(1.0, elapsed / plan.duration_s)
            remaining = max(0.0, plan.duration_s - elapsed)
        poses: dict[str, Any] = {}
        current = self._current_pose_map() or {}
        for arm in ARMS:
            pose = current.get(arm)
            poses[arm] = None if pose is None else {
                "position": [float(v) for v in pose.position],
                "orientation": [float(v) for v in pose.orientation],
            }
        return {
            "armed": self.armed,
            "stopped": self.stopped,
            "mode": self._space,
            "pose_frame": self.pose_frame,
            "interfaces": list(self.available_interfaces),
            "limits": {
                "linear_m_s": self.limits.linear_m_s,
                "angular_rad_s": self.limits.angular_rad_s,
                "joint_rad_s": self.limits.joint_rad_s,
                "gripper_m_s": self.limits.gripper_m_s,
                "max_duration_s": self.max_duration_s,
            },
            "plan": None if plan is None else {
                **plan.describe(),
                "elapsed_s": None if self._plan_started is None else max(0.0, now - self._plan_started),
                "progress": progress,
                "remaining_s": remaining,
                "expires_in_s": None if self._expires_at is None else max(0.0, self._expires_at - now),
            },
            "planning": None if self._pending_plan is None else {
                "request_id": self._pending_plan["request_id"],
                "arm": self._pending_plan["arm"],
                "elapsed_s": max(0.0, now - self._pending_plan["requested_at"]),
                "timeout_s": self.plan_timeout_s,
            },
            "planner": {
                **self.planner_availability().to_dict(),
                "error_kind": self.last_plan_error_kind,
                "supervisor": self._planner_supervisor_info(),
            },
            "last_plan_error": self.last_plan_error,
            "last_plan_error_kind": self.last_plan_error_kind,
            "current_pose": poses,
            "gripper_m": dict(self._gripper),
            "grippers": self.grippers.status(),
            "gripper_travel_m": self.gripper_limits.travel_m,
            "counters": {
                "ticks": self.ticks,
                "commands": self.commands,
                "rejects": self.rejects,
                "expired": self.expired,
                "plan_attempts": self.plan_attempts,
                "plan_failures": self.plan_failures,
                "space_switch_skips": self.space_switch_skips,
                "tick_errors": self.tick_errors,
            },
        }

    # --- 内部 -----------------------------------------------------------
    def _step(self, now: float, space: str, dim: int) -> np.ndarray | None:
        if not self.armed or self.stopped:
            return None
        # 夹爪不参与臂的轨迹：每拍独立推进（限速斜坡 + 接触守护），
        # 否则"只给夹爪、不动臂"的指令会被下面的 return None 吃掉。
        self._advance_gripper(now)
        return self._with_live_gripper(self._step_arm(now, space, dim), space)

    def _step_arm(self, now: float, space: str, dim: int) -> np.ndarray | None:
        """臂的轨迹推进（夹爪分量由 :meth:`_with_live_gripper` 每拍覆盖）。"""
        self.poll_plan(now)
        self.ticks += 1
        if self._space != space:
            # 这一拍恰好接入了新计划（例如位姿调用拿到了关节轨迹）：space 变了，
            # 采样维度与调用方的 schema 不符。丢掉这一拍，下一拍由仲裁器换源。
            self.space_switch_skips += 1
            return None
        plan = self._plan
        if plan is None:
            # 到位/冻结后仍按 30 Hz 重发（否则下游 60 ms 超时会 DWELL）
            return None if self._hold_sample is None else self._hold_sample.copy()

        if self._expires_at is not None and now >= self._expires_at:
            self.expired += 1
            self._hold_sample = (
                self._last_sample.copy() if self._last_sample is not None else plan.sample(0.0).copy()
            )
            self._plan = None
            self._plan_started = None
            self._expires_at = None
            return self._hold_sample.copy()

        started = self._plan_started if self._plan_started is not None else now
        s = 0.0 if plan.duration_s <= 0 else (now - started) / plan.duration_s
        sample = np.asarray(plan.sample(max(0.0, min(1.0, s))), dtype=np.float64)
        self._last_sample = sample.copy()
        if s >= 1.0:
            self._plan = None
            self._plan_started = None
            self._hold_sample = sample.copy()
        return sample

    def _gripper_feedback_from_joints(self) -> Mapping[str, Any] | None:
        """没有专用夹爪反馈时，用 16 维关节反馈里的位置（effort 未知）。"""
        if self.read_state is None:
            return None
        try:
            state = self.read_state()
        except Exception:
            return None
        if state is None:
            return None
        values = np.asarray(state, dtype=np.float64).reshape(-1)
        if values.shape[0] != JOINT_DIM:
            return None
        return {
            name.removesuffix("_gripper"): {"position": float(values[ARM_DIM + i])}
            for i, name in enumerate(GRIPPER_NAMES)
        }

    def _with_live_gripper(self, sample: np.ndarray | None, space: str) -> np.ndarray | None:
        """关节帧的夹爪分量每拍取斜坡当前值：轨迹里烤进去的终值不算数。"""
        if sample is None or space != "joints" or sample.shape[0] != JOINT_DIM:
            return sample
        out = sample.copy()
        for i, name in enumerate(GRIPPER_NAMES):
            out[ARM_DIM + i] = self.grippers.commanded(name.removesuffix("_gripper"))
        self._last_sample = out.copy()
        self._hold_sample = out.copy() if self._hold_sample is not None else self._hold_sample
        return out

    def _ensure_streaming(self) -> None:
        """夹爪动作时必须让**臂的目标流继续出帧**。

        夹爪内容走 ``/gripper/command``（gripper_node → 运控），但运控只有在持续
        收到目标（Running）时才会把 16 轴帧发给桥；只改夹爪、不动臂时目标流一停，
        桥 60~200 ms 就判"活跃源超时"进 SAFE_HOLD，夹爪命令**整段不生效**
        （2026-12-02 实机：左手夹爪里放着方块，close/open 全部无位移、无 effort）。
        所以这里用当前位姿/关节填一个 hold 样本，让 step_* 继续返回帧。
        """
        if self._hold_sample is not None:
            return
        try:
            if self._space == "pose":
                self._hold_sample = self._pose_vector(self._current_pose_map())
            else:
                self._hold_sample = self._current_joint_values()
        except CommandRejected:
            pass

    def _advance_gripper(self, now: float) -> None:
        feedback = None
        if self.read_gripper is not None:
            try:
                feedback = self.read_gripper()
            except Exception:  # 反馈读取失败 → 退回关节反馈，再不行就冻结
                feedback = None
        if feedback is None:
            feedback = self._gripper_feedback_from_joints()
        previous = dict(self._gripper)
        self.grippers.tick(now, feedback, dt=self.control_period)
        for arm in ARMS:
            self._gripper[arm] = self.grippers.commanded(arm)
        if self._gripper != previous:
            self.gripper_ticks += 1

    def _start_plan(self, plan, *, expires_s: float | None) -> None:
        self._space = "joints" if plan.output_space == "joints" else "pose"
        if plan.output_space == "joints":
            self._space = "joints"
        else:
            self._space = "pose"
        self._plan = plan
        self._plan_started = self.clock.now()
        self._expires_at = (
            None if expires_s is None else self.clock.now() + float(expires_s)
        )
        self._hold_sample = None

    def _resolve_duration(self, computed: float, requested: float | None) -> float:
        duration = computed if requested is None else max(float(requested), computed)
        if not (math.isfinite(duration) and duration > 0):
            raise CommandRejected(f"轨迹时长非法：{duration!r}")
        if duration > self.max_duration_s:
            self.rejects += 1
            raise CommandRejected(
                f"轨迹预计需要 {duration:.1f} s，超过上限 {self.max_duration_s:.0f} s："
                "请分段下达，或提高限速（部署侧配置）"
            )
        return duration

    def _cancel_pending_plan(self) -> None:
        if self._pending_plan is None:
            return
        self._pending_plan = None
        if self.planner_service is not None:
            self.planner_service.cancel()

    def _require_armed(self) -> None:
        if not self.armed or self.stopped:
            self.rejects += 1
            raise CommandRejected("尚未 arm：请先 capabilities 检查并用 arm(confirm=true) 打开运动开关")

    def _joint_goal_with_gripper(self, goal: np.ndarray) -> np.ndarray:
        out = goal.copy()
        if self._gripper_explicit:
            for i, name in enumerate(GRIPPER_NAMES):
                # 取斜坡的**当前指令值**，不是终点：夹爪由自己的限速通道推进
                out[ARM_DIM + i] = self.grippers.commanded(name.removesuffix("_gripper"))
        return out

    def _current_joint_values(self) -> np.ndarray:
        state = self.read_state() if self.read_state is not None else None
        if state is None:
            raise CommandRejected("没有关节反馈（read_state 返回 None），无法生成关节轨迹")
        values = np.asarray(state, dtype=np.float64).reshape(-1)
        if values.shape[0] == JOINT_DIM:
            out = values.copy()
        elif values.shape[0] == ARM_DIM:
            grip = [self._gripper[name.removesuffix("_gripper")] for name in GRIPPER_NAMES]
            out = np.concatenate([values, np.asarray(grip, dtype=np.float64)])
        else:
            raise CommandRejected(
                f"关节反馈维度 {values.shape[0]} 不是 {ARM_DIM} 或 {JOINT_DIM}：请检查 /joint_states 来源"
            )
        if self._gripper_explicit:
            for i, name in enumerate(GRIPPER_NAMES):
                out[ARM_DIM + i] = self.grippers.commanded(name.removesuffix("_gripper"))
        return out

    def _current_pose_map(self) -> dict[str, PoseTarget]:
        if self.read_pose is None:
            return {}
        return dict(self.read_pose() or {})

    def _pose_vector(self, poses: Mapping[str, PoseTarget] | None) -> np.ndarray:
        poses = poses or {}
        out = np.empty(POSE_DIM, dtype=np.float64)
        for i, arm in enumerate(ARMS):
            pose = poses.get(arm)
            if pose is None:
                raise CommandRejected(
                    f"{arm} 臂没有末端位姿反馈，无法生成位姿轨迹："
                    "请检查 TF（world_root → *_gripper_tip_*）"
                )
            out[i * 7 : i * 7 + 3] = np.asarray(pose.position, dtype=np.float64)
            out[i * 7 + 3 : i * 7 + 7] = np.asarray(pose.orientation, dtype=np.float64)
        return out

    def _extend_path_with_gripper(self, path: np.ndarray) -> np.ndarray:
        """RRT 在 14 维（臂）里规划；拼回 16 维时夹爪按"当前 → 指令"线性过渡。"""
        current = self._current_joint_values()[ARM_DIM:]
        goal = np.asarray(
            [self.grippers.commanded(name.removesuffix("_gripper")) for name in GRIPPER_NAMES],
            dtype=np.float64,
        )
        grip = current + (goal - current) * np.linspace(0.0, 1.0, path.shape[0])[:, None]
        return np.column_stack([path, grip])
