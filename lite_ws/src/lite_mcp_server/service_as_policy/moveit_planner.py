"""MoveIt2 规划后端：``/move_action``（MoveGroup action）+ ``plan_only=true``。

非阻塞的关键：全过程都是 future 回调——
``send_goal_async`` → goal accepted → ``get_result_async`` → 结果进线程安全队列；
控制循环只在 :meth:`poll` 里取一次队列。**任何回调里都不 sleep、不 spin_until_future_complete。**

约束：
* ``planning_options.plan_only = True``：只规划不执行（执行由我们的 30 Hz 流负责）；
* 只规划 **单臂 group**（``left_arm`` / ``right_arm``，与 SRDF 一致），另一臂由
  session 用实测关节值补齐；
* 从 ``planned_trajectory.joint_trajectory`` 取 waypoints，**时间基准交给我们的
  三次多项式重定时**（不用 MoveIt 的 ``time_from_start``）。
"""

from __future__ import annotations

import threading
import time
from collections import deque
from typing import Any, Mapping

import numpy as np

from .planner_service import PlannerAvailability, PlanResult


class MoveItPlanner:
    """rclpy 版规划客户端（rclpy/moveit_msgs 在构造函数里 import）。"""

    def __init__(
        self,
        node: Any,
        *,
        action_name: str = "/move_action",
        tip_links: Mapping[str, str] | None = None,
        groups: Mapping[str, str] | None = None,
        planning_time_s: float = 3.0,
        attempts: int = 3,
        velocity_scaling: float = 0.2,
        position_tol_m: float = 0.01,
        orientation_tol_rad: float = 0.05,
        goal_accept_timeout_s: float = 1.0,
    ) -> None:
        from moveit_msgs.action import MoveGroup
        from rclpy.action import ActionClient

        self._MoveGroup = MoveGroup
        self._node = node
        self._action_name = action_name
        self._client = ActionClient(node, MoveGroup, action_name)
        self._tips = dict(
            tip_links
            or {"left": "left_gripper_tip_middle_link", "right": "right_gripper_tip_middle_link"}
        )
        self._groups = dict(groups or {"left": "left_arm", "right": "right_arm"})
        self._planning_time = float(planning_time_s)
        self._attempts = int(attempts)
        self._vel = float(velocity_scaling)
        self._pos_tol = float(position_tol_m)
        self._ori_tol = float(orientation_tol_rad)
        # goal 是否被受理要在 1 s 内知道：动作图会在服务端死后继续报 ready 20 s+（实测），
        # 光靠 plan_timeout_s 等 10 s 报"规划超时"会把锅甩给规划器。
        self._goal_accept_timeout_s = float(goal_accept_timeout_s)
        self._goal_sent_at: float | None = None

        self._lock = threading.Lock()
        self._results: deque[PlanResult] = deque(maxlen=8)
        self._goal_handle = None
        self._request_id: str | None = None
        self.requests = 0
        self.failures = 0
        self.last_error = ""

        # --- 可用性（诚实化的来源）-------------------------------------
        self._availability = PlannerAvailability(
            backend="moveit", state="unknown", detail="尚未探测"
        )
        self._probed_at: float | None = None
        self._last_state: str | None = None

    # --- 可用性 ---------------------------------------------------------
    def availability(self) -> PlannerAvailability:
        """非阻塞探测 ``/move_action`` 是否可发现（图查询，开销很小）。

        没有 move_group 时，这里立刻返回 ``unavailable``，让上层能在**调用返回前**
        就拒绝，而不是把失败塞进异步队列。
        """
        try:
            ready = bool(self._client.server_is_ready())
        except Exception as exc:  # 图/上下文异常也算不可用，但不编造就绪
            self._set_availability("unavailable", f"探测 /move_action 失败：{exc}")
            return self._availability
        if ready:
            self._set_availability("ready", "")
        else:
            self._set_availability(
                "unavailable",
                f"{self._action_name} 上没有 move_group 的 action server"
                "（move_group 未启动，或没装 moveit_ros_move_group）",
            )
        return self._availability

    def wait_until_ready(self, timeout_s: float) -> PlannerAvailability:
        """启动/拉起时用：阻塞等到 action server 可发现，或超时。"""
        deadline = time.monotonic() + max(0.0, float(timeout_s))
        while True:
            availability = self.availability()
            if availability.ready or time.monotonic() >= deadline:
                return availability
            time.sleep(0.2)

    def _set_availability(self, state: str, detail: str) -> None:
        self._probed_at = time.monotonic()
        self._availability = PlannerAvailability(
            backend="moveit", state=state, detail=detail, checked_at=self._probed_at
        )
        if self._last_state != state:
            if state == "ready" and self._last_state is not None:
                # 后端恢复：旧的失败原因不该继续显示，否则 agent 会一直以为坏的
                self.last_error = ""
            self._last_state = state

    # --- PlannerService -------------------------------------------------
    def request(
        self,
        request_id: str,
        *,
        arm: str,
        goal_pose: np.ndarray,
        start_q: np.ndarray,
        group: str,
        frame_id: str,
    ) -> None:
        availability = self.availability()
        if not availability.ready:
            self._finish(PlanResult(request_id, False, reason=availability.detail))
            return
        go = self._build_goal(arm=arm, goal_pose=goal_pose, group=group, frame_id=frame_id)
        self._request_id = request_id
        self.requests += 1
        self._goal_sent_at = time.monotonic()
        future = self._client.send_goal_async(go)
        future.add_done_callback(lambda fut: self._on_goal(fut, arm=arm, start_q=start_q))

    def cancel(self) -> None:
        handle = self._goal_handle
        if handle is not None:
            handle.cancel_goal_async()
        self._goal_handle = None

    def poll(self) -> PlanResult | None:
        self._check_goal_acceptance()
        with self._lock:
            return self._results.popleft() if self._results else None

    def _check_goal_acceptance(self) -> None:
        """goal 发出去却没人受理（服务端已死/图是旧的）→ 立刻失败，不要等规划超时。"""
        sent_at = self._goal_sent_at
        if sent_at is None or self._goal_handle is not None:
            return
        if time.monotonic() - sent_at <= self._goal_accept_timeout_s:
            return
        self._goal_sent_at = None
        self._finish(
            PlanResult(
                self._request_id or "?",
                False,
                reason=(
                    f"move_group 未在 {self._goal_accept_timeout_s:.1f} s 内受理 goal"
                    "（服务端可能已退出，动作图滞后）"
                ),
            )
        )

    # --- 回调链（都在 executor 线程里，必须快）--------------------------
    def _on_goal(self, future, *, arm: str, start_q: np.ndarray) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:  # 网络/序列化异常
            self._finish(PlanResult(self._request_id or "?", False, reason=f"发送规划请求失败：{exc}"))
            return
        self._goal_sent_at = None
        if goal_handle is None or not goal_handle.accepted:
            self._finish(PlanResult(self._request_id or "?", False, reason="move_group 拒绝了规划请求"))
            return
        self._goal_handle = goal_handle
        goal_handle.get_result_async().add_done_callback(
            lambda fut: self._on_result(fut, arm=arm, start_q=start_q)
        )

    def _on_result(self, future, *, arm: str, start_q: np.ndarray) -> None:
        request_id = self._request_id or "?"
        try:
            wrapped = future.result()
        except Exception as exc:
            self._finish(PlanResult(request_id, False, reason=f"规划结果回调失败：{exc}"))
            return
        result = wrapped.result
        error_code = int(getattr(getattr(result, "error_code", None), "val", -1))
        if error_code != 1:  # moveit_msgs/MoveItErrorCodes.SUCCESS
            self._finish(
                PlanResult(request_id, False, reason=f"move_group 规划失败（error_code={error_code}）")
            )
            return
        try:
            self._finish(
                self._extract(request_id, result, arm=arm, start_q=start_q)
            )
        except Exception as exc:
            self._finish(PlanResult(request_id, False, reason=f"解析规划轨迹失败：{exc}"))

    # --- 内部 -----------------------------------------------------------
    def _finish(self, result: PlanResult) -> None:
        self._goal_sent_at = None
        if not result.ok:
            self.failures += 1
            self.last_error = result.reason
        self._goal_handle = None
        with self._lock:
            self._results.append(result)

    def _build_goal(self, *, arm: str, goal_pose: np.ndarray, group: str, frame_id: str):
        from geometry_msgs.msg import Pose
        from moveit_msgs.msg import (
            BoundingVolume,
            Constraints,
            OrientationConstraint,
            PositionConstraint,
        )
        from shape_msgs.msg import SolidPrimitive

        pose = np.asarray(goal_pose, dtype=np.float64).reshape(-1)
        base = 0 if arm == "left" else 7
        position = pose[base : base + 3]
        quat = pose[base + 3 : base + 7]
        norm = float(np.linalg.norm(quat))
        if norm <= 0:
            raise ValueError("目标四元数模为 0")
        quat = quat / norm

        goal = self._MoveGroup.Goal()
        req = goal.request
        req.group_name = group
        req.num_planning_attempts = self._attempts
        req.allowed_planning_time = self._planning_time
        req.max_velocity_scaling_factor = self._vel
        req.max_acceleration_scaling_factor = self._vel
        req.start_state.is_diff = True  # 用当前状态作为起点

        target = Pose()
        target.position.x, target.position.y, target.position.z = (float(v) for v in position)
        target.orientation.x, target.orientation.y = float(quat[0]), float(quat[1])
        target.orientation.z, target.orientation.w = float(quat[2]), float(quat[3])

        constraints = Constraints()
        region = BoundingVolume()
        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [float(self._pos_tol)]
        region.primitives.append(sphere)
        region.primitive_poses.append(target)
        pc = PositionConstraint()
        pc.header.frame_id = frame_id
        pc.link_name = self._tips[arm]
        pc.target_point_offset.x = pc.target_point_offset.y = pc.target_point_offset.z = 0.0
        pc.constraint_region = region
        pc.weight = 1.0
        constraints.position_constraints.append(pc)

        oc = OrientationConstraint()
        oc.header.frame_id = frame_id
        oc.link_name = self._tips[arm]
        oc.orientation = target.orientation
        oc.absolute_x_axis_tolerance = self._ori_tol
        oc.absolute_y_axis_tolerance = self._ori_tol
        oc.absolute_z_axis_tolerance = self._ori_tol
        oc.weight = 1.0
        constraints.orientation_constraints.append(oc)

        req.goal_constraints.append(constraints)
        goal.planning_options.plan_only = True  # 只规划，不执行
        return goal

    def _extract(self, request_id: str, result, *, arm: str, start_q: np.ndarray) -> PlanResult:
        """把 MoveIt 的单臂轨迹拼成 14 维 waypoints（另一臂保持 starting state）。"""
        from .schema import JOINT_NAMES

        jt = result.planned_trajectory.joint_trajectory
        names = list(jt.joint_names)
        points = list(jt.points)
        if not names:
            return PlanResult(request_id, False, reason="规划结果没有关节名")
        if len(points) < 2:
            return PlanResult(request_id, False, reason="规划结果点数不足（<2）")

        index_of = {name: i for i, name in enumerate(JOINT_NAMES)}
        unknown = [name for name in names if name not in index_of]
        if unknown:
            return PlanResult(request_id, False, reason=f"规划结果含未知关节名：{unknown}")

        base = 0 if arm == "left" else 7
        expected = set(JOINT_NAMES[base : base + 7])
        if set(names) != expected:
            return PlanResult(
                request_id,
                False,
                reason=f"规划轨迹的关节 {sorted(names)} 与被规划的 {arm} 臂不匹配",
            )

        start = np.asarray(start_q, dtype=np.float64).reshape(-1)[:14].copy()
        waypoints = np.tile(start, (len(points), 1))
        for row, point in enumerate(points):
            for name, value in zip(names, point.positions):
                waypoints[row, index_of[name]] = float(value)

        duration = None
        tfs = getattr(points[-1], "time_from_start", None)
        if tfs is not None:
            duration = float(tfs.sec) + float(getattr(tfs, "nanosec", 0)) * 1e-9
        return PlanResult(request_id=request_id, ok=True, waypoints=waypoints, duration_s=duration)
