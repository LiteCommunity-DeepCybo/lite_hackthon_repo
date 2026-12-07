"""夹爪：限速斜坡 + 接触/卡死守护（纯逻辑，零 ROS）。

背景（issue #4）
----------------
旧实现把"目标开度"直接塞进 30 Hz 目标流：一帧之内从 0 跳到 47 mm。
运控层对夹爪用的是**位置阻抗 + 力矩上限**（``gripper_kp=20 N/m``、
``gripper_torque_limit=0.25 N·m``），位置阶跃会被它当成"误差 47 mm"去猛压，
接触瞬间的冲击落在 3D 打印件上 —— 反馈里就是"开合太快、压坏结构"。

设计依据（全部来自运控层既有实现，不新增下行通道）
--------------------------------------------------
* 夹爪的**唯一**有效入口是 ``/gripper/command``（``sensor_msgs/JointState``，
  归一化 0..1），由 ``gripper_node`` 换算成米、以 50 Hz 发布到
  ``/lite_move_controller/gripper_command``，运控层主节点再并进 16 轴帧。
  ``MoveTarget.gripper`` 字段这条路径在运控层**没有被消费**（见 PR 说明）。
* 反馈来自 ``/joint_states``（位置 + effort）或 ``MoveStatus``
  （``q_measured`` / ``tau_measured``），都是运控层已经发布的量。

三条不变量
----------
1. **永不阶跃**：每拍位移受 ``max_speed`` 与 ``max_accel`` 双重限制。
2. **永不持续顶**：判定接触/卡死后，指令立刻退回实测值（接触模式下只保留
   ``preload`` 级别的预载），绝不让目标停在硬限位上。
3. **反馈不新鲜就不动**：反馈超龄时冻结指令，而不是闭眼继续推。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping


@dataclass(frozen=True)
class GripperLimits:
    """夹爪的运动学与守护阈值（全部 SI：米 / 秒 / N·m）。"""

    travel_m: float = 0.047  # 单指行程（URDF prismatic 上限）
    # 下面的默认值是**按 lite 真机标定过**的（issue #26，2026-12-02 实测）：
    # 默认 10 mm/s 时实测滞后就有 1.5~2 mm，配 1.5 mm 的阈值会在正常起步阶段误判"被挡住"。
    max_speed_m_s: float = 0.005  # 张开/一般移动的上限（全行程约 9.4 s）
    close_speed_m_s: float = 0.003  # 闭合更慢：接触判据需要时间分辨率
    max_accel_m_s2: float = 0.10  # 起停不超过这个加速度
    # 接触判据用"跟随滞后"而不是"实测没动"：限速斜坡每拍只走 0.2~0.3 mm，
    # 用绝对位移阈值会在正常加速段误判（干跑实测过）。滞后随接触单调增长。
    contact_lag_m: float = 0.004  # 指令领先实测多少（4 mm）算被挡（真机标定值）
    stall_ticks: int = 8  # 连续多少拍超过滞后阈值算接触/卡死（配 4 mm 用 8 拍）
    # 起步宽限：新指令后的前 N 拍不判接触/力矩。实机起步有 1~2 拍跟随延迟、
    # effort 也会尖到接近上限，这段的"异常"是正常的（issue #18）。
    startup_grace_ticks: int = 30
    # |effort| 阈值：**只在闭合方向**作为接触/中止证据；张开方向顶着闭合限位的保持力矩是正常现象，
    # 不能据此判失败（issue #24 / #26）。
    #
    # ⚠️ effort 的物理含义（2026-12-03 真机核对，issue #28）：
    #   本字段来自**电机转矩**，而电机与夹爪之间是**齿轮齿条传动**，齿条摩擦/背隙会引入
    #   额外阻力，所以它不是"夹持力"的标定值：实测空载闭合端 tau ≈ 0.44~0.47 N·m、
    #   全开端也有 ≈ 0.28 N·m（而运控标称力矩上限是 0.25）。因此这里**只把 effort 当硬兜底**
    #   （默认 0.6 N·m，约为空载读数的 1.3 倍），接触判定以机械滞后为主；
    #   要做真正的夹持力控制，需要先标定"电机转矩 → 指端力"，那是另一件事。
    effort_cap: float = 0.6
    preload_m: float = 0.0006  # 接触后的预载（0.6 mm），超过 effort_cap 即卸掉
    # held 判据：接触开度超过这个值才算夹到物体（空夹会停在两指互抵/机械终点）。
    # 2026-12-03 S100 复测：空载闭合终点实测左 1.4 mm / 右 1.0 mm，旧 4 mm 阈值下 held=false
    # 正确；PR #13 真机评论里"右爪 4.68 mm 且 held=true"**未复现**，判定为误报
    # （可能爪内有物、或记录的是 commanded 而非 measured），故默认值保持 4 mm；
    # 仅保留该参数，供不同装配/夹爪按"该臂空载终点 + 2 mm"标定。
    held_min_m: float = 0.004
    feedback_max_age_s: float = 0.25  # 反馈超龄就不推进
    follow_tol_m: float = 0.0005  # 认为"到位"的跟随误差

    def __post_init__(self) -> None:
        if self.travel_m <= 0:
            raise ValueError("travel_m 必须为正")
        if self.max_speed_m_s <= 0 or self.close_speed_m_s <= 0:
            raise ValueError("速度上限必须为正")
        if self.max_accel_m_s2 <= 0:
            raise ValueError("加速度上限必须为正")
        if self.stall_ticks < 1:
            raise ValueError("stall_ticks 至少为 1")
        if self.startup_grace_ticks < 0:
            raise ValueError("startup_grace_ticks 不能为负")
        if self.contact_lag_m <= 0:
            raise ValueError("contact_lag_m 必须为正")
        if not (0 <= self.held_min_m < self.travel_m):
            raise ValueError("held_min_m 必须落在 [0, travel_m)")
        if not (0 <= self.effort_cap):
            raise ValueError("effort_cap 必须非负")
        if not (0 <= self.preload_m < self.travel_m):
            raise ValueError("preload_m 必须落在 [0, travel_m)")
        if self.feedback_max_age_s <= 0:
            raise ValueError("feedback_max_age_s 必须为正")


@dataclass(frozen=True)
class GripperFeedback:
    position_m: float
    effort: float | None = None
    age_s: float | None = None

    @classmethod
    def from_mapping(cls, data: Mapping[str, Any]) -> GripperFeedback:
        return cls(
            position_m=float(data["position"] if "position" in data else data["position_m"]),
            effort=None if data.get("effort") is None else float(data["effort"]),
            age_s=None if data.get("age_s") is None else float(data["age_s"]),
        )


@dataclass
class GripperState:
    mode: str = "idle"
    phase: str = "idle"
    target_m: float = 0.0
    commanded_m: float = 0.0
    measured_m: float | None = None
    effort: float | None = None
    contact_m: float | None = None
    contact_cause: str | None = None  # 接触是怎么判到的（滞后 / 力矩）
    effort_note: str | None = None  # 张开方向力矩偏高：记录但不判失败
    preload_released: bool = False  # 预载因力矩超限被撤掉（但仍算接触）
    held: bool = False
    aborted: str | None = None

    @property
    def contact_gap_m(self) -> float | None:
        """接触瞬间的两指尖间距（= 2 × 单指行程量），现场更习惯用它判断物体宽度。"""
        return None if self.contact_m is None else 2.0 * self.contact_m

    def to_dict(self) -> dict[str, Any]:
        return {
            "mode": self.mode,
            "phase": self.phase,
            "target_m": round(self.target_m, 5),
            "commanded_m": round(self.commanded_m, 5),
            "measured_m": None if self.measured_m is None else round(self.measured_m, 5),
            "effort": None if self.effort is None else round(self.effort, 4),
            "contact_m": None if self.contact_m is None else round(self.contact_m, 5),
            "contact_gap_m": None if self.contact_gap_m is None else round(self.contact_gap_m, 5),
            "contact_cause": self.contact_cause,
            "effort_note": self.effort_note,
            "preload_released": self.preload_released,
            "held": self.held,
            "aborted": self.aborted,
        }


class _Arm:
    """单只夹爪的斜坡状态机。"""

    def __init__(self, limits: GripperLimits) -> None:
        self.limits = limits
        self.state = GripperState()
        self.velocity = 0.0
        self._prev_measured: float | None = None
        self._still = 0
        self._active = False
        self._initialized = False
        self._anchor_pending = False
        self._grace = 0
        self._settle = 0

    # --- 指令 -----------------------------------------------------------
    def command(self, target_m: float, mode: str, start_m: float | None) -> None:
        limits = self.limits
        if mode not in ("position", "contact"):
            raise ValueError(f"unknown gripper mode {mode!r} (position | contact)")
        target = _finite("opening_m", target_m)
        if not (0.0 <= target <= limits.travel_m):
            raise ValueError(
                f"gripper target {target:.4f} m is outside the travel range "
                f"[0, {limits.travel_m:.4f}] m"
            )
        # 起点：动过就从**上一条指令**接着走（避免每次新指令都回跳到滞后的实测）；
        # 第一次用且没有实测 → 先锚在 0 并等第一帧反馈，绝不直接跳到 target。
        if self._initialized:
            start = self.state.commanded_m
            self._anchor_pending = False
        elif start_m is not None:
            start = start_m
            self._anchor_pending = False
        else:
            start = self.state.commanded_m
            self._anchor_pending = True
        self.state = GripperState(
            mode=mode,
            phase="moving",
            target_m=target,
            commanded_m=min(max(start, 0.0), limits.travel_m),
        )
        self._initialized = True
        self.velocity = 0.0
        self._still = 0
        self._settle = 0
        self._grace = limits.startup_grace_ticks
        self._active = True

    def stop(self) -> None:
        self._active = False
        self.velocity = 0.0
        if self.state.phase == "moving":
            self.state.phase = "held"

    # --- 每拍 -----------------------------------------------------------
    def tick(self, now: float, dt: float, feedback: GripperFeedback | None) -> None:
        if not self._active:
            return
        limits = self.limits
        st = self.state
        if feedback is None:
            st.phase = "no_feedback"
            return
        if feedback.age_s is not None and feedback.age_s > limits.feedback_max_age_s:
            st.phase = "stale_feedback"
            st.measured_m = feedback.position_m
            return  # 不推进：宁可不夹，也不闭眼压
        st.measured_m = feedback.position_m
        st.effort = feedback.effort
        if self._anchor_pending:
            # 第一次拿到反馈：以实测为锚，这一拍不推进（否则就是一次阶跃）
            st.commanded_m = min(max(feedback.position_m, 0.0), limits.travel_m)
            self.velocity = 0.0
            self._anchor_pending = False
            self._prev_measured = feedback.position_m
            return

        if st.phase in ("contact", "aborted", "done"):
            self._hold_or_release(feedback)
            return

        self._advance(dt)
        if self._grace > 0:
            # 起步宽限：只推进，不判接触/力矩；把滞后计数清掉避免"欠账"
            self._grace -= 1
            self._still = 0
        else:
            self._guard(feedback)
        if abs(st.commanded_m - st.target_m) < 1e-6:
            if abs(st.target_m - feedback.position_m) <= limits.follow_tol_m:
                st.phase = "done"
                self.velocity = 0.0
                self._active = False
                return
            # 指令已到目标、实测却差一截：机械终点 / 被物体挡住。
            # 真机（2026-12-03）：右爪空载停在 4.68 mm、左爪 1.41 mm；effort 0.225 又低于阈值，
            # 只靠力矩/滞后会一直卡在 moving —— 这里按模式收尾。
            self._settle += 1
            if self._settle >= limits.stall_ticks:
                cause = (f"endpoint {feedback.position_m * 1000:.1f} mm "
                         f"!= target {st.target_m * 1000:.1f} mm")
                if st.mode == "contact":
                    self._contact(feedback, cause=cause)
                else:
                    self._abort(feedback, cause)
            return
        self._settle = 0

    # --- 内部 -----------------------------------------------------------
    def _speed(self) -> float:
        st = self.state
        return (
            self.limits.close_speed_m_s
            if st.mode == "contact" or st.target_m < st.commanded_m
            else self.limits.max_speed_m_s
        )

    def _advance(self, dt: float) -> None:
        limits = self.limits
        st = self.state
        if dt <= 0:
            return
        err = st.target_m - st.commanded_m
        want = max(-self._speed(), min(self._speed(), err / dt))
        dv = max(-limits.max_accel_m_s2 * dt, min(limits.max_accel_m_s2 * dt, want - self.velocity))
        self.velocity = max(-self._speed(), min(self._speed(), self.velocity + dv))
        st.commanded_m = min(max(st.commanded_m + self.velocity * dt, 0.0), limits.travel_m)
        if (err > 0 and st.commanded_m >= st.target_m) or (err < 0 and st.commanded_m <= st.target_m):
            st.commanded_m = st.target_m
            self.velocity = 0.0

    def _guard(self, feedback: GripperFeedback) -> None:
        """跟随滞后（接触/卡死）与力矩两条守护；命中即退回实测，绝不持续顶。"""
        limits = self.limits
        st = self.state

        closing = st.target_m < st.commanded_m - 1e-9
        if feedback.effort is not None and abs(feedback.effort) > limits.effort_cap:
            if closing:
                if st.mode == "contact":
                    # contact 模式的语义就是"闭到接触为止"：力矩被压到上限恰恰说明顶到东西。
                    # 判成失败会让上层把"夹住了"读成"没夹到"（issue #27）。
                    self._contact(
                        feedback,
                        cause=f"effort {abs(feedback.effort):.3f} > {limits.effort_cap:.3f} N*m",
                    )
                    return
                self._abort(
                    feedback, f"effort {abs(feedback.effort):.3f} > {limits.effort_cap:.3f} N*m"
                )
                return
            # 张开方向：顶着"闭合限位的保持力矩"是正常的（实测约 0.19 N·m）。
            # 这里只记录，不判失败；真被挡住会由下面的滞后判据抓到（issue #24 / #26）。
            st.effort_note = (
                f"opening against resistance: |effort| {abs(feedback.effort):.3f} "
                f"> {limits.effort_cap:.3f} N*m (not a failure while opening)"
            )

        # 滞后 = 指令沿运动方向领先实测的距离。
        #  张开：指令在上、实测被挡住 → 正值增长；
        #  闭合：指令在下、实测被物体/限位挡住 → 取反后同样为正。
        # 方向按"实测 → 目标"的意图判断。若按 `target vs commanded`：
        # 指令到达目标而实测还停在机械终点/物体上时方向会翻成张开、滞后变负，
        # 于是永远判不出接触（真机复测 C4：右爪空载停在 4.68 mm 一直 moving）。
        direction = 1.0 if st.target_m >= feedback.position_m else -1.0
        lag = direction * (st.commanded_m - feedback.position_m)
        self._still = self._still + 1 if lag > limits.contact_lag_m else 0
        if self._still >= limits.stall_ticks:
            reason = f"no-follow：{self._still} 拍滞后 {lag*1000:.1f} mm > {limits.contact_lag_m*1000:.1f} mm"
            if st.mode == "contact":
                self._contact(feedback)
            else:
                self._abort(feedback, reason)

    def _contact(self, feedback: GripperFeedback, *, cause: str | None = None) -> None:
        limits = self.limits
        st = self.state
        st.phase = "contact"
        st.contact_m = feedback.position_m
        st.contact_cause = cause
        st.commanded_m = min(feedback.position_m + limits.preload_m, limits.travel_m)
        # 空夹会停在机械终点（真机右爪约 4.7 mm），不算“夹到东西”
        st.held = st.contact_m > limits.held_min_m
        self.velocity = 0.0

    def _abort(self, feedback: GripperFeedback, reason: str) -> None:
        st = self.state
        st.phase = "aborted"
        st.aborted = reason
        st.commanded_m = feedback.position_m  # 卸力：目标 = 实测
        st.held = False
        self.velocity = 0.0

    def _hold_or_release(self, feedback: GripperFeedback) -> None:
        """接触之后：预载把力矩顶过上限就撤掉预载，但**仍然算接触**。

        这里刻意不调用 ``_abort()``：``phase=aborted`` 的语义是"没按预期完成"，
        而 contact 模式在接触后回到零预载是**正常运行状态**（issue #27）。
        """
        st = self.state
        limits = self.limits
        if st.phase != "contact" or feedback.effort is None:
            return
        if abs(feedback.effort) > limits.effort_cap:
            st.commanded_m = feedback.position_m  # 卸预载：目标 = 实测
            st.preload_released = True
            self.velocity = 0.0


class GripperChannel:
    """双臂夹爪集合：``tick`` 推进斜坡，``command`` 改目标。"""

    def __init__(self, limits: GripperLimits | None = None, *, arms: tuple[str, ...] = ("left", "right")):
        self.limits = limits or GripperLimits()
        self._arms = {arm: _Arm(self.limits) for arm in arms}

    # --- 指令 -----------------------------------------------------------
    def command(self, arm: str, target_m: float, *, mode: str = "position") -> None:
        node = self._node(arm)
        measured = node.state.measured_m
        node.command(target_m, mode, measured)

    def open(self, arm: str) -> None:
        self.command(arm, self.limits.travel_m, mode="position")

    def close(self, arm: str, *, min_opening_m: float = 0.0) -> None:
        self.command(arm, min_opening_m, mode="contact")

    def stop(self, arm: str | None = None) -> None:
        for name, node in self._arms.items():
            if arm is None or name == arm:
                node.stop()

    def reset(self) -> None:
        for node in self._arms.values():
            node.state = GripperState()
            node.velocity = 0.0
            node._prev_measured = None
            node._still = 0
            node._active = False
            node._initialized = False
            node._anchor_pending = False

    # --- 每拍 -----------------------------------------------------------
    def tick(self, now: float, feedback: Mapping[str, Any] | None, *, dt: float) -> None:
        feedback = feedback or {}
        for arm, node in self._arms.items():
            node.tick(now, dt, _as_feedback(feedback.get(arm)))

    # --- 查询 -----------------------------------------------------------
    def commanded(self, arm: str) -> float:
        return self._node(arm).state.commanded_m

    def is_moving(self) -> bool:
        return any(node.state.phase in ("moving", "contact") and node._active for node in self._arms.values())

    def normalized(self) -> dict[str, float]:
        """``/gripper/command`` 要的归一化开度（0 = 闭合，1 = 全开）。"""
        travel = self.limits.travel_m
        return {
            arm: min(1.0, max(0.0, node.state.commanded_m / travel))
            for arm, node in self._arms.items()
        }

    def downlink(self) -> dict[str, float]:
        """按下发载荷：**只包含收到过指令的臂**。

        没收到过指令的夹爪不能出现在 ``/gripper/command`` 里：``0.0`` 是"完全闭合"，
        开机就发一帧会把闲置的那只手直接关死。``gripper_node`` 在收到第一条含该
        名字的消息前保持实测开度，所以"不发"才是"别动"。同理，刚下指令但**还没
        拿到第一帧反馈**时（``_anchor_pending``）也不发：此时斜坡还没锚到实测值，
        发出去的就是那次本该避免的阶跃。
        """
        travel = self.limits.travel_m
        return {
            arm: min(1.0, max(0.0, node.state.commanded_m / travel))
            for arm, node in self._arms.items()
            if node._initialized and not node._anchor_pending
        }

    def state(self, arm: str) -> GripperState:
        return self._node(arm).state

    def status(self) -> dict[str, Any]:
        return {arm: node.state.to_dict() for arm, node in self._arms.items()}

    def _node(self, arm: str) -> _Arm:
        if arm not in self._arms:
            raise ValueError(f"arm must be one of {tuple(self._arms)}, got {arm!r}")
        return self._arms[arm]


def _as_feedback(value: Any) -> GripperFeedback | None:
    if value is None:
        return None
    if isinstance(value, GripperFeedback):
        return value
    if isinstance(value, Mapping):
        return GripperFeedback.from_mapping(value)
    raise TypeError(f"夹爪反馈必须是 GripperFeedback / 映射 / None，收到 {type(value).__name__}")


def _finite(name: str, value: Any) -> float:
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} 必须是有限数，收到 {value!r}")
    return number
