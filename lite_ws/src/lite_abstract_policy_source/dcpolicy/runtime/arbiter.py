"""L6：仲裁器 —— 决定"这一拍谁能下发"。

三条硬规则
----------
1. **单写者**：任何时刻只有一个 source 的动作能到达 sink。
2. **无跳变接管**：策略 → 遥操时先用当前观测给遥操做 ``prime``（主从臂直接从当前位置起算，
   VR 增量从当前位姿起算）；遥操 → 策略时先丢策略残留队列，再保持若干拍等机械稳定。
3. **断流保持**：源连续给不出动作（推理打嗝、相机掉线）超过阈值，自动落到 HOLD，
   而不是让上一拍动作无限延长。

这套状态机在 LeRobot 里散落在 HIL processor step、``drop_queued_actions`` 与 rollout
的 hold 逻辑中；抽出来的好处是可以用单元测试断言"切换时状态没有跳变"。
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Any

from ..clock import Clock
from ..errors import ContractError
from ..policy.base import ResetScope
from ..types import ActionPacket, AppliedAction, Observation, SinkFeedback
from ..source.base import ActionSource


class ControlMode(str, Enum):
    POLICY = "policy"
    TELEOP = "teleop"
    HOLD = "hold"


@dataclass(frozen=True)
class Transition:
    t: float
    frm: ControlMode
    to: ControlMode
    reason: str


class SourceArbiter:
    """按模式选举 source，并管理切换过程。"""

    def __init__(
        self,
        *,
        policy: ActionSource | None = None,
        teleop: ActionSource | None = None,
        clock: Clock,
        hold_ticks: int = 3,
        none_tolerance: int = 2,
        start: ControlMode | None = None,
    ) -> None:
        if policy is None and teleop is None:
            raise ValueError("至少需要一个 source")
        self._sources: dict[ControlMode, ActionSource] = {}
        if policy is not None:
            self._sources[ControlMode.POLICY] = policy
        if teleop is not None:
            self._sources[ControlMode.TELEOP] = teleop
        self._clock = clock
        self._hold_ticks = int(hold_ticks)
        self._none_tolerance = int(none_tolerance)

        initial = start or (ControlMode.POLICY if policy is not None else ControlMode.TELEOP)
        if initial not in self._sources:
            raise ContractError(f"启动模式 {initial.value} 没有对应的 source")
        self._requested = initial
        self._pending: ControlMode | None = initial
        self._mode = ControlMode.HOLD
        self._hold_left = 0
        self._misses = 0
        # 首次进入某个模式时没有"上一段的残留动作"要丢：不能清掉远端刚投递过来的块。
        self._entered = False
        self.transitions: list[Transition] = []

    # --- 对外 -----------------------------------------------------------
    @property
    def mode(self) -> ControlMode:
        return self._mode

    @property
    def requested(self) -> ControlMode:
        return self._requested

    def source_for(self, mode: ControlMode) -> ActionSource:
        if mode not in self._sources:
            raise ContractError(f"模式 {mode.value} 没有对应 source")
        return self._sources[mode]

    def set_source(self, mode: ControlMode, source: ActionSource, *, reason: str = "source_swap") -> None:
        """Replace the source behind one slot at runtime (single-writer is preserved).

        Used when a different producer must take over an existing channel, e.g. a
        learned policy taking the joint channel from the agent. The arbiter still owns
        selection: the new source only produces after ``request(mode)``.
        """
        if mode is ControlMode.HOLD:
            raise ContractError("HOLD 不是可投放的槽位")
        same = self._sources.get(mode)
        if same is source:
            return
        self._sources[mode] = source
        if self._mode is mode:
            # 当前就在这个槽上：先落 HOLD，让新源从干净状态开始（下一步由调用方 request）
            self._hold_left = self._hold_ticks if mode is ControlMode.POLICY else 0
            self._pending = mode
            self.transitions.append(
                Transition(t=self._clock.now(), frm=self._mode, to=ControlMode.HOLD, reason=reason)
            )
            self._mode = ControlMode.HOLD

    def request(self, mode: ControlMode, reason: str = "operator") -> None:
        """请求切换（可在任意线程调用）。真正的切换发生在下一次 :meth:`pick`。"""
        if mode not in self._sources and mode is not ControlMode.HOLD:
            raise ContractError(f"模式 {mode.value} 没有对应 source")
        if mode is self._requested:
            return
        self._requested = mode
        self._pending = mode
        self._hold_left = self._hold_ticks if mode is ControlMode.POLICY else 0
        # 离开策略时立刻丢弃残留队列，避免"切走了还在发旧块"
        if ControlMode.POLICY in self._sources:
            self._sources[ControlMode.POLICY].reset(ResetScope.QUEUE)

    def pick(self, obs: Observation | None, now: float) -> tuple[ControlMode, ActionPacket | None]:
        self._enter_pending(obs, now)
        source = self._sources.get(self._mode)
        if source is None:
            return self._mode, None
        packet = source.poll(obs, now)
        if packet is None:
            self._misses += 1
            if self._mode is ControlMode.POLICY and self._misses > self._none_tolerance:
                self.request(ControlMode.HOLD, reason="starvation")
            return self._mode, None
        self._misses = 0
        return self._mode, packet

    def on_applied(self, applied: AppliedAction) -> None:
        source = self._sources.get(self._mode)
        if source is not None:
            source.on_applied(applied)
        if applied.rejected and applied.dropped in {"stopped", "not_ready"}:
            self.request(ControlMode.HOLD, reason=f"sink:{applied.dropped}")

    def on_feedback(self, feedback: SinkFeedback) -> None:
        """把下游状态转发给当前 source；下游说"停"就落 HOLD（权威在下游）。"""
        source = self._sources.get(self._mode)
        if source is not None:
            source.on_feedback(feedback)
        if feedback.should_hold and self._mode is not ControlMode.HOLD:
            self.request(ControlMode.HOLD, reason=f"downstream:{feedback.state}")

    def stats(self) -> dict[str, Any]:
        return {
            "mode": self._mode.value,
            "requested": self._requested.value,
            "misses": self._misses,
            "transitions": len(self.transitions),
        }

    # --- 内部 -----------------------------------------------------------
    def _enter_pending(self, obs: Observation | None, now: float) -> None:
        target = self._pending
        if target is None or target is self._mode:
            if target is not None and target is self._mode:
                self._pending = None
            return
        if target is ControlMode.POLICY and self._hold_left > 0:
            self._hold_left -= 1
            if self._mode is not ControlMode.HOLD:
                self._go(ControlMode.HOLD, now, "settle_before_policy")
            return
        if target is ControlMode.TELEOP:
            self._sources[ControlMode.TELEOP].prime(obs)
        elif target is ControlMode.POLICY:
            policy = self._sources[ControlMode.POLICY]
            if self._entered:
                policy.reset(ResetScope.QUEUE)
            policy.prime(obs)
        self._pending = None
        self._misses = 0
        self._go(target, now, f"request:{target.value}")

    def _go(self, mode: ControlMode, now: float, reason: str) -> None:
        if mode is self._mode:
            return
        self.transitions.append(Transition(t=now, frm=self._mode, to=mode, reason=reason))
        self._mode = mode
        if mode is not ControlMode.HOLD:
            self._entered = True
