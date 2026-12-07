"""模型侧的统一源：把 ``Policy`` 包装成"每拍一个动作"。

它承担四件 LeRobot 散在三个地方的事：
1. chunk 队列与执行长度（``n_action_steps``）。
2. 滞后作废与重算（队首太老就整块丢弃）。
3. RTC 钩子（真实推理延迟 + 上一块剩余动作），为异步推理预留。
4. 上行记账（``on_applied``），用于诊断"策略想要什么 vs 实际执行什么"。
"""

from __future__ import annotations

from collections import deque
from typing import Any, Mapping, Protocol

import numpy as np

from ..clock import Clock
from ..errors import ContractError
from ..pipeline import Pipeline
from ..policy.base import ObservationBatch, Policy, ResetScope
from ..schema import ActionSchema
from ..types import ActionChunk, ActionPacket, AppliedAction, Observation, SourceRef
from .base import ActionSource, SourceCapabilities


class RTCHook(Protocol):
    """实时块拼接钩子。同步推理时 ``left_over`` 恒为 None，异步推理落地后自动生效。"""

    def reanchor(
        self, chunk: ActionChunk, *, inference_delay: float, left_over: np.ndarray | None
    ) -> ActionChunk: ...


class NullRTC:
    def reanchor(
        self, chunk: ActionChunk, *, inference_delay: float, left_over: np.ndarray | None
    ) -> ActionChunk:
        return chunk


class ModelSource(ActionSource):
    """本地模型源。

    参数
    ----
    policy:
        为 ``None`` 时表示"远端喂块"模式：由传输层调用 :meth:`submit_chunk` 投递
        （跨进程部署里，策略进程已经做完反归一化，报文里是物理量）。
    post:
        模型坐标 → 物理量的管线（反归一化 / relative→absolute / 软限幅）。
        在**预测时刻**对整块执行一次，保证 relative 语义拿到的参考点是预测时的状态。
    max_backlog_frames:
        队首动作允许滞留的**帧数**（按 schema.control_period 折算）；超过即整块作废重算。
        默认 5 帧 ≈ 30 Hz 下的 167 ms，落在下游 200 ms 超时之内。
        注意不能按 chunk 出生时间判断每一拍：块尾天然比块首老。
    """

    def __init__(
        self,
        policy: Policy | None,
        *,
        clock: Clock,
        post: Pipeline | None = None,
        schema: ActionSchema | None = None,
        max_backlog_frames: int = 5,
        max_obs_age_frames: int = 2,
        rtc: RTCHook | None = None,
        execute_steps: int | None = None,
    ) -> None:
        if policy is None and schema is None:
            raise ValueError("ModelSource(policy=None) 必须提供 schema（远端喂块模式）")
        self._policy = policy
        self._clock = clock
        self._post = post
        self._max_backlog_frames = int(max_backlog_frames)
        self._max_obs_age_frames = int(max_obs_age_frames)
        self._rtc = rtc or NullRTC()

        if policy is not None:
            base_schema = policy.action_schema
            if post is not None:
                self._schema = post.validate(base_schema, schema or post.adapt(base_schema))
            else:
                self._schema = schema or base_schema
                if not base_schema.compatible(self._schema):
                    raise ContractError(
                        "policy 的输出 schema 与 ModelSource 的 schema 不兼容，且没有 post 管线可转换"
                    )
            self._execute_steps = int(execute_steps or policy.capabilities.n_action_steps)
            if not 0 < self._execute_steps <= policy.capabilities.chunk_size:
                raise ValueError(
                    f"execute_steps={self._execute_steps} 必须落在 (0, chunk_size="
                    f"{policy.capabilities.chunk_size}]"
                )
        else:
            self._schema = schema  # type: ignore[assignment]
            # 远端模式默认整块执行；调用方也可以显式限制执行步数。
            self._execute_steps = int(execute_steps) if execute_steps else None

        self._queue: deque[ActionPacket] = deque()
        self._chunk_id = 0
        self._predictions = 0
        self._backlog_drops = 0
        self._stale_obs_drops = 0
        self._last_applied: AppliedAction | None = None
        self._applied_count = 0
        self.name = policy.name if policy is not None else "model-remote"

    # --- ActionSource ---------------------------------------------------
    @property
    def schema(self) -> ActionSchema:
        return self._schema

    @property
    def capabilities(self) -> SourceCapabilities:
        policy_caps = self._policy.capabilities if self._policy is not None else None
        return SourceCapabilities(
            chunked=True,
            requires_observation=bool(policy_caps.requires_observation) if policy_caps else True,
            has_feedback=False,
            rate_hz=(1.0 / self._schema.control_period) if self._schema.control_period > 0 else None,
        )

    def reset(self, scope: ResetScope = ResetScope.EPISODE) -> None:
        self._queue.clear()
        if self._post is not None:
            self._post.reset()
        if self._policy is not None:
            self._policy.reset(scope)
        if scope in (ResetScope.EPISODE, ResetScope.SESSION):
            self._chunk_id = 0

    def poll(self, obs: Observation | None, now: float) -> ActionPacket | None:
        self._drop_backlog(now)
        if self._queue:
            return self._queue.popleft()
        if not self._can_predict(obs, now):
            return None
        self._fill(obs, now)  # type: ignore[arg-type]
        if self._queue:
            return self._queue.popleft()
        return None

    # --- 远端投递 -------------------------------------------------------
    def submit_chunk(self, chunk: ActionChunk) -> None:
        """跨进程路径：策略进程算好的块直接入队（已是物理量）。"""
        if not chunk.schema.compatible(self._schema):
            raise ContractError(
                "远端动作块 schema 与本端不兼容：\n"
                f"  本端: {self._schema.describe()}\n  远端: {chunk.schema.describe()}"
            )
        limit = self._execute_steps if self._execute_steps is not None else len(chunk)
        self._queue.extend(list(chunk.packets())[:limit])
        self._chunk_id = chunk.chunk_id

    # --- 上行 -----------------------------------------------------------
    def on_applied(self, applied: AppliedAction) -> None:
        self._last_applied = applied
        self._applied_count += 1

    def stats(self) -> Mapping[str, Any]:
        return {
            "queued": len(self._queue),
            "predictions": self._predictions,
            "backlog_drops": self._backlog_drops,
            "stale_obs_drops": self._stale_obs_drops,
            "applied": self._applied_count,
            "chunk_id": self._chunk_id,
        }

    # --- 内部 -----------------------------------------------------------
    def _can_predict(self, obs: Observation | None, now: float) -> bool:
        if self._policy is None:
            return False  # 远端模式只吃 submit_chunk
        if not self._policy.capabilities.requires_observation:
            return True
        if obs is None:
            return False
        if now - obs.t_capture > self._max_obs_age_frames * self._schema.control_period:
            self._stale_obs_drops += 1
            return False
        return True

    def _drop_backlog(self, now: float) -> None:
        """队首太老 → 整块作废。块尾天然老，所以只看队首。"""
        if not self._queue:
            return
        head = self._queue[0]
        if head.is_stale(now, self._max_backlog_frames * self._schema.control_period):
            dropped = len(self._queue)
            self._queue.clear()
            if self._post is not None:
                self._post.reset()  # delta 累积器必须回到"从当前观测重算"
            self._backlog_drops += 1
            del dropped

    def _fill(self, obs: Observation | None, now: float) -> None:
        policy = self._policy
        if policy is None:
            return
        batch = ObservationBatch.from_observation(obs) if obs is not None else ObservationBatch(
            state=None, images={}, language=None, t_capture=now
        )
        chunk = policy.validate_chunk(policy.predict(batch))
        inference_delay = now - (obs.t_capture if obs is not None else now)
        chunk = self._rtc.reanchor(chunk, inference_delay=inference_delay, left_over=None)

        packets = list(chunk.packets())[: self._execute_steps]  # type: ignore[index]
        if self._post is not None:
            packets = [self._post(p, obs) for p in packets]
        for packet in packets:
            if not packet.schema.compatible(self._schema):
                raise ContractError(
                    "post 管线产出的 schema 与 ModelSource.schema 不兼容：\n"
                    f"  期望: {self._schema.describe()}\n  实际: {packet.schema.describe()}"
                )
        self._queue.extend(packets)
        self._chunk_id = chunk.chunk_id
        self._predictions += 1

    def source_ref(self) -> SourceRef:
        if self._policy is None:
            return SourceRef(kind="model", name=self.name)
        return self._policy.source_ref()
