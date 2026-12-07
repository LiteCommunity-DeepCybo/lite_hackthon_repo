"""``PolicyActionSource``: a policy server feeding the same 30 Hz contract.

The transport is injected as ``feed`` so this module stays testable without a
websocket: ``feed(prompt)`` returns the next action chunk (rows x 16, SI units,
training joint order) or ``None``. Who builds the observation (joint state, camera
frames, prompt) is the deployment's business and lives in the feed.
"""

from __future__ import annotations

import inspect
import time
from collections import deque
from typing import Any, Callable, Mapping

import numpy as np

from dcpolicy.policy.base import ResetScope
from dcpolicy.schema import ActionSchema
from dcpolicy.source.base import ActionSource, SourceCapabilities
from dcpolicy.types import ActionPacket, SourceRef

from .prompt import PromptBook

Feed = Callable[..., Any]


class PolicyActionSource(ActionSource):
    """Chunked source: one chunk request per refill, one row per tick."""

    name = "policy"

    def __init__(
        self,
        schema: ActionSchema,
        feed: Feed,
        *,
        policy_name: str = "policy",
        prompts: PromptBook | None = None,
        control_period: float = 1.0 / 30.0,
        max_backlog_frames: int = 5,
        source_kind: str = "model",
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        if control_period <= 0:
            raise ValueError("control_period must be positive")
        self._schema = schema
        self._feed = feed
        self._policy_name = policy_name
        self._prompts = prompts if prompts is not None else PromptBook()
        self._period = float(control_period)
        self._max_backlog = int(max_backlog_frames)
        self._kind = source_kind
        self._clock = clock
        self._rows: deque[np.ndarray] = deque()
        self._chunks = 0
        self._samples = 0
        self._errors = 0
        self._last_error: str | None = None
        self._closed = False
        # 只探测一次 feed 是否接受 prompt 关键字：不能靠"调用失败再重试"，
        # 否则 feed 内部真实的 TypeError 会被误当成签名问题而重跑一次。
        self._takes_prompt: bool | None = None

    # --- 契约 -----------------------------------------------------------
    @property
    def schema(self) -> ActionSchema:
        return self._schema

    @property
    def capabilities(self) -> SourceCapabilities:
        # 观测由 feed 自己取（真实关节/相机），调度层不必为它拉相机。
        return SourceCapabilities(
            chunked=True, requires_observation=False, has_feedback=False, rate_hz=1.0 / self._period
        )

    @property
    def prompt(self) -> str:
        return self._prompts.get(self._policy_name)

    def set_prompt(self, text: str) -> str:
        """Takes effect on the next chunk request (openpi reads it per inference)."""
        return self._prompts.set(self._policy_name, text)

    def reset(self, scope: ResetScope = ResetScope.EPISODE) -> None:
        self._rows.clear()

    def submit_chunk(self, chunk: Any) -> int:
        """Push a chunk from outside (tests / push-style transports)."""
        rows = _as_rows(chunk, self._schema.ndim)
        if len(rows) > self._max_backlog:
            rows = rows[-self._max_backlog :]
        self._rows.extend(rows)
        self._chunks += 1
        return len(rows)

    def poll(self, obs: Any, now: float) -> ActionPacket | None:
        if self._closed:
            return None
        if not self._rows:
            self._refill()
        if not self._rows:
            return None
        values = self._rows.popleft()
        self._samples += 1
        return ActionPacket(
            values=values,
            schema=self._schema,
            t_predict=float(now),
            source=SourceRef(kind=self._kind, name=self._policy_name, fingerprint=self._schema.fingerprint()),
            meta={
                "prompt": self.prompt,
                "queue": len(self._rows),
                "chunk": self._chunks,
            },
        )

    def close(self) -> None:
        self._closed = True
        self._rows.clear()
        closer = getattr(self._feed, "close", None)
        if callable(closer):
            try:
                closer()
            except Exception:  # 关闭路径不抛
                pass

    def stats(self) -> Mapping[str, Any]:
        return {
            "policy": self._policy_name,
            "prompt": self.prompt,
            "chunks": self._chunks,
            "samples": self._samples,
            "queue": len(self._rows),
            "errors": self._errors,
            "last_error": self._last_error,
        }

    # --- 内部 -----------------------------------------------------------
    def _refill(self) -> None:
        try:
            if self._takes_prompt is None:
                self._takes_prompt = _accepts_prompt(self._feed)
            chunk = self._feed(prompt=self.prompt) if self._takes_prompt else self._feed()
        except Exception as exc:  # noqa: BLE001 - feed 的失败不该打死 30 Hz 循环
            self._record_error(exc)
            return
        if chunk is None:
            return
        try:
            self.submit_chunk(chunk)
        except (TypeError, ValueError) as exc:
            self._record_error(exc)

    def _record_error(self, exc: BaseException) -> None:
        self._errors += 1
        self._last_error = f"{type(exc).__name__}: {exc}"


def _accepts_prompt(feed: Any) -> bool:
    """旧的零参数 feed 仍然可用；prompt 由它自己管。"""
    try:
        params = inspect.signature(feed).parameters
    except (TypeError, ValueError):
        return False
    if "prompt" in params:
        return True
    return any(p.kind is inspect.Parameter.VAR_KEYWORD for p in params.values())


def _as_rows(chunk: Any, ndim: int) -> list[np.ndarray]:
    arr = np.asarray(getattr(chunk, "values", chunk), dtype=np.float64)
    if arr.ndim == 1:
        arr = arr.reshape(1, -1)
    if arr.ndim != 2:
        raise ValueError(f"chunk must be 2-D (rows x {ndim}), got shape={arr.shape}")
    if arr.shape[1] != ndim:
        raise ValueError(f"chunk width {arr.shape[1]} != schema dims {ndim}")
    if not np.all(np.isfinite(arr)):
        raise ValueError("chunk contains NaN/Inf")
    return [arr[i].copy() for i in range(arr.shape[0])]
