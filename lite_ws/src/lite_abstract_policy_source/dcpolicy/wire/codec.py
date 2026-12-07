"""跨进程协议：策略进程 ↔ 控制进程。

三个决定，都是在"真会出事"的边界上做的：

1. **协议版本 + 启动握手**。``Hello`` 里带完整 schema；不兼容立即拒绝，不允许"跑起来再说"。
2. **只传块，不传时刻**。生产侧时钟域与消费侧不同，``t_predict`` 跨机器比较毫无意义。
   消费侧收到块后把 ``t_predict`` 重打成本地时刻（:func:`adopt_chunk`），
   生产侧自己的推理耗时通过 ``producer_latency`` 字段如实上报，用于诊断而非调度。
3. **超龄拒绝在边界上做**。控制侧收到块时就知道"这份块基于多旧的观测"，
   超过阈值直接丢，绝不下发。
"""

from __future__ import annotations

import json
from dataclasses import dataclass, replace
from enum import Enum
from typing import Any, Mapping

import numpy as np

from ..errors import WireError
from ..schema import ActionSchema
from ..source.base import SourceCapabilities
from ..types import ActionChunk, Observation

PROTOCOL_VERSION = 1


class MessageType(str, Enum):
    HELLO = "hello"
    OBSERVATION = "observation"
    CHUNK = "chunk"
    ERROR = "error"


def encode(message: Mapping[str, Any]) -> bytes:
    return json.dumps(message, separators=(",", ":"), ensure_ascii=False).encode("utf-8")


def decode(data: bytes | str) -> dict[str, Any]:
    try:
        raw = json.loads(data)
    except (ValueError, TypeError) as exc:
        raise WireError(f"报文不是合法 JSON：{exc}") from exc
    if not isinstance(raw, dict) or "type" not in raw:
        raise WireError("报文缺少 type 字段")
    return raw


# --- Hello 握手 ---------------------------------------------------------


@dataclass(frozen=True)
class Hello:
    session: str
    schema: ActionSchema
    capabilities: SourceCapabilities
    protocol: int = PROTOCOL_VERSION

    def to_message(self) -> dict[str, Any]:
        return {
            "type": MessageType.HELLO.value,
            "protocol": self.protocol,
            "session": self.session,
            "schema": self.schema.to_dict(),
            "capabilities": {
                "chunked": self.capabilities.chunked,
                "requires_observation": self.capabilities.requires_observation,
                "has_feedback": self.capabilities.has_feedback,
                "rate_hz": self.capabilities.rate_hz,
            },
        }

    @classmethod
    def from_message(cls, message: Mapping[str, Any]) -> Hello:
        if message.get("type") != MessageType.HELLO.value:
            raise WireError(f"期望 hello，收到 {message.get('type')!r}")
        caps = message.get("capabilities", {})
        return cls(
            session=str(message.get("session", "")),
            schema=ActionSchema.from_dict(message["schema"]),
            capabilities=SourceCapabilities(
                chunked=bool(caps.get("chunked", False)),
                requires_observation=bool(caps.get("requires_observation", True)),
                has_feedback=bool(caps.get("has_feedback", False)),
                rate_hz=caps.get("rate_hz"),
            ),
            protocol=int(message.get("protocol", 0)),
        )


def check_handshake(local_schema: ActionSchema, hello: Hello, *, expected: int = PROTOCOL_VERSION) -> Hello:
    """版本与 schema 协商；任何一项不对就在启动期炸掉。"""
    if hello.protocol != expected:
        raise WireError(
            f"协议版本不匹配：本端 {expected}，对端 {hello.protocol}。请同步部署版本，不要静默降级。"
        )
    if not hello.schema.compatible(local_schema):
        raise WireError(
            "动作 schema 不兼容，拒绝连接：\n"
            f"  本端: {local_schema.describe()}\n"
            f"  对端: {hello.schema.describe()}\n"
            f"  本端指纹 {local_schema.fingerprint()} / 对端指纹 {hello.schema.fingerprint()}"
        )
    return hello


# --- 观测：控制进程 → 策略进程 ------------------------------------------


def encode_observation(obs: Observation) -> dict[str, Any]:
    return {"type": MessageType.OBSERVATION.value, "observation": obs.to_dict()}


def decode_observation(message: Mapping[str, Any]) -> Observation:
    if message.get("type") != MessageType.OBSERVATION.value:
        raise WireError(f"期望 observation，收到 {message.get('type')!r}")
    return Observation.from_dict(message["observation"])


# --- 动作块：策略进程 → 控制进程 ----------------------------------------


@dataclass(frozen=True)
class ChunkEnvelope:
    chunk: ActionChunk
    sent_at: float  # 生产侧时钟，仅用于诊断
    producer_latency: float = 0.0  # 生产侧自测的"观测→块"耗时，仅用于诊断
    producer: str = "policy-host"

    def to_message(self) -> dict[str, Any]:
        return {
            "type": MessageType.CHUNK.value,
            "sent_at": self.sent_at,
            "producer_latency": self.producer_latency,
            "producer": self.producer,
            "chunk": self.chunk.to_dict(),
        }

    @classmethod
    def from_message(cls, message: Mapping[str, Any]) -> ChunkEnvelope:
        if message.get("type") != MessageType.CHUNK.value:
            raise WireError(f"期望 chunk，收到 {message.get('type')!r}")
        return cls(
            chunk=ActionChunk.from_dict(message["chunk"]),
            sent_at=float(message.get("sent_at", 0.0)),
            producer_latency=float(message.get("producer_latency", 0.0)),
            producer=str(message.get("producer", "policy-host")),
        )


def adopt_chunk(envelope: ChunkEnvelope, recv_now: float, *, clock_domain: str = "control") -> ActionChunk:
    """把远端块"本地化"：时间戳重打成控制侧时刻，来源与耗时保留为元数据。"""
    if not np.all(np.isfinite(envelope.chunk.values)):
        raise WireError("远端动作块含 NaN/Inf")
    meta = dict(envelope.chunk.meta)
    meta.update(
        {
            "producer": envelope.producer,
            "producer_sent_at": envelope.sent_at,
            "producer_latency": envelope.producer_latency,
        }
    )
    return replace(
        envelope.chunk,
        t_predict=float(recv_now),
        clock_domain=clock_domain,
        meta=meta,
    )


def reject_if_obs_too_old(obs: Observation, recv_now: float, max_obs_age: float) -> None:
    """控制侧在发观测前自检；策略侧也曾用同一个阈值拒绝"过期观测"。"""
    age = recv_now - obs.t_capture
    if age > max_obs_age:
        raise WireError(f"观测已过期 {age:.3f}s > max_obs_age={max_obs_age:.3f}s，拒绝推理")
