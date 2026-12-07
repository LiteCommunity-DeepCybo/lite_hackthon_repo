"""把"控制进程 ↔ 策略进程"拆开跑：两者之间只传 JSON 报文。

把这 20 行换成一个 gRPC / 共享内存 / WebSocket 传输，整条链路的行为不变——
因为契约（Hello / Observation / ChunkEnvelope）已经定义好了。

    python3 examples/remote_split.py
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np

from dcpolicy.clock import MonotonicClock
from dcpolicy.conformance import LoopbackConfig, LoopbackPolicy
from dcpolicy.types import ObservationBatch
from dcpolicy.runtime import ControlLoop, SourceArbiter
from dcpolicy.conformance import FakeSink, observation_schema_for
from dcpolicy.source import ModelSource, SourceCapabilities
from dcpolicy.wire import (
    ChunkEnvelope,
    Hello,
    adopt_chunk,
    check_handshake,
    decode,
    decode_observation,
    encode,
    encode_observation,
)


class PolicyHost:
    """策略进程：只认识报文，不认识 sink / 控制环。"""

    def __init__(self, policy: LoopbackPolicy) -> None:
        self._policy = policy
        self._clock = MonotonicClock(domain="policy-host")
        self._hello = Hello(
            session="demo-session",
            schema=policy.action_schema,
            capabilities=SourceCapabilities(chunked=True, requires_observation=True),
        )
        self.served = 0

    def handshake(self) -> bytes:
        return encode(self._hello.to_message())

    def handle(self, payload: bytes) -> bytes:
        started = self._clock.now()
        observation = decode_observation(decode(payload))
        chunk = self._policy.predict(ObservationBatch.from_observation(observation))
        self.served += 1
        envelope = ChunkEnvelope(
            chunk=chunk,
            sent_at=self._clock.now(),
            producer_latency=self._clock.now() - started,
            producer="policy-host",
        )
        return encode(envelope.to_message())


def main() -> None:
    clock = MonotonicClock(domain="control")
    policy = LoopbackPolicy(LoopbackConfig(chunk_size=8, n_action_steps=4, dim=16, step=0.3))
    schema = policy.action_schema
    sink = FakeSink(schema, clock=clock, obs_schema=observation_schema_for(schema))
    remote = ModelSource(None, clock=clock, schema=schema)  # 本地不跑模型，只吃远端块
    arbiter = SourceArbiter(policy=remote, clock=clock)
    loop = ControlLoop(sink, arbiter, clock=clock)

    host = PolicyHost(policy)

    # --- 启动握手：版本 + schema 协商 -------------------------------------------------
    hello = Hello.from_message(decode(host.handshake()))
    check_handshake(schema, hello)
    print(f"握手成功：session={hello.session} protocol={hello.protocol} "
          f"schema={hello.schema.fingerprint()} chunked={hello.capabilities.chunked}")

    print(f"\n{'tick':>4} {'mode':>7} {'applied[0]':>11} {'obs_age(ms)':>12}")
    for i in range(8):
        observation = sink.read()
        assert observation is not None
        # 控制侧只在队列见底时才请求新块（真实部署里这就是一次请求-响应）
        if remote.stats()["queued"] == 0:
            # ==== 传输边界：真实部署里这里是 gRPC / 共享内存 ====
            response = host.handle(encode(encode_observation(observation)))
            envelope = ChunkEnvelope.from_message(decode(response))
            remote.submit_chunk(adopt_chunk(envelope, clock.now()))  # 远端时刻重打成控制侧时刻
            # ==================================================
        result = loop.tick()
        applied = "—" if result.applied is None else f"{result.applied.applied[0]:+.3f}"
        age_ms = 0.0 if result.obs_age is None else result.obs_age * 1e3
        print(f"{result.index:>4} {result.mode.value:>7} {applied:>11} {age_ms:>12.2f}")
        time.sleep(0.02)

    print(f"\n策略进程推理次数={host.served} 控制侧统计={loop.stats()['dropped']}")


if __name__ == "__main__":
    main()
