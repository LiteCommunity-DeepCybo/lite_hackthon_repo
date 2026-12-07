"""``ActionSource`` 契约套件：模型源与遥操源必须跑同一套断言。

这就是"统一"的可证伪形式：如果哪天某个新 source 不满足这些性质，
CI 会在它合入前失败，而不是在上真机时才发现。
"""

from __future__ import annotations

import numpy as np
import pytest

from ..clock import FakeClock
from ..source.base import ActionSource
from ..types import ActionPacket

from .support import make_obs


class SourceConformance:
    # 继承本套件的实现，其全部断言自动带 contract 标记
    pytestmark = pytest.mark.contract

    def make_source(self) -> tuple[ActionSource, FakeClock]:
        raise NotImplementedError

    @pytest.fixture()
    def env(self) -> tuple[ActionSource, FakeClock]:
        return self.make_source()

    # --- 契约 -----------------------------------------------------------
    def test_declares_action_schema(self, env: tuple[ActionSource, FakeClock]) -> None:
        source, _ = env
        assert source.schema.ndim > 0
        assert source.schema.fingerprint()

    def test_poll_returns_packet_or_none(self, env: tuple[ActionSource, FakeClock]) -> None:
        source, clock = env
        for _ in range(12):
            obs = make_obs(source.schema, clock.now())
            packet = source.poll(obs, clock.now())
            assert packet is None or isinstance(packet, ActionPacket)
            clock.advance(source.schema.control_period)

    def test_packet_matches_declared_schema(self, env: tuple[ActionSource, FakeClock]) -> None:
        source, clock = env
        seen = 0
        for _ in range(8):
            packet = source.poll(make_obs(source.schema, clock.now()), clock.now())
            clock.advance(source.schema.control_period)
            if packet is None:
                continue
            seen += 1
            assert packet.schema.compatible(source.schema), (
                f"产出 schema 与声明不一致：\n  {packet.schema.describe()}\n  {source.schema.describe()}"
            )
            assert packet.values.shape == (source.schema.ndim,)
            assert np.all(np.isfinite(packet.values))
        assert seen > 0, "8 拍内一个动作都没产出来，说明源总是返回 None"

    def test_timestamps_are_not_from_the_future(self, env: tuple[ActionSource, FakeClock]) -> None:
        source, clock = env
        now = clock.now()
        packet = source.poll(make_obs(source.schema, now), now)
        if packet is not None:
            assert packet.t_predict <= now + 1e-9, "t_predict 来自未来，时钟域接错了"
            assert packet.t_target is None, "生产侧不得自行盖上 t_target（那是调度侧的职责）"

    def test_reset_is_idempotent(self, env: tuple[ActionSource, FakeClock]) -> None:
        source, clock = env
        source.reset()
        source.reset()
        now = clock.now()
        packet = source.poll(make_obs(source.schema, now), now)
        assert packet is None or isinstance(packet, ActionPacket)

    def test_capabilities_are_consistent(self, env: tuple[ActionSource, FakeClock]) -> None:
        source, _ = env
        caps = source.capabilities
        if caps.chunked:
            assert source.schema.control_period > 0
        if caps.rate_hz is not None:
            assert caps.rate_hz > 0
