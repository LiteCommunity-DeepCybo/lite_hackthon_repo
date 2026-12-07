"""Policy 契约测试模板（复制后改名为 ``test_policy_<name>.py``）。

用法
----
1. 把 ``Dummy`` 前缀替换成你的类名（可用 ``testkit/scripts/new_conformance_test.py`` 自动生成）；
2. 保留 ``<Name>Contract`` 这个 conformance 子类——它给出所有"必然成立"的断言；
3. 按需补"实现特有"的用例（模板里带 TODO 的位置），删掉不适用的；
4. 本地 ``pytest -m contract``，CI 会重复跑同一套。

约定
----
* 不许 mock 被测对象本身（只能 mock 它的依赖：网络、设备、时钟）；
* 每条用例都要能在无 GPU、无硬件的 CI 上跑（硬件用例打 ``@pytest.mark.hardware``）。
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import pytest

from dcpolicy.conformance import PolicyConformance
from dcpolicy.policy import Policy, PolicyCapabilities, PolicyConfig, ResetScope
from dcpolicy.schema import ActionSchema, Dim
from dcpolicy.types import ActionChunk, ObservationBatch, SourceRef

pytestmark = pytest.mark.contract

# ⚠ REPLACE：真实实现的动作契约（应由 profile 生成，不要手抄维度）
SCHEMA = ActionSchema(dims=tuple(Dim(f"j{i}") for i in range(4)), control_period=1 / 30)


# ⚠ REPLACE：把你的配置塞进来（type 在同一仓库内唯一）
@dataclass(frozen=True)
class DummyConfig(PolicyConfig):
    type: str = "dummy-policy"
    chunk_size: int = 4
    n_action_steps: int = 2


class DummyPolicy(Policy):
    name = "dummy-policy"  # ⚠ REPLACE：注册名，必须与 Config.type 呼应
    config_class = DummyConfig

    def __init__(self, config: DummyConfig | None = None) -> None:
        super().__init__(config or DummyConfig())
        self.calls = 0

    @property
    def action_schema(self) -> ActionSchema:
        return SCHEMA

    @property
    def capabilities(self) -> PolicyCapabilities:
        return PolicyCapabilities(
            chunk_size=self.config.chunk_size,
            n_action_steps=self.config.n_action_steps,
            requires_history=(0,),
        )

    def reset(self, scope: ResetScope = ResetScope.EPISODE) -> None:
        if scope in (ResetScope.EPISODE, ResetScope.SESSION):
            self.calls = 0

    def predict(self, obs: ObservationBatch) -> ActionChunk:
        self.calls += 1
        values = np.zeros((self.config.chunk_size, SCHEMA.ndim), dtype=np.float64)
        return ActionChunk(
            values=values,
            schema=SCHEMA,
            dt=SCHEMA.control_period,
            t_predict=float(obs.t_capture),
            source=SourceRef("model", self.name),
            chunk_id=self.calls,
        )


@pytest.fixture()
def sut() -> DummyPolicy:
    return DummyPolicy()


class TestDummyPolicyContract(PolicyConformance):
    """全套通用断言：形状/声明一致、reset 确定性、不改输入、拒绝错误长度……"""

    def make_policy(self) -> Policy:
        return DummyPolicy()


# ── 以下是"实现特有"的用例：模板给出骨架，按你的实现取舍 ────────────────────


def test_predict_shape_matches_declared_horizon(sut: DummyPolicy) -> None:
    batch = ObservationBatch(state=np.zeros(SCHEMA.ndim), images={}, language=None, t_capture=0.0)
    chunk = sut.predict(batch)
    assert chunk.values.shape == (sut.capabilities.chunk_size, SCHEMA.ndim)


def test_predict_is_finite(sut: DummyPolicy) -> None:
    # TODO: 换成有噪声/采样的策略；固定 seed 后必须可复现
    batch = ObservationBatch(state=np.zeros(SCHEMA.ndim), images={}, language=None, t_capture=0.0)
    assert np.all(np.isfinite(sut.predict(batch).values))


def test_reset_queue_keeps_episode_state(sut: DummyPolicy) -> None:
    # TODO: 若你的策略没有 episode 状态，可删掉这条
    batch = ObservationBatch(state=np.zeros(SCHEMA.ndim), images={}, language=None, t_capture=0.0)
    sut.predict(batch)
    sut.reset(ResetScope.QUEUE)
    assert sut.calls == 1, "QUEUE 复位不应清 episode 状态"


@pytest.mark.slow
@pytest.mark.skip(reason="性能用例：在 CI 的 slow 阶段打开（模板占位）")
def test_inference_latency_budget(sut: DummyPolicy) -> None:
    # TODO: 记录 p50/p95 推理时延，设定阈值（例如 p95 < 控制周期的一半）
    raise AssertionError("unreachable")


@pytest.mark.hardware
@pytest.mark.skip(reason="硬件用例：在真机阶段打开（模板占位）")
def test_gpu_and_real_checkpoint(sut: DummyPolicy) -> None:
    # TODO: 加载真实 checkpoint，用真实相机帧跑一次端到端
    raise AssertionError("unreachable")
