"""``Policy`` 契约套件：任何注册进注册表的策略都该满足。"""

from __future__ import annotations

import numpy as np
import pytest

from ..policy.base import Policy, ResetScope
from ..types import ActionChunk, ObservationBatch


class PolicyConformance:
    # 继承本套件的实现，其全部断言自动带 contract 标记
    pytestmark = pytest.mark.contract

    def make_policy(self) -> Policy:
        raise NotImplementedError

    @pytest.fixture()
    def policy(self) -> Policy:
        return self.make_policy()

    def _batch(self, policy: Policy, t: float = 0.0) -> ObservationBatch:
        return ObservationBatch(
            state=np.zeros(policy.action_schema.ndim, dtype=np.float64),
            images={},
            language=None,
            t_capture=t,
        )

    def test_declares_name_and_config(self, policy: Policy) -> None:
        assert policy.name
        assert policy.config_class is not None
        assert isinstance(policy.config, policy.config_class)

    def test_capabilities_are_consistent(self, policy: Policy) -> None:
        caps = policy.capabilities
        assert caps.chunk_size > 0
        assert 0 < caps.n_action_steps <= caps.chunk_size
        assert caps.requires_history

    def test_predict_shape_matches_capabilities(self, policy: Policy) -> None:
        chunk = policy.predict(self._batch(policy))
        assert isinstance(chunk, ActionChunk)
        assert len(chunk) == policy.capabilities.chunk_size
        assert chunk.values.shape == (policy.capabilities.chunk_size, policy.action_schema.ndim)

    def test_predict_schema_matches_declared(self, policy: Policy) -> None:
        chunk = policy.predict(self._batch(policy))
        assert chunk.schema.compatible(policy.action_schema)
        assert np.all(np.isfinite(chunk.values))

    def test_reset_episode_restores_determinism(self, policy: Policy) -> None:
        batch = self._batch(policy)
        policy.reset(ResetScope.EPISODE)
        first = policy.predict(batch).values.copy()
        policy.reset(ResetScope.EPISODE)
        second = policy.predict(batch).values.copy()
        np.testing.assert_array_equal(first, second, err_msg="reset(EPISODE) 后重放结果不一致")

    def test_reset_is_idempotent(self, policy: Policy) -> None:
        policy.reset(ResetScope.SESSION)
        policy.reset(ResetScope.SESSION)
        chunk = policy.predict(self._batch(policy))
        assert len(chunk) == policy.capabilities.chunk_size

    def test_predict_does_not_mutate_observation(self, policy: Policy) -> None:
        batch = self._batch(policy)
        before = None if batch.state is None else batch.state.copy()
        policy.predict(batch)
        if before is not None:
            np.testing.assert_array_equal(before, batch.state, err_msg="predict 改了输入观测")

    def test_validate_chunk_rejects_wrong_length(self, policy: Policy) -> None:
        from ..errors import ContractError
        from ..types import SourceRef

        bad = ActionChunk(
            values=np.zeros((1, policy.action_schema.ndim)),
            schema=policy.action_schema,
            dt=policy.action_schema.control_period,
            t_predict=0.0,
            source=SourceRef("model", "bad"),
        )
        with pytest.raises(ContractError):
            policy.validate_chunk(bad)
