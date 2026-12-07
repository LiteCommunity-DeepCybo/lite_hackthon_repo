"""Policy 契约 + 参考实现的行为细节。"""

from __future__ import annotations

import numpy as np

from dcpolicy.conformance import LoopbackConfig, LoopbackPolicy
from dcpolicy.policy import ResetScope
from dcpolicy.types import ObservationBatch

from dcpolicy.conformance import PolicyConformance


class TestLoopbackPolicyConformance(PolicyConformance):
    def make_policy(self):
        return LoopbackPolicy(LoopbackConfig(chunk_size=6, n_action_steps=3, dim=4))


def test_chunk_id_increments_per_prediction() -> None:
    policy = LoopbackPolicy(LoopbackConfig(dim=2, chunk_size=3, n_action_steps=1))
    batch = ObservationBatch(state=np.zeros(2), images={}, language=None, t_capture=0.0)
    assert policy.predict(batch).chunk_id == 1
    assert policy.predict(batch).chunk_id == 2


def test_reset_queue_keeps_episode_phase() -> None:
    policy = LoopbackPolicy(LoopbackConfig(dim=2, chunk_size=3, n_action_steps=1))
    batch = ObservationBatch(state=np.zeros(2), images={}, language=None, t_capture=0.0)
    first = policy.predict(batch).values.copy()
    policy.reset(ResetScope.QUEUE)
    second = policy.predict(batch).values.copy()
    assert not np.allclose(first, second), "QUEUE 复位不应清 episode 状态"

    policy.reset(ResetScope.EPISODE)
    third = policy.predict(batch).values.copy()
    np.testing.assert_allclose(third, first), "EPISODE 复位必须回到起点"


def test_state_mismatch_is_a_contract_error() -> None:
    from dcpolicy.errors import ContractError

    policy = LoopbackPolicy(LoopbackConfig(dim=4))
    batch = ObservationBatch(state=np.zeros(3), images={}, language=None, t_capture=0.0)
    try:
        policy.predict(batch)
    except ContractError:
        return
    raise AssertionError("维度不符时必须抛 ContractError")
