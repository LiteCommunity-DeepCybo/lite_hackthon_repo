"""注册表与基类约束：新增策略必须满足的最小条件。"""

from __future__ import annotations

import pytest

from dcpolicy.errors import ContractError
from dcpolicy.conformance import LoopbackConfig, LoopbackPolicy
from dcpolicy.policy import (
    Policy,
    PolicyConfig,
    available_policies,
    get_policy_class,
    register_policy,
)
from dcpolicy.schema import ActionSchema, Dim


def test_loopback_is_registered() -> None:
    assert "loopback" in available_policies()
    assert get_policy_class("loopback") is LoopbackPolicy


def test_unknown_policy_raises_with_known_list() -> None:
    with pytest.raises(KeyError, match="loopback"):
        get_policy_class("does-not-exist")


def test_config_roundtrip() -> None:
    config = LoopbackConfig(chunk_size=4, n_action_steps=2, dim=8)
    restored = PolicyConfig.from_dict(config.to_dict())
    assert restored == config


def test_config_requires_type() -> None:
    with pytest.raises(ValueError, match="type"):
        PolicyConfig.from_dict({"chunk_size": 4})


def test_registered_policies_expose_required_classvars() -> None:
    """注册表驱动的最小元测试：CI 里新增策略自动被扫到。"""
    for name in available_policies():
        cls = get_policy_class(name)
        assert isinstance(getattr(cls, "name", None), str) and cls.name
        assert issubclass(cls.config_class, PolicyConfig)


def test_subclass_without_name_is_rejected_at_class_creation() -> None:
    with pytest.raises(ContractError, match="name"):

        class Nameless(Policy):
            config_class = LoopbackConfig

            @property
            def action_schema(self) -> ActionSchema:
                return ActionSchema(dims=(Dim("a"),))

            @property
            def capabilities(self):
                raise NotImplementedError

            def reset(self, scope=None) -> None:
                return None

            def predict(self, obs):
                raise NotImplementedError


def test_subclass_without_config_class_is_rejected() -> None:
    with pytest.raises(ContractError, match="config_class"):

        class NoConfig(Policy):
            name = "no-config"
            config_class = None  # type: ignore[assignment]

            @property
            def action_schema(self) -> ActionSchema:
                return ActionSchema(dims=(Dim("a"),))

            @property
            def capabilities(self):
                raise NotImplementedError

            def reset(self, scope=None) -> None:
                return None

            def predict(self, obs):
                raise NotImplementedError


def test_duplicate_registration_is_rejected() -> None:
    with pytest.raises(ValueError, match="已被"):

        @register_policy
        class Clashing(LoopbackPolicy):
            name = "loopback"
            config_class = LoopbackConfig
