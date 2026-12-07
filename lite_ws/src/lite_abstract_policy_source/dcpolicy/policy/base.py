"""L3：模型基类 —— 只描述"观测 → 动作块"，不掺部署时序。

与 LeRobot 的差异
----------------
* 不做 ``nn.Module`` 子类：训练框架通过 ``TorchPolicy`` 适配器接入（见 README），
  纯推理实现（ONNX / 远端 / 回放）零 torch 依赖，CI 里不需要 GPU。
* 能力用 ``PolicyCapabilities`` 显式声明（chunk 长度、执行长度、是否需要历史），
  而不是靠"调用失败再报错"。
* ``reset(scope)`` 区分 episode / session / queue 三种粒度：LeRobot 只有一个
  ``reset()``，RTC 与队列清空只能靠魔法属性名。

约定
----
``predict`` 是纯函数式的：给定同一批观测、同一 seed，必须给出同一份动作块；
不允许读写 episode 以外的状态（历史缓冲属于 policy 内部，且必须被 ``reset`` 清掉）。
"""

from __future__ import annotations

import abc
from dataclasses import dataclass, field, replace
from enum import Enum
from typing import Any, ClassVar, Mapping

import numpy as np

from ..errors import ContractError
from ..schema import ActionSchema
from ..types import ActionChunk, Observation, ObservationBatch, SourceRef


class ResetScope(str, Enum):
    """复位粒度。乱用会导致"策略把上一集的队列带到下一集"。"""

    QUEUE = "queue"  # 只丢未执行的动作，保留模型内部状态
    EPISODE = "episode"  # 新回合：清历史、清队列
    SESSION = "session"  # 新会话：清一切，包括缓存/预热


@dataclass(frozen=True)
class PolicyCapabilities:
    """策略对外的能力声明；ControlLoop 与 ModelSource 依据它做调度。"""

    chunk_size: int  # 预测长度 H
    n_action_steps: int  # 每块实际执行长度（<= H）
    requires_observation: bool = True
    requires_history: tuple[int, ...] = (0,)  # 需要的观测相对步（-1 表示上一拍）
    supports_rtc: bool = False
    uses_language: bool = False
    deterministic: bool = True

    def __post_init__(self) -> None:
        object.__setattr__(self, "requires_history", tuple(int(i) for i in self.requires_history))
        if self.chunk_size <= 0:
            raise ValueError("chunk_size 必须为正")
        if not 0 < self.n_action_steps <= self.chunk_size:
            raise ValueError(
                f"n_action_steps({self.n_action_steps}) 必须满足 0 < n_action_steps <= chunk_size({self.chunk_size})"
            )
        if not self.requires_history:
            raise ValueError("requires_history 不能为空，至少 (0,)")


@dataclass(frozen=True)
class PolicyConfig:
    """策略配置基类：可 JSON 往返，进 checkpoint。"""

    type: str

    def to_dict(self) -> dict[str, Any]:
        return dict(self.__dict__)

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> PolicyConfig:
        data = dict(data)
        policy_type = data.pop("type", None)
        if policy_type is None:
            raise ValueError("PolicyConfig 缺少 'type' 字段")
        config_cls = _CONFIG_REGISTRY.get(policy_type)
        if config_cls is None:
            raise ValueError(
                f"未注册的策略类型 {policy_type!r}；已注册：{sorted(_CONFIG_REGISTRY)}"
            )
        return config_cls(**data)  # type: ignore[arg-type]


_CONFIG_REGISTRY: dict[str, type[PolicyConfig]] = {}


def register_policy_config(config_cls: type[PolicyConfig]) -> type[PolicyConfig]:
    if config_cls.type in _CONFIG_REGISTRY and _CONFIG_REGISTRY[config_cls.type] is not config_cls:
        raise ValueError(f"策略配置类型 {config_cls.type!r} 已被 {_CONFIG_REGISTRY[config_cls.type]} 注册")
    _CONFIG_REGISTRY[config_cls.type] = config_cls
    return config_cls


_POLICY_REGISTRY: dict[str, type[Policy]] = {}


def register_policy(policy_cls: type[Policy]) -> type[Policy]:
    """注册表是 CI 的入口：每个注册项都会自动被 conformance 套件扫到。"""
    name = getattr(policy_cls, "name", "")
    if not name:
        raise ContractError(f"{policy_cls.__name__} 缺少类属性 name")
    if name in _POLICY_REGISTRY and _POLICY_REGISTRY[name] is not policy_cls:
        raise ValueError(f"策略名 {name!r} 已被 {_POLICY_REGISTRY[name]} 占用")
    _POLICY_REGISTRY[name] = policy_cls
    return policy_cls


def get_policy_class(name: str) -> type[Policy]:
    if name not in _POLICY_REGISTRY:
        raise KeyError(f"未注册的策略 {name!r}；已注册：{sorted(_POLICY_REGISTRY)}")
    return _POLICY_REGISTRY[name]


def available_policies() -> tuple[str, ...]:
    return tuple(sorted(_POLICY_REGISTRY))


class Policy(abc.ABC):
    """所有策略模型的基类。"""

    # 每个子类必须填写
    name: ClassVar[str]
    config_class: ClassVar[type[PolicyConfig]]

    def __init_subclass__(cls, **kwargs: Any) -> None:
        super().__init_subclass__(**kwargs)
        if abc.ABC in cls.__bases__:
            return  # 抽象中间层不强制
        if not getattr(cls, "name", ""):
            raise ContractError(f"{cls.__name__} 必须声明非空 name（用于注册与数据集标注）")
        if not getattr(cls, "config_class", None):
            raise ContractError(f"{cls.__name__} 必须声明 config_class")
        if not issubclass(cls.config_class, PolicyConfig):
            raise ContractError(f"{cls.__name__}.config_class 必须是 PolicyConfig 子类")

    def __init__(self, config: PolicyConfig) -> None:
        if not isinstance(config, self.config_class):
            raise TypeError(
                f"{type(self).__name__} 期望 {self.config_class.__name__}，收到 {type(config).__name__}"
            )
        self.config = config

    # --- 必须实现 -------------------------------------------------------
    @property
    @abc.abstractmethod
    def action_schema(self) -> ActionSchema:
        """模型输出（模型坐标，未反归一化）的契约。"""

    @property
    @abc.abstractmethod
    def capabilities(self) -> PolicyCapabilities: ...

    @abc.abstractmethod
    def reset(self, scope: ResetScope = ResetScope.EPISODE) -> None:
        """清空内部状态。必须幂等；``SESSION`` 必须清得比 ``EPISODE`` 更彻底。"""

    @abc.abstractmethod
    def predict(self, obs: ObservationBatch) -> ActionChunk:
        """``(H, A)`` 动作块；H 必须等于 ``capabilities.chunk_size``。"""

    # --- 可选扩展 -------------------------------------------------------
    def source_ref(self) -> SourceRef:
        """进数据集/日志的来源标识；子类可覆盖以带上 checkpoint 版本。"""
        return SourceRef(
            kind="model",
            name=self.name,
            version=str(getattr(self.config, "version", "")),
            fingerprint=self.action_schema.fingerprint(),
        )

    def validate_chunk(self, chunk: ActionChunk) -> ActionChunk:
        """形状/契约校验；ModelSource 每次预测后都会调用它。"""
        if not isinstance(chunk, ActionChunk):
            raise ContractError(f"predict 必须返回 ActionChunk，收到 {type(chunk).__name__}")
        expected = self.capabilities.chunk_size
        if len(chunk) != expected:
            raise ContractError(
                f"{self.name}: predict 返回 {len(chunk)} 步，但 capabilities 声明 chunk_size={expected}"
            )
        if not chunk.schema.compatible(self.action_schema):
            raise ContractError(
                f"{self.name}: 动作块 schema 与 action_schema 不兼容\n"
                f"  声明: {self.action_schema.describe()}\n  实际: {chunk.schema.describe()}"
            )
        return chunk

    def __repr__(self) -> str:
        return f"<{type(self).__name__} name={self.name} {self.action_schema.describe()}>"
