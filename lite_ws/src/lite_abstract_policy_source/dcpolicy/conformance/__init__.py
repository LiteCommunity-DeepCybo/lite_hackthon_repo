"""契约套件：抽象层的"可执行定义"。

新增 ``ActionSource`` / ``Policy`` / ``CommandSink`` 实现时，继承对应套件即可获得
全套断言（形状、时间戳、复位语义、拒绝语义、限幅上报……）。
"""

from .pipeline_suite import PipelineConformance
from .policy_suite import PolicyConformance
from .sink_suite import SinkConformance
from .source_suite import SourceConformance
from .support import (
    FakeSink,
    FakeTeleopDevice,
    LoopbackConfig,
    LoopbackPolicy,
    ReplaySource,
    loopback_schema,
    make_obs,
    observation_schema_for,
)

__all__ = [
    "FakeSink",
    "FakeTeleopDevice",
    "LoopbackConfig",
    "LoopbackPolicy",
    "PipelineConformance",
    "PolicyConformance",
    "ReplaySource",
    "SinkConformance",
    "SourceConformance",
    "loopback_schema",
    "make_obs",
    "observation_schema_for",
]
