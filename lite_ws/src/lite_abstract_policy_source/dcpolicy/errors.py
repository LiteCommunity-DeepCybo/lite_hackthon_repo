"""契约错误：所有跨层失败都用这里的类型，便于上层统一处理与 CI 断言。"""

from __future__ import annotations


class PolicyLayerError(Exception):
    """本层所有错误的基类。"""


class SchemaError(PolicyLayerError, ValueError):
    """动作/观测 schema 不匹配，或无法通过 given pipeline 转换。"""


class ContractError(PolicyLayerError):
    """实现违反了基类契约（形状、时间戳、复位语义等）。"""


class WireError(PolicyLayerError):
    """跨进程协议错误：版本、schema 协商、报文格式。"""


class StaleActionError(ContractError):
    """动作超龄（生产到执行超过 max_age）。"""


class SinkRejectedError(PolicyLayerError):
    """下游 sink 拒绝执行（急停、未连接、模式不允许）。"""
