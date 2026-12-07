"""安全/告警钩子：**只有接口，没有实现**。

按评审结论：限幅属于下层（运控/桥）的职责，策略生成层既不做安全、也不夹取。
这里只留一个串联最后可插的钩子，供后续单独设计"有效性安全机制"时使用：

* 实现方只 **返回告警文本**，不得修改数据（不夹取、不拒动）；
* ``ControlLoop`` 把告警记进 ``TickResult.warnings``，数据集/监控可以据此标注；
* 默认 :class:`NullSafetyHook` 什么都不做，因此默认路径零行为变化。

真正的安全机制（限位、力矩上限、急停联锁）仍应在运控层实现；本钩子只用于
"发现可疑数据"（标定漂移、模型输出量级异常），不做兜底。
"""

from __future__ import annotations

from typing import Protocol, runtime_checkable

from .types import ActionPacket, Observation


@runtime_checkable
class SafetyHook(Protocol):
    """只读检查器。"""

    name: str

    def check_observation(self, obs: Observation) -> tuple[str, ...]:
        """返回"这一帧观测可疑"的原因，空元组表示正常。"""

    def check_action(self, packet: ActionPacket) -> tuple[str, ...]:
        """返回"这一拍动作可疑"的原因，空元组表示正常。"""


class NullSafetyHook:
    """默认实现：不做任何检查，零开销。"""

    name = "null"

    def check_observation(self, obs: Observation) -> tuple[str, ...]:
        return ()

    def check_action(self, packet: ActionPacket) -> tuple[str, ...]:
        return ()


NULL_SAFETY_HOOK = NullSafetyHook()
