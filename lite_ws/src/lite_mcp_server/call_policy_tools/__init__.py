"""② ``call_policy_tools``: let the agent start, inspect and select existing policies.

Tool surface (same conventions as ①: JSON in/out, never raises, explicit confirm):

* ``list_policies()``               registry whitelist + process state + prompt
* ``launch_policy(name, confirm)``  spawn a registered policy server, returns at once
* ``stop_policy(name)``             stop a server this node started
* ``policy_health(name)``           probe the server's HTTP /healthz
* ``set_active_policy(name, confirm)`` hand the joint channel to a policy, or take it back
* ``set_policy_prompt(prompt, name)`` set the subtask instruction sent to the server

与 ① 的分工：① 负责"把指令变成 30 Hz 下发"，② 负责"谁在产生指令"。两者都通过抽象层
的 ``ActionSource`` 接入同一条 ``ControlLoop``：切换策略/交还给 agent 时，下游始终只有
一个写者（仲裁器换槽，而不是多开一个 publisher）。

装配需要部署侧补两块（见 ``feed.py``）：

1. ``obs_builder(prompt)``：把真实关节/相机组成 openpi 的观测；
2. ``infer(obs)``：websocket 请求-应答（msgpack），返回 ``(H, 16)`` 的 SI 动作块。
通过 ``register_feed(name, builder)`` 登记后，``set_active_policy`` 才会接受该策略。
"""

from .feed import FEED_BUILDERS, OpenPIFeed, build_feeds, register_feed
from .manager import PolicyProcessManager, RunningPolicy, http_healthz
from .prompt import MAX_PROMPT_CHARS, PromptBook
from .registry import PolicyRegistry, PolicySpec
from .source import PolicyActionSource
from .tools import PolicyTools

TOOLS: tuple[str, ...] = (
    "list_policies",
    "policy_health",
    "launch_policy",
    "stop_policy",
    "set_active_policy",
    "set_policy_prompt",
)

__all__ = [
    "FEED_BUILDERS",
    "MAX_PROMPT_CHARS",
    "OpenPIFeed",
    "PolicyActionSource",
    "PolicyProcessManager",
    "PolicyRegistry",
    "PolicySpec",
    "PolicyTools",
    "PromptBook",
    "RunningPolicy",
    "TOOLS",
    "build_feeds",
    "http_healthz",
    "register_feed",
]
