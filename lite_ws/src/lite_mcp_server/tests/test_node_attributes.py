"""守卫：节点不要覆盖 rclpy 的内部属性。

真实踩到过：``self._clock = MonotonicClock(...)`` 覆盖了 ``rclpy.node.Node._clock``，
于是 ``create_timer()`` 把我们的时钟塞进 ``rclpy.timer.Timer``，节点启动即崩：
``AttributeError: 'MonotonicClock' object has no attribute 'handle'``。
这类错误只在真机起节点时才暴露，所以用 AST 静态守住。
"""

from __future__ import annotations

import ast
import pathlib

NODE = pathlib.Path("service_as_policy/node.py")

# rclpy 的 Node 内部会用到的属性名（我们自己起名时要避开）
RESERVED = {"_clock", "_context", "_executor", "_node", "_handle", "_event_loop"}


def _assigned_self_attributes(source: str) -> set[str]:
    names: set[str] = set()
    for node in ast.walk(ast.parse(source)):
        if isinstance(node, ast.Attribute) and isinstance(node.ctx, ast.Store):
            if isinstance(node.value, ast.Name) and node.value.id == "self":
                names.add(node.attr)
    return names


def test_node_does_not_shadow_rclpy_internals() -> None:
    assigned = _assigned_self_attributes(NODE.read_text())
    clashes = sorted(assigned & RESERVED)
    assert not clashes, (
        f"service_as_policy/node.py 覆盖了 rclpy 的保留属性 {clashes}："
        "换个名字（例如 _mono_clock），否则 create_timer/publisher 会拿到错误的对象"
    )


def test_policy_clock_is_the_name_actually_used() -> None:
    source = NODE.read_text()
    # main 上 #16 已把该属性定名为 _mono_clock（PR 里原本叫 _policy_clock）：
    # 两者都只是"别撞 rclpy Node._clock"，这里只要求**实际使用**的名字存在。
    assert "_mono_clock" in source, "策略层时钟应当命名（_mono_clock）并实际使用"
    # 只在代码里检查：注释中提到 self._clock 是说明"为什么改名"，应当允许
    used = {
        node.attr
        for node in ast.walk(ast.parse(source))
        if isinstance(node, ast.Attribute)
        and isinstance(node.value, ast.Name)
        and node.value.id == "self"
    }
    assert "_clock" not in used, "节点仍在访问 self._clock（rclpy 保留属性）"
