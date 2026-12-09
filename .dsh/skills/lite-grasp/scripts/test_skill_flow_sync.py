#!/usr/bin/python3
"""文档 ↔ 流程闸门同步测试（不碰 ROS / 不动臂）。

SKILL.md 的流程表是操作者看到的“合法链”，`flow_gate._NEXT` 是代码实际放行的“合法链”。
两者一旦分叉，就会出现“文档让做、代码拒绝”或“代码允许、文档不知道”（的
`place_block` 半成品就是这样）。这个测试把两者钉在一起：

    /usr/bin/python3 -m pytest scripts/test_skill_flow_sync.py -q

规则：
- SKILL 流程表里出现的 phase 集合，必须等于闸门 `_NEXT` 的 phase 集合减去安全/入口动作
  （`up` 在 §5 起栈写，`retreat` 在 §0.4 写，不在流程表里）。
- 闸门里每个转移目标都必须是已定义的 phase 或安全动作。
- 文档必须把 `place_block` 记录为正式原语（启用），闸门放行。
"""
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import flow_gate  # noqa: E402

WS = os.environ.get("LITE_WS", os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
PKG = os.environ.get("LITE_GRASP_PKG", os.path.join(WS, ".dsh", "skills", "lite-grasp"))
_DOC_ROOT = os.path.join(PKG, "SKILL.md")          # DSH 包根（起）
_DOC_LEGACY = os.path.join(PKG, "docs", "SKILL.md")  # 旧布局兼容
DOC = os.environ.get("LITE_SKILL_DOC",
                     _DOC_ROOT if os.path.exists(_DOC_ROOT) else _DOC_LEGACY)

# 不在流程表、但由安全/入口章节定义的 phase
SAFETY = {"up", "retreat"}


def _doc():
    with open(DOC, encoding="utf-8") as f:
        return f.read()


def _table_phases(doc):
    """从流程表第二列取 phase（表头/非 phase 自然被过滤）。"""
    out = set()
    for line in doc.splitlines():
        m = re.match(r"^\|\s*[^|]*\|\s*`?([a-z0-9_]+)`?\s*\|", line)
        if m:
            out.add(m.group(1))
    return out & set(flow_gate._NEXT)


def test_phases_match_gate():
    table = _table_phases(_doc())
    gate = set(flow_gate._NEXT) - SAFETY
    assert table == gate, (
        f"SKILL 流程表与 flow_gate._NEXT 不一致：\n"
        f"  只在文档: {sorted(table - gate)}\n  只在闸门: {sorted(gate - table)}")


def test_all_targets_defined():
    allowed = set(flow_gate._NEXT) | set(flow_gate.ALWAYS)
    for phase, nxt in flow_gate._NEXT.items():
        bad = set(nxt) - allowed
        assert not bad, f"flow_gate._NEXT[{phase!r}] 含未定义目标 {sorted(bad)}"


def test_safety_and_primitives_documented():
    doc = _doc()
    assert "retreat" in doc and "gate_refused" in doc
    # skill 是原语包：place_block 必须是文档化的可用原语，且闸门放行。
    # tri2_capture/tri2_solve 已于 从流程/闸门/文档移除，不再断言。
    assert "place_block" in doc and "place_block" in flow_gate._NEXT
