"""契约守卫：docstring 三段式 + 纯英文 ASCII + 使用文档覆盖每个已注册工具。

文档漂移是这类服务最容易积的债：加了工具忘了写文档，调用方（agent）只能猜。
所以这里把它变成测试失败，而不是 review 意见。
"""

from __future__ import annotations

import ast
import pathlib

SERVER = pathlib.Path("physbrain_mcp/mcp_server.py")
USAGE = pathlib.Path("docs/physbrain_guide.md")
BOUNDARIES = pathlib.Path("docs/physbrain_boundaries.md")
README = pathlib.Path("README.md")

REQUIRED_SECTIONS = ("Purpose:", "Limitations:", "Use when:")


def _registered_by_scope() -> tuple[dict[str, str], dict[str, str]]:
    """按"是否在 ``if client.cfg.prestudy:`` 块里注册"分成 (主线, 预研)。"""
    tree = ast.parse(SERVER.read_text())
    mainline: dict[str, str] = {}
    prestudy: dict[str, str] = {}

    def visit(node, inside_prestudy: bool) -> None:
        if isinstance(node, ast.FunctionDef):
            decorated = any(
                isinstance(d, ast.Call) and getattr(d.func, "attr", "") == "tool"
                for d in node.decorator_list
            )
            if decorated:
                target = prestudy if inside_prestudy else mainline
                target[node.name] = ast.get_docstring(node) or ""
        for child in ast.iter_child_nodes(node):
            child_prestudy = inside_prestudy
            if isinstance(child, ast.If):
                test = ast.unparse(child.test)
                child_prestudy = inside_prestudy or "prestudy" in test
            visit(child, child_prestudy)

    visit(tree, False)
    return mainline, prestudy


def _registered() -> dict[str, str]:
    mainline, prestudy = _registered_by_scope()
    return {**mainline, **prestudy}


def test_mainline_registers_only_two_tools():
    """主线能力面刻意很窄：只发现能力 + 定位对象。"""
    mainline, _prestudy = _registered_by_scope()
    assert set(mainline) == {"pb_capabilities", "pb_locate"}


def test_prestudy_tools_are_behind_the_flag():
    """弱能力在预研分支里，且必须**在开关后面**注册，不能漏到主线。"""
    _mainline, prestudy = _registered_by_scope()
    assert set(prestudy) == {"pb_describe", "pb_boxes", "pb_plan"}


def test_every_tool_documents_purpose_limitations_and_usage():
    for name, doc in _registered().items():
        missing = [s for s in REQUIRED_SECTIONS if s not in doc]
        assert not missing, f"{name} 的 docstring 缺段落：{missing}"


def test_every_tool_docstring_is_ascii_english():
    for name, doc in _registered().items():
        assert doc.isascii(), f"{name} 的 docstring 混入了非 ASCII 字符（中文只留注释）"
        assert "  " not in doc.split("Purpose:")[0].strip(), f"{name} 的摘要行有多余空格"


def test_docstrings_are_substantial():
    for name, doc in _registered().items():
        assert len(doc.strip()) >= 200, f"{name} 的描述太短，模型读不到足够信息"


def test_docs_cover_every_registered_tool():
    """主线工具归使用指南；预研工具归边界报告。两边合起来必须全覆盖。"""
    assert USAGE.is_file(), "docs/physbrain_guide.md 缺失"
    assert BOUNDARIES.is_file(), "docs/physbrain_boundaries.md 缺失（预研边界报告）"
    text = USAGE.read_text() + BOUNDARIES.read_text()
    missing = [n for n in _registered() if f"`{n}`" not in text and n not in text]
    assert not missing, f"文档未覆盖：{missing}"


def test_guide_alone_covers_the_mainline_tools():
    text = USAGE.read_text()
    mainline, _ = _registered_by_scope()
    missing = [n for n in mainline if f"`{n}`" not in text]
    assert not missing, f"使用指南未覆盖主线工具：{missing}"


def test_guide_documents_connection_and_auth():
    text = USAGE.read_text()
    assert "/mcp" in text, "缺少 Streamable HTTP 端点说明"
    assert "Authorization" in text, "缺少 Bearer 鉴权说明"
    assert "healthz" in text, "缺少探活说明"


def test_guide_states_the_scope_boundary():
    """文档必须写清"只做定位"，否则参赛者会按别的能力去设计 agent。"""
    text = USAGE.read_text()
    assert "not_offered" in text or "不提供" in text, "缺少能力边界说明"
    assert "action" in text.lower(), "必须写清动作块不可用"


def test_readme_points_at_the_guide():
    assert USAGE.as_posix() in README.read_text()


def test_docs_have_no_tabs_or_crlf():
    for path in (USAGE, README):
        raw = path.read_bytes()
        assert b"\t" not in raw, f"{path} 含 tab"
        assert b"\r\n" not in raw, f"{path} 用了 CRLF"
