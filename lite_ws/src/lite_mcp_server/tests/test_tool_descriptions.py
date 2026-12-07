"""Guard: every registered tool has a clear English docstring.

The MCP SDK turns each tool docstring into the model-visible description, so a
missing or Chinese-only docstring silently degrades tool selection. This test
enforces the house style without needing the ``mcp`` package installed.
"""

from __future__ import annotations

import ast
import pathlib

import pytest

MOTION_TOOLS = {
    "capabilities",
    "arm",
    "disarm",
    "stop",
    "hold",
    "get_status",
    "get_joint_state",
    "get_ee_state",
    "get_gripper_state",
    "move_joints_linear",
    "move_pose_linear",
    "move_pose_global",
    "set_gripper",
    "open_gripper",
    "close_gripper",
}
CAMERA_TOOLS = {"get_camera_image"}
DEPTH_TOOLS = {"get_depth_image", "get_point_at_pixel"}
POLICY_TOOLS = {
    "list_policies",
    "policy_health",
    "launch_policy",
    "stop_policy",
    "set_active_policy",
    "set_policy_prompt",
}
USE_MARKERS = ("Use this when", "Use when", "Use to", "Use for", "Use before", "Use after", "Use once", "Use ")


def _functions(path: str) -> dict[str, ast.FunctionDef]:
    tree = ast.parse(pathlib.Path(path).read_text())
    return {n.name: n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef)}


TOOL_GROUPS = [
    ("service_as_policy/tools.py", MOTION_TOOLS),
    ("service_as_policy/mcp_server.py", MOTION_TOOLS),
    ("service_as_policy/camera_tools.py", CAMERA_TOOLS),
    ("service_as_policy/mcp_server.py", CAMERA_TOOLS),
    ("service_as_policy/depth_tools.py", DEPTH_TOOLS),
    ("service_as_policy/mcp_server.py", DEPTH_TOOLS),
    ("call_policy_tools/tools.py", POLICY_TOOLS),
    ("service_as_policy/mcp_server.py", POLICY_TOOLS),
]


@pytest.mark.parametrize("path,names", TOOL_GROUPS)
def test_every_tool_has_english_docstring_with_limitations(path: str, names: set) -> None:
    functions = _functions(path)
    TOOL_NAMES = names
    missing = sorted(TOOL_NAMES - set(functions))
    assert not missing, f"{path} 缺少工具实现：{missing}"

    problems = []
    for name in sorted(TOOL_NAMES):
        doc = ast.get_docstring(functions[name])
        if not doc:
            problems.append(f"{name}: 没有 docstring")
            continue
        if any(ord(ch) > 127 for ch in doc):
            problems.append(f"{name}: docstring 含非 ASCII 字符（应只留英文，中文放注释）")
        if "imitation" not in doc.lower() and "Limitation" not in doc:
            problems.append(f"{name}: 未写 Limitations")
        if not any(marker in doc for marker in USE_MARKERS):
            problems.append(f"{name}: 未写使用倾向（Use this when / Use for ...）")
        if len(doc.splitlines()) < 4:
            problems.append(f"{name}: docstring 太短（{len(doc.splitlines())} 行）")
    assert not problems, "\n".join(problems)


@pytest.mark.parametrize("path,names", [g for g in TOOL_GROUPS if "tools.py" in g[0]])
def test_tools_module_docstrings_are_english_too(path: str, names: set) -> None:
    """tools.py 是实际实现，模型看到的是 mcp_server 的包装；两者都要英文。"""
    functions = _functions(path)
    for name in names:
        doc = ast.get_docstring(functions[name]) or ""
        assert doc.strip(), f"{name} 缺少 docstring"
        assert not any(ord(ch) > 127 for ch in doc), f"{name} docstring 含非 ASCII"

def test_chinese_is_allowed_in_comments_but_not_in_tool_descriptions() -> None:
    """约定：实现里的 # 注释可以是中文；被注册工具的描述必须是英文。

    这里用 node.py（有中文注释，但不是工具描述）与两个工具模块对比，
    确保团队不会反过来把中文写进 docstring、或把注释也强制改成英文。
    """
    node_src = pathlib.Path("service_as_policy/node.py").read_text()
    assert any(ord(ch) > 127 for ch in node_src), "node.py 的中文注释不应被清空"

    for path, names in TOOL_GROUPS:
        functions = _functions(path)
        for name in names:
            doc = ast.get_docstring(functions[name]) or ""
            assert not any(ord(ch) > 127 for ch in doc), f"{path}:{name} 的描述必须是英文"
