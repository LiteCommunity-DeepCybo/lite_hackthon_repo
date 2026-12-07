"""验收脚本自身的守卫：只能依赖标准库、判读口径不能被悄悄改坏。

脚本是给 S100 现场用的：那边没有我们仓库的虚拟环境，也不一定装了 `mcp` SDK，
所以它一旦引了第三方包就等于"跑不起来"。这里用 AST 扫 import。
"""

from __future__ import annotations

import ast
import importlib.util
import pathlib
import sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "verify_gripper_on_robot.py"

STDLIB_ONLY = {
    "__future__", "argparse", "json", "sys", "time", "urllib", "typing",
    "pathlib", "math", "dataclasses",
}


def _load():
    spec = importlib.util.spec_from_file_location("verify_gripper_on_robot", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def test_script_imports_stdlib_only() -> None:
    tree = ast.parse(SCRIPT.read_text())
    used: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            used.update(alias.name.split(".")[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
            used.add(node.module.split(".")[0])
    third_party = {name for name in used if name not in STDLIB_ONLY}
    assert not third_party, (
        "验收脚本必须只用标准库（S100 现场不一定装第三方包）：" f"{sorted(third_party)}"
    )


def test_script_is_python_and_executable() -> None:
    assert SCRIPT.is_file()
    assert SCRIPT.read_text().startswith("#!/usr/bin/env python3")
    assert SCRIPT.stat().st_mode & 0o111, "脚本应当可执行（chmod +x）"


def test_mm_helper_converts_and_tolerates_garbage() -> None:
    module = _load()
    assert module._mm(0.047) == pytest.approx(47.0)
    assert module._mm(0.02974) == pytest.approx(29.74)
    assert module._mm(None) is None
    assert module._mm("nope") is None


def test_report_counts_failures() -> None:
    module = _load()
    rep = module.Report()
    rep.add("ok", "PASS")
    rep.add("skip", "SKIP")
    assert rep.failed == 0
    rep.add("bad", "FAIL", {"why": 1})
    assert rep.failed == 1
    assert [row["item"] for row in rep.rows] == ["ok", "skip", "bad"]


def test_motion_requires_an_explicit_flag() -> None:
    """默认必须不动硬件：没加 --allow-motion 时不能驱动夹爪。"""
    text = SCRIPT.read_text()
    assert '"--allow-motion", action="store_true"' in text, "allow-motion 必须是显式开关"
    assert "if not args.allow_motion:" in text, "未显式开关时必须走只读分支"
    assert "sys" in text  # 避免 lint 报未使用（脚本里用于 exit）
