"""分层守卫：核心包只有抽象，具体实现必须留在 ``integrations/``。

这条测试比任何文档都可靠：任何人往核心里塞具体硬件/厂商代码，CI 会红。
"""

from __future__ import annotations

import ast
import subprocess
import sys
from pathlib import Path

CORE = Path(__file__).resolve().parents[1] / "dcpolicy"
FORBIDDEN_PREFIXES = ("integrations", "examples", "tests")
CONFORMANCE_PREFIX = "conformance"


def _imports(path: Path) -> list[str]:
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    names: list[str] = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            names.extend(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom):
            if node.level and node.level > 0:
                # 相对导入：拼成 dcpolicy.x 便于统一判断
                base = "dcpolicy"
                if node.module:
                    names.append(f"{base}.{node.module}")
                else:
                    names.append(base)
            elif node.module:
                names.append(node.module)
    return names


def test_core_does_not_import_concrete_layers() -> None:
    offenders: list[str] = []
    for path in CORE.rglob("*.py"):
        for name in _imports(path):
            if name.startswith(FORBIDDEN_PREFIXES):
                offenders.append(f"{path.relative_to(CORE)} -> {name}")
    assert not offenders, "核心包只能依赖自己：\n" + "\n".join(offenders)


def test_core_does_not_depend_on_conformance_support() -> None:
    offenders: list[str] = []
    for path in CORE.rglob("*.py"):
        if CONFORMANCE_PREFIX in path.parts:
            continue  # conformance 自己可以用 support
        for name in _imports(path):
            if name.startswith(f"dcpolicy.{CONFORMANCE_PREFIX}") or name == f"dcpolicy.{CONFORMANCE_PREFIX}":
                offenders.append(f"{path.relative_to(CORE)} -> {name}")
            elif f".{CONFORMANCE_PREFIX}" in name:
                offenders.append(f"{path.relative_to(CORE)} -> {name}")
    assert not offenders, "核心抽象不得依赖测试替身：\n" + "\n".join(offenders)


def test_importing_core_pulls_in_no_integration_or_extra_dependency() -> None:
    """`import dcpolicy` 不得连带拉起 integrations / yaml / msgpack 之类的东西。"""
    code = (
        "import sys, dcpolicy;"
        "print(sorted(m for m in ('integrations', 'yaml', 'websockets', 'msgpack') if m in sys.modules))"
    )
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True)
    assert out.stdout.strip() == "[]", f"核心导入带出了额外依赖：{out.stdout.strip()}"


def test_integrations_may_import_core() -> None:
    """反方向是允许的：具体实现依赖抽象。"""
    integration = Path(__file__).resolve().parents[1] / "integrations" / "lite_schema.py"
    assert any(name.startswith("dcpolicy") for name in _imports(integration))
