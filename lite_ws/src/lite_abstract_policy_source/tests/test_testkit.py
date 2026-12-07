"""testkit 自检：模板生成出来必须是绿的，矩阵必须与套件用例一一对应。"""

from __future__ import annotations

import re
import subprocess
import sys
from pathlib import Path

import pytest

from dcpolicy.conformance import (
    PipelineConformance,
    PolicyConformance,
    SinkConformance,
    SourceConformance,
)

ROOT = Path(__file__).resolve().parents[1]
TESTKIT = ROOT / "testkit"
SCAFFOLD = TESTKIT / "scripts" / "new_conformance_test.py"
KINDS = ("policy", "source", "sink", "pipeline", "deployment", "registry")
MATRIX = TESTKIT / "CONTRACT_MATRIX.md"


def _run(cmd: list[str], **kwargs) -> subprocess.CompletedProcess:
    return subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, **kwargs)


def test_scaffolder_templates_exist() -> None:
    source = (SCAFFOLD).read_text(encoding="utf-8")
    for kind, filename in re.findall(r'"(\w+)": "([\w.]+)"', source):
        path = TESTKIT / "templates" / filename
        assert path.is_file(), f"{kind} 模板缺失：{path}"


def test_templates_declare_contract_marker() -> None:
    for path in (TESTKIT / "templates").glob("*_template.py"):
        assert "pytest.mark.contract" in path.read_text(encoding="utf-8"), f"{path.name} 没打 contract 标记"


def test_rendered_templates_are_green(tmp_path: Path) -> None:
    """把 6 份模板按脚手架渲染出来并真的跑一遍 pytest。"""
    for kind in KINDS:
        result = _run(
            [sys.executable, str(SCAFFOLD), "--kind", kind, "--name", "my_impl", "--out", str(tmp_path)]
        )
        assert result.returncode == 0, result.stderr

    rendered = sorted(p.name for p in tmp_path.glob("test_*.py"))
    assert len(rendered) == len(KINDS), rendered

    # 被渲染到仓库外时也要能跑：给临时目录一份最小的 pytest 配置（注册标记）
    (tmp_path / "pytest.ini").write_text(
        "[pytest]\nmarkers =\n    contract: contract suite\n    hardware: needs robot\n    slow: slow case\n",
        encoding="utf-8",
    )

    run = _run([sys.executable, "-m", "pytest", str(tmp_path), "-q", "-o", "addopts="])
    assert run.returncode == 0, f"模板渲染后不绿：\n{run.stdout[-4000:]}\n{run.stderr[-2000:]}"


def test_scaffolder_refuses_overwrite_without_force(tmp_path: Path) -> None:
    args = [sys.executable, str(SCAFFOLD), "--kind", "policy", "--name", "act", "--out", str(tmp_path)]
    assert _run(args).returncode == 0
    again = _run(args)
    assert again.returncode == 1 and "未覆盖" in again.stderr
    assert _run(args + ["--force"]).returncode == 0


def test_every_suite_case_is_documented_in_matrix() -> None:
    """文档不维护就会过期：矩阵必须列出每条通用断言。"""
    text = MATRIX.read_text(encoding="utf-8")
    missing: list[str] = []
    for suite in (SourceConformance, PolicyConformance, SinkConformance, PipelineConformance):
        for name in dir(suite):
            if name.startswith("test_") and name not in text:
                missing.append(f"{suite.__name__}.{name}")
    assert not missing, "契约矩阵漏了这些断言：\n" + "\n".join(missing)


def test_reusable_workflow_is_callable() -> None:
    path = ROOT / ".github" / "workflows" / "contract.yml"
    assert path.is_file(), "可复用流水线必须放在 .github/workflows/ 下才能被 uses: 引用"
    text = path.read_text(encoding="utf-8")
    assert "workflow_call" in text
    assert "pytest -m contract" in text
    assert "Registry coverage" in text


def test_templates_do_not_mock_the_subject() -> None:
    """反模式检查：模板里不许出现对被测对象自身的 mock。"""
    banned = ("MagicMock()", "Mock(spec=ActionSource", "Mock(spec=Policy", "Mock(spec=CommandSink")
    for path in (TESTKIT / "templates").glob("*_template.py"):
        text = path.read_text(encoding="utf-8")
        for token in banned:
            assert token not in text, f"{path.name} 出现反模式：{token}"


def test_matrix_ids_cover_all_five_layers() -> None:
    text = MATRIX.read_text(encoding="utf-8")
    for layer in ("ActionSource", "Policy", "CommandSink", "Pipeline", "部署级", "注册表"):
        assert layer in text, f"矩阵缺少 {layer} 一节"


def test_readme_documents_the_five_step_flow() -> None:
    text = (TESTKIT / "README.md").read_text(encoding="utf-8")
    for token in ("new_conformance_test.py", "pytest -m contract", "反模式", "责任人"):
        assert token in text
