"""抽象层完整性守卫：接口面冻结、核心无未批准的实现、每个 ABC 都有契约套件。"""

from __future__ import annotations

import ast
import inspect
from pathlib import Path

import pytest

import dcpolicy
from dcpolicy.conformance import (
    PipelineConformance,
    PolicyConformance,
    SinkConformance,
    SourceConformance,
)
from dcpolicy.pipeline import Pipeline, Step
from dcpolicy.policy import Policy
from dcpolicy.sink import CommandSink
from dcpolicy.source import ActionSource

CORE = Path(__file__).resolve().parents[1] / "dcpolicy"

# 接口面冻结：改这里 = 改公司级契约，必须走评审
EXPECTED_ABSTRACT = {
    ActionSource: {"schema", "reset", "poll"},
    Policy: {"action_schema", "capabilities", "reset", "predict"},
    CommandSink: {"schema", "send", "hold", "stop", "read"},
    Step: {"transform_schema"},
}

# 核心允许存在的"共享机制"实现（每条都必须能解释"为什么所有实现都需要它"）
ALLOWED_CONCRETE = {
    "ModelSource": "推理源共有的块队列/超龄/上行记账",
    "TeleopSource": "遥操源共有的接管对齐/反馈",
    "PoseTeleopSource": "位姿类遥操源共有的过龄/丢跟踪语义（ArucoUMI、VR 复用）",
    "NullRTC": "RTC 默认实现（不改变块）",
    "ControlLoop": "一拍的定义（所有部署共用）",
    "SourceArbiter": "单写者与切换规则",
    "MemoryRecorder": "默认记录器",
    "MonotonicClock": "单调时钟",
    "FakeClock": "测试时钟",
    "IdentityStep": "空变换（占位/默认管线）",
    "DeltaToAbsoluteStep": "Semantics.DELTA 的对偶转换",
    "RelativeToAbsoluteStep": "Semantics.RELATIVE 的对偶转换",
    "Pipeline": "step 容器（不是基类，供组合）",
    "NullSafetyHook": "安全钩子的默认空实现",
}


def test_abstract_surface_is_frozen() -> None:
    for cls, expected in EXPECTED_ABSTRACT.items():
        assert cls.__abstractmethods__ == frozenset(expected), (
            f"{cls.__name__} 的抽象面变了：{sorted(cls.__abstractmethods__)} != {sorted(expected)}"
        )


def test_pipeline_is_a_container_not_a_base_class() -> None:
    assert inspect.isclass(Pipeline) and not inspect.isabstract(Pipeline)
    assert not issubclass(Pipeline, Step)


def test_every_abc_has_a_conformance_suite() -> None:
    pairs = {
        ActionSource: ("SourceConformance", SourceConformance, "make_source"),
        Policy: ("PolicyConformance", PolicyConformance, "make_policy"),
        CommandSink: ("SinkConformance", SinkConformance, "make_sink"),
        Step: ("PipelineConformance", PipelineConformance, "make_pipeline"),
    }
    for abc, (name, suite, factory) in pairs.items():
        assert suite.__name__ == name
        assert hasattr(suite, factory), f"{name} 缺少工厂方法 {factory}()"
        cases = [n for n in dir(suite) if n.startswith("test_")]
        assert len(cases) >= 5, f"{name} 只有 {len(cases)} 条断言，太少"


def _concrete_classes() -> list[tuple[str, str]]:
    """核心里的具体类（非 dataclass / 非 ABC / 非异常 / 非枚举）。"""
    found: list[tuple[str, str]] = []
    for path in CORE.rglob("*.py"):
        if "conformance" in path.parts:
            continue
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
        for node in ast.walk(tree):
            if not isinstance(node, ast.ClassDef):
                continue
            decorators = {
                d.func.id if isinstance(d, ast.Call) else getattr(d, "id", "")
                for d in node.decorator_list
            }
            bases = {getattr(b, "id", getattr(b, "attr", "")) for b in node.bases}
            if "dataclass" in decorators:
                continue
            if bases & {"ABC", "Protocol", "Exception", "PolicyLayerError", "Enum", "str", "IntEnum"}:
                continue
            if node.name.endswith(("Error", "Exception")):
                continue
            found.append((str(path.relative_to(CORE)), node.name))
    return found


def test_core_has_no_unapproved_concrete_classes() -> None:
    offenders = [(path, name) for path, name in _concrete_classes() if name not in ALLOWED_CONCRETE]
    assert not offenders, "核心出现了未批准的具体实现（应放到 integrations/）：\n" + "\n".join(
        f"{p}::{n}" for p, n in offenders
    )


def test_allowlist_has_no_stale_entries() -> None:
    present = {name for _, name in _concrete_classes()}
    stale = set(ALLOWED_CONCRETE) - present
    assert not stale, f"白名单里的类已经不存在，清理掉：{sorted(stale)}"


def test_public_api_resolves_and_has_no_duplicates() -> None:
    assert len(dcpolicy.__all__) == len(set(dcpolicy.__all__)), "重复导出"
    missing = [name for name in dcpolicy.__all__ if not hasattr(dcpolicy, name)]
    assert not missing, f"__all__ 里有无法解析的名字：{missing}"
