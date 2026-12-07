"""Pipeline / Step 契约测试模板（动作表示转换）。

管线唯一要做对的事：**构造期就能说清"源 schema 能否变成目标 schema"**，
运行期不改时间戳/来源、不就地修改输入。
"""

from __future__ import annotations

import numpy as np
import pytest

from dcpolicy.conformance import PipelineConformance
from dcpolicy.errors import SchemaError
from dcpolicy.pipeline import DeltaToAbsoluteStep, Pipeline
from dcpolicy.schema import ActionSchema, Dim, Semantics

pytestmark = pytest.mark.contract

SOURCE = ActionSchema(
    dims=tuple(Dim(f"j{i}") for i in range(4)),
    semantics=Semantics.DELTA,
    control_period=1 / 30,
)


class TestDummyPipelineContract(PipelineConformance):
    """TODO: 换成你们真实使用的管线（反归一化、IK、位姿→关节…）"""

    def make_schema(self) -> ActionSchema:
        return SOURCE

    def make_pipeline(self) -> Pipeline:
        return Pipeline([DeltaToAbsoluteStep()], name="delta-to-absolute")


def test_pipeline_rejects_wrong_dimension_at_build_time() -> None:
    target = ActionSchema(dims=tuple(Dim(f"j{i}") for i in range(5)))
    with pytest.raises(SchemaError, match="维度数不同"):
        Pipeline([DeltaToAbsoluteStep()]).validate(SOURCE, target)


def test_pipeline_accepts_matching_target() -> None:
    target = SOURCE.with_semantics(Semantics.ABSOLUTE)
    adapted = Pipeline([DeltaToAbsoluteStep()]).validate(SOURCE, target)
    assert adapted.semantics is Semantics.ABSOLUTE


@pytest.mark.slow
@pytest.mark.skip(reason="性能用例：管线每拍耗时应远小于控制周期（模板占位）")
def test_pipeline_latency_budget() -> None:
    raise AssertionError("unreachable")
