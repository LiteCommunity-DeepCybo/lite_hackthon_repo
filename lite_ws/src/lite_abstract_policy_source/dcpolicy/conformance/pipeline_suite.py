"""``Pipeline``/``Step`` 契约套件：变换必须可预测、可复现、不污染输入。"""

from __future__ import annotations

import numpy as np
import pytest

from ..errors import SchemaError
from ..pipeline import Pipeline, pipeline_from_config
from ..schema import ActionSchema
from ..types import ActionPacket, SourceRef
from .support import make_obs


class PipelineConformance:
    # 继承本套件的实现，其全部断言自动带 contract 标记
    pytestmark = pytest.mark.contract

    """子类实现 ``make_schema`` 与 ``make_pipeline`` 即获得全部断言。"""

    def make_schema(self) -> ActionSchema:
        raise NotImplementedError

    def make_pipeline(self) -> Pipeline:
        raise NotImplementedError

    @pytest.fixture()
    def env(self) -> tuple[ActionSchema, Pipeline]:
        return self.make_schema(), self.make_pipeline()

    def _packet(self, schema: ActionSchema) -> ActionPacket:
        return ActionPacket(
            values=np.zeros(schema.ndim),
            schema=schema,
            t_predict=1.5,
            source=SourceRef("scripted", "conformance"),
        )

    def test_adapt_is_pure(self, env: tuple[ActionSchema, Pipeline]) -> None:
        schema, pipeline = env
        assert pipeline.adapt(schema).compatible(pipeline.adapt(schema))

    def test_runtime_schema_matches_adapt(self, env: tuple[ActionSchema, Pipeline]) -> None:
        schema, pipeline = env
        expected = pipeline.adapt(schema)
        out = pipeline(self._packet(schema), make_obs(schema, 1.5))
        assert out.schema.compatible(expected), (
            f"运行期 schema 与 adapt() 推演不一致：\n  adapt : {expected.describe()}\n  运行期: {out.schema.describe()}"
        )

    def test_timing_and_provenance_are_preserved(self, env: tuple[ActionSchema, Pipeline]) -> None:
        schema, pipeline = env
        packet = self._packet(schema)
        out = pipeline(packet, make_obs(schema, 1.5))
        assert out.t_predict == packet.t_predict, "step 不得改时间戳"
        assert out.source == packet.source, "step 不得改来源"

    def test_input_packet_is_not_mutated(self, env: tuple[ActionSchema, Pipeline]) -> None:
        schema, pipeline = env
        packet = self._packet(schema)
        before = packet.values.copy()
        pipeline(packet, make_obs(schema, 1.5))
        np.testing.assert_array_equal(packet.values, before, err_msg="step 就地改了输入")

    def test_reset_is_idempotent(self, env: tuple[ActionSchema, Pipeline]) -> None:
        _, pipeline = env
        pipeline.reset()
        pipeline.reset()

    def test_config_roundtrip(self, env: tuple[ActionSchema, Pipeline]) -> None:
        schema, pipeline = env
        try:
            restored = pipeline_from_config(pipeline.get_config())
        except SchemaError as exc:  # 自定义 step 未注册 → 允许，但要显式说明
            pytest.skip(f"step 未注册，无法从 config 还原：{exc}")
        assert restored.adapt(schema).compatible(pipeline.adapt(schema))
