"""管线：语义转换 + 构造期 schema 校验 + 序列化。"""

from __future__ import annotations

import numpy as np
import pytest

from dcpolicy.errors import SchemaError
from dcpolicy.pipeline import (
    DeltaToAbsoluteStep,
    IdentityStep,
    Pipeline,
    RelativeToAbsoluteStep,
    pipeline_from_config,
)
from dcpolicy.schema import ActionSchema, Dim, Semantics
from dcpolicy.types import ActionPacket, SourceRef

from dcpolicy.conformance import make_obs


def schema(dim: int = 2, semantics: Semantics = Semantics.ABSOLUTE) -> ActionSchema:
    return ActionSchema(dims=tuple(Dim(f"j{i}") for i in range(dim)), semantics=semantics)


def packet(values, s: ActionSchema, t: float = 0.0) -> ActionPacket:
    return ActionPacket(
        values=np.asarray(values, dtype=np.float64),
        schema=s,
        t_predict=t,
        source=SourceRef("model", "unit"),
    )


def test_delta_accumulates_from_observation_seed() -> None:
    delta = schema(semantics=Semantics.DELTA)
    step = DeltaToAbsoluteStep()
    obs = make_obs(delta, 0.0, state=np.array([1.0, 2.0]))
    first = step(packet([0.1, -0.1], delta), obs)
    second = step(packet([0.2, -0.2], delta), obs)
    np.testing.assert_allclose(first.values, [1.1, 1.9])
    np.testing.assert_allclose(second.values, [1.3, 1.7])
    assert second.schema.semantics is Semantics.ABSOLUTE


def test_delta_requires_seed_observation() -> None:
    with pytest.raises(SchemaError):
        DeltaToAbsoluteStep()(packet([0.1, 0.1], schema(semantics=Semantics.DELTA)))


def test_delta_reset_reseeds_from_observation() -> None:
    delta = schema(semantics=Semantics.DELTA)
    step = DeltaToAbsoluteStep()
    obs = make_obs(delta, 0.0, state=np.array([5.0, 5.0]))
    step(packet([1.0, 1.0], delta), obs)
    step.reset()
    np.testing.assert_allclose(step(packet([1.0, 1.0], delta), obs).values, [6.0, 6.0])


def test_relative_uses_current_state_and_is_replayable() -> None:
    rel = schema(semantics=Semantics.RELATIVE)
    step = RelativeToAbsoluteStep()
    obs = make_obs(rel, 0.0, state=np.array([0.5, -0.5]))
    np.testing.assert_allclose(step(packet([0.1, 0.1], rel), obs).values, [0.6, -0.4])
    np.testing.assert_allclose(step(packet([0.1, 0.1], rel), obs).values, [0.6, -0.4])


def test_pipeline_validate_rejects_missing_semantics_conversion() -> None:
    source = schema(semantics=Semantics.DELTA)
    with pytest.raises(SchemaError, match="语义"):
        Pipeline([IdentityStep()]).validate(source, schema())


def test_pipeline_validate_accepts_full_chain() -> None:
    adapted = Pipeline([DeltaToAbsoluteStep()]).validate(schema(semantics=Semantics.DELTA), schema())
    assert adapted.semantics is Semantics.ABSOLUTE


def test_pipeline_validate_reports_first_mismatch() -> None:
    with pytest.raises(SchemaError, match="维度数不同"):
        Pipeline([]).validate(schema(3), schema(4))


def test_pipeline_config_roundtrip() -> None:
    pipeline = Pipeline([DeltaToAbsoluteStep(), IdentityStep()], name="post")
    restored = pipeline_from_config(pipeline.get_config())
    assert [type(s) for s in restored.steps] == [type(s) for s in pipeline.steps]
    assert restored.name == "post"


def test_identity_step_is_noop() -> None:
    s = schema()
    pkt = packet([0.3, 0.4], s)
    assert IdentityStep()(pkt) is pkt
