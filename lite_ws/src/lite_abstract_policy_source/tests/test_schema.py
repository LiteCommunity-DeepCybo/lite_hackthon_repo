"""schema 层：语义契约 + 兼容性 + 序列化（不含限幅）。"""

from __future__ import annotations

import json

import pytest

from dcpolicy.schema import ActionSchema, AxisKind, CameraSpec, Dim, ObservationSchema, Semantics


def test_dim_carries_only_semantics() -> None:
    dim = Dim("left_elbow_pitch", AxisKind.POSITION, "rad")
    assert set(dim.to_dict()) == {"name", "kind", "unit"}
    assert not hasattr(dim, "lower")


def test_dim_rejects_empty_unit() -> None:
    with pytest.raises(ValueError):
        Dim("j", unit="")


def test_schema_rejects_duplicate_names() -> None:
    with pytest.raises(ValueError):
        ActionSchema(dims=(Dim("a"), Dim("a")))


def test_schema_requires_positive_period() -> None:
    with pytest.raises(ValueError):
        ActionSchema(dims=(Dim("a"),), control_period=0.0)


def test_fingerprint_is_stable_across_roundtrip() -> None:
    schema = ActionSchema(dims=(Dim("a"), Dim("b", AxisKind.GRIPPER, "m")))
    rebuilt = ActionSchema.from_dict(json.loads(json.dumps(schema.to_dict())))
    assert rebuilt.fingerprint() == schema.fingerprint()
    assert rebuilt.compatible(schema)


def test_fingerprint_changes_with_units() -> None:
    a = ActionSchema(dims=(Dim("g", AxisKind.GRIPPER, "m"),))
    b = ActionSchema(dims=(Dim("g", AxisKind.GRIPPER, "normalized"),))
    assert a.fingerprint() != b.fingerprint()
    assert not a.compatible(b)


def test_compatible_ignores_control_period_but_not_semantics() -> None:
    base = ActionSchema(dims=(Dim("a"),), control_period=1 / 30)
    slower = ActionSchema(dims=(Dim("a"),), control_period=0.1)
    assert base.compatible(slower)
    delta = base.with_semantics(Semantics.DELTA)
    assert not base.compatible(delta)
    assert base.same_wire(delta)


def test_observation_schema_roundtrip_with_camera() -> None:
    schema = ObservationSchema(
        state_dims=(Dim("a"), Dim("b")),
        cameras=(CameraSpec("head", 720, 1280, encoding="jpeg", frame_id="camera"),),
        frame="joints",
    )
    restored = ObservationSchema.from_dict(schema.to_dict())
    assert restored.compatible(schema)
    assert restored.cameras[0].encoding == "jpeg"


def test_camera_encoding_is_validated() -> None:
    with pytest.raises(ValueError, match="编码"):
        CameraSpec("head", 10, 10, encoding="rgb8")


def test_default_period_is_30hz() -> None:
    assert ActionSchema(dims=(Dim("a"),)).control_period == pytest.approx(1 / 30)
