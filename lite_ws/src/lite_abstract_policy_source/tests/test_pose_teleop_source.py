"""共享的位姿类遥操源：ArucoUMI / VR 都走这条路径，所以契约在这里测。"""

from __future__ import annotations

import numpy as np
import pytest

from dcpolicy.clock import FakeClock
from dcpolicy.conformance import FakeSink, SourceConformance
from dcpolicy.errors import ContractError
from dcpolicy.runtime import ControlLoop, SourceArbiter
from dcpolicy.schema import ActionSchema, ObservationSchema
from dcpolicy.source import ArmTipPose, PoseTeleopSource, pose_schema

pytestmark = pytest.mark.contract

LEFT = (0.10, 0.20, 0.30)
RIGHT = (0.40, 0.50, 0.60)
IDENTITY_Q = (0.0, 0.0, 0.0, 1.0)


def tip(position=LEFT, *, age_s=None, tracked=True) -> ArmTipPose:
    return ArmTipPose(position, IDENTITY_Q, age_s=age_s, tracked=tracked)


class FakeProvider:
    def __init__(self, payload=None):
        self.payload = payload if payload is not None else {"left": tip(LEFT), "right": tip(RIGHT)}
        self.calls = 0

    def sample(self):
        self.calls += 1
        return self.payload


def make_source(provider=None, **kwargs):
    clock = FakeClock(domain="control")
    provider = provider or FakeProvider()
    return PoseTeleopSource(provider, clock=clock, frame="world_root", **kwargs), provider, clock


class TestPoseTeleopSourceContract(SourceConformance):
    def make_source(self):
        source, _, clock = make_source()
        return source, clock


def test_schema_shape_and_order() -> None:
    schema = pose_schema()
    assert schema.ndim == 14
    assert schema.names[:7] == ("left_x", "left_y", "left_z", "left_qx", "left_qy", "left_qz", "left_qw")
    assert schema.names[7:] == ("right_x", "right_y", "right_z", "right_qx", "right_qy", "right_qz", "right_qw")
    assert schema.space.value == "cartesian" and schema.semantics.value == "absolute"


def test_values_follow_schema_order() -> None:
    source, _, clock = make_source()
    packet = source.poll(None, clock.now())
    assert packet is not None
    np.testing.assert_allclose(packet.values[:3], LEFT)
    np.testing.assert_allclose(packet.values[7:10], RIGHT)
    assert packet.source.kind == "teleop"


def test_missing_arm_yields_no_action() -> None:
    source, provider, clock = make_source()
    provider.payload = {"left": tip(LEFT)}
    assert source.poll(None, clock.now()) is None
    assert source.stats()["missing"] == 1


def test_untracked_arm_yields_no_action() -> None:
    source, provider, clock = make_source()
    provider.payload = {"left": tip(LEFT), "right": tip(RIGHT, tracked=False)}
    assert source.poll(None, clock.now()) is None
    assert source.stats()["untracked"] == 1


def test_stale_sample_yields_no_action() -> None:
    source, provider, clock = make_source(max_age_s=0.05)
    provider.payload = {"left": tip(age_s=0.2), "right": tip(RIGHT, age_s=0.2)}
    assert source.poll(None, clock.now()) is None
    assert source.stats()["stale"] == 1


def test_fresh_sample_is_accepted() -> None:
    source, provider, clock = make_source(max_age_s=0.05)
    provider.payload = {"left": tip(age_s=0.01), "right": tip(RIGHT, age_s=0.01)}
    assert source.poll(None, clock.now()) is not None


def test_empty_sample_yields_no_action() -> None:
    source, provider, clock = make_source()
    provider.payload = None
    assert source.poll(None, clock.now()) is None


def test_single_arm_mode_holds_last_valid_pose() -> None:
    source, provider, clock = make_source(require_both_arms=False)
    assert source.poll(None, clock.now()) is not None
    provider.payload = {"left": tip((0.2, 0.2, 0.2))}
    packet = source.poll(None, clock.now())
    assert packet is not None
    np.testing.assert_allclose(packet.values[7:10], RIGHT)
    np.testing.assert_allclose(packet.values[:3], (0.2, 0.2, 0.2))


def test_single_arm_mode_requires_first_valid_sample() -> None:
    source, provider, clock = make_source(require_both_arms=False)
    provider.payload = {"left": tip(LEFT)}
    assert source.poll(None, clock.now()) is None


def test_unknown_arm_is_a_contract_error() -> None:
    source, provider, clock = make_source()
    provider.payload = {"left": tip(), "right": tip(RIGHT), "middle": tip()}
    with pytest.raises(ContractError, match="契约之外的臂"):
        source.poll(None, clock.now())


def test_wrong_provider_type_is_a_contract_error() -> None:
    source, provider, clock = make_source()
    provider.payload = {"left": tip(), "right": {"position": [0, 0, 0]}}  # type: ignore[dict-item]
    with pytest.raises(ContractError, match="ArmTipPose"):
        source.poll(None, clock.now())


def test_non_unit_quaternion_is_rejected_at_construction() -> None:
    with pytest.raises(ContractError, match="四元数"):
        ArmTipPose(LEFT, (0.0, 0.0, 0.0, 0.5))


def test_non_finite_pose_is_rejected() -> None:
    with pytest.raises(ContractError, match="NaN/Inf"):
        ArmTipPose((float("nan"), 0.0, 0.0), IDENTITY_Q)


def test_reset_clears_held_pose() -> None:
    source, provider, clock = make_source(require_both_arms=False)
    source.poll(None, clock.now())
    source.reset()
    provider.payload = {"left": tip(LEFT)}
    assert source.poll(None, clock.now()) is None


def test_schema_with_odd_dimensions_is_rejected() -> None:
    clock = FakeClock()
    bad = ActionSchema(dims=pose_schema().dims[:-1])
    with pytest.raises(ContractError, match="每条臂"):
        PoseTeleopSource(FakeProvider(), clock=clock, schema=bad)


def test_loop_delivers_pose_packets() -> None:
    source, _, clock = make_source()
    sink = FakeSink(source.schema, clock=clock)
    loop = ControlLoop(sink, SourceArbiter(policy=source, clock=clock), clock=clock)
    results = loop.run(3, advance=1 / 30)
    assert all(r.applied is not None for r in results)
    np.testing.assert_allclose(results[-1].applied.applied[7:10], RIGHT)


def test_takeover_through_arbiter_uses_prime_hook() -> None:
    """位姿源没有内部积分状态，prime 应为无害的空实现（不抛异常）。"""
    source, _, clock = make_source()
    source.prime(None)
    assert source.poll(None, clock.now()) is not None
    _ = ObservationSchema(state_dims=source.schema.dims)
