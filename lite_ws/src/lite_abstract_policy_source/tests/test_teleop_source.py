"""TeleopSource：直映射、无跳变接管、力反馈通道。"""

from __future__ import annotations

import numpy as np
import pytest

from dcpolicy.clock import FakeClock
from dcpolicy.errors import ContractError
from dcpolicy.schema import ActionSchema, ActionSpace, Dim
from dcpolicy.source import DirectJointAdapter, PoseDeltaAdapter, TeleopSource
from dcpolicy.types import AppliedAction

from dcpolicy.conformance import FakeTeleopDevice, make_obs
from dcpolicy.conformance import SourceConformance


def joint_schema(dim: int = 4) -> ActionSchema:
    return ActionSchema(
        dims=tuple(Dim(f"j{i}", unit="rad") for i in range(dim)),
        frame="joints",
        control_period=0.02,
    )


def make_teleop(dim: int = 4, feedback=None) -> tuple[TeleopSource, FakeTeleopDevice, FakeClock]:
    clock = FakeClock()
    schema = joint_schema(dim)
    device = FakeTeleopDevice({f"j{i}": 0.0 for i in range(dim)})
    source = TeleopSource(device, schema, clock=clock, feedback=feedback)
    return source, device, clock


class TestTeleopSourceConformance(SourceConformance):
    def make_source(self):
        source, _, clock = make_teleop()
        return source, clock


def test_direct_adapter_maps_by_schema_order() -> None:
    source, device, clock = make_teleop(dim=3)
    device.set(j0=1.0, j1=2.0, j2=3.0)
    packet = source.poll(None, clock.now())
    assert packet is not None
    np.testing.assert_allclose(packet.values, [1.0, 2.0, 3.0])
    assert packet.source.kind == "teleop"


def test_missing_device_key_is_a_contract_error() -> None:
    source, device, clock = make_teleop(dim=2)
    device._values = {"j0": 1.0}
    with pytest.raises(ContractError, match="缺少读数"):
        source.poll(None, clock.now())


def test_disconnected_device_produces_nothing() -> None:
    source, device, clock = make_teleop()
    device._connected = False
    assert source.poll(None, clock.now()) is None


def test_prime_makes_takeover_bumpless() -> None:
    """机器人当前在 1.5 rad，领航臂读数是 0：接管后第一拍必须仍在 1.5，不能跳。"""
    source, device, clock = make_teleop(dim=2)
    obs = make_obs(source.schema, clock.now(), state=np.array([1.5, 1.5]))
    source.prime(obs)
    packet = source.poll(obs, clock.now())
    assert packet is not None
    np.testing.assert_allclose(packet.values, [1.5, 1.5])

    # 接管之后跟手：领航臂再动 0.2，机器人跟着走 0.2
    device.set(j0=0.2)
    clock.advance(0.02)
    moved = source.poll(obs, clock.now())
    assert moved is not None
    np.testing.assert_allclose(moved.values, [1.7, 1.5])


def test_feedback_channel_receives_applied_action() -> None:
    captured: list[np.ndarray] = []

    def feedback(applied: AppliedAction):
        captured.append(np.asarray(applied.applied))
        return {"torque": float(applied.applied[0])}

    source, device, clock = make_teleop(dim=2, feedback=feedback)
    packet = source.poll(None, clock.now())
    assert packet is not None
    applied = AppliedAction(
        requested=packet.values,
        applied=packet.values,
        schema=packet.schema,
        t_applied=clock.now(),
    )
    source.on_applied(applied)
    assert len(captured) == 1
    assert device.feedback == [{"torque": 0.0}]
    assert source.stats()["feedback_sent"] == 1


def test_feedback_is_skipped_for_rejected_action() -> None:
    source, device, clock = make_teleop(dim=2, feedback=lambda a: {"x": 1.0})
    packet = source.poll(None, clock.now())
    assert packet is not None
    rejected = AppliedAction.rejected_packet(packet, "stopped", clock.now())
    source.on_applied(rejected)
    assert device.feedback == []


def test_pose_delta_adapter_integrates_and_seeds_from_state() -> None:
    schema = ActionSchema(
        dims=tuple(Dim(f"p{i}", unit="m") for i in range(6)),
        space=ActionSpace.CARTESIAN,
        frame="base_link",
    )
    clock = FakeClock()
    device = FakeTeleopDevice({"dx": 0.0, "dy": 0.0, "dz": 0.0, "drx": 0.0, "dry": 0.0, "drz": 0.0})
    adapter = PoseDeltaAdapter(dims=6)
    source = TeleopSource(device, schema, adapter=adapter, clock=clock)
    obs = make_obs(schema, clock.now(), state=np.array([0.1, 0.2, 0.3, 0.0, 0.0, 0.0]))
    source.prime(obs)
    first = source.poll(obs, clock.now())
    assert first is not None
    np.testing.assert_allclose(first.values, [0.1, 0.2, 0.3, 0.0, 0.0, 0.0])

    device.set(dx=0.05)
    second = source.poll(obs, clock.now())
    assert second is not None
    np.testing.assert_allclose(second.values, [0.15, 0.2, 0.3, 0.0, 0.0, 0.0])


def test_close_is_forwarded_to_device() -> None:
    source, device, _ = make_teleop()
    source.close()
    assert device.closed
