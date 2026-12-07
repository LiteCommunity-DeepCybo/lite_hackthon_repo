"""openpi 适配：观测字典、动作块、metadata 自检、与 ModelSource 的配合。"""

from __future__ import annotations

import numpy as np
import pytest

from dcpolicy.clock import FakeClock
from dcpolicy.errors import ContractError, WireError
from integrations.openpi import OpenPIConfig, OpenPIPolicy
from integrations.lite_schema import build_schemas, load_robot_profile
from dcpolicy.runtime import ControlLoop, ControlMode, SourceArbiter
from dcpolicy.schema import ActionSchema, CameraSpec, Dim, ObservationSchema
from dcpolicy.conformance import FakeSink, observation_schema_for
from dcpolicy.source import ModelSource
from dcpolicy.types import ObservationBatch
from integrations.openpi import check_server_metadata, decode_action_chunk, encode_batch, encode_observation
from dcpolicy.types import Observation

from pathlib import Path

LITE_PROFILE = Path.home() / ".dsh-ros2" / "robots" / "lite.yaml"


class FakeOpenPIClient:
    """与 openpi_client.WebsocketClientPolicy 同形：infer(dict) -> dict。"""

    def __init__(self, horizon: int, dim: int, *, offset: float = 0.0) -> None:
        self.horizon = horizon
        self.dim = dim
        self.offset = offset
        self.calls: list[dict] = []
        self.resets = 0

    def infer(self, obs: dict) -> dict:
        self.calls.append(obs)
        base = np.full((self.horizon, self.dim), self.offset, dtype=np.float64)
        ramp = np.arange(self.horizon, dtype=np.float64)[:, None]
        return {"actions": base + ramp, "server_timing": {"infer_ms": 12.5, "prev_total_ms": 30.0}}

    def reset(self) -> None:
        self.resets += 1


def batch(dim: int, *, language: str | None = None) -> ObservationBatch:
    return ObservationBatch(
        state=np.zeros(dim, dtype=np.float64),
        images={
            "head": np.zeros((2, 2, 3), dtype=np.uint8),
            "wrist_left": np.zeros((2, 2, 3), dtype=np.uint8),
        },
        language=language,
        t_capture=1.5,
    )


# --- 报文映射 ---------------------------------------------------------------
def test_encode_batch_nested_keys_and_renames() -> None:
    payload = encode_batch(batch(4), prompt="pick the pen")
    assert set(payload) == {"state", "images", "prompt"}
    assert payload["state"].dtype == np.float32
    assert set(payload["images"]) == {"image_head", "image_wrist_left"}
    assert payload["prompt"] == "pick the pen"


def test_encode_batch_flat_style() -> None:
    payload = encode_batch(batch(4), prompt="go", key_style="flat")
    assert "observation/state" in payload
    assert "observation/image_head" in payload
    assert payload["prompt"] == "go"


def test_encode_batch_uses_language_when_no_prompt() -> None:
    payload = encode_batch(batch(4, language="from batch"))
    assert payload["prompt"] == "from batch"


def test_encode_batch_without_state_is_empty_vector() -> None:
    b = ObservationBatch(state=None, images={}, language=None, t_capture=0.0)
    assert encode_batch(b).pop("state").shape == (0,)


def test_decode_action_chunk_checks_dimension() -> None:
    schema = ActionSchema(dims=tuple(Dim(f"j{i}") for i in range(4)))
    from dcpolicy.types import SourceRef

    with pytest.raises(WireError, match="动作维度"):
        decode_action_chunk(
            {"actions": np.zeros((3, 5))}, schema, t_predict=0.0, source=SourceRef("model", "x")
        )
    with pytest.raises(WireError, match="缺少 'actions'"):
        decode_action_chunk({}, schema, t_predict=0.0, source=SourceRef("model", "x"))


def test_decode_action_chunk_carries_server_timing() -> None:
    from dcpolicy.types import SourceRef

    schema = ActionSchema(dims=tuple(Dim(f"j{i}") for i in range(4)))
    chunk = decode_action_chunk(
        {"actions": np.zeros((8, 4)), "server_timing": {"infer_ms": 9.0}},
        schema,
        t_predict=2.0,
        source=SourceRef("model", "openpi"),
        chunk_id=3,
    )
    assert len(chunk) == 8 and chunk.chunk_id == 3
    assert chunk.meta["server_timing"]["infer_ms"] == 9.0


def test_check_server_metadata_rejects_dim_drift() -> None:
    schema = ActionSchema(dims=tuple(Dim(f"j{i}") for i in range(16)))
    with pytest.raises(WireError, match="action_dim"):
        check_server_metadata({"action_dim": 14}, schema)
    assert check_server_metadata({"env": "lite"}, schema)["env"] == "lite"


# --- 策略适配 ---------------------------------------------------------------
def openpi_policy(dim: int = 16, horizon: int = 8, steps: int = 4, **kwargs):
    client = FakeOpenPIClient(horizon, dim, **kwargs)
    schema = ActionSchema(dims=tuple(Dim(f"j{i}") for i in range(dim)))
    policy = OpenPIPolicy(
        OpenPIConfig(action_horizon=horizon, n_action_steps=steps),
        client=client,
        schema=schema,
    )
    return policy, client, schema


def test_predict_returns_chunk_and_forwards_prompt() -> None:
    policy, client, _ = openpi_policy()
    policy.prompt = "stack the blocks"
    chunk = policy.predict(batch(16))
    assert len(chunk) == 8
    assert client.calls[0]["prompt"] == "stack the blocks"
    np.testing.assert_allclose(chunk.values[0], np.zeros(16))


def test_predict_rejects_horizon_mismatch() -> None:
    policy, client, _ = openpi_policy(horizon=8)
    client.horizon = 5  # 服务端配置和本端不一致
    with pytest.raises(ContractError, match="action_horizon"):
        policy.predict(batch(16))


def test_reset_forwards_to_client() -> None:
    policy, client, _ = openpi_policy()
    policy.reset()
    assert client.resets == 1


def test_capabilities_respect_execution_horizon() -> None:
    policy, _, _ = openpi_policy(horizon=8, steps=3)
    caps = policy.capabilities
    assert caps.chunk_size == 8 and caps.n_action_steps == 3


def test_one_chunk_serves_several_control_ticks() -> None:
    """openpi 的 ActionChunkBroker 可以下线：队列与逐拍派发归 ModelSource。"""
    policy, client, schema = openpi_policy(dim=4, horizon=8, steps=4)
    clock = FakeClock()
    source = ModelSource(policy, clock=clock)
    sink = FakeSink(schema, clock=clock)
    arbiter = SourceArbiter(policy=source, clock=clock)
    loop = ControlLoop(sink, arbiter, clock=clock)

    results = loop.run(4, advance=0.05)
    assert all(r.mode is ControlMode.POLICY for r in results)
    assert len(client.calls) == 1, "一块用完之前不应重复请求"
    # 每拍取块内下一行（0,1,2,3）
    assert [float(r.applied.applied[0]) for r in results] == pytest.approx([0.0, 1.0, 2.0, 3.0])

    loop.run(1, advance=0.05)
    assert len(client.calls) == 2, "执行满 n_action_steps 后才重新推理"


def test_source_ref_marks_env() -> None:
    client = FakeOpenPIClient(4, 4)
    schema = ActionSchema(dims=tuple(Dim(f"j{i}") for i in range(4)))
    policy = OpenPIPolicy(
        OpenPIConfig(action_horizon=4, n_action_steps=4),
        client=client,
        schema=schema,
        server_metadata={"env": "deepcybo_lite"},
    )
    assert "deepcybo_lite" in policy.source_ref().name


@pytest.mark.skipif(not LITE_PROFILE.is_file(), reason="本机没有 Prime Lite profile")
def test_real_contract_end_to_end_with_images() -> None:
    """真实 16 维契约 + 三路相机 + openpi 报文，走完整条链路。"""
    build = build_schemas(load_robot_profile(LITE_PROFILE))
    schema = build.action
    obs_schema = ObservationSchema(
        state_dims=build.observation.state_dims,
        cameras=(
            CameraSpec("head", 480, 640),
            CameraSpec("wrist_left", 480, 640),
            CameraSpec("wrist_right", 480, 640),
        ),
        frame="joints",
    )
    client = FakeOpenPIClient(8, schema.ndim)
    policy = OpenPIPolicy(OpenPIConfig(action_horizon=8, n_action_steps=4), client=client, schema=schema)
    policy.prompt = "pick up the pen"
    clock = FakeClock()

    obs = Observation(
        state=np.zeros(obs_schema.ndim),
        schema=obs_schema,
        t_capture=0.0,
        images={
            "head": np.zeros((480, 640, 3), dtype=np.uint8),
            "wrist_left": np.zeros((480, 640, 3), dtype=np.uint8),
            "wrist_right": np.zeros((480, 640, 3), dtype=np.uint8),
        },
    )
    payload = encode_observation(obs, prompt=policy.prompt)
    assert set(payload["images"]) == {"image_head", "image_wrist_left", "image_wrist_right"}
    assert payload["state"].shape == (16,)

    source = ModelSource(policy, clock=clock, max_obs_age_frames=5)
    sink = FakeSink(schema, clock=clock, obs_schema=obs_schema)
    arbiter = SourceArbiter(policy=source, clock=clock)
    loop = ControlLoop(sink, arbiter, clock=clock)
    result = loop.tick()
    assert result.applied is not None
    assert client.calls[0]["prompt"] == "pick up the pen"
