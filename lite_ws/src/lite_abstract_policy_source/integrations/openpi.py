"""openpi 策略服务适配（websocket + msgpack_numpy）。

对着你们 fork（``TeamLite-DeepCybo/openpi``）的真实实现：

* 连上先发一帧 metadata，之后 ``obs dict -> {"actions": (H, A), "server_timing"}``；
* ``DeepCyboLiteInputs`` 吃 ``{"state", "images": {"image_head", ...}, "prompt"}``；
  另支持 openpi 文档里的 flat 形状；
* 归一化在服务端，客户端不做——所以 ``ModelSource(post=None)``；
* 客户端原有的 ``ActionChunkBroker`` 可以下线：块队列/逐拍切片/超龄作废由
  ``ModelSource`` 负责（多了 ``execute_steps`` 与 ``on_applied`` 记账）。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Mapping, Protocol

import numpy as np

from dcpolicy.errors import ContractError, WireError
from dcpolicy.policy.base import (
    Policy,
    PolicyCapabilities,
    PolicyConfig,
    ResetScope,
    register_policy,
    register_policy_config,
)
from dcpolicy.schema import ActionSchema
from dcpolicy.types import ActionChunk, Observation, ObservationBatch, SourceRef

DEFAULT_IMAGE_KEYS: Mapping[str, str] = {
    "head": "image_head",
    "wrist_left": "image_wrist_left",
    "wrist_right": "image_wrist_right",
}


# --- 报文映射 ---------------------------------------------------------------
def encode_batch(
    batch: ObservationBatch,
    *,
    prompt: str | None = None,
    image_keys: Mapping[str, str] | None = None,
    key_style: str = "nested",
) -> dict[str, Any]:
    if key_style not in {"nested", "flat"}:
        raise ValueError(f"key_style 只支持 nested/flat，收到 {key_style!r}")
    renames = dict(DEFAULT_IMAGE_KEYS if image_keys is None else image_keys)
    images = {renames.get(name, name): frame for name, frame in batch.images.items()}
    state = (
        np.asarray(batch.state, dtype=np.float32)
        if batch.state is not None
        else np.zeros(0, dtype=np.float32)
    )

    if key_style == "nested":
        payload: dict[str, Any] = {"state": state, "images": images}
    else:
        payload = {"observation/state": state}
        for name, frame in images.items():
            payload[f"observation/{name}"] = frame

    text = prompt if prompt is not None else batch.language
    if text:
        payload["prompt"] = text
    return payload


def encode_observation(
    obs: Observation,
    *,
    prompt: str | None = None,
    image_keys: Mapping[str, str] | None = None,
    key_style: str = "nested",
) -> dict[str, Any]:
    return encode_batch(
        ObservationBatch.from_observation(obs, language=prompt),
        image_keys=image_keys,
        key_style=key_style,
    )


def decode_action_chunk(
    response: Mapping[str, Any],
    schema: ActionSchema,
    *,
    t_predict: float,
    source: SourceRef,
    chunk_id: int = 0,
    dt: float | None = None,
) -> ActionChunk:
    if not isinstance(response, Mapping):
        raise WireError(f"策略响应必须是 dict，收到 {type(response).__name__}")
    if "actions" not in response:
        raise WireError(f"策略响应缺少 'actions'，实际键：{sorted(response)}")
    values = np.asarray(response["actions"], dtype=np.float64)
    if values.ndim != 2:
        raise WireError(f"actions 必须是 (H, A)，收到 shape={values.shape}")
    if values.shape[1] != schema.ndim:
        raise WireError(
            f"动作维度 {values.shape[1]} 与契约 {schema.ndim} 不符："
            "检查训练侧 JOINT_NAMES 与 profile 生成的顺序是否一致"
        )
    if values.shape[0] <= 0 or not np.all(np.isfinite(values)):
        raise WireError("actions 的 horizon 必须为正且全部有限")
    meta: dict[str, Any] = {}
    timing = response.get("server_timing")
    if isinstance(timing, Mapping):
        meta["server_timing"] = dict(timing)
    return ActionChunk(
        values=values,
        schema=schema,
        dt=float(dt if dt is not None else schema.control_period),
        t_predict=float(t_predict),
        source=source,
        chunk_id=int(chunk_id),
        meta=meta,
    )


def check_server_metadata(metadata: Mapping[str, Any] | None, schema: ActionSchema) -> dict[str, Any]:
    metadata = dict(metadata or {})
    action_dim = metadata.get("action_dim")
    if action_dim is not None and int(action_dim) != schema.ndim:
        raise WireError(
            f"服务端 action_dim={action_dim} 与本端契约 {schema.ndim} 不符（两侧 JOINT_NAMES 不同源）"
        )
    return metadata


# --- 策略适配 ---------------------------------------------------------------
class PolicyClient(Protocol):
    """与 ``openpi_client.base_policy.BasePolicy`` 同形的鸭子类型。"""

    def infer(self, obs: dict[str, Any]) -> dict[str, Any]: ...


@register_policy_config
@dataclass(frozen=True)
class OpenPIConfig(PolicyConfig):
    type: str = "openpi"
    action_horizon: int = 50
    n_action_steps: int = 50
    key_style: str = "nested"
    version: str = ""


@register_policy
class OpenPIPolicy(Policy):
    name = "openpi"
    config_class = OpenPIConfig

    def __init__(
        self,
        config: OpenPIConfig | None = None,
        *,
        client: PolicyClient,
        schema: ActionSchema,
        prompt: str | None = None,
        image_keys: Mapping[str, str] | None = None,
        server_metadata: Mapping[str, Any] | None = None,
    ) -> None:
        config = config or OpenPIConfig()
        super().__init__(config)
        self._client = client
        self._schema = schema
        self._image_keys = dict(DEFAULT_IMAGE_KEYS if image_keys is None else image_keys)
        self._chunk_id = 0
        self.prompt = prompt  # 换指令不需要重连：prompt 随每次请求带
        self.server_metadata = check_server_metadata(server_metadata, schema)

    @property
    def action_schema(self) -> ActionSchema:
        return self._schema

    @property
    def capabilities(self) -> PolicyCapabilities:
        horizon = int(self.config.action_horizon)
        if horizon <= 0:
            raise ContractError(f"action_horizon 必须为正，收到 {horizon}")
        return PolicyCapabilities(
            chunk_size=horizon,
            n_action_steps=max(1, min(int(self.config.n_action_steps), horizon)),
            requires_history=(0,),
        )

    def reset(self, scope: ResetScope = ResetScope.EPISODE) -> None:
        if scope in (ResetScope.EPISODE, ResetScope.SESSION):
            reset = getattr(self._client, "reset", None)
            if callable(reset):
                reset()
            self._chunk_id = 0

    def predict(self, obs: ObservationBatch) -> ActionChunk:
        payload = encode_batch(
            obs,
            prompt=self.prompt,
            image_keys=self._image_keys,
            key_style=self.config.key_style,
        )
        response = self._client.infer(payload)
        self._chunk_id += 1
        chunk = decode_action_chunk(
            response,
            self._schema,
            t_predict=obs.t_capture,
            source=self.source_ref(),
            chunk_id=self._chunk_id,
        )
        if len(chunk) != self.capabilities.chunk_size:
            raise ContractError(
                f"服务端返回 {len(chunk)} 步，但配置 action_horizon={self.capabilities.chunk_size}；"
                "两侧 horizon 不一致会让执行长度和归一化长度对不上"
            )
        return chunk

    def source_ref(self) -> SourceRef:
        env = str(self.server_metadata.get("env", "")) if self.server_metadata else ""
        return SourceRef(
            kind="model",
            name=f"{self.name}:{env}" if env else self.name,
            version=self.config.version,
            fingerprint=self._schema.fingerprint(),
        )
