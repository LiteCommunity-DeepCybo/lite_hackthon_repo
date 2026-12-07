"""部署清单：契约指纹、JSON 往返、拒绝不匹配。"""

from __future__ import annotations

import pytest

from dcpolicy.errors import ContractError
from dcpolicy.manifest import DeploymentManifest, hash_norm_stats, validate_deployment
from integrations.normalization import NormStats
from dcpolicy.conformance import loopback_schema
from dcpolicy.schema import CameraSpec, ObservationSchema
from dcpolicy.conformance import observation_schema_for
from dcpolicy.wire import PROTOCOL_VERSION


def build_manifest(**kwargs) -> DeploymentManifest:
    schema = loopback_schema(dim=4)
    return DeploymentManifest.build(
        policy_name="loopback",
        policy_version="ckpt-7",
        action_schema=schema,
        observation_schema=observation_schema_for(schema),
        **kwargs,
    )


def test_manifest_roundtrip(tmp_path) -> None:
    manifest = build_manifest(git_sha="deadbeef")
    path = manifest.save(tmp_path)
    assert path.name == "deployment.json"
    loaded = DeploymentManifest.load(tmp_path)
    assert loaded == manifest
    assert loaded.git_sha == "deadbeef"
    assert loaded.protocol == PROTOCOL_VERSION


def test_validate_accepts_matching_contract() -> None:
    schema = loopback_schema(dim=4)
    manifest = build_manifest()
    validate_deployment(
        manifest,
        action_schema=schema,
        observation_schema=observation_schema_for(schema),
        protocol=PROTOCOL_VERSION,
    )


def test_validate_rejects_changed_action_contract() -> None:
    manifest = build_manifest()
    changed = loopback_schema(dim=5)
    with pytest.raises(ContractError, match="动作契约"):
        validate_deployment(manifest, action_schema=changed)


def test_validate_rejects_changed_camera_set() -> None:
    schema = loopback_schema(dim=4)
    obs = observation_schema_for(schema)
    manifest = DeploymentManifest.build(
        policy_name="loopback",
        policy_version="ckpt-7",
        action_schema=schema,
        observation_schema=obs,
    )
    with_camera = ObservationSchema(
        state_dims=obs.state_dims,
        cameras=(CameraSpec("head", 8, 8),),
        frame=obs.frame,
    )
    with pytest.raises(ContractError, match="观测契约"):
        validate_deployment(manifest, action_schema=schema, observation_schema=with_camera)


def test_validate_rejects_protocol_drift() -> None:
    manifest = build_manifest()
    with pytest.raises(ContractError, match="协议版本"):
        validate_deployment(manifest, action_schema=loopback_schema(dim=4), protocol=PROTOCOL_VERSION + 1)


def test_norm_stats_hash_changes_with_stats() -> None:
    a = hash_norm_stats(NormStats(mean=(0.0,), std=(1.0,)))
    b = hash_norm_stats(NormStats(mean=(0.0,), std=(2.0,)))
    assert a != b
    assert hash_norm_stats(None) == ""


def test_load_missing_manifest_raises(tmp_path) -> None:
    with pytest.raises(FileNotFoundError):
        DeploymentManifest.load(tmp_path)
