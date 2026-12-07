"""② 的注册表就是白名单：只能拉起明确列出的 checkpoint。"""

from __future__ import annotations

import pathlib

import pytest

from call_policy_tools.registry import PolicyRegistry, PolicySpec


def _yaml(tmp_path: pathlib.Path, ckpt: pathlib.Path) -> pathlib.Path:
    path = tmp_path / "policies.yaml"
    path.write_text(
        f"""
repo_root: /opt/openpi
command: ["uv", "run", "scripts/serve_policy.py"]
policies:
  pi05_lite:
    config: pi05_deepcybo_lite
    dir: {ckpt}
    port: 8000
    prompt: "pick up the red block"
  act_lite:
    config: act_deepcybo_lite
    dir: {ckpt}
    port: 8001
""",
        encoding="utf-8",
    )
    return path


def test_registry_loads_and_builds_argv(tmp_path: pathlib.Path) -> None:
    ckpt = tmp_path / "ckpt"
    ckpt.mkdir()
    registry = PolicyRegistry.from_file(_yaml(tmp_path, ckpt))
    assert registry.names() == ("act_lite", "pi05_lite")
    spec = registry.get("pi05_lite")
    assert spec.config == "pi05_deepcybo_lite"
    assert spec.port == 8000
    assert spec.default_prompt == "pick up the red block"
    argv = registry.argv("pi05_lite")
    assert argv[:3] == ["uv", "run", "scripts/serve_policy.py"]
    assert "policy:checkpoint" in argv
    assert "--policy.config=pi05_deepcybo_lite" in argv
    assert f"--policy.dir={ckpt}" in argv
    assert "--port=8000" in argv


def test_unknown_name_is_refused(tmp_path: pathlib.Path) -> None:
    ckpt = tmp_path / "ckpt"
    ckpt.mkdir()
    registry = PolicyRegistry.from_file(_yaml(tmp_path, ckpt))
    with pytest.raises(KeyError):
        registry.get("rm -rf /")


def test_missing_checkpoint_directory_fails_at_load(tmp_path: pathlib.Path) -> None:
    path = tmp_path / "policies.yaml"
    path.write_text(
        "repo_root: /opt/openpi\npolicies:\n  ghost:\n    config: c\n    dir: /nope/missing\n",
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="does not exist"):
        PolicyRegistry.from_file(path)


def test_spec_rejects_bad_port_and_empty_fields() -> None:
    with pytest.raises(ValueError):
        PolicySpec(name="a", config="c", directory="/tmp", port=0)
    with pytest.raises(ValueError):
        PolicySpec(name="", config="c", directory="/tmp")


def test_registry_requires_repo_root() -> None:
    with pytest.raises(ValueError, match="repo_root"):
        PolicyRegistry.from_dict({"policies": {}})
