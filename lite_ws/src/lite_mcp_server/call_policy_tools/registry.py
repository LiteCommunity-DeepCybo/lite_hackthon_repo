"""Policy registry: a whitelist of launchable policies (no arbitrary paths).

The agent may only start entries listed here; ``dir`` must exist on disk. This
keeps ``launch_policy`` from becoming an arbitrary-command tool.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping

import yaml


@dataclass(frozen=True)
class PolicySpec:
    name: str
    config: str
    directory: str
    port: int = 8000
    host: str = "127.0.0.1"
    api_key_env: str | None = None
    extra_args: tuple[str, ...] = ()
    # 该 checkpoint 训练时用的指令；agent 若不再覆盖，就沿用这个默认子任务描述
    default_prompt: str = ""

    def __post_init__(self) -> None:
        if not self.name or not self.config or not self.directory:
            raise ValueError("policy spec needs name/config/directory")
        if not (0 < int(self.port) < 65536):
            raise ValueError(f"{self.name}: invalid port {self.port}")


@dataclass(frozen=True)
class PolicyRegistry:
    repo_root: str
    command: tuple[str, ...] = ("uv", "run", "scripts/serve_policy.py")
    policies: Mapping[str, PolicySpec] = field(default_factory=dict)

    def names(self) -> tuple[str, ...]:
        return tuple(sorted(self.policies))

    def get(self, name: str) -> PolicySpec:
        if name not in self.policies:
            raise KeyError(f"unknown policy {name!r}; available: {list(self.names())}")
        return self.policies[name]

    def argv(self, name: str) -> list[str]:
        """Build the launch command for one policy (never shell=True)."""
        spec = self.get(name)
        argv = [*self.command, "policy:checkpoint", f"--policy.config={spec.config}",
                f"--policy.dir={spec.directory}", f"--port={spec.port}"]
        argv.extend(spec.extra_args)
        return argv

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> PolicyRegistry:
        repo_root = str(data.get("repo_root", "")).strip()
        if not repo_root:
            raise ValueError("policy registry needs repo_root")
        command = tuple(str(part) for part in data.get("command", ("uv", "run", "scripts/serve_policy.py")))
        if not command:
            raise ValueError("policy registry needs a non-empty command")
        policies: dict[str, PolicySpec] = {}
        for name, raw in (data.get("policies") or {}).items():
            raw = dict(raw or {})
            spec = PolicySpec(
                name=str(name),
                config=str(raw.get("config", "")),
                directory=str(raw.get("dir", raw.get("directory", ""))),
                port=int(raw.get("port", 8000)),
                host=str(raw.get("host", "127.0.0.1")),
                api_key_env=raw.get("api_key_env"),
                extra_args=tuple(str(a) for a in raw.get("extra_args", ())),
                default_prompt=" ".join(str(raw.get("prompt", raw.get("default_prompt", ""))).split()),
            )
            if not Path(spec.directory).is_dir():
                raise ValueError(
                    f"policy {spec.name!r}: directory does not exist: {spec.directory} "
                    "(the registry is the whitelist; fix the path before launching)"
                )
            policies[name] = spec
        return cls(repo_root=repo_root, command=command, policies=policies)

    @classmethod
    def from_file(cls, path: str | Path) -> PolicyRegistry:
        with open(path, "r", encoding="utf-8") as handle:
            data = yaml.safe_load(handle) or {}
        if not isinstance(data, dict):
            raise ValueError(f"{path}: policy registry must be a mapping")
        return cls.from_dict(data)
