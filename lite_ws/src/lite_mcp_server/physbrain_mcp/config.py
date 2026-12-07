"""配置：一份 YAML + 环境变量覆盖。

设计取舍：**所有会随赛场变化的量都进配置**（模型地址、模型名、端口、token、并发），
代码里不留硬编码。环境变量优先级最高，方便同一份镜像在不同机器上跑：

    PHYSBRAIN_CONFIG     配置文件路径（默认 config/physbrain.yaml）
    PHYSBRAIN_OLLAMA_URL 模型服务地址，覆盖 ollama.base_url
    PHYSBRAIN_MCP_TOKEN  Bearer token（逗号分隔可给多个），覆盖 server.tokens
    PHYSBRAIN_HOST/PORT  监听地址与端口
"""

from __future__ import annotations

import os
import pathlib
from dataclasses import dataclass, field

DEFAULT_CONFIG = pathlib.Path(__file__).resolve().parent.parent / "config" / "physbrain.yaml"


@dataclass(frozen=True)
class ModelTier:
    """一个可服务的模型档位。``tier`` 是工具面上的名字，``name`` 是 Ollama 里的模型名。"""

    tier: str
    name: str
    num_ctx: int = 4096
    timeout_s: float = 180.0
    note: str = ""


@dataclass
class Limits:
    max_concurrent: int = 1
    queue_wait_s: float = 20.0
    max_image_mb: float = 12.0


@dataclass
class OllamaConfig:
    base_url: str = "http://127.0.0.1:11434"
    keep_alive: str = "5m"
    connect_timeout_s: float = 5.0


@dataclass
class ServerConfig:
    host: str = "127.0.0.1"
    port: int = 8800
    path: str = "/mcp"
    tokens: tuple[str, ...] = ()
    # 额外放行的 Host（MCP SDK 的 DNS-rebinding 防护用）。
    # 留空则自动推导：本机所有 IP + 主机名，都带 :* 端口通配。
    allowed_hosts: tuple[str, ...] = ()


@dataclass
class Config:
    server: ServerConfig = field(default_factory=ServerConfig)
    ollama: OllamaConfig = field(default_factory=OllamaConfig)
    limits: Limits = field(default_factory=Limits)
    tiers: dict[str, ModelTier] = field(default_factory=dict)
    default_tier: str = "small"
    image_allow_dir: str = "/tmp"
    prestudy: bool = False

    def tier_or_default(self, tier: str | None) -> ModelTier:
        key = (tier or self.default_tier).strip().lower()
        if key not in self.tiers:
            raise KeyError(
                f"unknown tier {tier!r}; available: {sorted(self.tiers)}"
            )
        return self.tiers[key]


def _tiers_from_dict(raw: dict, ollama_url: str) -> dict[str, ModelTier]:
    tiers: dict[str, ModelTier] = {}
    for key, spec in (raw or {}).items():
        if not isinstance(spec, dict):
            continue
        name = str(spec.get("name") or "").strip()
        if not name:
            continue
        tiers[str(key)] = ModelTier(
            tier=str(key),
            name=name,
            num_ctx=int(spec.get("num_ctx", 4096)),
            timeout_s=float(spec.get("timeout_s", 180.0)),
            note=str(spec.get("note", "")),
        )
    return tiers


def _defaults() -> Config:
    """没有配置文件时的兜底：与本次部署实测的档位一致。"""
    return Config(
        tiers={
            "small": ModelTier("small", "physbrain1.5:2b", 8192, 120.0, "fast, lower quality"),
            "large": ModelTier("large", "physbrain1.5:8b", 4096, 240.0, "slower, best quality"),
        }
    )


def load_config(path: str | os.PathLike | None = None) -> Config:
    """读 YAML，应用环境变量覆盖。缺文件时用内置默认值（不报错，便于快速试跑）。"""
    cfg = _defaults()
    target = pathlib.Path(path or os.environ.get("PHYSBRAIN_CONFIG", DEFAULT_CONFIG))

    if target.is_file():
        import yaml  # 局部 import：不装 yaml 也能跑默认档位

        raw = yaml.safe_load(target.read_text()) or {}
        srv = raw.get("server") or {}
        cfg.server = ServerConfig(
            host=str(srv.get("host", cfg.server.host)),
            port=int(srv.get("port", cfg.server.port)),
            path=str(srv.get("path", cfg.server.path)),
            tokens=tuple(str(t) for t in (srv.get("tokens") or ()) if str(t).strip()),
            allowed_hosts=tuple(str(h) for h in (srv.get("allowed_hosts") or ()) if str(h).strip()),
        )
        o = raw.get("ollama") or {}
        cfg.ollama = OllamaConfig(
            base_url=str(o.get("base_url", cfg.ollama.base_url)).rstrip("/"),
            keep_alive=str(o.get("keep_alive", cfg.ollama.keep_alive)),
            connect_timeout_s=float(o.get("connect_timeout_s", cfg.ollama.connect_timeout_s)),
        )
        lim = raw.get("limits") or {}
        cfg.limits = Limits(
            max_concurrent=int(lim.get("max_concurrent", cfg.limits.max_concurrent)),
            queue_wait_s=float(lim.get("queue_wait_s", cfg.limits.queue_wait_s)),
            max_image_mb=float(lim.get("max_image_mb", cfg.limits.max_image_mb)),
        )
        cfg.tiers = _tiers_from_dict(raw.get("models"), cfg.ollama.base_url) or cfg.tiers
        cfg.default_tier = str(raw.get("default_tier") or cfg.default_tier)
        cfg.image_allow_dir = str(raw.get("image_allow_dir") or cfg.image_allow_dir)
        cfg.prestudy = bool((raw.get("prestudy") or {}).get("enabled", False))

    # --- 环境变量覆盖（最高优先级）---
    if url := os.environ.get("PHYSBRAIN_OLLAMA_URL"):
        cfg.ollama.base_url = url.rstrip("/")
    if host := os.environ.get("PHYSBRAIN_HOST"):
        cfg.server.host = host
    if port := os.environ.get("PHYSBRAIN_PORT"):
        cfg.server.port = int(port)
    if os.environ.get("PHYSBRAIN_PRESTUDY", "").lower() in ("1", "true", "on"):
        cfg.prestudy = True
    env_tokens = [t.strip() for t in os.environ.get("PHYSBRAIN_MCP_TOKEN", "").split(",") if t.strip()]
    if env_tokens:
        cfg.server.tokens = tuple(env_tokens)

    if cfg.default_tier not in cfg.tiers and cfg.tiers:
        cfg.default_tier = sorted(cfg.tiers)[0]
    return cfg
