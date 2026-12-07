"""部署清单：CD 的门禁。

checkpoint 目录里放一份 ``deployment.json``，把"这份权重能跟哪种机器人、哪套采集配置
对话"钉死。启动时校验，不匹配就拒绝加载 —— 而不是等第一帧动作形状不对再炸。

清单内容（全部是内容哈希，不是版本号字符串）：
* action schema 指纹：关节顺序/单位/语义变了就变。
* observation schema 指纹：相机与状态维度变了就变。
* 归一化统计量哈希：训练侧换过数据统计就必须重新导出。
* 协议版本：跨进程两侧必须一致。
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping

from .errors import ContractError
from .schema import ActionSchema, ObservationSchema
from .wire import PROTOCOL_VERSION

MANIFEST_FILENAME = "deployment.json"


def hash_norm_stats(stats: Mapping[str, Any] | None) -> str:
    """归一化统计量的内容哈希（统计量形态由训练侧决定，这里只认一份可哈希的字典）。"""
    if stats is None:
        return ""
    payload = stats.to_dict() if hasattr(stats, "to_dict") else stats
    if not payload:
        return ""
    blob = json.dumps(dict(payload), sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(blob.encode("utf-8")).hexdigest()[:16]


@dataclass(frozen=True)
class DeploymentManifest:
    policy_name: str
    policy_version: str
    action_schema: str
    observation_schema: str = ""
    protocol: int = PROTOCOL_VERSION
    norm_stats_hash: str = ""
    git_sha: str = ""
    created_at: str = ""

    def to_dict(self) -> dict[str, Any]:
        return {
            "policy_name": self.policy_name,
            "policy_version": self.policy_version,
            "action_schema": self.action_schema,
            "observation_schema": self.observation_schema,
            "protocol": self.protocol,
            "norm_stats_hash": self.norm_stats_hash,
            "git_sha": self.git_sha,
            "created_at": self.created_at,
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> DeploymentManifest:
        missing = [k for k in ("policy_name", "policy_version", "action_schema") if k not in data]
        if missing:
            raise ContractError(f"部署清单缺少字段：{missing}")
        return cls(
            policy_name=str(data["policy_name"]),
            policy_version=str(data["policy_version"]),
            action_schema=str(data["action_schema"]),
            observation_schema=str(data.get("observation_schema", "")),
            protocol=int(data.get("protocol", PROTOCOL_VERSION)),
            norm_stats_hash=str(data.get("norm_stats_hash", "")),
            git_sha=str(data.get("git_sha", "")),
            created_at=str(data.get("created_at", "")),
        )

    @classmethod
    def build(
        cls,
        *,
        policy_name: str,
        policy_version: str,
        action_schema: ActionSchema,
        observation_schema: ObservationSchema | None = None,
        norm_stats: Mapping[str, Any] | None = None,
        git_sha: str = "",
        protocol: int = PROTOCOL_VERSION,
        created_at: str | None = None,
    ) -> DeploymentManifest:
        return cls(
            policy_name=policy_name,
            policy_version=policy_version,
            action_schema=action_schema.fingerprint(),
            observation_schema=observation_schema.fingerprint() if observation_schema else "",
            protocol=protocol,
            norm_stats_hash=hash_norm_stats(norm_stats),
            git_sha=git_sha,
            created_at=created_at or datetime.now(timezone.utc).isoformat(timespec="seconds"),
        )

    def save(self, directory: str | Path) -> Path:
        path = Path(directory)
        path.mkdir(parents=True, exist_ok=True)
        target = path / MANIFEST_FILENAME
        target.write_text(json.dumps(self.to_dict(), indent=2, ensure_ascii=False), encoding="utf-8")
        return target

    @classmethod
    def load(cls, directory: str | Path) -> DeploymentManifest:
        target = Path(directory) / MANIFEST_FILENAME
        if not target.is_file():
            raise FileNotFoundError(f"缺少部署清单：{target}（CD 门禁要求 checkpoint 自带 manifest）")
        return cls.from_dict(json.loads(target.read_text(encoding="utf-8")))


def validate_deployment(
    manifest: DeploymentManifest,
    *,
    action_schema: ActionSchema,
    observation_schema: ObservationSchema | None = None,
    protocol: int | None = None,
) -> None:
    """启动期校验：清单里的契约必须与现场一致。"""
    if manifest.action_schema != action_schema.fingerprint():
        raise ContractError(
            "动作契约与 checkpoint 不一致，拒绝加载：\n"
            f"  checkpoint 指纹: {manifest.action_schema}\n"
            f"  现场    指纹: {action_schema.fingerprint()}\n"
            f"  现场契约: {action_schema.describe()}\n"
            "请确认关节顺序/单位/语义没有被改动；若确实改了，重新训练并重新导出 manifest。"
        )
    if observation_schema is not None and manifest.observation_schema:
        if manifest.observation_schema != observation_schema.fingerprint():
            raise ContractError(
                "观测契约与 checkpoint 不一致（相机或状态维度变了）：\n"
                f"  checkpoint: {manifest.observation_schema}\n  现场: {observation_schema.fingerprint()}"
            )
    if protocol is not None and manifest.protocol != protocol:
        raise ContractError(
            f"协议版本不一致：manifest={manifest.protocol}，本进程={protocol}。"
            "跨进程部署必须同步升级，禁止静默降级。"
        )
