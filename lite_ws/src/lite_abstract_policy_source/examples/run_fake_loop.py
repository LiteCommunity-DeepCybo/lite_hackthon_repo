"""无硬件跑通整条链路：契约 → 策略 → 仲裁 → 记录 → 假 sink（含限幅与遥操接管）。

    python3 examples/run_fake_loop.py
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

if __package__ in (None, ""):  # 允许直接 python3 examples/xxx.py 运行
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from dcpolicy.clock import MonotonicClock
from dcpolicy.manifest import DeploymentManifest
from dcpolicy.conformance import LoopbackConfig, LoopbackPolicy
from integrations.lite_schema import build_schemas, load_robot_profile
from dcpolicy.runtime import ControlLoop, ControlMode, MemoryRecorder, SourceArbiter
from dcpolicy.schema import ActionSchema, AxisKind, Dim
from dcpolicy.conformance import FakeSink, observation_schema_for
from dcpolicy.source import ModelSource, TeleopSource

PROFILE = Path.home() / ".dsh-ros2" / "robots" / "lite.yaml"


class DemoLeader:
    """假主从臂：读数由脚本驱动，接口与真实设备一致。"""

    name = "demo-leader"

    def __init__(self, names: tuple[str, ...]) -> None:
        self._values = {name: 0.0 for name in names}

    @property
    def is_connected(self) -> bool:
        return True

    def set(self, name: str, value: float) -> None:
        self._values[name] = float(value)

    def read(self) -> dict[str, float]:
        return dict(self._values)

    def send_feedback(self, payload) -> None:  # 力反馈占位
        pass

    def close(self) -> None:
        pass


def print_profile_contract() -> None:
    print("== 真实契约由 profile 生成（不是手抄） ==")
    if not PROFILE.is_file():
        print("   本机没有 ~/.dsh-ros2/robots/lite.yaml，跳过")
        return
    build = build_schemas(load_robot_profile(PROFILE))
    print("  ", build.action.describe())
    if build.missing_limits:
        print(f"   提示： {len(build.missing_limits)} 个关节缺限幅（URDF 里有），真机前必须补齐")


def demo_schema(policy: LoopbackPolicy) -> ActionSchema:
    """demo 用的同形契约（策略与 sink 必须逐维一致，否则启动期就报错）。"""
    base = policy.action_schema
    return ActionSchema(
        dims=base.dims,
        space=base.space,
        semantics=base.semantics,
        frame=base.frame,
        control_period=base.control_period,
        group="demo",
    )


def main() -> None:
    print_profile_contract()

    clock = MonotonicClock()
    policy = LoopbackPolicy(LoopbackConfig(chunk_size=8, n_action_steps=4, dim=16, step=0.4))
    schema = demo_schema(policy)
    sink = FakeSink(schema, clock=clock, obs_schema=observation_schema_for(schema))
    # 真实部署在这里挂 post 管线：反归一化 / relative→absolute / 软限幅
    model = ModelSource(policy, clock=clock, post=None, schema=policy.action_schema)
    device = DemoLeader(schema.names)
    teleop = TeleopSource(device, schema, clock=clock)
    arbiter = SourceArbiter(policy=model, teleop=teleop, clock=clock, hold_ticks=2)
    loop = ControlLoop(sink, arbiter, clock=clock, recorder=MemoryRecorder(), max_stale_frames=6)

    print("\n== 策略自主 + 中途接管 ==")
    print(f"{'tick':>4} {'mode':>7} {'requested[0]':>13} {'applied[0]':>11} {'warn':>5}  dropped")
    for i in range(12):
        if i == 6:
            arbiter.request(ControlMode.TELEOP)
        if i == 9:
            device.set(schema.names[0], -0.5)  # 领航臂被拉动 -0.5 rad
        result = loop.tick()
        _print_tick(result)
        time.sleep(0.02)  # 真实时钟：这一等就是 20ms 控制周期

    print("\n== 统计 ==")
    for key, value in loop.stats().items():
        print(f"  {key}: {value}")

    manifest = DeploymentManifest.build(
        policy_name=policy.name,
        policy_version=policy.config.version,
        action_schema=policy.action_schema,
        observation_schema=observation_schema_for(policy.action_schema),
    )
    print("\n== 部署清单（CD 门禁，随 checkpoint 落盘） ==")
    for key, value in manifest.to_dict().items():
        print(f"  {key}: {value}")


def _print_tick(result) -> None:
    requested = "—" if result.requested is None else f"{result.requested.values[0]:+.3f}"
    applied = "—" if result.applied is None else f"{result.applied.applied[0]:+.3f}"
    print(
        f"{result.index:>4} {result.mode.value:>7} {requested:>13} {applied:>11} "
        f"{len(result.warnings):>5}  {result.dropped or ''}"
    )


if __name__ == "__main__":
    main()
