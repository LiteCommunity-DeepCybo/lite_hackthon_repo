"""② 的工具面：拉取/探活/切换/下发 prompt，以及"策略占用时 ① 必须拒绝"。"""

from __future__ import annotations

import pathlib

import numpy as np
import pytest

from dcpolicy.clock import FakeClock
from dcpolicy.runtime import ControlMode
from dcpolicy.schema import ObservationSchema
from integrations.lite_move_controller import MoveControllerSink

from call_policy_tools.manager import PolicyProcessManager
from call_policy_tools.prompt import PromptBook
from call_policy_tools.registry import PolicyRegistry
from call_policy_tools.tools import PolicyTools

from service_as_policy import tools as motion_tools
from service_as_policy.runtime import AgentRuntime
from service_as_policy.session import MotionSession
from service_as_policy.types import PoseTarget

from .conftest import HOME_POSE

pytestmark = pytest.mark.contract


class FakeProcess:
    pid = 5150
    returncode = None

    def poll(self):
        return self.returncode

    def terminate(self):
        self.returncode = -15

    def kill(self):
        self.returncode = -9

    def wait(self, timeout=None):
        if self.returncode is None:
            raise TimeoutError
        return self.returncode


def make_runtime() -> tuple[AgentRuntime, FakeClock, list]:
    clock = FakeClock(domain="control")
    session = MotionSession(
        clock=clock,
        read_state=lambda: np.zeros(16),
        read_pose=lambda: {arm: PoseTarget(arm, HOME_POSE[0], HOME_POSE[1]) for arm in ("left", "right")},
    )
    session.arm(confirm=True)
    sent: list = []
    sink = MoveControllerSink(
        session.pose_schema,
        clock=clock,
        publish_pose=sent.append,
        publish_joints=sent.append,
        read_state=lambda: np.zeros(16),
        joint_mode="arms_grippers",
        obs_schema=ObservationSchema(state_dims=session.joint_schema.dims, frame="joints"),
    )
    runtime = AgentRuntime(session=session, sink=sink, clock=clock)
    return runtime, clock, sent


def make_tools(tmp_path: pathlib.Path, *, healthy: bool = True, feeds: dict | None = None):
    ckpt = tmp_path / "ckpt"
    ckpt.mkdir()
    registry = PolicyRegistry.from_dict(
        {
            "repo_root": str(tmp_path),
            "policies": {
                "pi05": {
                    "config": "pi05_deepcybo_lite",
                    "dir": str(ckpt),
                    "port": 8000,
                    "prompt": "pick up the red block",
                },
                "no_feed": {"config": "act_lite", "dir": str(ckpt), "port": 8001},
            },
        }
    )
    manager = PolicyProcessManager(
        registry,
        spawn=lambda argv, *, cwd, log_path: FakeProcess(),
        probe=lambda host, port: healthy,
    )
    runtime, clock, sent = make_runtime()
    chunk = np.full((6, 16), 0.25)
    bundle = PolicyTools(
        manager=manager,
        runtime=runtime,
        feeds=feeds if feeds is not None else {"pi05": lambda prompt="": chunk},
        prompts=PromptBook(),
    )
    return bundle, runtime, clock, sent


def test_default_prompt_from_registry_is_loaded(tmp_path) -> None:
    bundle, *_ = make_tools(tmp_path)
    assert bundle.prompts.get("pi05") == "pick up the red block"
    listed = bundle.list_policies()
    assert listed["ok"] is True
    assert listed["policies"]["pi05"]["prompt"] == "pick up the red block"
    assert listed["active"] is None


def test_launch_requires_confirm(tmp_path) -> None:
    bundle, *_ = make_tools(tmp_path)
    refused = bundle.launch_policy("pi05")
    assert refused["ok"] is False
    assert "confirm=true" in refused["reason"]


def test_launch_and_health(tmp_path) -> None:
    bundle, *_ = make_tools(tmp_path, healthy=True)
    started = bundle.launch_policy("pi05", confirm=True)
    assert started["ok"] is True
    assert started["endpoint"] == "ws://127.0.0.1:8000"
    # healthy=True 意味着启动前探测就发现有服务：这里如实报 external
    assert started["state"] in ("starting", "external")
    health = bundle.policy_health("pi05")
    assert health["ok"] is True and health["name"] == "pi05"


def test_health_of_unknown_policy_is_refused(tmp_path) -> None:
    bundle, *_ = make_tools(tmp_path)
    assert bundle.policy_health("ghost")["ok"] is False


def test_activation_refusals(tmp_path) -> None:
    bundle, runtime, *_ = make_tools(tmp_path, healthy=False)
    assert bundle.set_active_policy("pi05")["ok"] is False          # 没 confirm
    assert bundle.set_active_policy("ghost", confirm=True)["ok"] is False
    assert bundle.set_active_policy("no_feed", confirm=True)["ok"] is False  # 没有 feed
    assert "no action feed" in bundle.set_active_policy("no_feed", confirm=True)["reason"]
    unhealthy = bundle.set_active_policy("pi05", confirm=True)      # 服务没起来
    assert unhealthy["ok"] is False
    assert "not answering" in unhealthy["reason"]
    assert runtime.active_policy is None


def test_activation_swaps_the_joint_channel(tmp_path) -> None:
    bundle, runtime, clock, sent = make_tools(tmp_path)
    result = bundle.set_active_policy("pi05", confirm=True)
    assert result["ok"] is True
    assert result["state"] == "active"
    assert result["prompt"] == "pick up the red block"
    assert runtime.active_policy == "pi05"
    assert runtime.session.mode == "joints"
    assert runtime.arbiter.source_for(ControlMode.TELEOP) is not runtime.joint_source

    tick = runtime.tick()
    assert tick.requested is not None
    assert tick.requested.source.kind == "model"
    np.testing.assert_allclose(tick.requested.values, np.full(16, 0.25))
    assert sent, "策略动作应当已经下发到 joint_target"
    assert sent[-1]["targets"][0]["joint_positions"] == pytest.approx([0.25] * 7)


def test_agent_motion_tools_are_refused_while_policy_is_active(tmp_path) -> None:
    bundle, runtime, *_ = make_tools(tmp_path)
    bundle.set_active_policy("pi05", confirm=True)
    for payload in (
        motion_tools.move_joints_linear(runtime, positions=[0.0] * 16),
        motion_tools.move_pose_linear(runtime, "left", 0.3, 0.0, 0.2, 0.0, 0.0, 0.0, 1.0),
        motion_tools.set_gripper(runtime, "left", 0.01),
    ):
        assert payload["ok"] is False
        assert "policy 'pi05'" in payload["reason"]
        assert "set_active_policy" in payload["reason"]
    # 安全动作必须仍然可用（先 hold 再 stop：stop 之后需要重新 arm）
    assert motion_tools.hold(runtime)["ok"] is True
    assert motion_tools.stop(runtime)["ok"] is True


def test_take_back_restores_the_agent_source(tmp_path) -> None:
    bundle, runtime, clock, _ = make_tools(tmp_path)
    bundle.set_active_policy("pi05", confirm=True)
    released = bundle.set_active_policy("", confirm=True)
    assert released["ok"] is True
    assert released["state"] == "agent"
    assert released["released"] == "pi05"
    assert runtime.active_policy is None
    assert runtime.arbiter.source_for(ControlMode.TELEOP) is runtime.joint_source
    again = motion_tools.move_joints_linear(runtime, positions=[0.0] * 16)
    assert again["ok"] is True


def test_release_is_idempotent(tmp_path) -> None:
    bundle, *_ = make_tools(tmp_path)
    first = bundle.set_active_policy("")
    assert first["ok"] is True and first["state"] == "agent"


def test_activation_twice_is_unchanged(tmp_path) -> None:
    bundle, *_ = make_tools(tmp_path)
    bundle.set_active_policy("pi05", confirm=True)
    again = bundle.set_active_policy("pi05", confirm=True)
    assert again["state"] == "unchanged"


def test_prompt_tool_targets_active_policy(tmp_path) -> None:
    bundle, *_ = make_tools(tmp_path)
    assert bundle.set_policy_prompt("nothing active")["ok"] is False
    bundle.set_active_policy("pi05", confirm=True)
    updated = bundle.set_policy_prompt("stack the two blocks")
    assert updated["ok"] is True
    assert updated["name"] == "pi05"
    assert updated["active"] is True
    assert updated["effective"] == "next chunk request"
    assert bundle.prompts.get("pi05") == "stack the two blocks"
    # 显式指定名字（即使未激活）也可以先写进去
    assert bundle.set_policy_prompt("open the drawer", name="no_feed")["ok"] is True
    assert bundle.set_policy_prompt("x" * 600, name="pi05")["ok"] is False


def test_prompt_is_forwarded_to_the_feed(tmp_path) -> None:
    seen: list[str] = []

    def feed(prompt: str = "") -> np.ndarray:
        seen.append(prompt)
        return np.full((2, 16), 0.1)

    bundle, runtime, clock, _ = make_tools(tmp_path, feeds={"pi05": feed})
    bundle.set_active_policy("pi05", confirm=True)
    runtime.tick()
    assert seen[-1] == "pick up the red block"
    bundle.set_policy_prompt("place it in the box")
    for _ in range(3):  # 排空 2 行后重新请求
        runtime.tick()
    assert seen[-1] == "place it in the box"


def test_stop_active_policy_restores_first(tmp_path) -> None:
    bundle, runtime, *_ = make_tools(tmp_path)
    bundle.set_active_policy("pi05", confirm=True)
    stopped = bundle.stop_policy("pi05")
    assert stopped["ok"] is True
    assert stopped["restored"] is True
    assert runtime.active_policy is None
    assert runtime.arbiter.source_for(ControlMode.TELEOP) is runtime.joint_source


def test_stop_unknown_policy_is_refused(tmp_path) -> None:
    bundle, *_ = make_tools(tmp_path)
    assert bundle.stop_policy("ghost")["ok"] is False


def test_shutdown_releases_and_stops_everything(tmp_path) -> None:
    bundle, runtime, *_ = make_tools(tmp_path)
    bundle.set_active_policy("pi05", confirm=True)
    bundle.shutdown()
    assert runtime.active_policy is None
    assert bundle.active is None
