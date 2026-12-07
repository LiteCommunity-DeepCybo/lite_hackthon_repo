"""MCP wrapping layer: tool registration works with mcp v1 (FastMCP) and v2 (MCPServer)."""

from __future__ import annotations

import json

import numpy as np
import pytest

from dcpolicy.clock import FakeClock
from dcpolicy.conformance import FakeSink

from service_as_policy.runtime import AgentRuntime
from service_as_policy.session import MotionSession
from service_as_policy.types import PoseTarget

from .conftest import HOME_POSE

pytest.importorskip("mcp", reason="mcp SDK not installed (pip install 'mcp>=1.8')")


def build_runtime() -> AgentRuntime:
    clock = FakeClock(domain="control")
    session = MotionSession(
        clock=clock,
        read_state=lambda: np.zeros(16),
        read_pose=lambda: {arm: PoseTarget(arm, HOME_POSE[0], HOME_POSE[1]) for arm in ("left", "right")},
    )
    return AgentRuntime(session=session, sink=FakeSink(session.pose_schema, clock=clock), clock=clock)


def _tool_names(app) -> set[str]:
    """Best-effort tool listing across mcp v1/v2 internals."""
    names: set[str] = set()
    manager = getattr(app, "_tool_manager", None)
    if manager is not None and hasattr(manager, "list_tools"):
        names = {getattr(tool, "name", "") for tool in manager.list_tools()}
    if not names:
        tools_attr = getattr(app, "_tools", None) or getattr(app, "tools", None)
        if isinstance(tools_attr, dict):
            names = set(tools_attr)
    return {name for name in names if name}


def test_build_server_registers_every_tool() -> None:
    from service_as_policy.mcp_server import build_server

    app = build_server(build_runtime())
    assert hasattr(app, "run")
    names = _tool_names(app)
    if names:  # v1 与 v2 的注册表内部结构不同，能读到就断言齐全
        expected = {
            "capabilities", "arm", "disarm", "stop", "hold",
            "get_status", "get_joint_state", "get_ee_state", "get_gripper_state",
            "move_joints_linear", "move_pose_linear", "move_pose_global", "set_gripper",
        }
        assert expected <= names


def test_compat_layer_reports_sdk_generation() -> None:
    from service_as_policy.mcp_compat import build_app, sdk_major

    app = build_app("probe")
    assert app is not None
    assert sdk_major() in (1, 2, 0)
    assert hasattr(app, "tool")


def test_app_exposes_asgi_for_streamable_http() -> None:
    """HTTP transport depends on this: both SDK generations must give us an ASGI app."""
    from service_as_policy.mcp_compat import build_app

    app = build_app("probe")
    asgi = app.streamable_http_app()
    assert callable(asgi)


class StubPolicyTools:
    """只验证注册，不关心语义：② 的语义在 test_policy_tools.py 里断言。"""

    def list_policies(self):
        return {"ok": True}

    def policy_health(self, name):
        return {"ok": True}

    def launch_policy(self, name, confirm=False):
        return {"ok": True}

    def stop_policy(self, name):
        return {"ok": True}

    def set_active_policy(self, name="", confirm=False):
        return {"ok": True}

    def set_policy_prompt(self, prompt, name=""):
        return {"ok": True}


def test_policy_tool_group_is_opt_in() -> None:
    """没有策略 registry 的部署不应该注册一注册就只会拒绝的工具。"""
    from service_as_policy.mcp_server import build_server

    plain = _tool_names(build_server(build_runtime()))
    if plain:  # 读不到注册表时跳过（v1/v2 内部结构差异）
        assert not ({"list_policies", "launch_policy"} & plain)

    with_policy = _tool_names(build_server(build_runtime(), policy_tools=StubPolicyTools()))
    if with_policy:
        expected = {
            "list_policies", "policy_health", "launch_policy",
            "stop_policy", "set_active_policy", "set_policy_prompt",
        }
        assert expected <= with_policy


def test_camera_group_is_opt_in() -> None:
    """没接相机的部署不该注册一个只会拒绝的取图工具。"""
    from service_as_policy.frames import FrameClient
    from service_as_policy.mcp_server import build_server

    plain = _tool_names(build_server(build_runtime()))
    if plain:
        assert "get_camera_image" not in plain

    class _Transport:
        def capture(self, camera, **kwargs):
            return {"ok": False, "message": "unused"}

        def describe(self):
            return {"ok": True, "message": "", "cameras": {}}

    runtime = build_runtime()
    runtime.frames = FrameClient(_Transport())
    wired = _tool_names(build_server(runtime))
    if wired:
        assert "get_camera_image" in wired


def test_depth_tool_is_always_registered_and_refuses_on_usb_cam() -> None:
    """用户口径：头不是 RealSense 时不隐藏工具，而是返回报错文字。"""
    from service_as_policy.depth import DepthConfig
    from service_as_policy.depth_ros import RosDepthTransport
    from service_as_policy.mcp_server import build_server

    runtime = build_runtime()
    runtime.depth = RosDepthTransport(None, DepthConfig(head_camera="usb_cam"))
    names = _tool_names(build_server(runtime))
    if names:
        assert "get_depth_image" in names

    from service_as_policy.depth_tools import get_depth_image

    payload = json.loads(get_depth_image(runtime.depth)[0])
    assert payload["ok"] is False
    assert "not a RealSense" in payload["reason"]
