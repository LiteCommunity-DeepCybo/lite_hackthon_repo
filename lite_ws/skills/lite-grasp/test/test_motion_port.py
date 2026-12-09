#!/usr/bin/python3
"""motion_port 的离线单测（不连机器人、不连 MCP 服务）。

覆盖的契约：
  * 默认走 legacy（get_port() 返回 None），行为零变化
  * LITE_MOTION_PORT=mcp 才返回 McpPort
  * 旧 state 字段映射：单指行程 m → 两指间距 mm
  * u∈[0,1] → opening_m（单指行程）的换算
  * pose / hang 明确拒绝（不静默降级）
  * wait_converge 的到位判据
"""
import os

import pytest


@pytest.fixture()
def port():
    from lite_grasp_agent import motion_port as mp
    mp.reset()
    p = mp.McpPort(url="http://127.0.0.1:9/mcp")
    yield p
    mp.reset()


def test_default_is_legacy(monkeypatch):
    from lite_grasp_agent import motion_port as mp
    monkeypatch.delenv("LITE_MOTION_PORT", raising=False)
    mp.reset()
    assert mp.get_port() is None


def test_mcp_mode_selects_port(monkeypatch):
    from lite_grasp_agent import motion_port as mp
    monkeypatch.setenv("LITE_MOTION_PORT", "mcp")
    mp.reset()
    got = mp.get_port()
    assert isinstance(got, mp.McpPort)
    assert got.url.endswith("/mcp")


def test_state_maps_gripper_single_travel_to_two_finger_mm(port, monkeypatch):
    js = {
        "left_gripper": {"position": 0.0235, "effort": -0.5},
        "right_gripper": {"position": 0.0, "effort": 0.0},
        "left_shoulder_pitch": {"position": 0.1},
    }
    monkeypatch.setattr(port, "_joints", lambda: js)
    st = port.state()
    assert st["ok"] is True
    assert st["left_gripper_mm"] == pytest.approx(47.0)
    assert st["gripper_mm"] == pytest.approx(0.0)
    assert st["left_shoulder_pitch"] == pytest.approx(0.1)


def test_u_to_opening_m_conversion(port, monkeypatch):
    seen = {}

    def fake_call(name, args, timeout=180.0):
        seen[name] = args
        return {"ok": True}

    monkeypatch.setattr(port, "_call_tool", fake_call)
    monkeypatch.setattr(port, "state", lambda: {"gripper_mm": 47.0})
    r = port.call({"cmd": "gripper", "arm": "right", "u": 0.5})
    # 夹爪走服务侧 /gripper/command 通道（opening_m = 单指行程）
    assert seen["set_gripper"]["opening_m"] == pytest.approx(0.0235)
    assert seen["set_gripper"]["arm"] == "right"
    assert r["ok"] is True and r["opening_mm"] == pytest.approx(47.0)


def test_open_close_default_u(port, monkeypatch):
    seen = []

    def fake_call(name, args, timeout=180.0):
        if name == "get_status":
            return {"ok": True, "status": {"armed": True}}
        if name == "set_gripper":
            seen.append(args)
        return {"ok": True}

    monkeypatch.setattr(port, "_call_tool", fake_call)
    monkeypatch.setattr(port, "state", lambda: {"left_gripper_mm": 94.0})
    port.call({"cmd": "open", "arm": "left"})
    port.call({"cmd": "close", "arm": "left"})
    assert seen[0]["opening_m"] == pytest.approx(0.047)
    assert seen[1]["opening_m"] == pytest.approx(0.0)


def test_pose_is_refused(port):
    from lite_grasp_agent.motion_port import PortError
    with pytest.raises(PortError, match="pose"):
        port.call({"cmd": "pose", "arm": "right", "p": [0, 0, 0]})


def test_hang_is_refused(port):
    from lite_grasp_agent.motion_port import PortError
    with pytest.raises(PortError, match="hang"):
        port.call({"cmd": "hang"})


def test_send_fills_other_arm_from_state(port, monkeypatch):
    cur = {n: {"position": 1.11} for n in
           ("left_shoulder_pitch", "left_shoulder_roll", "left_shoulder_yaw",
            "left_elbow_pitch", "left_wrist_yaw", "left_wrist_roll", "left_wrist_pitch")}
    for n in ("right_shoulder_pitch", "right_shoulder_roll", "right_shoulder_yaw",
              "right_elbow_pitch", "right_wrist_yaw", "right_wrist_roll", "right_wrist_pitch"):
        cur[n] = {"position": 2.22}
    monkeypatch.setattr(port, "_joints", lambda: cur)
    seen = {}

    def fake_call(name, args, timeout=180.0):
        seen["a"] = args
        return {"ok": True}

    monkeypatch.setattr(port, "_call_tool", fake_call)
    port._send("right", [0.1] * 7)
    named = seen["a"]["named"]
    assert named["right_shoulder_pitch"] == pytest.approx(0.1)
    assert named["left_shoulder_pitch"] == pytest.approx(1.11)   # 另一臂保持实测值


def test_wait_converge_detects_arrival(port, monkeypatch):
    target = [0.5] * 7
    cur = {n: {"position": 0.5} for n in
           ("right_shoulder_pitch", "right_shoulder_roll", "right_shoulder_yaw",
            "right_elbow_pitch", "right_wrist_yaw", "right_wrist_roll", "right_wrist_pitch")}
    monkeypatch.setattr(port, "_joints", lambda: cur)
    r = port.wait_converge("right", target, tol=0.02, timeout=1.0, settle=0.0)
    assert r["converged"] is True
    assert r["error"] < 0.02


def test_wait_converge_reports_not_converged(port, monkeypatch):
    target = [1.0] * 7
    cur = {n: {"position": 0.0} for n in
           ("right_shoulder_pitch", "right_shoulder_roll", "right_shoulder_yaw",
            "right_elbow_pitch", "right_wrist_yaw", "right_wrist_roll", "right_wrist_pitch")}
    monkeypatch.setattr(port, "_joints", lambda: cur)
    r = port.wait_converge("right", target, tol=0.02, timeout=0.4,
                           still_win=0.1, still_eps=1e6, settle=0.0)
    assert r["converged"] is False
    assert r["error"] == pytest.approx(1.0, abs=1e-6)


def test_used_arms_recorded_under_mcp_port(monkeypatch):
    """回归：MCP 端口下也必须记账"动过哪条臂"。

    2026-11-23 bug：`_note_arm` 被留在 legacy 分支里，MCP 端口直接 return 端口调用，
    导致 used_arms() 永远为空 → stack_down 认为"本进程没动过臂" → 跳过 park
    原地卸力（高位抓完时会带着力矩砸下来）。
    """
    from lite_grasp_agent import pipeline as P
    from lite_grasp_agent import motion_port as mp

    class _StubPort:
        calls = []

        def call(self, req, timeout=180.0):
            type(self).calls.append(dict(req))
            return {"ok": True}

    monkeypatch.setattr(mp, "get_port", lambda: _StubPort())
    P.reset_used_arms()
    P.call({"cmd": "goto", "arm": "left", "q": [0.0] * 7})
    P.call({"cmd": "open", "arm": "right"})
    P.call({"cmd": "state"})                      # 不带 arm → 不记账
    arms = P.used_arms()
    P.reset_used_arms()
    assert "left" in arms and "right" in arms, f"漏记账：{arms}"
    assert _StubPort.calls, "端口没被调用（说明没走 MCP 分支）"
