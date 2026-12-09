#!/usr/bin/python3
"""流程闸门的纯函数测试（不碰 ROS / 不动臂）。

跑法：
    /usr/bin/python3 -m pytest scripts/test_flow_gate.py -q
"""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import flow_gate  # noqa: E402


def _gate(tmp_path):
    return flow_gate.Gate(str(tmp_path / "state.json"), str(tmp_path))


def _refused(gate, phase, st):
    try:
        gate.require(phase, st)
    except flow_gate.GateRefused as exc:
        return exc
    raise AssertionError(f"{phase} 本应被拒绝，却放行了")


def test_initial_state(tmp_path):
    g, st = _gate(tmp_path), {}
    g.require("detect", st)          # ① 可以从头开始
    _refused(g, "pre", st)           # 不能一上来就 pre
    _refused(g, "grasp", st)
    g.require("up", st)              # 安全动作永远允许
    g.require("down", st)
    g.require("retreat", st)
    g.require("da", st)


def test_happy_path(tmp_path):
    g, st = _gate(tmp_path), {}
    g.record("up", True, st)
    g.record("detect", True, st, z_top=0.5)
    g.require("plan", st)
    g.record("plan", True, st, arm="left")
    g.require("demo", st)
    g.record("demo", True, st)
    g.require("tri", st)
    g.record("tri", True, st, ray_gap_mm=3.0, match_min=0.9)
    g.require("pre", st)
    g.record("pre", True, st, err_m=0.004)
    g.require("grasp", st)
    g.record("grasp", True, st, held_mm=55)
    g.require("place", st)


def test_tri_fail_blocks_pre(tmp_path):
    g, st = _gate(tmp_path), {}
    for phase in ("up", "detect", "plan", "demo"):
        g.record(phase, True, st)
    g.record("tri", False, st, ray_gap_mm=96.8, match_min=0.94)
    _refused(g, "pre", st)           # ← 的违规点
    g.require("tri", st)             # 允许重拍
    g.require("retreat", st)
    assert "pre" not in g.summary(st)["next_allowed"]



def test_grasp_then_place_block(tmp_path):
    g, st = _gate(tmp_path), {}
    for phase in ("up", "detect", "plan", "demo", "tri"):
        g.record(phase, True, st)
    g.record("pre", True, st, err_m=0.004)
    g.record("grasp", True, st, held_mm=55)
    g.require("place_block", st)
    g.record("place_block", True, st, z_base=0.5185)
    g.require("detect", st)
    g.require("down", st)


def test_place_block_fail_only_retreat(tmp_path):
    g, st = _gate(tmp_path), {}
    for phase in ("up", "detect", "plan", "demo", "tri", "pre"):
        g.record(phase, True, st)
    g.record("grasp", True, st, held_mm=55)
    g.record("place_block", False, st, reason="move_above IK")
    _refused(g, "detect", st)
    _refused(g, "place", st)
    g.require("retreat", st)
    g.record("retreat", True, st, tip_z=0.681)
    g.require("detect", st)

def test_fail_only_retreat(tmp_path):
    g, st = _gate(tmp_path), {}
    for phase in ("up", "detect", "plan", "demo"):
        g.record(phase, True, st)
    g.record("tri", True, st)
    g.record("pre", True, st, err_m=0.01)
    g.record("grasp", False, st, reason="空夹")
    _refused(g, "place", st)
    _refused(g, "demo", st)
    g.require("retreat", st)
    g.record("retreat", True, st, tip_z=0.681)
    g.require("detect", st)


def test_detect_fail_can_retry(tmp_path):
    g, st = _gate(tmp_path), {}
    g.record("up", True, st)
    g.record("detect", False, st, reason="单簇不过")
    g.require("detect", st)
    _refused(g, "plan", st)


def test_up_resets(tmp_path):
    g, st = _gate(tmp_path), {}
    g.record("up", True, st)
    g.record("detect", True, st)
    g.record("plan", True, st, arm="left")
    g.record("up", True, st)
    assert g.summary(st)["step"] == "up"
    g.require("detect", st)
    _refused(g, "demo", st)


def test_da_sweep_window(tmp_path):
    g, st = _gate(tmp_path), {}
    g.record("up", True, st)
    _refused(g, "da_sweep", st)      # 臂还没到观察位
    for phase in ("detect", "plan", "demo"):
        g.record(phase, True, st)
    g.require("da_sweep", st)


def test_trace_written(tmp_path):
    g, st = _gate(tmp_path), {}
    g.record("up", True, st)
    g.record("detect", True, st, z_top=0.5)
    lines = [json.loads(x) for x in open(g.trace_path)]
    assert [ln["phase"] for ln in lines] == ["up", "detect"]
    assert lines[-1]["next_allowed"][0] == "plan"
