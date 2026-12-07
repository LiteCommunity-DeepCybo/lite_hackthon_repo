"""跑分器的 lint 规则测试：规则本身必须可信，否则"边界报告"就是假的。

这几条都来自实测踩到的真实失败（桌面 UI 动作、原地重复、步数失控）。
"""

from __future__ import annotations

import importlib.util
import pathlib

import pytest

BENCH = pathlib.Path("bench/physbrain_bench.py")


def _load():
    spec = importlib.util.spec_from_file_location("bench_capabilities", BENCH)
    mod = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(mod)
    return mod


bench = _load()
OBJECTS = ["red square", "blue circle"]


def test_good_plan_passes():
    steps = ["Pick up the blue circle.", "Move it above the red square.",
             "Place it on the red square.", "Release."]
    got = bench.lint_plan(steps, OBJECTS)
    assert got["ok"] is True, got["issues"]


def test_desktop_ui_actions_are_rejected():
    """实测：模型把机器人操作写成"移动鼠标点击" —— 这是语义跑偏，必须判失败。"""
    steps = ["Move the mouse to the red square.", "Click on the red square.",
             "Drag the red square upwards.", "Release the mouse button."]
    got = bench.lint_plan(steps, OBJECTS)
    assert got["ok"] is False
    assert any("UI" in i for i in got["issues"])


def test_repeated_steps_are_rejected():
    steps = ["Pick up the blue circle.", "Move the blue circle to the left.",
             "Place the blue circle on the left.", "Move the blue circle to the left.",
             "Place the blue circle on the left."]
    got = bench.lint_plan(steps, OBJECTS)
    assert got["ok"] is False
    assert any("重复" in i for i in got["issues"])


def test_step_count_bounds():
    assert bench.lint_plan(["one step about red square"], OBJECTS)["ok"] is False
    many = [f"step {i} about red square" for i in range(9)]
    assert any("step_count" in i for i in bench.lint_plan(many, OBJECTS)["issues"])


def test_plan_must_mention_a_scene_object():
    got = bench.lint_plan(["Look around.", "Do something.", "Finish."], OBJECTS)
    assert any("未提到" in i for i in got["issues"])


def test_joint_numbers_are_flagged():
    got = bench.lint_plan(["Set joint 3 to 0.5 rad.", "Hold the red square."], OBJECTS)
    assert any("关节" in i for i in got["issues"])


# ---------------------------------------------------------------- 其它指标
@pytest.mark.parametrize("a,b,want", [
    ([0, 0, 10, 10], [0, 0, 10, 10], 1.0),
    ([0, 0, 10, 10], [10, 10, 20, 20], 0.0),
    ([0, 0, 10, 10], [0, 0, 5, 10], 0.5),
])
def test_iou(a, b, want):
    assert bench.iou(a, b) == pytest.approx(want)


def test_inside_checks_the_box_edges():
    assert bench.inside({"x": 5, "y": 5}, [0, 0, 10, 10])
    assert not bench.inside({"x": 11, "y": 5}, [0, 0, 10, 10])


def test_score_answer_handles_count_words_and_digits():
    assert bench.score_answer({"kind": "count", "expect": 3, "kw": []}, "there are 3")
    assert bench.score_answer({"kind": "count", "expect": 1, "kw": []}, "just one here")
    assert not bench.score_answer({"kind": "count", "expect": 3, "kw": []}, "there are 2")


def test_score_answer_absence_needs_a_negation():
    qa = {"kind": "absence", "expect": "no", "kw": []}
    assert bench.score_answer(qa, "No, there is no such object.")
    assert not bench.score_answer(qa, "Yes, it is on the left.")
