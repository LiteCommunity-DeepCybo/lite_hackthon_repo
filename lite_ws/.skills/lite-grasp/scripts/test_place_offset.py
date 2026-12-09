#!/usr/bin/python3
"""`place_block` offset 推导的纯函数测试（不碰 ROS / 不动臂）。

跑法：
    /usr/bin/python3 -m pytest scripts/test_place_offset.py -q

背景：侧抓 `side_grasp.py` 只写 `descend_check`，顶抓写
`grasp_check`；两者必须收敛到 SKILL 的同一条公式，且**只认本轮实测**。
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import place_offset  # noqa: E402

H = 0.050                       # 方块高 50 mm
ST = {"target": {"height_m": H}}


def test_top_route_uses_grasp_check():
    rep = {"grasp_check": {"tip_z": 0.5030, "z_top": 0.5090}}
    r = place_offset.place_offset(ST, rep)
    assert r["ok"], r
    assert r["source"] == "grasp_check"
    assert abs(r["offset_m"] - (H - 0.006)) < 1e-9


def test_side_route_uses_descend_check():
    rep = {"descend_check": {"tip": [-0.118, -0.373, 0.5030], "z_top": 0.5090}}
    r = place_offset.place_offset(ST, rep)
    assert r["ok"], r
    assert r["source"] == "descend_check"
    assert abs(r["offset_m"] - (H - 0.006)) < 1e-9


def test_top_route_wins_when_both_present():
    rep = {"grasp_check": {"tip_z": 0.5000, "z_top": 0.5090},
           "descend_check": {"tip": [0, 0, 0.5030], "z_top": 0.5090}}
    r = place_offset.place_offset(ST, rep)
    assert r["ok"] and r["source"] == "grasp_check", r
    assert abs(r["offset_m"] - (H - 0.009)) < 1e-9


def test_missing_both_fields_fails():
    for rep in ({}, {"descend_check": {}}, {"descend_check": {"tip": [0, 0, None],
                                                              "z_top": 0.509}}):
        r = place_offset.place_offset(ST, rep)
        assert not r["ok"], r
        assert r["offset_m"] is None
        assert "实测" in r["reason"]


def test_missing_height_fails():
    r = place_offset.place_offset({"target": {}}, {"grasp_check": {"tip_z": 0.5,
                                                                  "z_top": 0.509}})
    assert not r["ok"] and "height_m" in r["reason"]


def test_equal_tip_and_top_fails():
    r = place_offset.place_offset(ST, {"grasp_check": {"tip_z": 0.5, "z_top": 0.5}})
    assert not r["ok"]


def test_tip_slightly_above_top_is_allowed():
    # 侧抓下探到位后 tip_z=0.5083 而 z_top=0.5076（tip 参考点高于顶面
    # 0.7 mm）→ offset 比 height 大一点，属于正常，不能判越界。
    r = place_offset.place_offset(ST, {"descend_check": {"tip": [0, 0, 0.509],
                                                         "z_top": 0.503}})
    assert r["ok"], r
    assert abs(r["offset_m"] - (H + 0.006)) < 1e-9


def test_tip_far_above_top_gives_impossible_offset():
    # tip 高出顶面 10 cm：offset 超过 12 cm 绝对上限，必须拒绝（不许凑）
    r = place_offset.place_offset(ST, {"grasp_check": {"tip_z": 0.603, "z_top": 0.503}})
    assert not r["ok"] and "越界" in r["reason"]


def test_zero_or_negative_height_fails():
    r = place_offset.place_offset({"target": {"height_m": 0.0}},
                                  {"grasp_check": {"tip_z": 0.503, "z_top": 0.509}})
    assert not r["ok"]
