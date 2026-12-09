#!/usr/bin/python3
"""指尖连线基准的数值测试（不碰 ROS / 不动臂）。

用户要求：侧抓居中的瞄准点从“爪体包围盒中心”换成“两指尖连线中心”。
本测试锁住 `finger_line.py` 的换算与 `side_grasp.measure_lateral` 的接线。

跑法：
    /usr/bin/python3 -m pytest scripts/test_finger_line.py -q
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import finger_line  # noqa: E402

K = np.array([[500.0, 0.0, 640.0], [0.0, 500.0, 360.0], [0.0, 0.0, 1.0]])
I = np.eye(3)
Z = 0.30


def _p_tip_on_axis(du_px=0.0):
    """构造一个“投影后 u = 640 + du_px”的 tip 点（相机/工具同向、光轴同向）。"""
    x = du_px * Z / 500.0
    return np.array([x, 0.0, Z]), I, np.zeros(3), I


def test_finger_line_right_of_tip_is_positive():
    p_tip, R_tip, p_cam, R_cam = _p_tip_on_axis(0.0)
    r = finger_line.finger_line_offset(p_tip, R_tip, p_cam, R_cam, K, 650.0)
    assert r["ok"], r
    assert abs(r["du_px"] - 10.0) < 1e-6
    assert abs(r["dx_cam_m"] - 10.0 * Z / 500.0) < 1e-9
    assert abs(r["d_x_m"] - 10.0 * Z / 500.0) < 1e-9       # 6 mm


def test_finger_line_flips_with_camera_x_axis():
    # 相机 x 轴相对工具 x 轴反向（绕 z 转 180°）→ d_x 取反
    p_tip, R_tip, p_cam, _ = _p_tip_on_axis(0.0)
    R_cam = np.array([[-1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0]])
    r = finger_line.finger_line_offset(p_tip, R_tip, p_cam, R_cam, K, 650.0)
    assert r["ok"], r
    assert abs(r["d_x_m"] + 10.0 * Z / 500.0) < 1e-9


def test_finger_line_zero_when_aim_equals_tip():
    p_tip, R_tip, p_cam, R_cam = _p_tip_on_axis(0.0)
    r = finger_line.finger_line_offset(p_tip, R_tip, p_cam, R_cam, K, 640.0)
    assert r["ok"] and abs(r["d_x_m"]) < 1e-12


def test_finger_line_tip_behind_camera_rejected():
    p_tip = np.array([0.0, 0.0, -0.1])
    r = finger_line.finger_line_offset(p_tip, I, np.zeros(3), I, K, 640.0)
    assert not r["ok"] and "后方" in r["reason"]


def test_finger_line_bad_fx_rejected():
    Kbad = K.copy()
    Kbad[0, 0] = 0.0
    r = finger_line.finger_line_offset(np.zeros(3) + [0, 0, Z], I, np.zeros(3), I, Kbad, 640.0)
    assert not r["ok"] and "fx" in r["reason"]


def test_lateral_subtracts_finger_offset():
    # 相对 tip 是 +7.5 mm、指尖线在 tip 右侧 6 mm → 相对指尖线只剩 +1.5 mm
    assert abs(finger_line.lateral_wrt_finger_line(7.5, 0.006) - 1.5) < 1e-9
    assert abs(finger_line.lateral_wrt_finger_line(-2.0, 0.006) + 8.0) < 1e-9


def test_side_grasp_uses_finger_line():
    """静态接线检查：measure_lateral 必须用指尖连线行 + 指尖连线中心。"""
    ws = os.environ.get("LITE_WS", os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    src = open(os.path.join(ws, "scripts", "side_grasp.py"), encoding="utf-8").read()
    seg = src[src.index("def measure_lateral"):]
    seg = seg[:seg.index("def tip_now")]
    assert "finger_line_ref(" in seg, "measure_lateral 必须调 finger_line_ref"
    assert "row=(fl.get(\"v_aim\")" in seg, "测量行必须取两指尖连线 v_aim"
    assert "d_x_mm" in seg, "必须扣掉 tip→指尖线的几何差"
    assert "lateral_wrt_tip_mm" in seg, "要保留相对 tip 的原值以便回溯"
    assert "exclude=" in seg, "必须把夹爪自身排除出颜色检测（否则爪壳被当成目标）"
    assert "exclude_source" in seg, "排除框来源（dsh / finger_px）必须写进报告"
    assert "EXCLUDE or " in seg, "dsh 给的排除框必须优先于粉色兜底"


def test_doc_says_gripper_color_not_fixed():
    """SKILL §2.4 必须写明：夹爪颜色不固定、排除框由 dsh 看图给，事故不进流程/判据。"""
    ws = os.environ.get("LITE_WS", os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    pkg = os.environ.get("LITE_GRASP_PKG", os.path.join(ws, ".dsh", "skills", "lite-grasp"))
    doc = open(os.path.join(pkg, "SKILL.md"), encoding="utf-8").read()
    assert "不许假设它的颜色" in doc
    assert "由 dsh 看图圈出夹爪本体" in doc
    assert "exclude_source" in doc
