#!/usr/bin/env python3
"""规则自检：把 四次失败固化成**可执行的断言**（不连硬件、不动臂）。

    python3 -m lite_grasp_agent.selftest

为什么是自检而不是文档：规则只有跑得起来才不会被下一个会话绕过。
每条断言都对应一次真实事故，注释里写了事故现场的数字。
"""
from __future__ import annotations

import numpy as np

from . import planner as PL
from .pipeline import FINGER_TIP_DROP, grasp_bite, in_any_container, Kin

# 的几何（纸箱台面 0.4425；右盒内部 y -0.627..-0.568，口沿 0.485）
BOX = [-0.19, -0.01, -0.72, -0.55, 0.485]
INSIDE_BOAT = {"center_world": [-0.071, -0.676, 0.490], "z_top": 0.493}
OUTSIDE_BOAT = {"center_world": [-0.091, -0.463, 0.480], "z_top": 0.480}
CONTAINER_Y = (-0.627, -0.568)
BOAT_EXTENT_Y = 0.054


def check_container_guard():
    """事故①：盒内衬上的船被当成盒外散船抓 → top 兜底盲扫 → 把真目标扫下桌。"""
    assert in_any_container(INSIDE_BOAT, [BOX]) is not None, "盒内目标必须被判定为在容器内"
    assert in_any_container(OUTSIDE_BOAT, [BOX]) is None, "盒外目标不能被误判成在容器内"
    return "容器内目标拒绝：OK"


def check_release_window():
    """事故②：投放窗口用"指尖到内缘的绝对距离"，在只差 10 mm 时拒投了本该成功的一投。

    实测：tip_y=-0.553（离内缘 -0.568 差 15 mm）投下去**进盒**，overlap≈13%。
    """
    w = PL.release_window_y(CONTAINER_Y, BOAT_EXTENT_Y)
    assert w["tip_y_max"] >= -0.553, f"窗口 {w['tip_y_max']} 过严：会拒掉实测成功过的 -0.553"
    assert PL._overlap_frac(CONTAINER_Y, -0.553, BOAT_EXTENT_Y) >= 0.10, "实测成功点应满足最小重叠"
    # 窗口不能宽到离谱：物体几乎整只在盒外时必须拒绝
    assert w["tip_y_max"] <= -0.545, f"窗口 {w['tip_y_max']} 过宽：整只船都在盒外也会被放行"
    return f"投放窗口：OK（tip_y_max={w['tip_y_max']}，实测成功点 -0.553 放行）"


def check_grasp_bite():
    """事故③：矮物体固定吃 8 mm，指垫全在物体上方 → 连续空夹。"""
    tgt = {"z_top": 0.4796, "height_m": 0.047, "z_table": 0.4425}
    bite = grasp_bite(tgt)
    assert 0.015 < bite < 0.047, f"14~48 mm 的船应吃到物体上部，实得 {bite*1000:.1f} mm"
    finger_low = tgt["z_top"] - bite - FINGER_TIP_DROP
    assert finger_low > tgt["z_table"] + 0.004, "指骨不能压到台面"
    assert finger_low < tgt["z_top"] - 0.010, "指骨必须压到物体顶部以下（否则指垫在物体上方）"
    # 高物体仍按上部 1/3
    assert abs(grasp_bite({"z_top": 0.60, "height_m": 0.12, "z_table": 0.4425}) - 0.055) < 1e-9
    # 极矮物体不能吃穿到物体下方
    tiny = grasp_bite({"z_top": 0.462, "height_m": 0.012, "z_table": 0.4425})
    assert tiny <= 0.012, f"12 mm 物体吃 {tiny*1000:.1f} mm 会跑到物体下方"
    return f"抓取深度：OK（47 mm 船 bite={bite*1000:.1f} mm，指骨低于顶面 {(bite+FINGER_TIP_DROP)*1000:.1f} mm）"


def check_cartesian_continuity():
    """事故④：关节线性插值下探时指尖横向甩 44 mm，没人发现 → 靠推进才把物体带倒。"""
    kin = Kin(arm="right")
    q0 = np.array([0.43, 1.05, -0.10, 1.81, -0.47, -0.18, 0.02])
    p0, R = kin.fk(q0)
    # 竖直下探 5 cm：A 必须给出"直线 + 关节连续"的通过结论
    line = PL.cartesian_line(kin, R, q0, p0, p0 + np.array([0, 0, -0.05]))
    assert line["ok"], f"竖直下探不该失败：{line['reason']}"
    # 指尖在直线上的横向偏差必须是 0（这就是当初甩 44 mm 的原因）
    dev = max(float(np.hypot(pt[0] - p0[0], pt[1] - p0[1])) for pt in line["points"])
    assert dev < 0.001, f"竖直段横向偏差 {dev*1000:.1f} mm"
    # 明显超出工作空间的目标必须被判不可达，并给出边界
    far = PL.cartesian_line(kin, R, q0, p0, np.array([-0.078, -0.5975, 0.44]))
    assert not far["ok"] and far["reached_m"] < far["want_m"], "够不到的目标必须报不可达"
    assert len(far["boundary"]) == 3, "不可达时必须给出边界"
    return f"笛卡尔校验：OK（竖直 50 mm 横偏 {dev*1000:.2f} mm；不可达目标给出边界 {far['boundary']}）"


def check_descent_chunking():
    """事故⑤：下探只发一个关节目标 → 运控关节空间插值 → 指尖鼓出 24.5 mm，推着目标走。

    用户现场："对位挺准，但会推着目标往前挪一点才抓住"。
    """
    from .pipeline import ARM_DEMO, make_orientation
    kin = Kin(arm="right")
    zc, gz, cx, cy = 0.4796, 0.4585, -0.0915, -0.4626
    R, _, _ = make_orientation([1.0, 0.0], 55, -1)
    seed = np.array(ARM_DEMO["right"], float)
    pre, gp = np.array([cx, cy, zc + 0.06]), np.array([cx, cy, gz])
    q0, ep0, _ = kin.ik(pre, R, seed, iters=500)
    q1, ep1, _ = kin.ik(gp, R, q0, iters=500)
    assert ep0 < 4e-3 and ep1 < 4e-3, "该测试姿态本身应可解"

    def dev(qs):
        m = 0.0
        for a, b in zip(qs[:-1], qs[1:]):
            for f in np.linspace(0, 1, 11):
                p, _ = kin.fk(a + (b - a) * f)
                m = max(m, float(np.hypot(p[0] - cx, p[1] - cy)))
        return m

    single = dev([q0, q1])
    line = PL.cartesian_line(kin, R, q0, pre, gp, step=0.005)
    assert line["ok"], "竖直下探线必须可达"
    idx = np.linspace(0, len(line["joints"]) - 1, 6).astype(int)
    chunked = dev([line["joints"][i] for i in idx])
    assert single > 0.015, f"单段偏差应显著（实得 {single * 1000:.1f} mm）"
    assert chunked < 0.010, f"分 5 段后偏差应 <10 mm（实得 {chunked * 1000:.1f} mm）"
    return f"下探分段：OK（单段 {single * 1000:.1f} mm → 分5段 {chunked * 1000:.1f} mm）"


CHECKS = (check_container_guard, check_release_window, check_grasp_bite,
          check_cartesian_continuity, check_descent_chunking)


def main():
    bad = 0
    for fn in CHECKS:
        try:
            print(f"[PASS] {fn.__name__}: {fn()}")
        except AssertionError as exc:
            bad += 1
            print(f"[FAIL] {fn.__name__}: {exc}")
    print(f"\n{len(CHECKS) - bad}/{len(CHECKS)} 通过")
    return 0 if bad == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
