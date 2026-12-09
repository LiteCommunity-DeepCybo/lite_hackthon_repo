#!/usr/bin/env python3
"""目标检测/选择逻辑的纯 numpy 单测（不需要 ROS / 相机 / OpenCV）。

构造一个"微微倾斜的桌面 + 一个矮块 + 一个高块 + 一块箱子残片"的合成世界点云，
验证：
  1. 桌面平面能拟合出来（倾斜也认）
  2. 高出的两块被分成两个簇，箱子残片被 footprint 过滤掉
  3. 高度/长短边/开口轴描述正确
  4. pick_candidate 的 largest / highest / nearest 选对
  5. check_graspable 对"太宽"给出拒绝理由
"""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from lite_grasp_agent import targets as T  # noqa: E402


def make_cloud():
    rng = np.random.default_rng(0)
    pts = []
    # 桌面：y 方向略倾斜 1°（0.02 斜率）
    n = 20000
    x = rng.uniform(-0.35, 0.05, n)
    y = rng.uniform(-0.60, -0.30, n)
    z = 0.42 + 0.02 * (y + 0.45) + rng.normal(0, 0.0015, n)
    pts.append(np.column_stack([x, y, z]))

    def box(cx, cy, sx, sy, h, count=1800):
        # 顶面
        m = count // 2
        bx = rng.uniform(cx - sx / 2, cx + sx / 2, m)
        by = rng.uniform(cy - sy / 2, cy + sy / 2, m)
        bz = 0.42 + 0.02 * (cy + 0.45) + h + rng.normal(0, 0.0015, m)
        # 侧面（一半点），让高度可测
        k = count - m
        side = rng.integers(0, 4, k)
        ex = np.where(side == 0, cx + sx / 2, np.where(side == 1, cx - sx / 2,
                      rng.uniform(cx - sx / 2, cx + sx / 2, k)))
        ey = np.where(side == 2, cy + sy / 2, np.where(side == 3, cy - sy / 2,
                      rng.uniform(cy - sy / 2, cy + sy / 2, k)))
        ez = 0.42 + 0.02 * (ey + 0.45) + rng.uniform(0, h, k)
        pts.append(np.column_stack([np.concatenate([bx, ex]), np.concatenate([by, ey]),
                                    np.concatenate([bz, ez])]))

    # 矮块：短边 5.6 cm 沿 x、长边 11.8 cm 沿 y，高 4 cm（泡沫那种）
    box(-0.130, -0.470, 0.056, 0.118, 0.040)
    # 高块 6 x 6 cm，高 9 cm（换个位置，避免与矮块连在一起）
    box(-0.262, -0.520, 0.060, 0.060, 0.090)
    # 箱子残片：很大很矮，放在场景另一侧（应被 footprint 过滤）
    box(-0.150, -0.730, 0.45, 0.25, 0.012, count=6000)
    return np.vstack(pts)


def main():
    pw = make_cloud()
    plane = T.fit_table_plane(pw)
    print(f"table: z_ref={plane['z_ref']:.4f} coef={[round(v,4) for v in plane['coef']]} "
          f"inliers={plane['n_inlier']}")
    assert abs(plane["coef"][0]) < 0.01, "x 方向不该有倾斜"
    assert abs(plane["coef"][1] - 0.02) < 0.01, "y 方向倾斜应被识别出来"

    above = np.where(pw[:, 2] > plane["pred"] + T.MIN_HEIGHT_M)[0]
    clusters = T.segment_clusters(pw, above, cell=0.015, min_points=80)
    print(f"clusters above table: {len(clusters)}")
    cands = []
    for idx in clusters:
        d = T.describe_cluster(pw, idx, plane)
        if d["footprint_m2"] > T.MAX_FOOTPRINT_M2 or d["extent_long_m"] > 0.40:
            print(f"  reject (footprint {d['footprint_m2']*1e4:.0f} cm2): "
                  f"{d['center_world'][:2]}")
            continue
        cands.append(d)
        print(f"  cand: center={d['center_world'][:2]} h={d['height_m']*1000:.0f}mm "
              f"short={d['extent_short_m']*1000:.0f}mm long={d['extent_long_m']*1000:.0f}mm "
              f"yaw={np.degrees(d['yaw_opening_rad']):.1f}deg")
    assert len(cands) == 2, f"应恰好两个候选（两个块），箱子残片应被 footprint 过滤；实际 {len(cands)}"

    low = [c for c in cands if c["height_m"] < 0.06]
    high = [c for c in cands if c["height_m"] > 0.06]
    assert low and high, "应能按高度区分矮块和高块"
    lc, hc = low[0], high[0]
    assert 0.030 < lc["height_m"] < 0.050, lc["height_m"]
    assert 0.080 < hc["height_m"] < 0.100, hc["height_m"]
    assert 0.045 < lc["extent_short_m"] < 0.070, lc["extent_short_m"]
    assert 0.100 < lc["extent_long_m"] < 0.135, lc["extent_long_m"]
    # 开口轴应接近 ±x（矮块 11.8cm 沿 y、5.6cm 沿 x）
    assert abs(abs(lc["opening_axis_xy"][0]) - 1.0) < 0.15, lc["opening_axis_xy"]

    pick = T.pick_candidate(cands, "largest")
    assert pick["chosen"]["footprint_m2"] == max(c["footprint_m2"] for c in cands)
    pick_near = T.pick_candidate(cands, "nearest", hint_xy=(-0.13, -0.47))
    assert abs(pick_near["chosen"]["center_world"][0] + 0.13) < 0.03
    pick_high = T.pick_candidate(cands, "highest")
    assert pick_high["chosen"]["height_m"] > 0.06
    print("pick: largest / nearest / highest 均正确")

    ok = T.check_graspable(lc)
    assert ok["ok"], ok
    wide = T.check_graspable({**lc, "extent_short_m": 0.12})
    assert not wide["ok"] and "超过可夹开口" in wide["reasons"][0], wide
    tall = T.check_graspable({**hc, "height_m": 0.20})
    assert not tall["ok"], tall
    print("check_graspable: 正常/太宽/太高 判定正确")

    # 高度 -> 抓取深度（与 pipeline.plan 的规则一致）
    for h, want in ((0.040, 0.018), (0.090, 0.020), (0.012, 0.008)):
        drop = min(0.02, max(0.008, 0.45 * h))
        assert abs(drop - want) < 1e-6, (h, drop)
    print("grasp_drop 规则：4cm->18mm, 9cm->20mm, 1.2cm->8mm")
    print("TARGET LOGIC TEST PASS")


if __name__ == "__main__":
    main()
