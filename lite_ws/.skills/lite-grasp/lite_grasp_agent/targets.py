#!/usr/bin/env python3
"""通用目标检测：不再假设"目标是灰色泡沫"。

思路（与物体种类无关）
----------------------
1. 头相机 RGB-D 在 ROI 内去投影成世界点云；
2. 用最低 30% 的点拟合**桌面平面**（迭代最小二乘，容忍倾斜）；
3. 取"高出桌面 ≥ min_height"的点 → XY 网格连通域聚类；
4. 每个簇描述成：中心、顶面高度、**高度**、长/短边、开口轴（短轴）、footprint；
5. 按策略挑一个目标（largest / nearest / highest / first），并给出可抓性判断。

这样泡沫、纸杯、积木、瓶子、盒子……只要是"立在桌面上的东西"都能得到同样的
`center_world / z_top / height_m / opening_axis_xy / extent_*`，
下游 `pipeline.plan()` 不用改。

颜色只是**可选的筛选器**（有多个物体时用来指定"抓红色的那个"），不是检测的前提。
"""
from __future__ import annotations

import math

import numpy as np

# 常用颜色在 HSV(OpenCV: H 0-180, S 0-255, V 0-255) 下的范围
COLOR_PRESETS = {
    "red": [(0, 70, 40, 10, 255, 255), (170, 70, 40, 180, 255, 255)],
    "orange": [(10, 70, 40, 25, 255, 255)],
    "yellow": [(20, 70, 60, 35, 255, 255)],
    "green": [(36, 50, 30, 85, 255, 255)],
    "cyan": [(85, 50, 40, 100, 255, 255)],
    "blue": [(100, 60, 30, 130, 255, 255)],
    "purple": [(130, 50, 30, 160, 255, 255)],
    "black": [(0, 0, 0, 180, 255, 60)],
    "gray": [(0, 0, 30, 180, 85, 115)],
    "white": [(0, 0, 150, 180, 45, 255)],
}

MAX_FOOTPRINT_M2 = 0.10      # 超过这个 footprint 的多半是箱子/墙/桌面残块
MAX_HEIGHT_M = 0.30          # 太高的不按"顶上抓"处理（留给上层判断）
MIN_HEIGHT_M = 0.008         # 离桌面 8 mm 以上才算物体


# ---------------------------------------------------------------- 平面与聚类
def fit_table_plane(pw, tol=0.006, iters=300, seed=0):
    """RANSAC 拟合"桌面"平面 z = a x + b y + c（只要接近水平的解）。

    为什么不用"最低 30% 点"或"直方图主峰 + 最小二乘"：
      * ROI 里一旦出现更低的地面/箱侧，平面会掉到地面，把整张桌子当成 90 mm 高的"物体"；
      * 物体侧面的点在 z 上会和桌面混在一起，最小二乘会被它们压平（实测 1° 坡被算成 0.4°）。
    RANSAC 只数"共面点数"，对离群点（物体、地面、手臂）稳健。
    """
    n_pts = len(pw)
    if n_pts < 30:
        z = float(np.median(pw[:, 2]))
        return {"coef": [0.0, 0.0, z], "z_ref": z, "n_inlier": n_pts, "mode_z": z,
                "z_of": lambda x, y: z, "pred": np.full(n_pts, z)}
    rng = np.random.default_rng(seed)
    cands = []
    for _ in range(iters):
        idx = rng.choice(n_pts, 3, replace=False)
        p0, p1, p2 = pw[idx]
        n = np.cross(p1 - p0, p2 - p0)
        nn = float(np.linalg.norm(n))
        if nn < 1e-9:
            continue
        n = n / nn
        if abs(n[2]) < 0.9:          # 只接受接近水平的平面
            continue
        d = -float(n @ p0)
        resid = np.abs(pw @ n + d)
        inl = resid < tol
        cnt = int(inl.sum())
        if cnt >= 50:
            cands.append((cnt, n, d, float(np.median(pw[inl, 2]))))
    if not cands:
        best = None
    else:
        # 点数最多的那几层里，取**最低**的那层（桌面一定在所有物体下面）：
        # 否则"桌面 + 上面一块平板"会被拟合成一个中间高度的斜平面（实测踩过）。
        top = max(c[0] for c in cands)
        near = [c for c in cands if c[0] >= 0.85 * top]
        pick = min(near, key=lambda c: c[3])
        best = (pick[0], pick[1], pick[2])
    if best is None:
        z = float(np.median(pw[:, 2]))
        return {"coef": [0.0, 0.0, z], "z_ref": z, "n_inlier": n_pts, "mode_z": z,
                "z_of": lambda x, y: z, "pred": np.full(n_pts, z)}
    _, n, d = best
    # 用内点做最小二乘精修（z 为中心化形式，数值更稳）
    resid = np.abs(pw @ n + d)
    mask = resid < max(tol, 0.008)
    if mask.sum() >= 25:
        A = np.column_stack([pw[mask, 0], pw[mask, 1], np.ones(int(mask.sum()))])
        coef, *_ = np.linalg.lstsq(A, pw[mask, 2], rcond=None)
    else:
        coef = np.array([0.0, 0.0, float(-d / n[2])])
    pred_all = np.column_stack([pw[:, 0], pw[:, 1], np.ones(n_pts)]) @ coef
    inl = np.abs(pw[:, 2] - pred_all) < max(tol, 0.008)
    return {"coef": [float(v) for v in coef], "z_ref": float(coef[2]),
            "mode_z": round(float(np.median(pw[inl, 2])) if inl.any() else coef[2], 4),
            "n_inlier": int(inl.sum()),
            "z_of": lambda x, y: float(coef[0] * x + coef[1] * y + coef[2]),
            "pred": pred_all}


def fit_support_plane(pw, z_top, tol=0.006, iters=500, seed=0,
                      min_gap=0.004, max_gap=0.300, min_inlier=None,
                      center_xy=None, refine_iters=4):
    """在候选点里找**物体下方的支撑面**（桌面/箱顶），而不是"点数最多的水平面"。

    为什么不能用 fit_table_plane：它的规则是"点数最多的那层里取最低的"，
    一旦候选区含桌外地板，地板点数远多于桌/箱顶，就会把支撑面算到地板上去
    （实测：z_table 被拟到 -135.8 mm，物体"高度"变成 591 mm）。

    做法：枚举近水平平面，只保留在物体顶面下方 (min_gap, max_gap) 之间的，
    再取**离物体顶面最近的**那个（支撑面一定紧贴物体底部，且比地板高）。
    """
    n_pts = len(pw)
    if n_pts < 30:
        return None
    # 内点数门槛：没有这个门槛，"取最高层"会被物体边缘/碎片上的几十个点骗走
    # （实测：桌面主峰 13726 点，却被 441 mm 上 ~60 点的杂面顶掉）
    if min_inlier is None:
        min_inlier = max(120, int(0.03 * n_pts))
    rng = np.random.default_rng(seed)
    best = None
    for _ in range(iters):
        idx = rng.choice(n_pts, 3, replace=False)
        p0, p1, p2 = pw[idx]
        n = np.cross(p1 - p0, p2 - p0)
        nn = float(np.linalg.norm(n))
        if nn < 1e-9:
            continue
        n = n / nn
        if abs(n[2]) < 0.90:                 # 只要水平面
            continue
        d = -float(n @ p0)
        inl = np.abs(pw @ n + d) < tol
        cnt = int(inl.sum())
        if cnt < min_inlier:
            continue
        z_here = float(np.median(pw[inl, 2]))
        gap = z_top - z_here
        if not (min_gap <= gap <= max_gap):
            continue
        if best is None or z_here > best["z"]:    # 最高的那层 = 紧贴物体底部的支撑面
            best = {"n": n, "d": d, "z": z_here, "cnt": cnt}
    if best is None:
        return None
    n, d = best["n"], best["d"]

    # 三点平面必须精修：环带只是一圈窄带，把三点法向量外推到环带内部
    # 会把斜率放大好几倍（实测 a=0.199 ≈ 11°，真桌面约 4°）。用内点做最小二乘迭代。
    inl = np.abs(pw @ n + d) < tol
    coef = None
    for _ in range(max(1, refine_iters)):
        if int(inl.sum()) < max(20, min_inlier // 2):
            break
        A = np.column_stack([pw[inl, 0], pw[inl, 1], np.ones(int(inl.sum()))])
        _c, *_ = np.linalg.lstsq(A, pw[inl, 2], rcond=None)
        r = np.abs(np.column_stack([pw[:, 0], pw[:, 1], np.ones(n_pts)]) @ _c - pw[:, 2])
        new_inl = r < tol
        if int(new_inl.sum()) < max(20, min_inlier // 2):
            break
        coef, inl = _c, new_inl
    if coef is None:
        a, b = -n[0] / n[2], -n[1] / n[2]
        coef = np.array([a, b, -d / n[2]], float)
    a, b, c = (float(coef[0]), float(coef[1]), float(coef[2]))
    z_here = a * float(pw[inl, 0].mean()) + b * float(pw[inl, 1].mean()) + c

    # 在**物体正下方**校验：支撑面必须紧贴物体底部
    if center_xy is not None:
        z_here = a * float(center_xy[0]) + b * float(center_xy[1]) + c
    if not (min_gap <= z_top - z_here <= max_gap):
        return None
    return {"coef": [a, b, c], "z_ref": float(z_here), "n_inlier": int(inl.sum()),
            "z_of": lambda x, y: float(a * x + b * y + c)}


def segment_clusters(pw, indices, cell=0.015, min_points=80, max_points=200000):
    """XY 网格 8 邻域连通域；返回 [index_array, ...]。纯 numpy，不依赖 OpenCV。"""
    if len(indices) == 0:
        return []
    pts = pw[indices]
    keys = np.floor(pts[:, :2] / cell).astype(np.int64)
    buckets = {}
    for k, (cx, cy) in enumerate(keys):
        buckets.setdefault((int(cx), int(cy)), []).append(k)
    seen = set()
    out = []
    for start in buckets:
        if start in seen:
            continue
        stack = [start]
        seen.add(start)
        comp = []
        while stack:
            c = stack.pop()
            comp.extend(buckets[c])
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    nb = (c[0] + dx, c[1] + dy)
                    if nb in buckets and nb not in seen:
                        seen.add(nb)
                        stack.append(nb)
        if min_points <= len(comp) <= max_points:
            out.append(np.array([indices[i] for i in comp], dtype=int))
    return out


def describe_cluster(pw, idx, plane, min_top_band=0.010):
    """一个簇 → 目标描述（中心/顶面/高度/长宽/开口轴）。"""
    p = pw[idx]
    z = p[:, 2]
    z_top = float(np.percentile(z, 90))
    z_bot = float(np.percentile(z, 5))
    top = p[z >= z_top - min_top_band]
    if len(top) < 20:
        top = p
    center = np.median(top[:, :2], axis=0)
    z_table = float(np.median(plane["pred"][idx]))
    height = max(0.0, z_top - z_table)
    xy = top[:, :2] - center
    ev, evec = np.linalg.eigh(np.cov(xy.T)) if len(xy) > 5 else (np.array([1.0, 0.1]),
                                                                 np.eye(2))
    la = evec[:, int(np.argmax(ev))]
    if la[0] < 0:
        la = -la
    oa = np.array([-la[1], la[0]])
    if oa[0] < 0:
        oa = -oa
    proj_l = xy @ la
    proj_s = xy @ oa
    ext_l = float(np.percentile(proj_l, 97) - np.percentile(proj_l, 3))
    ext_s = float(np.percentile(proj_s, 97) - np.percentile(proj_s, 3))
    shape = classify_shape(xy, ext_l, ext_s, height)
    return {
        "ok": True,
        "center_world": [round(float(center[0]), 5), round(float(center[1]), 5),
                         round(z_top, 5)],
        "z_top": round(z_top, 5),
        "z_table": round(z_table, 5),
        "height_m": round(height, 5),
        "opening_axis_xy": [round(float(oa[0]), 5), round(float(oa[1]), 5)],
        "long_axis_xy": [round(float(la[0]), 5), round(float(la[1]), 5)],
        "yaw_opening_rad": round(float(math.atan2(oa[1], oa[0])), 5),
        "extent_long_m": round(ext_l, 5),
        "extent_short_m": round(ext_s, 5),
        "footprint_m2": round(ext_l * ext_s, 5),
        "shape": shape["shape"],
        "shape_detail": shape,
        "n_points": int(len(idx)),
        "bbox_px": _bbox_px(p, pw),      # 占位，调用方可覆盖
    }


def convex_hull(xy):
    """Andrew monotone chain（纯 numpy，避免为了 2D 凸包引入 cv2）。"""
    pts = sorted(set(map(tuple, np.round(xy, 6))))
    if len(pts) <= 2:
        return np.array(pts, float)

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.array(lower[:-1] + upper[:-1], float)


def classify_shape(xy, extent_long, extent_short, height):
    """用顶面点云的**形状**给一个粗分类（不需要训练、不需要语义模型）。

    区分依据（都是纯几何）：
      * 凸包圆度 circularity = 4πA/P²：圆≈1.0，正方形≈0.785
      * 矩形填充率 rect_fill = A_hull /(长×短)：矩形≈1.0，圆≈0.785
      * 细长比 aspect = 长/短
      * 高度

    输出 shape ∈ {plate, block, slab, cylinder, tall_cylinder, unknown}
      plate          很薄、面积大        （纸片/薄书）
      slab           短边明显 < 长边     （长方形块，如泡沫、纸巾盒）
      block          接近方形            （积木/小盒）
      cylinder       顶面接近圆          （罐/杯/瓶的截面）
      tall_cylinder  圆柱且高 > 12 cm    （可乐瓶/水杯——顶抓会干涉，建议侧抓）
    """
    hull = convex_hull(xy)
    area = 0.0
    per = 0.0
    if len(hull) >= 3:
        x, y = hull[:, 0], hull[:, 1]
        area = 0.5 * abs(float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1))))
        per = float(np.sum(np.linalg.norm(np.roll(hull, -1, axis=0) - hull, axis=1)))
    circularity = (4 * math.pi * area / (per ** 2)) if per > 1e-9 else 0.0
    rect_fill = area / max(1e-9, extent_long * extent_short)
    aspect = extent_long / max(1e-6, extent_short)
    h_mm = height * 1000.0

    if h_mm < 12 and extent_long > 0.04:
        shape = "plate"
    elif circularity > 0.85 and rect_fill < 0.90:
        shape = "tall_cylinder" if h_mm > 120 else "cylinder"
    elif aspect > 1.6:
        shape = "slab"
    elif extent_long > 0.015:
        shape = "block"
    else:
        shape = "unknown"
    return {"shape": shape,
            "circularity": round(circularity, 3),
            "rect_fill": round(rect_fill, 3),
            "aspect": round(aspect, 2),
            "height_mm": round(h_mm, 1)}


# 用户口述的名字 → 形状（只在需要"按名字筛"时用，不参与检测）
SHAPE_ALIASES = {
    "bottle": "tall_cylinder", "cola": "tall_cylinder", "can": "cylinder",
    "cup": "cylinder", "cylinder": "cylinder", "瓶": "tall_cylinder",
    "可乐": "tall_cylinder", "杯": "cylinder", "罐": "cylinder", "圆柱": "cylinder",
    "box": "block", "cube": "block", "block": "block", "盒": "block", "积木": "block",
    "foam": "slab", "sponge": "slab", "泡沫": "slab", "块": "slab",
    "plate": "plate", "paper": "plate", "薄片": "plate", "纸": "plate",
    "coke": "tall_cylinder", "pepsi": "tall_cylinder", "water_bottle": "tall_cylinder",
    "矿泉水": "tall_cylinder", "水瓶": "tall_cylinder", "易拉罐": "cylinder",
    "tissue": "slab", "纸巾": "slab", "纸盒": "block", "carton": "block",
}


def resolve_shape_filter(spec):
    """把 'bottle' / '瓶子' / 'slab' 之类解析成形状名（也接受原始形状名）。"""
    if spec is None:
        return None
    names = {v for v in SHAPE_ALIASES.values()} | set(SHAPE_ALIASES)
    s = str(spec).strip().lower()
    if s in names:
        return SHAPE_ALIASES.get(s, s)
    raise ValueError(f"unknown shape/class hint: {spec}")


def _bbox_px(p, pw):
    return None



# ---------------------------------------------------------------- 颜色筛选
def color_mask(hsv, spec):
    """spec 可以是预设名（red/green/...）或 [(h0,s0,v0,h1,s1,v1), ...]。"""
    import cv2
    if isinstance(spec, str):
        ranges = COLOR_PRESETS.get(spec)
        if ranges is None:
            raise ValueError(f"unknown color preset: {spec}")
    else:
        ranges = [tuple(r) for r in spec]
    m = np.zeros(hsv.shape[:2], np.uint8)
    for h0, s0, v0, h1, s1, v1 in ranges:
        m = cv2.bitwise_or(m, cv2.inRange(hsv, (h0, s0, v0), (h1, s1, v1)))
    return m


# ---------------------------------------------------------------- 主入口
def detect_targets(color, depth, K, roi=(210, 490, 266, 470),
                   min_height=MIN_HEIGHT_M, cell=0.015, min_points=80,
                   color_spec=None, max_footprint=MAX_FOOTPRINT_M2,
                   max_height=MAX_HEIGHT_M, zmax=2.0, save_to=None):
    """与物体种类无关：返回桌面高度 + 所有高出桌面的候选目标。"""
    import cv2
    h, w = color.shape[:2]
    # roi 一律按 640x480 基准给。640x480 -> 1280x720 是绕主点的 x2 放大
    # （实测 fx 908.6 / 454.3 = 2.000）；4:3 与 16:9 竖直视场不同，
    # 720p 上下被裁掉了，按 h/480=1.5 纯缩放会把 ROI 挪到错误方向。
    if (w, h) != (640, 480) and roi is not None:
        s = w / 640.0                      # 水平 FOV 不变 => 像素尺度比 = 宽度比
        hx, hy = w / 2.0, h / 2.0          # 绕主点等比放大，不是按 h/480 缩放
        roi = (hx + (roi[0] - 320.0) * s, hx + (roi[1] - 320.0) * s,
               hy + (roi[2] - 240.0) * s, hy + (roi[3] - 240.0) * s)
        min_points = int(round(min_points * s * s))

    x0, x1, y0, y1 = [int(v) for v in roi]
    roi_mask = np.zeros((h, w), np.uint8)
    roi_mask[max(0, y0):min(h, y1), max(0, x0):min(w, x1)] = 255

    mask = roi_mask
    if color_spec:
        hsv = cv2.cvtColor(color, cv2.COLOR_BGR2HSV)
        mask = cv2.bitwise_and(roi_mask, color_mask(hsv, color_spec))

    ys, xs = np.where(mask > 0)
    zs = depth[ys, xs].astype(np.float32) / 1000.0
    good = (zs > 0.1) & (zs < zmax) & np.isfinite(zs)
    xs, ys, zs = xs[good], ys[good], zs[good]
    if xs.size < 200:
        return {"ok": False, "reason": f"too few depth points ({xs.size})", "candidates": []}

    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    pc = np.column_stack([(xs - cx) * zs / fx, (ys - cy) * zs / fy, zs])
    from .perception import head_extrinsics
    Rwc, twc = head_extrinsics()
    pw = (Rwc @ pc.T).T + twc

    plane = fit_table_plane(pw)
    above = np.where(pw[:, 2] > plane["pred"] + min_height)[0]
    clusters = segment_clusters(pw, above, cell=cell, min_points=min_points)

    cands = []
    for idx in clusters:
        d = describe_cluster(pw, idx, plane)
        if d["extent_long_m"] > 0.40 or d["footprint_m2"] > max_footprint:
            continue                                  # 箱子/墙/手臂
        if d["height_m"] > max_height:
            continue
        sel = idx
        d["bbox_px"] = [int(xs[sel].min()), int(ys[sel].min()),
                        int(xs[sel].max() - xs[sel].min()), int(ys[sel].max() - ys[sel].min())]
        cands.append(d)
    cands.sort(key=lambda c: -c["footprint_m2"])

    res = {"ok": bool(cands),
           "table": {"z_ref": round(plane["z_ref"], 5), "coef": [round(v, 6) for v in plane["coef"]],
                     "n_inliers": plane["n_inlier"]},
           "candidates": cands,
           "n_candidates": len(cands)}
    if not cands:
        res["reason"] = "no object standing above the table in ROI"

    if save_to:
        from pathlib import Path
        Path(save_to).parent.mkdir(parents=True, exist_ok=True)
        gp = color.copy()
        for x in range(0, w, 50):
            cv2.line(gp, (x, 0), (x, h), (0, 200, 0), 1)
        for y in range(0, h, 50):
            cv2.line(gp, (0, y), (w, y), (0, 200, 0), 1)
        for i, c in enumerate(cands):
            bx, by, bw, bh = c["bbox_px"]
            cv2.rectangle(gp, (bx, by), (bx + bw, by + bh), (0, 0, 255), 2)
            cv2.putText(gp, f"#{i} h={c['height_m']*100:.0f}mm "
                            f"{c['extent_short_m']*1000:.0f}x{c['extent_long_m']*1000:.0f}",
                        (bx, max(12, by - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)
        cv2.imwrite(str(save_to), color)
        cv2.imwrite(str(Path(save_to).with_name(Path(save_to).stem + "_annotated.jpg")), gp)
        res["image"] = str(save_to)
    return res


def target_from_bbox(color, depth, K, bbox=None, polygon=None, roi=None,
                     min_height=MIN_HEIGHT_M, cell=0.015, min_points=60,
                     zmax=2.0, save_to=None, label=None, grow_px=4):
    """**云端给像素结论 → 板端只做几何**：像素框/多边形 → 点云 → 世界坐标目标描述。

    与 `detect_targets` 的区别：这里不做颜色阈值、不做"哪个是目标"的判断。
    候选范围完全由云端给（bbox 或多边形），板端只负责：
      1. 在该区域取深度点、反投影到世界（头相机外参）；
      2. 用**整幅 ROI** 拟合桌面平面（不能只用框内点——框内几乎全是物体，
         平面拟合会退化成把物体顶面当桌子）；
      3. 框内高出平面的点做聚类 → 描述（中心/顶面/高度/长宽/开口轴）。

    这样即使云端给的框略松（含桌面），也不会污染几何；而"这是什么"由云端定。
    """
    import cv2
    h, w = color.shape[:2]
    region = np.zeros((h, w), np.uint8)
    if polygon is not None and len(polygon) >= 3:
        cv2.fillPoly(region, [np.round(np.asarray(polygon, np.float32)).astype(np.int32)], 255)
    elif bbox is not None:
        x0, y0, x1, y1 = [int(round(float(v))) for v in bbox]
        g = int(grow_px)
        cv2.rectangle(region, (max(0, x0 - g), max(0, y0 - g)),
                      (min(w - 1, x1 + g), min(h - 1, y1 + g)), 255, -1)
    else:
        return {"ok": False, "reason": "需要 bbox 或 polygon"}

    # 拟合平面用的区域：默认取整幅下 2/3（桌面一定在这里），只想让桌面点参与
    plane_roi = roi if roi is not None else (0, w, int(h * 0.35), h)
    plane_mask = np.zeros((h, w), np.uint8)
    px0, px1, py0, py1 = [int(v) for v in plane_roi]
    plane_mask[max(0, py0):min(h, py1), max(0, px0):min(w, px1)] = 255

    def cloud(mask, stride=1):
        ys, xs = np.where(mask > 0)
        if stride > 1:
            xs, ys = xs[::stride], ys[::stride]
        zs = depth[ys, xs].astype(np.float32) / 1000.0
        good = (zs > 0.1) & (zs < zmax) & np.isfinite(zs)
        xs, ys, zs = xs[good], ys[good], zs[good]
        fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
        pc = np.column_stack([(xs - cx) * zs / fx, (ys - cy) * zs / fy, zs])
        from .perception import head_extrinsics
        Rwc, twc = head_extrinsics()
        return xs, ys, (Rwc @ pc.T).T + twc

    xs, ys, pw = cloud(region)
    if len(pw) < 40:
        return {"ok": False, "reason": f"框内有效深度点太少 ({len(pw)})",
                "bbox": [float(v) for v in (bbox or [])], "label": label}
    z_top0 = float(np.percentile(pw[:, 2], 90))

    # 支撑面：只在**目标周围的环带**里找，且必须紧贴物体顶面下方（见 fit_support_plane）
    ring = np.zeros((h, w), np.uint8)
    if bbox is not None:
        x0, y0, x1, y1 = [int(round(float(v))) for v in bbox]
        g1, g2 = 46, 4
        cv2.rectangle(ring, (max(0, x0 - g1), max(0, y0 - g1)),
                      (min(w - 1, x1 + g1), min(h - 1, y1 + g1)), 255, -1)
        cv2.rectangle(ring, (max(0, x0 - g2), max(0, y0 - g2)),
                      (min(w - 1, x1 + g2), min(h - 1, y1 + g2)), 0, -1)
    else:
        ring = cv2.bitwise_not(region) if False else plane_mask.copy()
    _cx, _cy = float(pw[:, 0].mean()), float(pw[:, 1].mean())   # 物体平面中心
    _rx, _ry, pw_ring = cloud(ring, stride=2)
    plane = None
    if len(pw_ring) >= 200:
        plane = fit_support_plane(pw_ring, z_top0, center_xy=(_cx, _cy))
    if plane is None:                    # 环带不行就退回大区域，仍然用"紧贴顶面"的规则
        _xs, _ys, pw_big = cloud(plane_mask, stride=2)
        plane = (fit_support_plane(pw_big, z_top0, center_xy=(_cx, _cy))
                 if len(pw_big) >= 200 else None)
    if plane is None:
        return {"ok": False, "reason": "找不到物体下方的水平支撑面（桌面/箱顶）",
                "z_top_ref": round(z_top0, 4), "n_ring": int(len(pw_ring)),
                "label": label}
    _c = plane["coef"]
    # 注意：plane["z_of"] 是**标量**函数，这里要整列算
    z_pred = float(_c[0]) * pw[:, 0] + float(_c[1]) * pw[:, 1] + float(_c[2])
    above = np.where(pw[:, 2] > z_pred + min_height)[0]
    if above.size < min_points:
        return {"ok": False, "reason": f"框内高出桌面的点太少 ({above.size} < {min_points})",
                "plane_z_median": round(float(np.median(z_pred)), 4),
                "n_above": int(above.size), "label": label}

    clusters = segment_clusters(pw, above, cell=cell, min_points=min_points)
    if not clusters:
        return {"ok": False, "reason": "框内没有连通的点簇", "n_above": int(above.size),
                "label": label}
    clusters.sort(key=lambda c: -len(c))                 # 取最大的一簇（云端已指定区域）
    idx = clusters[0]
    d = describe_cluster(pw, idx, {"pred": z_pred})
    d["bbox_px"] = [int(xs[idx].min()), int(ys[idx].min()),
                    int(xs[idx].max() - xs[idx].min()), int(ys[idx].max() - ys[idx].min())]
    d["cloud_bbox"] = [float(v) for v in (bbox or [])]
    d["label"] = label
    d["source"] = "cloud"
    d["n_clusters"] = len(clusters)
    d["n_points_above"] = int(above.size)
    d["table"] = {"z_ref": round(plane["z_ref"], 5),
                  "n_inlier": plane["n_inlier"]}

    if save_to:
        from pathlib import Path
        Path(save_to).parent.mkdir(parents=True, exist_ok=True)
        gp = color.copy()
        if bbox is not None:
            bx0, by0, bx1, by1 = [int(v) for v in bbox]
            cv2.rectangle(gp, (bx0, by0), (bx1, by1), (0, 165, 255), 1)     # 云端给的框
        bx, by, bw2, bh2 = d["bbox_px"]
        cv2.rectangle(gp, (bx, by), (bx + bw2, by + bh2), (0, 0, 255), 2)   # 几何算出的范围
        cpx = int(round(K[0, 2]))
        cv2.line(gp, (cpx, 0), (cpx, h), (0, 255, 255), 1)
        cv2.putText(gp, f"{label or 'target'} h={d['height_m']*1000:.0f}mm "
                        f"{d['extent_short_m']*1000:.0f}x{d['extent_long_m']*1000:.0f}",
                    (bx, max(12, by - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
        for i in idx[::max(1, len(idx) // 400)]:
            cv2.circle(gp, (int(xs[i]), int(ys[i])), 1, (0, 255, 0), -1)
        cv2.imwrite(str(save_to), gp)
        d["image"] = str(save_to)
    return d


def _label_match(cand, hint):
    """标签匹配：先按语义标签（API 给的），再按"口语名→形状"回退。"""
    h = str(hint).strip().lower().replace(" ", "_")
    lab = (cand.get("class_label") or "").lower()
    if lab and (h in lab or lab in h):
        return True
    return cand.get("shape") == SHAPE_ALIASES.get(h)


def pick_candidate(candidates, strategy="largest", hint_xy=None, shape_hint=None,
                   label_hint=None):
    """在候选里挑一个：largest / nearest / highest / first。

    `shape_hint` 可以是形状名（cylinder/block/slab/plate/tall_cylinder），
    也可以是口语名字（bottle/can/cup/box/foam/瓶/可乐/泡沫…），先按形状过滤再挑。
    """
    if not candidates:
        return {"ok": False, "reason": "no candidates"}
    cands = list(candidates)
    if label_hint:
        filtered = [c for c in cands if _label_match(c, label_hint)]
        if not filtered:
            return {"ok": False,
                    "reason": f"没有标签匹配 '{label_hint}' 的目标"
                              f"（现有：{[(c.get('class_label'), c.get('shape')) for c in cands]}）",
                    "candidates": cands}
        cands = filtered
    want = resolve_shape_filter(shape_hint) if shape_hint else None
    if want:
        accept = {want}
        if want == "cylinder":
            accept |= {"tall_cylinder"}          # "圆柱" 应包含高圆柱
        filtered = [c for c in cands if c.get("shape") in accept]
        if not filtered and want == "tall_cylinder":
            filtered = [c for c in cands if c.get("shape") == "cylinder"]   # 退而求其次
        if not filtered:
            return {"ok": False,
                    "reason": f"没有形状为 {want} 的目标（现有：{[c.get('shape') for c in cands]}）",
                    "candidates": cands}
        cands = filtered
    if strategy == "largest":
        best = max(cands, key=lambda c: c["footprint_m2"])
    elif strategy == "highest":
        best = max(cands, key=lambda c: c["height_m"])
    elif strategy == "nearest":
        hx, hy = (0.0, 0.0) if hint_xy is None else hint_xy
        best = min(cands, key=lambda c: (c["center_world"][0] - hx) ** 2 +
                                        (c["center_world"][1] - hy) ** 2)
    elif strategy == "first":
        best = cands[0]
    else:
        raise ValueError(f"unknown strategy: {strategy}")
    return {"ok": True, "chosen": best, "strategy": strategy,
            "shape_filter": want, "label_filter": label_hint,
            "n_after_filter": len(cands)}


def check_graspable(target, opening_mm=83.0, side_margin_mm=6.0,
                    max_top_grasp_height_m=0.12, min_side_m=0.030, mode="auto"):
    """可抓性。

    mode="top"  ：顶抓判据（开口要盖住短边、不能太薄、不能太高）。
    mode="side" ：**侧抓判据**。侧抓只夹住物体的一段侧面，不需要"开口盖住短边"，
                  所以"短边太薄"这条**不适用**——旧代码拿顶抓判据卡侧抓，会让薄片
                  目标恒报 graspable=false。侧抓只保留一条硬约束：物体在开口方向
                  上的尺寸不能超过开口（见 INC-13）。
    mode="auto" ：按 shape 选（默认，兼容旧行为）。

    返回 {"ok":bool, "reasons":[...], "recommend": "top"|"side"|"reject"}
    """
    if mode == "auto":
        mode = "top"
    reasons = []
    ext_s = target.get("extent_short_m")
    ext_l = target.get("extent_long_m")
    h = target.get("height_m")
    if ext_s is not None and ext_s * 1000 > opening_mm - 2 * side_margin_mm:
        reasons.append(f"短边 {ext_s*1000:.0f} mm 超过可夹开口 {opening_mm-2*side_margin_mm:.0f} mm")
    if mode != "side":
        if ext_s is not None and ext_s < min_side_m:
            reasons.append(f"短边 {ext_s*1000:.0f} mm 太薄，夹爪可能夹不实")
        if h is not None and h > max_top_grasp_height_m:
            reasons.append(f"高度 {h*1000:.0f} mm 太高，顶抓会与腕部干涉")
    shape = target.get("shape")
    if shape == "tall_cylinder":
        reasons.append("高圆柱（瓶/杯）：顶抓会与腕部干涉，应改侧抓")
    elif shape == "cylinder" and (h or 0) > 0.09:
        reasons.append(f"圆柱高度 {h*1000:.0f} mm 偏高，顶抓可能干涉")
    ok = not reasons
    return {"ok": ok, "reasons": reasons, "mode": mode,
            "recommend": ("side" if mode == "side" else "top") if ok
                         else ("side" if shape in ("cylinder", "tall_cylinder") else "reject"),
            "shape": shape,
            "opening_mm": opening_mm, "extent_short_mm": None if ext_s is None else round(ext_s * 1000, 1),
            "extent_long_mm": None if ext_l is None else round(ext_l * 1000, 1),
            "height_mm": None if h is None else round(h * 1000, 1)}
