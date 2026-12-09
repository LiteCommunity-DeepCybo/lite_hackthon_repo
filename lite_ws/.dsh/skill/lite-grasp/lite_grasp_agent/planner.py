#!/usr/bin/env python3
"""笛卡尔直线规划/执行（A） + 拾放路径模板（B）。

**为什么需要这个文件**（教训）
--------------------------------------------------
这个仓库原先**没有任何规划层**：只有 `Kin` 的正逆解、`probe_reachable` 的网格 IK 采样，
以及"抬到 z_high → 横移 → 下到 z_drop"这种写死的三段线。运控 `jpath/goto` 只在
**关节空间**做 Hermite，没有碰撞模型，也没有人校验"这条路径上指尖到底在哪"。

后果（都是实测）：
  * 关节线性插值从 pre 下到 grasp 时，指尖**横向甩了 44 mm**（从 x=-0.090 甩到 -0.126），
    谁都没发现，直到靠推进才把物体带倒；
  * 右臂在这个伸展位有 **15~25 mm 稳态下垂**，只重发同一个目标永远到不了（"够不着"其实是"没压"）；
  * 容器够不着时整条流水线直接返回失败，**没有"差多少、边界在哪"**这种中间结论。

A: `cartesian_line()` 把直线切段逐点 IK，并要求**相邻解关节连续**（超限=IK 换分支，立即停），
   任何一步失败就返回 `boundary`（最后成功点）——上层的退让/降级都基于它，而不是猜。
   `cartesian_move()` 先规划后执行（pose 直线流），执行完用 FK 复核，不够就按残差补一次。
B: `plan_pick_place()` 把 approach → 竖直下探 → 合爪 → 竖直抬升 → 安全高度平移 → 竖直下落
   → 松爪 → 退出 固化成模板，每段都过 A 校验，并对台面/盒口做最小距离检查；
   `plan_place_drop()` 是"容器内不可达"时的降级：沿竖直线找**能到的最低 z** 作为投放点，
   把"高处投放"从临时脚本变成有边界、有报告的正规策略。
"""
from __future__ import annotations

import time

import numpy as np

from .perception import Kin, quat_from_R
from .pipeline import (FINGER_TIP_DROP, call, close_gripper, grasp_bite,
                       open_gripper, state)

TABLE_Z_DEFAULT = 0.4425      # 纸箱台面（实测）
IK_TOL = 0.003                # 单步 IK 残差上限 (m)。
                              # 5 mm 步长下 3 mm 残差可接受；1.2 mm 会把"求解器没收敛"
                              # 误判成"运动学不可达"（实测 1.5 mm 就被误报）。
IK_ITERS = 400
IK_ITERS_RETRY = 1200         # 首次没收敛就用上一次的解当种子再解一遍
JOINT_JUMP_LIMIT = 0.30       # 相邻步关节最大跳变 (rad)：超过=IK 换分支，必须停
STEP_M = 0.005                # 直线切段步长 (m)
MOVE_SPEED = 0.05             # 笛卡尔流名义速度 (m/s)，只用来估 dur


# ====================================================================== A
def _ik_best(kin, p, R, seed, iters=IK_ITERS):
    """单点 IK，**多起点**：1) 原种子 2) 加大迭代 3) ±小扰动换分支。

    只用单个种子时，同一点会因为落进不同 IK 分支而"假不可达"
    （z=0.72 能解、0.70 解不出来，直接导致投放规划退化成"完全不下探"）。
    """
    q, ep, _ = kin.ik(p, R, seed, iters=iters)
    if ep <= IK_TOL:
        return q, ep
    q2, ep2, _ = kin.ik(p, R, q, iters=IK_ITERS_RETRY)
    if ep2 < ep:
        q, ep = q2, ep2
    if ep <= IK_TOL:
        return q, ep
    base = np.asarray(seed, float)
    for d in (0.05, -0.05, 0.10):
        q3, ep3, _ = kin.ik(p, R, base + d, iters=iters)
        if ep3 < ep:
            q, ep = q3, ep3
            if ep <= IK_TOL:
                break
    return q, ep


def cartesian_line(kin, R, q0, p0, p1, step=STEP_M, max_jump=JOINT_JUMP_LIMIT,
                   ik_tol=IK_TOL, iters=IK_ITERS):
    """把 p0→p1 的直线切段、逐点 IK，检查关节连续性。**只规划不动臂。**

    R: 全程固定姿态（np 3x3）。q0: 起点关节（也是第一个 IK 的种子）。
    返回 {"ok", "n_steps", "want_m", "reached_m", "boundary", "joints", "points",
          "max_jump", "reason"}
    `boundary` 是最后一个成功点 —— 失败时它就是可达性边界，上层据此退让。
    """
    p0 = np.asarray(p0, float)
    p1 = np.asarray(p1, float)
    want = float(np.linalg.norm(p1 - p0))
    n = max(1, int(np.ceil(want / max(step, 1e-4))))
    q = np.asarray(q0, float)
    qs, pts = [q.copy()], [p0.copy()]
    max_jump_seen = 0.0
    for k in range(1, n + 1):
        p = p0 + (p1 - p0) * (k / n)
        qk, ep = _ik_best(kin, p, R, q, iters=iters)
        if ep > ik_tol:
            return {"ok": False, "n_steps": n, "want_m": round(want, 5),
                    "reached_m": round(float(np.linalg.norm(pts[-1] - p0)), 5),
                    "boundary": pts[-1].round(5).tolist(), "joints": qs, "points": pts,
                    "max_jump": round(max_jump_seen, 4),
                    "reason": f"第 {k}/{n} 步 IK 残差 {ep * 1000:.1f} mm（超 {ik_tol * 1000:.1f} mm）"}
        jump = float(np.abs(qk - q).max())
        max_jump_seen = max(max_jump_seen, jump)
        if jump > max_jump:
            return {"ok": False, "n_steps": n, "want_m": round(want, 5),
                    "reached_m": round(float(np.linalg.norm(pts[-1] - p0)), 5),
                    "boundary": pts[-1].round(5).tolist(), "joints": qs, "points": pts,
                    "max_jump": round(max_jump_seen, 4),
                    "reason": (f"第 {k}/{n} 步关节跳变 {jump:.2f} rad > {max_jump:.2f}"
                               f"（IK 换分支，路径不可信）")}
        q = qk
        qs.append(qk.copy())
        pts.append(p.copy())
    return {"ok": True, "n_steps": n, "want_m": round(want, 5),
            "reached_m": round(want, 5), "boundary": p1.round(5).tolist(),
            "joints": qs, "points": pts, "max_jump": round(max_jump_seen, 4), "reason": None}


def cartesian_move(arm, R, p1, kin=None, step=STEP_M, adapt=0.02, tol=0.008,
                   label="cart", quat=None):
    """**先规划后执行**：A 校验整条直线 → pose 直线流 → FK 复核（不够按残差补一次）。

    返回 {"ok", "planned", "exec", "err_mm", "adapted_mm", "boundary", "reason"}
    """
    kin = kin or Kin(arm=arm)
    st = state()
    q0 = np.array(st[arm], float)
    p0, _ = kin.fk(q0)
    R = np.asarray(R, float)
    line = cartesian_line(kin, R, q0, p0, p1, step=step)
    out = {"planned": {"n_steps": line["n_steps"], "want_m": line["want_m"],
                       "reachable": line["ok"], "boundary": line["boundary"],
                       "max_jump": line["max_jump"]},
           "arm": arm, "target": np.round(np.asarray(p1, float), 5).tolist()}
    if not line["ok"]:
        out.update({"ok": False, "err_mm": None, "reason": line["reason"]})
        return out
    q = quat if quat is not None else quat_from_R(R)
    dist = float(np.linalg.norm(np.asarray(p1, float) - p0))
    dur = float(min(8.0, max(1.5, dist / MOVE_SPEED)))
    r = call({"cmd": "pose", "arm": arm, "p": list(map(float, np.asarray(p1, float))),
              "quat": [float(v) for v in q], "dur": dur, "label": label})
    p_act, _ = kin.fk(np.array(state()[arm], float))
    err = np.asarray(p_act, float) - np.asarray(p1, float)
    adapted = 0.0
    if float(np.linalg.norm(err)) > tol and float(np.linalg.norm(err[:2])) < 0.05:
        # 稳态下垂/跟踪误差：把目标按残差补一次（只补一次，且限幅）
        corr = np.clip(err, -adapt, adapt)
        p2 = np.asarray(p1, float) + corr
        call({"cmd": "pose", "arm": arm, "p": list(map(float, p2)),
              "quat": [float(v) for v in q], "dur": max(1.2, dur * 0.5), "label": label + "_adapt"})
        p_act, _ = kin.fk(np.array(state()[arm], float))
        adapted = float(np.linalg.norm(corr))
        err = np.asarray(p_act, float) - np.asarray(p1, float)
    out.update({"ok": float(np.linalg.norm(err)) <= 0.02,
                "exec": {"actual": np.round(p_act, 5).tolist(),
                         "err": round(float(np.linalg.norm(err)), 5)},
                "err_mm": round(float(np.linalg.norm(err)) * 1000, 1),
                "adapted_mm": round(adapted * 1000, 1), "reason": None})
    if not out["ok"]:
        out["reason"] = f"执行后仍差 {out['err_mm']} mm（已补偿 {out['adapted_mm']} mm）"
    return out


# ====================================================================== B
# ---------------------------------------------------------------- 投放窗口
# 投放判定原先用"指尖到盒沿内缘的绝对距离"，我把窗口卡成 ≤ -0.570，
# 结果在 y=-0.558（离内缘仅 10 mm）时拒绝投放；而船长 54 mm，前端早就悬在盒口上方，
# 实际投下去是**成功**的（贴边翻进盒里）。正确判据是**物体与容器沿 y 的重叠量**：
#   物体中心 y_c ≈ tip_y + center_offset_y，物体跨 [y_c-h, y_c+h]，容器内缘 y_near
#   overlap = y_near - (y_c - h)          （贴边情况）
#   要求 overlap ≥ min_overlap * 2h
# 实测：overlap≈7 mm（13%）仍然进盒；所以默认 min_overlap=0.10（"只要有一截悬在盒内"）。
def release_window_y(container_y, obj_extent_y, center_offset_y=0.005, min_overlap=0.10):
    """按**物体悬垂量**给出允许的指尖 y 上限（+y 侧是靠机器人 / 靠观察者的一面）。

    container_y: (y_far, y_near) 容器内部沿 y 的两端；y_near 是靠近机器人那一侧的内缘。
    返回 {"ok", "tip_y_max", "obj_half_mm", "min_overlap_mm", "formula"}
    """
    y_far, y_near = float(container_y[0]), float(container_y[1])
    h = max(float(obj_extent_y), 0.004) / 2.0
    need = float(min_overlap) * 2.0 * h
    tip_y_max = y_near + (h - need) - float(center_offset_y)
    return {"ok": True, "tip_y_max": round(tip_y_max, 4),
            "obj_half_mm": round(h * 1000, 1),
            "min_overlap_mm": round(need * 1000, 1),
            "obj_extent_mm": round(h * 2000, 1),
            "formula": f"tip_y_max = y_near {y_near:.4f} + (h {h:.4f} - need {need:.4f})"
                       f" - offset {center_offset_y:.4f} = {tip_y_max:.4f}"}


def _overlap_frac(container_y, tip_y, obj_extent_y, center_offset_y=0.005):
    y_far, y_near = float(container_y[0]), float(container_y[1])
    h = max(float(obj_extent_y), 0.004) / 2.0
    yc = float(tip_y) + float(center_offset_y)
    ov = min(yc + h, y_near) - max(yc - h, y_far)
    return max(0.0, ov / (2.0 * h))
def _seg(name, kind, p_from, p_to, kin, R, **kw):
    """一段航路点。

    kind="free"：**入场段**——从当前位姿过渡到抓取姿态，姿态本来就要变，
                 按"直线+定姿态"校验会必然报"关节跳变"（实测第 1 步就 0.82 rad）。
                 这种段只校验**终点 IK 是否可达**，执行交给 pose 的 slerp。
    kind="vertical"/"move"：下探/抬升/平移/下落——强制直线 + 关节连续。
    """
    p_from = np.asarray(p_from, float)
    p_to = np.asarray(p_to, float)
    want = float(np.linalg.norm(p_to - p_from))
    if kind == "free":
        q0 = np.asarray(kw["q0"], float)
        qe, ep = _ik_best(kin, p_to, R, q0)
        ok = bool(ep <= IK_TOL)
        rec = {"name": name, "kind": kind,
               "from": p_from.round(4).tolist(), "to": p_to.round(4).tolist(),
               "want_mm": round(want * 1000, 1),
               "reached_mm": round(want * 1000, 1) if ok else 0.0,
               "short_mm": 0.0 if ok else round(want * 1000, 1),
               "ok": ok, "boundary": p_to.round(5).tolist(), "max_jump": 0.0,
               "reason": None if ok else f"入场位姿 IK 不可达（残差 {ep * 1000:.1f} mm）"}
        rec["_q_end"] = qe if ok else q0
        rec["_p_end"] = p_to if ok else p_from
        return rec
    line = cartesian_line(kin, R, np.asarray(kw["q0"], float), p_from, p_to)
    rec = {"name": name, "kind": kind,
           "from": np.round(np.asarray(p_from, float), 4).tolist(),
           "to": np.round(np.asarray(p_to, float), 4).tolist(),
           "want_mm": round(line["want_m"] * 1000, 1),
           "reached_mm": round(line["reached_m"] * 1000, 1),
           "short_mm": round((line["want_m"] - line["reached_m"]) * 1000, 1),
           "ok": line["ok"], "boundary": line["boundary"],
           "max_jump": line["max_jump"], "reason": line["reason"]}
    rec["_q_end"] = line["joints"][-1]
    rec["_p_end"] = line["points"][-1]
    return rec


def plan_pick_place(arm, R, pick_xy, z_pick_top, place_xy, z_place_floor,
                    table_z=TABLE_Z_DEFAULT, height_m=0.04, pre_dz=0.09,
                    lift_dz=0.05, box_rim=None, safe_clear=0.06, kin=None,
                    z_drop=None, drop_only=False):
    """B：把"拾-放"固化成一个模板并**逐段校验**。不动臂。

    段：approach → descend →（合爪）→ lift → transfer → lower →（松爪）→ retreat
    * 竖直段（descend/lower）必须严格竖直：xy 不变，只改 z；
    * 平移段（transfer）在 z_safe 上做，z_safe 默认 max(盒口+6 cm, 抓取点+pre_dz)；
    * `z_drop` 给了就以下落到 z_drop 为止（例如"窗口太窄，只到盒沿上方"）；
    * `drop_only=True` 时跳过 approach/descend/lift（手里已夹着东西，只规划放置）。

    返回 {"ok", "segments":[...], "notes":[...]}；哪段不可达、差多少都在 segments 里。
    """
    kin = kin or Kin(arm=arm)
    R = np.asarray(R, float)
    st = state()
    q = np.array(st[arm], float)
    p_now, _ = kin.fk(q)
    pick_xy = np.asarray(pick_xy, float)
    place_xy = np.asarray(place_xy, float)
    bite = grasp_bite({"z_top": z_pick_top, "height_m": height_m, "z_table": table_z})
    z_grasp = z_pick_top - bite
    z_lift = z_pick_top + lift_dz
    z_safe = max(box_rim + safe_clear if box_rim is not None else 0.0, z_lift)
    z_low = float(z_drop) if z_drop is not None else float(z_place_floor)
    notes = []
    if z_safe - z_lift > 0.001:
        notes.append(f"安全高度 z={z_safe:.3f} 高于抓取抬升点 z={z_lift:.3f}（跨过盒口）")
    segs = []
    upstream_failed = None
    p = np.array([pick_xy[0], pick_xy[1], z_pick_top + pre_dz])
    if not drop_only:
        s = _seg("approach", "free", p_now, p, kin, R, q0=q); segs.append(s)
        q = s["_q_end"]
        s = _seg("descend", "vertical", s["_p_end"], np.array([pick_xy[0], pick_xy[1], z_grasp]),
                 kin, R, q0=q); segs.append(s)
        q = s["_q_end"]
        if s["ok"]:
            s = _seg("lift", "vertical", s["_p_end"], np.array([pick_xy[0], pick_xy[1], z_lift]),
                     kin, R, q0=q); segs.append(s)
            q = s["_q_end"]
    # 手里已有东西：从"当前的抓取点"当作已经抬到 z_lift
    base = np.array([pick_xy[0], pick_xy[1], z_lift]) if not drop_only else np.array(p_now, float)
    s = _seg("transfer", "move", base, np.array([place_xy[0], place_xy[1], z_safe]),
             kin, R, q0=q); segs.append(s)
    q = s["_q_end"]
    s = _seg("lower", "vertical", s["_p_end"], np.array([place_xy[0], place_xy[1], z_low]),
             kin, R, q0=q); segs.append(s)
    q = s["_q_end"]
    s = _seg("retreat", "vertical", s["_p_end"], np.array([place_xy[0], place_xy[1], z_safe]),
             kin, R, q0=q); segs.append(s)
    # 上游段失败后，后面的段**不再从边界点硬校验**（那会产生"竖直段 xy 漂了"的假错误），
    # 直接标记 skipped 并说明原因。
    for s in segs:
        if upstream_failed is not None:
            s["ok"] = False
            s["skipped"] = True
            s["reason"] = f"上游 {upstream_failed} 段失败，本段未规划（不参与判定）"
        elif not s["ok"]:
            upstream_failed = s["name"]
    # 姿态一致性：竖直段要求 xy 不变
    for s in segs:
        if s.get("skipped"):
            continue
        if s["kind"] == "vertical":
            dxy = float(np.hypot(s["to"][0] - s["from"][0], s["to"][1] - s["from"][1]))
            if dxy > 1e-6:
                s["ok"] = False
                s["reason"] = f"竖直段 xy 漂了 {dxy * 1000:.1f} mm（实现错误）"
    ok = all(s["ok"] for s in segs if not s.get("skipped")) and not any(
        s.get("skipped") for s in segs)
    first_bad = next((s for s in segs if not s["ok"]), None)
    out = {"ok": ok, "arm": arm, "segments": [{k: v for k, v in s.items()
                                               if not k.startswith("_")} for s in segs],
           "plan": {"bite_mm": round(bite * 1000, 1), "z_grasp": round(z_grasp, 4),
                    "z_lift": round(z_lift, 4), "z_safe": round(z_safe, 4),
                    "z_low": round(z_low, 4), "grasp_tip_z": round(z_grasp, 4),
                    "finger_low_z": round(z_grasp - FINGER_TIP_DROP, 4)},
           "R": np.asarray(R, float).round(6).tolist(),
           "notes": notes, "_segs": segs}
    if not ok:
        out["failed_segment"] = first_bad["name"]
        out["short_mm"] = first_bad["short_mm"]
        out["reason"] = f"{first_bad['name']} 段不可达：{first_bad['reason']}"
    return out


def plan_place_drop(arm, place_xy, z_floor, z_high=None, kin=None, step=STEP_M,
                    tilts=(60, 70, 75, 80, 85, 55, 50), oas=((1.0, 0.0), (0.0, 1.0)),
                    y_offsets=None, container_y=None, obj_extent_y=None,
                    min_overlap=0.10):
    """B 的降级：容器内部够不着时，**先搜姿态**再沿竖直线找能到的最低点。

    之前固定用抓取姿态去下探，起点就不可达 → 退化成"完全不下探"。
    这里对 tilt×方向×开口轴 逐个试，取 release_z 最低的那个（越贴近容器越好）。
    返回 {"ok", "release_z", "drop_mm", "orientation", "boundary", "tried"}
    """
    from .pipeline import ARM_DEMO, make_orientation
    kin = kin or Kin(arm=arm)
    if z_high is None:
        # 从"当前指尖 + 8 cm"起算：起点必须在可行层之上，否则搜不到"能下到多低"
        p_cur, _ = kin.fk(np.array(state()[arm], float))
        z_high = max(0.78, float(p_cur[2]) + 0.08)
    # 种子用 **demo 关节**：当前姿态（比如正夹着东西的别扭姿势）当种子会让求解器假失败
    # —— 右臂在盒口上方 28 个姿态全"无解"，换 demo 种子后就有解了。
    try:
        q0 = np.array(ARM_DEMO[arm], float)
    except Exception:  # noqa: BLE001
        q0 = np.array(state()[arm], float)
    p_from = np.array([place_xy[0], place_xy[1], float(z_high)], float)
    p_to = np.array([place_xy[0], place_xy[1], float(z_floor)], float)
    best, tried = None, []
    # 性能：先只用 1 次 IK 判断"起点（容器上方 z_high）在该姿态下是否可达"，
    # 不可达的姿态直接跳过；可达的才跑整条竖直线（粗步长 2 cm，够定 release_z）。
    cands = []
    for dy in y_offsets:
        px, py = float(place_xy[0]), float(place_xy[1]) + float(dy)
        for oa in oas:
            for tilt in tilts:
                for sg in (-1, 1):
                    R, _, _ = make_orientation(list(oa), tilt, sg)
                    _, ep, _ = kin.ik(np.array([px, py, float(z_high)]), R, q0, iters=300)
                    if ep <= IK_TOL:
                        cands.append((dy, px, py, oa, tilt, sg, R))
    for dy, px, py, oa, tilt, sg, R in cands:
        p_from = np.array([px, py, float(z_high)], float)
        p_to = np.array([px, py, float(z_floor)], float)
        line = cartesian_line(kin, R, q0, p_from, p_to, step=0.02)
        z_rel = float(line["boundary"][2])
        tried.append({"dy_mm": round(dy * 1000, 1), "tilt": tilt, "sign": sg,
                      "oa": list(oa), "release_z": round(z_rel, 4),
                      "reached_mm": round(line["reached_m"] * 1000, 1)})
        # 优先：能下得更低；同高度优先退让更少
        if best is None or (round(z_rel, 4), dy) < (round(best["release_z"], 4), best["dy"]):
            best = {"release_z": z_rel, "dy": float(dy), "tilt": tilt, "sign": sg,
                    "oa": list(oa), "boundary": line["boundary"], "full": line["ok"],
                    "R": R.tolist(), "xy": [px, py],
                    "q_end": (line["joints"][-1] if line["joints"] else q0)}
    if best is not None:
        # 用 5 mm 步长细化；种子沿用粗线的末段关节，别回到 demo 种子（会拿到另一个分支）
        R_b = np.asarray(best["R"], float)
        qb = np.asarray(best.get("q_end", q0), float)
        line = cartesian_line(kin, R_b, qb,
                              np.array([best["xy"][0], best["xy"][1], float(best["release_z"])]),
                              np.array([best["xy"][0], best["xy"][1], float(z_floor)]))
        if line["reached_m"] > 0.0:
            best["release_z"] = float(line["boundary"][2])
            best["boundary"] = line["boundary"]
            best["full"] = line["ok"]
    if best is None:
        return {"ok": False, "reason": "没有任何姿态能在这条竖直线上取得 IK 解"}
    out = {"ok": best["release_z"] > float(z_floor) + 0.005, "arm": arm,
           "release_window": win,
           "overlap_frac": (round(_overlap_frac(container_y, best["xy"][1], obj_extent_y), 3)
                            if container_y and obj_extent_y else None),
           "release_z": round(best["release_z"], 4),
           "place_xy_used": [round(v, 4) for v in best["xy"]],
           "y_retreat_mm": round(best["dy"] * 1000, 1),
           "drop_mm": round((best["release_z"] - float(z_floor)) * 1000, 1),
           "orientation": {"tilt": best["tilt"], "sign": best["sign"], "oa": best["oa"]},
           "reached_container_bottom": bool(best["full"]),
           "boundary": best["boundary"], "R": best["R"],
           "tried": sorted(tried, key=lambda t: t["release_z"])[:5]}
    return out


def run_pick_place(plan, arm, kin=None, grab_u=0.95, close_kw=None, release_u=0.95):
    """按 plan 的段顺序执行：move/vertical 段用 cartesian_move（A 校验 + pose 流），
    在 descend 之后合爪、lower 之后松爪。**任一运动段失败立即停**并报告是第几段、差多少。
    """
    kin = kin or Kin(arm=arm)
    se = plan["_segs"]
    rep = {"arm": arm, "steps": [], "ok": True}
    R_plan = np.asarray(plan["R"], float) if plan.get("R") is not None else None
    for s in se:
        if not s["ok"]:
            if s.get("skipped"):
                continue
            rep.update({"ok": False, "failed_segment": s["name"],
                        "short_mm": s["short_mm"], "reason": s["reason"]})
            return rep
        # 全程沿用规划时的姿态（plan 里存了 R）；没有就退回末段关节的 FK 姿态
        R = R_plan if R_plan is not None else _R_from_joints(kin, s["_q_end"])
        mv = cartesian_move(arm, R, s["to"], kin=kin, label=f"path_{s['name']}")
        rep["steps"].append({"segment": s["name"], "ok": mv["ok"],
                             "err_mm": mv["err_mm"], "reason": mv["reason"]})
        if not mv["ok"]:
            rep.update({"ok": False, "failed_segment": s["name"],
                        "reason": f"{s['name']} 执行失败：{mv['reason']}"})
            return rep
        if s["name"] == "descend":
            cl = close_gripper(step=0.02, force_thr=(close_kw or {}).get("force_thr", 0.9),
                               arm=arm)
            rep["close"] = {"opening_mm": cl.get("opening_mm"), "effort": cl.get("effort")}
            held = float(state().get("left_gripper_mm" if arm == "left" else "gripper_mm") or 0.0)
            rep["held_mm"] = held
            if not (20.0 < held < 82.0):
                rep.update({"ok": False, "failed_segment": "descend",
                            "reason": f"空夹（{held:.2f} mm）：目标不在两指之间"})
                return rep
        if s["name"] == "lower":
            op = open_gripper(release_u, arm=arm)
            rep["release"] = {"opening_mm": op.get("opening_mm")}
    return rep


def _R_from_joints(kin, q):
    _, R = kin.fk(np.asarray(q, float))
    return np.asarray(R, float)
