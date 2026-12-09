#!/usr/bin/env python3
"""抓取流水线：规划 -> 接近 -> 腕相机居中 -> 受保护下探 -> 闭爪 -> 抬升验证。

会话里验证出来的关键参数（不要随意改）
--------------------------------------
* 接近倾角 **tilt 50°**（60° 时 pre 的横向偏置 30~37 mm 且横移已到工作空间边，
  60° 会导致"一根手指怼着泡沫"把它推走）；
* pre 高度 `z_top + 0.10`，开口轴对齐泡沫短轴；
* 下探步长 20~25 mm，**位姿残差 > 15 mm 即到可达极限**（右臂全伸展时 tip z 约 0.49~0.52，
  取决于泡沫的 y：y 每远 8 mm，可下探深度少约 2.5 cm）；
* 闭爪用 0.03 归一化步长、effort 上限 0.35；**判据看开度**：空夹合到 ~0.1 mm，
  夹住（56 mm 泡沫）约 43 mm；
* 横向门限：|lateral| ≤ 18 mm 才闭爪（83 mm 开口 vs 56 mm 泡沫，单边余量 13.5 mm）；
* 腕相机在最低处会把箱面暗区误当成目标 → 双帧一致（差 ≤ 8 mm）且步间跳变 ≤ 25 mm 才采信。
"""
from __future__ import annotations

import json
import math
import os
import socket
import time
from pathlib import Path

import numpy as np

from .perception import (Kin, quat_from_R, rot_from_approach, grab_wrist,
                         wrist_offset, lateral_from_edges, detect_blob_wrist,
                         gripper_center_px)

PORT = 5599
# demo（观察位）：
#   左臂 = 用户现场手摆的观察位（腕相机能把整张桌面收进画面，实测能看全箱子/瓶子/泡沫）；
#   右臂 **暂时回退旧 demo** —— 按"j1 同号、j2~j7 反号"镜像出来 tip z 到 0.735
#   （比左臂高 16 cm），实测腕相机朝天、看不到桌面，镜像在这套 joints 上不成立。
#   ⚠️ 右臂需要一个**人工摆的**观察位，还没提供。
# 右臂：肩肘沿用旧 demo，**只调腕三个关节**（用户提示的"单独调手腕"）。
# 原值腕 [-0.4634,-0.1796,0.0219] 相机朝天；改成 [-0.421,0.602,0.065] 后
# 光轴 z 分量 -0.86（俯视）、相机 z=0.606，见下方注释里的实测。
#   27 号（right_wrist_pitch）按用户要求回**旧 demo 值** +0.0219；
#   25/26（腕 yaw/roll）用搜索值，让相机俯视（光轴 z=-0.86）。
QDEMO = [0.6080, 0.5397, 0.1657, 2.0106, -0.8944, 0.0419, 0.0052]  # mirror LEFT_QDEMO (J6 negated)
# Depth-Anything-V2（X5 BPU）：闭爪前的"指间有没有东西"检查
DA_MODEL = "/userdata/Depth-Anything-V2/rdk_x5/artifacts/depth_anything_v2_vits_bayese_252x448_rgb.bin"
DA_EXEC = "/userdata/.horizon/hrt_model_exec"

TILT_DEG = 50.0
# 实测臂能稳定到达的最高 tip z（SAFE_TRAVEL_Z=0.68 是理论上限；0.66 留余量）
PRE_Z_MAX = 0.66
PRE_DZ = 0.10
# 关节空间移动（goto demo）前的安全高度：低于它必须先竖直抬起，
# 否则 j1/j4/j5 大幅旋转时末端会画弧扫过桌面（实测撞歪纸箱）
SAFE_TRAVEL_Z = 0.68
LAT_TOL_MM = 4.0          # 统一：居中/闭爪横向容差 4 mm
CENTER_TOL_MM = 4.0
POSE_ERR_TOL = 0.015


# ------------------------------------------------------------------ 客户端
# 本次进程里实际**动过**的臂：收工时只 park 这些，不要把没动的另一条也抬一遍
class _VisionSkip(Exception):
    """内部控制流：vision="tri" 分支做完就跳出居中块，不再走 uv 闭环。"""


_USED_ARMS = set()
# 记录必须**跨进程**。脚本化流程里"动臂"和"收工"是两个 python 进程，
# 只靠内存集合的话收工会以为没动过 → 退化成两条臂都 park（用户现场看到右臂被空抬）。
from . import paths as _paths

_USED_ARMS_FILE = os.path.join(str(_paths.out_dir()), ".used_arms")


def _load_used():
    try:
        with open(_USED_ARMS_FILE) as f:
            return {x.strip() for x in f.read().split(",") if x.strip() in ("left", "right")}
    except Exception:  # noqa: BLE001
        return set()


def used_arms():
    return sorted(_USED_ARMS | _load_used())


def _note_arm(arm):
    # ⚠️ 原来写成
    #     with open(_USED_ARMS_FILE, "w") as f:
    #         f.write(",".join(sorted(_USED_ARMS | _load_used())))
    # `open(...,"w")` 会**先把文件截断**，随后 `_load_used()` 读到空文件 → 每次都只剩
    # 本进程动过的臂。现场后果：一轮里左臂抓放、右臂抓放，最后一条右臂指令把文件
    # 覆写成 "right" → `down` 只 park 右臂，左臂停在 demo 高位直接 ZERO_TORQUE，
    # **脱力掉落**（用户看到"左臂像脱力了一样掉下去"）。
    # 必须先读后写。
    _USED_ARMS.add(arm)
    try:
        merged = sorted(_USED_ARMS | _load_used())
        os.makedirs(os.path.dirname(_USED_ARMS_FILE), exist_ok=True)
        with open(_USED_ARMS_FILE, "w") as f:
            f.write(",".join(merged))
    except Exception:  # noqa: BLE001
        pass


def reset_used_arms():
    """清空"动过的臂"记录。

    用户发现：`_USED_ARMS` 只加不减，而 MCP 进程是长活的 ——
    第 1 轮抓可乐用过左臂，之后**每次** stack_down 都会把左臂 demo→hang 抬放一遍，
    哪怕那一轮只拍了一张照片。所以拉起栈时清一次（每次上电算一个新会话）。
    """
    _USED_ARMS.clear()
    try:
        os.remove(_USED_ARMS_FILE)
    except Exception:  # noqa: BLE001
        pass


def call(req, timeout=180.0, port=PORT):
    # 记录"动过哪条臂"：任何带 arm 字段且是运动指令的请求。
    # ⚠️ 必须在端口分派**之前**：拆分时把它留在了 legacy 分支里，
    # 结果 MCP 端口下 used_arms() 永远为空 → stack_down 认为"本进程没动过臂"
    # → 跳过 park 原地卸力（在高位抓完时就是带着力矩砸下来）。
    _arm = req.get("arm")
    if _arm in ("left", "right") and req.get("cmd") in (
            "goto", "pose", "jpath", "rel", "open", "close", "hang"):
        _note_arm(_arm)
    # ── 架构拆分：skill 层只认这一个收口，下发实现由端口决定 ──
    # 默认 legacy（原 TCP 5599，行为零变化）；LITE_MOTION_PORT=mcp 时走
    # lite_mcp_server（MCP streamable-http，30 Hz 单写者）。见 motion_port.py。
    try:
        from . import motion_port as _mp
        _p = _mp.get_port()
    except Exception:  # noqa: BLE001  端口层故障不能拖垮旧路径
        _p = None
    if _p is not None:
        return _p.call(req, timeout=timeout)
    with socket.create_connection(("127.0.0.1", port), timeout=5.0) as s:
        s.settimeout(timeout)
        s.sendall((json.dumps(req) + "\n").encode())
        buf = b""
        while not buf.endswith(b"\n"):
            chunk = s.recv(1 << 16)
            if not chunk:
                break
            buf += chunk
    return json.loads(buf.decode())


def state():
    return call({"cmd": "state"})


def start():
    return call({"cmd": "start"})


def ensure_running():
    """运控可能停在 DWELL（目标超时 → 低频保持），此时大范围 goto 会被**静默拒绝**：
    实测 `home()` 返回 ok=True 但 converged=False、error=1.61，臂一步没动。
    这个坑让我拿到一张"假的 demo 位腕图"，据此误判"demo 相机朝天"。
    """
    try:
        return {"ok": True, "start": start()}
    except Exception as exc:  # noqa: BLE001
        return {"ok": False, "error": f"{type(exc).__name__}: {exc}"}


def home(hang=True, arms=("left", "right")):
    """两条臂都回 demo（用户定的收尾约定：每次结束都回 demo）。"""
    out = {}
    for arm in arms:
        out[arm] = call({"cmd": "goto", "arm": arm, "q": ARM_DEMO[arm],
                         "tol": 0.03, "timeout": 70})
    if hang:
        out["hang"] = call({"cmd": "hang"})
    return {"goto_demo": out, "arms": list(arms)}


DEFAULT_CLEAR_DY = 0.10          # 收手时同高后撤的最小距离（+y，朝机器人方向）


def _clear_back(kin, arm, dy=DEFAULT_CLEAR_DY, label="clear_back"):
    """**同高水平后撤**（收手三步之二）：z 不变，只沿 +y 退开，绝不夹带下降。

    （用户要求，SKILL §0.4）：任何收手（失败退、投放后收、retreat）都必须
    “先竖直抬高 → 水平移开 → 才 goto/home”。`goto demo` 是关节空间插值，从目标正上方
    出发会一边横移一边下降，指尖会扫到台面上已放置的目标（INC-21）。
    返回 (ok, info)；info 里是**实测 FK** 的指尖位置，不是指令值。
    """
    import numpy as np
    q0 = np.asarray(state()[arm], float)
    p0, R0 = kin.fk(q0)
    # 候选方向：① 沿 +y 后撤（离桌最远）② 朝 demo xy 方向横移（把臂收成折叠姿态）。
    # 高位 +y 100 mm 在 z=0.66 时无 IK 解（臂已接近伸展极限），
    # 所以必须给第二个方向，否则 retreat 会卡在“抬高后走不开”。
    cands = []
    for d in (float(dy), float(dy) * 0.6, float(dy) * 0.3):
        cands.append((f"clear_y{d * 1000:.0f}", [float(p0[0]), float(p0[1]) + d,
                                                 float(p0[2])]))
    try:
        pd = kin.fk(np.asarray(ARM_DEMO[arm], float))[0]
        for s in (1.0, 0.6, 0.3):
            cands.append((f"clear_demo{s:.1f}",
                          [float(p0[0] + (pd[0] - p0[0]) * s),
                           float(p0[1] + (pd[1] - p0[1]) * s), float(p0[2])]))
    except Exception:  # noqa: BLE001
        pass
    seen, best = [], None
    for name, tgt in cands:
        q1, e, _ = kin.ik(np.asarray(tgt, float), R0, q0, iters=250)
        dist = float(np.hypot(float(tgt[0]) - float(p0[0]), float(tgt[1]) - float(p0[1])))
        seen.append({"move": name, "ik_err": round(float(e), 4),
                     "dist_mm": round(dist * 1000.0, 1)})
        if e > 0.02:
            continue
        # **在所有可行解里挑水平位移最大的那个**（不是第一个可行解）：
        # 高位时 +y 100 mm 常常无解，不能因此退化成 6 mm 的象征性横移。
        if best is None or dist > best[2]:
            best = (name, q1, dist)
    if best is None:
        return False, {"skipped": "同高水平移开无 IK 解（+y 与 demo 方向都试过）",
                       "tries": seen}
    name, q1, dist = best
    call({"cmd": "jpath", "arm": arm, "q": q1.tolist(), "dur": 4.0, "label": label})
    time.sleep(0.3)
    p1, _ = kin.fk(np.asarray(state()[arm], float))
    return True, {"move": name, "tip": np.round(p1, 4).tolist(),
                  "dx_mm": round((float(p1[0]) - float(p0[0])) * 1000.0, 1),
                  "dy_mm": round((float(p1[1]) - float(p0[1])) * 1000.0, 1),
                  "dz_mm": round((float(p1[2]) - float(p0[2])) * 1000.0, 1),
                  "cleared_mm": round(dist * 1000.0, 1), "tries": seen}


def retreat_safe(arm="auto", z_safe=None):
    """失败后**唯一允许**的收手动作（SKILL §0.4）：竖直退到 SAFE_TRAVEL_Z，
    校验实测 tip z 之后才回 demo。

    为什么不是直接 home()/demo：`goto` 是关节空间插值，从"低位、贴着目标"的位姿
    直接插值回 demo 会沿桌面/目标扫过去（INC-07）。
    这里先在同一 xy 上竖直抬到安全高度，实测确认抬到了，再走开。
    """
    import numpy as np
    arm = "left" if arm == "left" else "right"
    zs0 = float(z_safe if z_safe is not None else SAFE_TRAVEL_Z)
    kin = Kin(arm=arm)
    q = np.asarray(state()[arm], float)
    p, R = kin.fk(q)
    rep = {"arm": arm, "z_safe": round(zs0, 3), "before": np.round(p, 4).tolist()}
    q2, z_used = None, float(p[2])
    # 固定 0.68 m 不一定在**当前 xy** 的可达范围内（x=0.14,y=-0.25 处差 37 mm，
    # 导致 retreat 失败、流程被卡死）。从 0.68 往下每 2 cm 试一次，退到能到的最高点为止；
    # 都不可达就保持当前高度（当前已在 demo/安全位），不再把 retreat 判失败。
    if float(p[2]) < zs0 - 1e-3:
        tries = []
        z_lo = max(float(p[2]) + 0.03, 0.55)
        z_try = zs0
        while z_try >= z_lo - 1e-6:
            q_try, e, _ = kin.ik([float(p[0]), float(p[1]), z_try], R, q, iters=400)
            tries.append({"z": round(float(z_try), 3), "ik_err": round(float(e), 4)})
            if e <= 0.02:
                q2, z_used = q_try, float(z_try)
                break
            z_try -= 0.02
        rep["ik_tries"] = tries
        if q2 is not None:
            rep["z_safe"] = round(z_used, 3)
            call({"cmd": "jpath", "arm": arm, "q": q2.tolist(), "dur": 4.0,
                  "label": "retreat_up"})
            time.sleep(0.5)
        elif float(p[2]) >= max(0.55, zs0 - 0.06):
            # 上一次 retreat 已经抬到 0.66，再抬 3 cm 无解（分档从 0.68 起，
            # 低于"当前 z+3cm"直接不进循环）→ 视为**已抬高**，直接进入水平移开。
            # 只在"当前已在安全高度附近"时才这么放行，低位无解仍然停手。
            rep["lift_note"] = "已在安全高度附近（不再上抬）"
        else:
            rep.update({"ok": False, "z_safe": round(float(p[2]), 3),
                        "reason": (f"同 xy 竖直退无解（{zs0:.2f} 及 2cm 降级都不可达）；"
                                   "停手，禁止 goto/home/水平移动")})
            return rep
    p2, _ = kin.fk(np.asarray(state()[arm], float))
    rep["after"] = np.round(p2, 4).tolist()
    rep["ok"] = bool(float(p2[2]) >= z_used - 0.01) if q2 is not None else True
    if not rep["ok"]:
        rep.update({"reason": "未退到可达安全高度，禁止水平移动"})
        return rep
    # （用户要求，SKILL §0.4）：收手三步 = 先竖直抬高 → 同高水平移开 → 才回 demo。
    # 只抬高不够：goto demo 是关节空间插值，从目标正上方会**一边横移一边下降**，
    # 指尖会扫到台面上已放置的目标（INC-21）。
    ok_clear, clear = _clear_back(kin, arm, dy=DEFAULT_CLEAR_DY, label="retreat_clear")
    rep["clear"] = clear
    if not ok_clear:
        rep.update({"ok": False,
                    "reason": ("已竖直抬高，但同高水平后撤无 IK 解：停在安全高度，"
                               "禁止 goto/home（等人工处理）")})
        return rep
    rep["demo"] = home(hang=False, arms=(arm,)).get("goto_demo", {}).get(arm)
    return rep


def recover():
    """清故障 + 重新授权 + 回到 TRACKING（不动机器人）。

    运控进了 FAULT（例如 `/joint_states` 瞬时失鲜）时先调这个，再继续动作。
    """
    r = call({"cmd": "enable"})          # clear_fault -> enable -> 授权 -> TRACKING
    return {"ok": r.get("state") == "RUNNING", **r}


# ------------------------------------------------------------------ 规划
GRIPPER_GAP_M = 0.083        # 两指完全张开时的间距（决定"两指高度差"的量级）


def make_orientation(oa, tilt_deg=TILT_DEG, sign=-1, roll_deg=0.0):
    """构造工具姿态：**开口轴严格水平**，接近方向在与开口轴垂直的竖直面内倾斜。

    为什么必须这样
    --------------
    旧做法是"先给一个固定的接近方向 a=(0,-sinθ,-cosθ)，再把开口轴正交化到 a 上"。
    一旦开口轴和 a 不垂直（目标 yaw 一偏就会），正交化后的 x 会带上 z 分量
    —— 两个手指就不等高了：实测 yaw 偏 19° 时两指高度差可达 13 mm，
    于是"一侧指压到目标、另一侧从目标上方擦过去"，夹不中。

    正确构造：先取水平的开口轴 x，再取**水平且垂直于 x** 的方向 d，
    让接近方向 a 只在 d 与 -z 所在的竖直面里倾斜。这样 x⊥a、x⊥z，
    两侧指尖永远等高（pad_height_diff_mm == 0）。

    参数
    ----
    sign : ±1 选 d 的方向（决定手臂从目标的哪一侧向下去够）；默认 -1 表示"向 -y 前下方"
    roll_deg : 需要贴合斜面时，绕接近轴再滚一点（默认 0 = 水平抓）
    """
    th = math.radians(tilt_deg)
    x = np.array([oa[0], oa[1], 0.0], float)
    n = float(np.linalg.norm(x))
    x = np.array([1.0, 0.0, 0.0]) if n < 1e-9 else x / n
    d = np.array([-x[1], x[0], 0.0]) * (1.0 if sign > 0 else -1.0)
    a = math.cos(th) * np.array([0.0, 0.0, -1.0]) + math.sin(th) * d
    a /= np.linalg.norm(a)
    y = np.cross(a, x)
    R = np.column_stack([x, y, a])
    if abs(roll_deg) > 1e-9:
        rr = math.radians(roll_deg)
        c, sn = math.cos(rr), math.sin(rr)
        R = R @ np.array([[c, -sn, 0.0], [sn, c, 0.0], [0.0, 0.0, 1.0]])
    pad_dz_mm = abs(float(R[2, 0])) * GRIPPER_GAP_M * 1000.0
    info = {"tilt_deg": tilt_deg, "sign": sign, "roll_deg": roll_deg,
            "pad_height_diff_mm": round(pad_dz_mm, 3),
            "approach": [round(float(v), 4) for v in R[:, 2]],
            "opening_axis": [round(float(v), 4) for v in R[:, 0]]}
    return R, quat_from_R(R), info


def _sat_joints(kin, q, pad=0.02, tol=1e-5):
    """找出"贴边"关节 = 求解器本来想越过限位、被硬裁回来的关节。

    `Kin.ik()` 每步都把关节裁到 `[qmin+pad, qmax-pad]`，所以任何 ik() 输出
    的 `margin` 恒 >= pad —— `min_margin >= 0.02` 这条判据**永远通过**，等于没有。
    真正该看的是"是不是被裁出来的"：贴边即饱和。
    """
    q = np.asarray(q, float)
    out = []
    for n, v, lo, hi in zip(kin.joints, q, kin.qmin, kin.qmax):
        if abs(v - (lo + pad)) < tol or abs(v - (hi - pad)) < tol:
            out.append(n)
    return out


def plan(target, tilt_deg=None, pre_dz=PRE_DZ, y_bias=0.0, pre_x_bias=0.0,
         opening_mm=83.0, tilts=(0, 20, 30, 40), signs=(-1, 1),
         roll_deg=0.0,
         arm=None):
    """给 pre 位姿 + 多组候选姿态（tilt × 方向）做可达性预查，挑一个能到的。

    `tilt_deg` 给了就只试那一个；否则在 `tilts` 里搜，`signs` 决定从目标的哪侧向下够。

    **`tilts` 默认 (0,20,30,40) —— 这是"真顶抓"的范围**（夹爪接近竖直，pre 在正上方
    才说得通）。原来默认 (40,50,60,70) 是**侧抓角度**，配上"pre 在正上方"会出现
    "臂抬得很高、夹爪几乎水平、目标跑到胳膊下面、腕相机看不到"的别扭姿态
    （确认）。需要大倾角就显式传，或者走侧抓路线（它自带侧向 pre 布局）。
    所有候选的**开口轴都保持水平**（两指尖等高），这是夹中与否的关键。
    """
    cx = target["center_world"][0] + pre_x_bias
    cy = target["center_world"][1] + y_bias
    zt = target["z_top"]
    # 兼容没有开口轴的目标（顶抓兜底路径会用最简 target）：退化到长轴/世界 x
    oa = target.get("opening_axis_xy") or target.get("long_axis_xy") or [1.0, 0.0]
    height = float(target.get("height_m") or 0.0)
    dz = max(pre_dz, height + 0.05) if height > 0 else pre_dz
    # 顶抓深度同样用 grasp_bite（别再写死 8 mm：夹空就是它）
    grasp_drop = grasp_bite(target) if height > 0 else 0.015
    grasp_tip_z = zt - grasp_drop
    p_pre = [round(cx, 5), round(cy, 5), round(zt + dz, 5)]

    # B1：`0` 是**合法**倾角（竖直顶抓），不能用 falsy 判断，
    # 否则 `tilt_deg=0` 会被当成"没指定"而回退成 40/50/60/70 全扫。
    tilt_list = [tilt_deg] if tilt_deg is not None else list(tilts)
    # 不再用 lite_ik_node 的 ik_query 打分。
    # 它对**任何**点都返回 FAILED/pos_res=0.0，而 pos_res=0.0 在排序里最靠前 —— 于是 plan()
    # 会系统性挑中"IK 根本没开始动"的姿态（见 INC-06）。
    arm_eff = arm if arm in ("left", "right") else "right"
    kin = Kin(arm=arm_eff)
    demo_q = np.array(ARM_DEMO[arm_eff], float)
    cands = []
    for t in tilt_list:
        for s in signs:
            R, quat, info = make_orientation(oa, t, s, roll_deg)
            # 多种子重解：观察位换过之后单一 seed 会漏解（顶抓被判"未通过"）
            _seeds = [demo_q]
            try:
                _cur = np.asarray(state()[arm_eff], float)
                if _cur.shape == (7,):
                    _seeds.append(_cur)
            except Exception:  # noqa: BLE001
                pass
            _seeds.append(np.array(LEGACY_DEMO[arm_eff], float))
            qk, epos, erot = None, 9e9, 9e9
            for _sd in _seeds:
                _q, _ep, _er = kin.ik(np.array(p_pre, float), R, _sd, iters=200)
                if _ep < epos:
                    qk, epos, erot = _q, _ep, _er
                if epos <= 0.012:      # 够好了就别再换 seed 重解（性能，）
                    break
            sat = _sat_joints(kin, qk)
            score = (0 if epos <= 0.02 else 1, len(sat), float(epos))
            if epos <= 0.02 and not sat:
                # 已有可行解：不再扫其余倾角（性能，；重判曾因此 127 s）
                cands.append({"tilt_deg": t, "sign": s, "R": R, "quat": quat,
                              "info": info, "q_pre": qk,
                              "ik": {"pos_err": round(float(epos), 4),
                                     "rot_err": round(float(erot), 4),
                                     "margin": round(float(kin.margin(qk)), 4),
                                     "saturated": sat},
                              "score": score})
                break
            cands.append({"tilt_deg": t, "sign": s, "R": R, "quat": quat,
                          "info": info, "q_pre": qk,
                          "ik": {"pos_err": round(float(epos), 4),
                                 "rot_err": round(float(erot), 4),
                                 "margin": round(float(kin.margin(qk)), 4),
                                 "saturated": sat},
                          "score": score})
    cands.sort(key=lambda c: c["score"])
    best = cands[0]

    # 运控没起时（离线规划/栈停着）降级到 demo 位，别让整条规划链直接炸
    try:
        st = state()
        p0, R0 = kin.fk(st[arm_eff])
    except Exception:  # noqa: BLE001
        p0, R0 = kin.fk(np.array(ARM_DEMO[arm_eff], float))
    try:
        from .targets import check_graspable
        # 这里是**侧抓**链路，不能用顶抓判据。旧代码 ok = ik AND check_graspable.ok，
        # 而"短边很薄"的物体在顶抓判据下恒为 false，于是 grasp_plan 永远 ok=false。
        feas = check_graspable(target, opening_mm=opening_mm, mode="side")
    except Exception as exc:  # noqa: BLE001
        feas = {"ok": True, "reasons": [f"check skipped: {exc}"], "recommend": "side"}
    # ok 看 IK 是否解得出**且不饱和**；可抓性单独放在 graspable 里报。
    # 补：先前只看 pos_err，导致 tilt=40 那种 wrist_yaw/roll 顶到限位的
    # 姿态也被判 ok=True（实测 saturated 非空、rot_err 0.027）。
    return {"ok": bool(best["ik"]["pos_err"] <= 0.03 and not best["ik"]["saturated"]),
            "target_center": [cx, cy], "z_top": zt, "height_m": height,
            "extent_short_m": target.get("extent_short_m"),
            "extent_long_m": target.get("extent_long_m"),
            "tilt_deg": best["tilt_deg"], "sign": best["sign"],
            "orientation_info": best["info"],
            "opening_axis": oa,
            "pre_pose": p_pre, "pre_quat": best["quat"],
            "pre_R": best["R"].round(6).tolist(),
            "pre_dz_used": round(dz, 4),
            "grasp_drop": round(grasp_drop, 5),
            "grasp_tip_z": round(grasp_tip_z, 5),
            "tool_axes": {"x": best["R"][:, 0].round(5).tolist(),
                          "y": best["R"][:, 1].round(5).tolist(),
                          "z": best["R"][:, 2].round(5).tolist()},
            "ik": best["ik"],
            "ik_query": {"arm": arm_eff,
                         "note": "lite_ik_node 查询恒 FAILED/pos_res=0.0，已不可用于判据；"
                                 "可达性请看同级的 ik 字段（本包 pinocchio IK）"},
            "pose_candidates": [{k: c[k] for k in ("tilt_deg", "sign", "quat", "info", "ik")}
                                for c in cands],
            "graspable": feas,
            "current_tip": [round(float(v), 5) for v in p0],
            "arm_reach_hint": "tip z 极限约 0.49~0.52，取决于目标 y；y 越靠 +y 越深"}



def move_pre(plan_dict, dur=10.0, tol=0.020, tries=4, max_total=60.0, arm="right"):
    """走到预抓取位姿；同一个目标反复推流直到真的到位。

    demo→pre 是 0.45 m 的大跨度，单次 `dur=8` 推流只走了一半，实测残差
    43 mm，`grasp()` 把它当"姿态选错了"直接换下一个候选/放弃。现在改用闭环：
    每次推 10 s，量一次误差，没到就再推（目标是同一个，绝对坐标，不会累积漂移）。

    按 SKILL §0.2 把单段 pose 压到 **≤10 s**、总预算 60 s（原来 18 s/140 s，
    两次候选姿态就能白等 ~280 s）。每轮打印 err/t，供 10 s 级状态检查；超预算带
    量化字段返回，绝不静默长等。可达性由调用方先过 plan().ok，不可达不进来。
    """
    t0 = time.monotonic()
    hist, last = [], {}
    for i in range(tries):
        last = call({"cmd": "pose", "p": plan_dict["pre_pose"],
                     "quat": plan_dict["pre_quat"], "dur": min(10.0, float(dur)),
                     "label": "pre", "arm": arm})
        hist.append({"try": i, "err": last.get("err"), "stable": last.get("stable"),
                     "t": round(time.monotonic() - t0, 1)})
        print(f"[move_pre] try {i} err={last.get('err')} stable={last.get('stable')} "
              f"t={round(time.monotonic() - t0, 1)}s", flush=True)
        if (last.get("err") is not None and last["err"] <= tol) or time.monotonic() - t0 > max_total:
            break
        errs = [h["err"] for h in hist if h.get("err") is not None]
        # 必须**连续两次**都没有改善才认定到不了（一次没改善可能只是 smoothstep 末段变慢）
        if len(errs) >= 3 and errs[-1] > 0.98 * errs[-2] and errs[-2] > 0.98 * errs[-3]:
            break
        dur = max(8.0, dur * 0.7)
    last = dict(last or {})
    last["tries"] = hist
    return last


# ------------------------------------------------------------------ 腕相机测量（双帧一致）
def measure(img_dir=None, tag="wrist", z_plane=None, roi=(60, 600, 160, 470), arm="right"):
    # 加 arm —— 闭环居中过去把右臂写死，左臂根本用不了。
    arm = "left" if arm == "left" else "right"
    st = state()
    kin = Kin(arm=arm)
    if z_plane is None:
        raise ValueError("z_plane required (use target z_top)")
    path = None
    if img_dir:
        Path(img_dir).mkdir(parents=True, exist_ok=True)
        path = Path(img_dir) / f"{tag}.jpg"
    img = grab_wrist(path, arm=arm)
    det = detect_blob_wrist(img, roi=roi)
    out = wrist_offset(img, st[arm], kin, z_plane, det)
    out["gripper_mm"] = st[ARM_GRIP_KEY[arm]]
    if out.get("ok") and path:
        import cv2
        cv2.drawContours(img, [det["contour"]], -1, (0, 255, 0), 2)
        cv2.drawMarker(img, (int(det["u"]), int(det["v"])), (255, 0, 0), cv2.MARKER_CROSS, 24, 2)
        # 主点/高度都按**实际图像**取（原先写死 320/480，1280x720 下标注画错位置）
        _h, _w = img.shape[:2]
        _cx = int(round(out["k"][0, 2]))
        _flag = " EDGE" if det.get("touching_border") else ""
        cv2.line(img, (_cx, 0), (_cx, _h), (0, 255, 255), 1)
        cv2.putText(img, f"du={det['u']-_cx:.0f} lat={out['lateral_mm']:.0f}mm{_flag}",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        cv2.imwrite(str(path.with_name(f"{tag}_annotated.jpg")), img)
    return out


def measure2(img_dir=None, tag="wrist", z_plane=None, roi=(60, 600, 160, 470), arm="right"):
    a = measure(img_dir, tag + "_a", z_plane, roi, arm=arm)
    time.sleep(0.35)
    b = measure(img_dir, tag + "_b", z_plane, roi, arm=arm)
    if a.get("ok") and b.get("ok"):
        b["agree"] = abs(a["lateral_mm"] - b["lateral_mm"]) <= 8.0
        b["lat_prev"] = a["lateral_mm"]
    else:
        b["agree"] = False
    return b


def _jpath_move(dv, dur=2.2, label="rel", arm="right"):
    """世界系相对位移，**走 jpath（关节通道）**。

    用户要求：删除旧的 `move_relative`（相对位姿原语在侧抓构型会
    ok=true 一步没走，reference §4 #1）。这里统一用 `_shift_tip` 的 IK+jpath；
    左右臂都支持。
    """
    arm = "left" if arm == "left" else "right"
    try:
        kin = Kin(arm=arm)
        q, p0, p1, err = _shift_tip(kin, arm, dv, dur, label)
        return {"ok": bool(err is not None and err <= 0.02), "channel": "jpath",
                "label": label, "arm": arm, "err": float(err),
                "from": np.round(p0, 4).tolist(), "to": np.round(p1, 4).tolist()}
    except Exception as exc:  # noqa: BLE001
        return {"ok": False, "reason": f"jpath move 失败：{type(exc).__name__}: {exc}"}


# ------------------------------------------------------------------ 居中
def center_lateral(z_plane, img_dir=None, tol_mm=CENTER_TOL_MM, iters=3, lift=0.03, gain=0.9,
                   arm="right"):
    """先抬起 3 cm 再横移，避免末端怼着目标修正。（支持左右臂）"""
    arm = "left" if arm == "left" else "right"
    hist = []
    for i in range(iters):
        m = measure2(img_dir, f"center_i{i}", z_plane, arm=arm)
        hist.append(m)
        if not m.get("ok"):
            return {"ok": False, "reason": "measure failed", "hist": hist}
        # 物理合理性门：板端颜色检测器是给特定配色标定的低亮低饱和阈值，换目标会框到
        # 背景杂物（读数可达几百 mm）。位置级横向偏移不可能超过 8 cm，超了就是测错了
        # → 拒绝移动（见 INC-22）。
        if abs(float(m.get("lateral_mm") or 0.0)) > 80.0:
            return {"ok": False, "centered": False, "lateral_mm": m.get("lateral_mm"),
                    "reason": f"横向偏移 {m.get('lateral_mm')} mm 超出物理范围，判为误检，不做横移",
                    "hist": hist}
        if m.get("agree") and abs(m["lateral_mm"]) <= tol_mm:
            return {"ok": True, "centered": True, "lateral_mm": m["lateral_mm"], "hist": hist}
        shift = float(np.clip(gain * m["lateral_mm"] / 1000.0, -0.04, 0.04))
        if abs(shift) < 0.003:
            return {"ok": True, "centered": True, "lateral_mm": m["lateral_mm"], "hist": hist}
        st = state()
        p0, R0 = Kin(arm=arm).fk(st[arm])
        dxw = (R0[:, 0] * shift).tolist()
        for name, dv in (("lift", [0, 0, lift]), ("shift", dxw), ("lower", [0, 0, -lift])):
            _jpath_move(dv, 2.0, f"center_{i}_{name}", arm=arm)
    return {"ok": True, "centered": False, "lateral_mm": hist[-1].get("lateral_mm"), "hist": hist}


# ------------------------------------------------------------------ 下探
def descend(z_plane, img_dir=None, step=0.02, max_steps=8,
            lat_tol_mm=LAT_TOL_MM, pose_err_tol=POSE_ERR_TOL, floor_z=None):
    """每步 ---20 mm，测一次腕相机。

    停止条件（任一）：
      * 位姿残差 > pose_err_tol  → 到机械可达极限；
      * 走完 max_steps；
      * `floor_z` 已给且 tip 到该高度 → 到了规划抓取深度（物体上半部）。
    """
    hist = []
    prev_lat = None
    for k in range(max_steps):
        rr = _jpath_move([0, 0, -step], 2.2, f"desc{k}")
        # 相对位移解不出 IK 时返回 {"ok": False, "error", "reason"}，
        # **没有** actual/err/stable。原来这里直接 rr["actual"][2] 抛 KeyError，把整条抓取
        # 流程打断（右臂 descend_joint 无解 -> 回退到本函数时必现，21:22 实测崩溃）。
        act = rr.get("actual") if isinstance(rr, dict) else None
        if act is None:
            return {"ok": False, "reason": "reach limit（jpath 相对位移无解）",
                    "detail": rr, "hist": hist,
                    "final": hist[-1] if hist else None,
                    "reached_planned_depth": False}
        m = measure2(img_dir, f"desc{k}", z_plane)
        reliable = True
        if prev_lat is not None and m.get("ok"):
            reliable = abs(m["lateral_mm"] - prev_lat) <= 25.0
        hist.append({"step": k, "z": act[2], "err": rr.get("err"),
                     "stable": rr.get("stable"), "wrist": m, "reliable": reliable})
        if m.get("ok"):
            prev_lat = m["lateral_mm"]
        if float(rr.get("err") or 0.0) > pose_err_tol:
            return {"ok": False, "reason": "reach limit", "hist": hist,
                    "final": hist[-1], "reached_planned_depth": False}
        if floor_z is not None and act[2] <= floor_z + 0.002:
            return {"ok": True, "reason": "reached planned grasp depth", "hist": hist,
                    "final": hist[-1], "reached_planned_depth": True}
    return {"ok": True, "hist": hist, "final": hist[-1],
            "reached_planned_depth": bool(floor_z is not None)}


def solve_grasp_joints(pl, target, kin=None, step=0.004, max_backoff=0.045,
                       table_clear=0.002, arm="right"):
    """离线解"抓取位姿"的关节角。**深度只许变浅，且指爪不许进桌面。**

    两个坑（都踩过）：
      1. 位姿流要求运控在线解 IK，从 pre 构型到抓取构型跨得远时会卡住（残差 2~3 cm），
         所以这里离线解好后用**关节目标**下发；
      2. `grasp_tip_z` 可能偏深。以前的"从理想深度往下扫、取最深可解点"是**错**的：
         它把 TCP 定到 423.5 mm（桌面 427.3），tilt=70° 时下指整段扎进桌面，
         臂被桌面顶住停在半空（q 差 0.09 rad、tip 差 60 mm），还差点压坏东西。
         现在改成：从理想深度**往上**退，取**第一个**既 IK 可行、又满足
         "两指网格最低点 z_min > z_table + table_clear" 的深度。
    """
    from .perception import Kin as _Kin, fingers_z_min
    arm = "left" if arm == "left" else "right"
    kin = kin or _Kin(arm=arm)
    q0 = state()[arm]
    R = np.array(pl["pre_R"], float)
    cx, cy = target["center_world"][0], target["center_world"][1]
    z_ideal = float(pl["grasp_tip_z"])
    z_top = float(target["z_top"])
    z_table = float(target.get("z_table") or 0.0)

    tries = []
    best = None
    z = z_ideal                      # 只许往上（更浅）退，绝不比计划更深
    n_steps = int(max_backoff / step) + 1
    for i in range(n_steps):
        p_t = np.array([cx, cy, z])
        got = None
        for name, seed in (("cur", q0), ("demo", QDEMO)):
            q, ep, er = kin.ik(p_t, R, seed, iters=500)
            if ep < 3e-4 and er < 3e-3:
                m = kin.margin(q)
                if m > 0.02:
                    got = (q, ep, er, m, name)
                    break
        fz = None
        clear = None
        if got is not None:
            fz = fingers_z_min(got[0], kin)
            clear = None if fz is None else round(fz - z_table, 4)
        rec = {"tip_z": round(z, 5), "ok": got is not None,
               "pos_err": None if got is None else round(got[1], 6),
               "margin": None if got is None else round(got[3], 4),
               "finger_z_min": None if fz is None else round(fz, 5),
               "table_clearance": clear}
        tries.append(rec)
        if got is not None and (clear is None or clear > table_clear):
            best = (z, got, fz)
            break                    # 第一个满足的 = 能到的最深安全深度
        z += step
    if best is None:
        return {"ok": False, "tries": tries, "z_table": z_table,
                "reason": "no safe grasp depth (IK 或指爪桌面间隙都不满足)"}
    z, (q_g, ep, er, margin, seed), fz = best

    # 关节路径采样：沿途**指爪**也别扎进桌面（不只 TCP）
    z_min_tip = 9.9
    z_min_finger = 9.9
    for k in range(21):
        t = k / 20.0
        sm = t * t * (3 - 2 * t)
        q = (1 - sm) * np.asarray(q0) + sm * np.asarray(q_g)
        pt, _ = kin.fk(q)
        z_min_tip = min(z_min_tip, float(pt[2]))
        fzt = fingers_z_min(q, kin)
        if fzt is not None:
            z_min_finger = min(z_min_finger, fzt)
    tip_ok = z_min_tip > z_table + table_clear
    finger_ok = z_min_finger > z_table + table_clear
    return {"ok": bool(tip_ok and finger_ok), "q_grasp": [round(float(v), 5) for v in q_g],
            "pos_err": round(ep, 6), "rot_err": round(er, 6), "margin": round(margin, 4),
            "seed": seed, "path_min_tip_z": round(z_min_tip, 5),
            "path_min_finger_z": round(z_min_finger, 5), "z_table": z_table,
            "tip_ok": bool(tip_ok), "finger_ok": bool(finger_ok),
            "planned_tip_z": round(z_ideal, 5),
            "used_tip_z": round(z, 5), "depth_backoff_mm": round((z - z_ideal) * 1000, 1),
            "finger_z_min": None if fz is None else round(fz, 5),
            "tries": tries,
            "target_tip": [round(float(cx), 4), round(float(cy), 4), round(z, 4)]}


def descend_joint(pl, target, img_dir=None, measure_fn=None, timeout=None, arm="right"):
    """关节空间下探到抓取位姿（无 IK 残差），再报实测 tip / 腕相机横向。

    measure_fn: 默认板端 `measure2`；云端模式下传 `lambda img_dir, tag, z: measure2_cloud(...)`，
    保证最后一次腕图量测也走云端（用户要求：修正用图不做板端分析）。
    """
    arm = "left" if arm == "left" else "right"
    _meas = measure_fn or (lambda d, t, z: measure2(d, t, z, arm=arm))
    sol = solve_grasp_joints(pl, target, arm=arm)
    if not sol["ok"]:
        return {"ok": False, "reason": "grasp pose not solvable (pinocchio)",
                "solve": sol, "hist": []}
    kin = Kin(arm=arm)
    want = np.array(sol["target_tip"], float)
    R_des = np.array(pl["pre_R"], float)
    z_table = float(target.get("z_table") or 0.0)
    q_des = np.array(sol["q_grasp"], float)
    # 阻抗控制有静差（无重力前馈）：抓取位姿伸展比 0.93，j1 实测比指令多走 0.045 rad，
    # 指尖差 53 mm。两种错修法都试过：位姿目标+3D 偏差重解 IK（目标被压到桌下、IK 失败）、
    # 一步整体积分（过冲 53 mm）。正确做法是**有界积分**，且安全校验放在
    # **预测落点**（q_cmd - 实测静差）上，而不是那个永远不会真的到达的过冲指令上。
    from .perception import fingers_z_min
    q_des = np.array(sol["q_grasp"], float)
    q_cmd = q_des.copy()
    corr, gotos = [], []
    gain, cap_off, cap_step = 0.8, 0.09, 0.06
    for it in range(5):
        r = call({"cmd": "goto", "arm": arm, "q": [float(v) for v in q_cmd],
                  "tol": 0.02, "timeout": 150.0})
        q_m = np.array(state()[arm], float)
        e = q_des - q_m
        emax = float(np.abs(e).max())
        tip_now, _ = kin.fk(q_m)
        gerr = float(np.linalg.norm(want - tip_now))
        fz_m = fingers_z_min(q_m, kin)
        sag = q_cmd - q_m
        corr.append({"it": it, "emax_rad": round(emax, 5),
                     "gerr_mm": round(gerr * 1000, 1),
                     "tip": [round(float(v), 4) for v in tip_now],
                     "finger_z": None if fz_m is None else round(fz_m, 4),
                     "sag_j1": round(float(sag[0]), 4)})
        gotos.append({"it": it, "error": r.get("error"), "converged": r.get("converged"),
                      "wait_s": r.get("elapsed")})
        if fz_m is not None and fz_m < z_table + 0.0005:
            corr[-1]["stop"] = "实测指爪已到桌面，立即中止"
            break
        if emax < 0.008 or gerr < 0.012:
            corr[-1]["done"] = True
            break
        step = gain * e
        mstep = float(np.abs(step).max())
        if mstep > cap_step:
            step *= cap_step / mstep
        q_next = q_cmd + step
        off = float(np.abs(q_next - q_des).max())
        if off > cap_off:
            q_next = q_des + (q_next - q_des) * (cap_off / off)
            corr[-1]["clamped"] = "补偿量触上限 %.2f rad" % cap_off
        pred = q_next - sag                    # 预测真实落点
        fz_p = fingers_z_min(pred, kin)
        p_pred, _ = kin.fk(pred)
        if (fz_p is not None and fz_p < z_table + 0.0005) or p_pred[2] < z_table + 0.001:
            corr[-1]["stop"] = "预测落点会进桌面 → 不再下压"
            corr[-1]["pred_z"] = round(float(p_pred[2]), 4)
            corr[-1]["pred_finger_z"] = None if fz_p is None else round(fz_p, 4)
            break
        q_cmd = q_next
    q_end = np.array(state()[arm], float)
    sol["q_grasp"] = [round(float(v), 5) for v in q_end]
    st = state()
    tip, _ = kin.fk(st[arm])
    dy = want - np.asarray(tip)
    err_final = float(np.linalg.norm(dy))
    m = _meas(img_dir, "desc_final", target["z_top"])
    hist = [{"z": round(float(tip[2]), 5), "err": r.get("error"),
             "stable": r.get("stable"), "wrist": m, "reliable": True,
             "err_final_mm": round(err_final * 1000, 1),
             "want": [round(float(v), 4) for v in want],
             "got": [round(float(v), 4) for v in tip]}]
    hist[0]["skew_correction"] = corr
    hist[0]["gotos"] = gotos
    ok = err_final < 0.012          # 判据是**实测几何**到位，不是 goto 自己说收敛
    return {"ok": bool(ok),
            "reason": "joint-space descent" if ok else
                      f"下探未到位（实测差 {err_final*1000:.1f} mm，多半被桌面/物体顶住）",
            "solve": sol, "hist": hist, "final": hist[0],
            "reached_planned_depth": abs(float(tip[2]) - sol["used_tip_z"]) < 0.02}


# ------------------------------------------------------------------ 夹爪
# 事故后的约定（别再改回去）：
#   * **开**：位置模式，开度直接用 API 的归一化 u∈[0,1]（0=闭合，1=全开）；
#     板端 `gripper_open()` 带"跟不上就卸力"守护，卡住会立刻把目标应回实测值。
#   * **关**：**力反馈**，小步下压，一接触（走不动或力上升）就停，目标改成实测值 + 极小预载，
#     绝不把目标压到 0 长时间出力。返回的 `contact_mm` 就是夹住时的开度。
def gripper_state(arm="right"):
    return call({"cmd": "gripper_state", "arm": arm})


def open_gripper(u=0.88, step=0.05, pause=0.30, max_effort=0.60, arm="right"):
    """张开到**归一化**开度 u（0~1）。u=0.88 ≈ 单指 41 mm、两指 83 mm。"""
    r = call({"cmd": "gripper", "mode": "open", "u": u, "step": step,
              "pause": pause, "max_effort": max_effort, "arm": arm})
    r["opened"] = (r.get("aborted") is None)
    return r


def close_gripper(step=0.02, force_thr=None, backoff=0.5, u_min=0.0, arm="right"):
    """**力反馈**闭爪：接触即停。

    `held` 的判定（修）：**光看 contact_mm 会漏判**。
    那次夹住 52.5 mm 泡沫时，力矩是**平滑上升**（−0.02→−0.55）而不是突跳，
    所以 contact_mm 一直是 null、held=false，明明夹住了却被当成空夹，然后松手丢掉了。
    现在加**开度兜底**：空夹会一路合到 ~0.4 mm，只要最终开度落在 (15, 78) mm 之间，
    就说明两指之间卡了东西。
    """
    r = call({"cmd": "gripper", "mode": "close", "step": step, "pause": 0.22,
              "force_thr": force_thr, "backoff": backoff, "u_min": u_min, "arm": arm})
    _open = float(r.get("opening_mm") or 0.0)
    r["held"] = bool(r.get("held") or (15.0 < _open < 78.0))
    r["held_by"] = "contact" if r.get("contact_mm") else ("opening" if r["held"] else "none")
    return r


def gripper_cycle(u=0.88, arm="right", close_kw=None, open_kw=None):
    """抬到 demo 后的**标准夹爪规程**：

    ① 先**力反馈闭合**——既验证"能不能闭上"，也把卡滞/回差归零（夹爪长时间半开
       会卡在一个位置，先走到全闭这个机械基准点再张开，成功率明显高）；
    ② 再按**归一化开度** u 张开到合适大小。

    返回 {ok, close, open, closed_mm, opened_mm, u_target}。`ok` = 张开后确实到位。
    """
    ck = close_gripper(arm=arm, **(close_kw or {}))
    op = open_gripper(u, arm=arm, **(open_kw or {}))
    gs = gripper_state(arm)
    return {"ok": bool(op.get("opened")), "u_target": u, "arm": arm,
            "close": ck, "open": op, "state": gs,
            "closed_mm": ck.get("opening_mm"), "opened_mm": gs.get("opening_mm"),
            "aborted": op.get("aborted")}


def gripper_precheck(arm="right", u_open=0.88, expect_mm=60.0, rounds=2):
    """抓前自检：确认夹爪能按归一化开度张开、且能靠力反馈停住。

    返回 {ok, open, close, reasons}。**ok=False 时调用方必须中止抓取**：
    夹爪读数异常（只到 10 mm、非单调）仍继续抓会压坏零件（见 INC-12）。
    """
    reasons, runs = [], []
    for k in range(max(1, rounds)):
        gp = open_gripper(u_open)
        gp2 = gripper_state(arm)
        runs.append({"open": gp, "state": gp2})
        if not gp.get("opened"):
            reasons.append(f"开爪未到位：{gp.get('aborted')}")
        mm = float(gp2.get("opening_mm") or 0.0)
        if mm < expect_mm:
            reasons.append(f"张开 {mm:.1f} mm < 期望 {expect_mm:.0f} mm")
        cl = close_gripper()
        # 空夹时两指互抵，力反馈应把它停在 ~0-3 mm 且不为负
        if float(cl.get("opening_mm") or 0.0) > 8.0:
            reasons.append(f"空夹未合拢到 0：{cl.get('opening_mm')} mm")
        open_gripper(u_open)
    return {"ok": not reasons, "reasons": reasons, "arm": arm,
            "u_open": u_open, "rounds": runs}


def lift(dz=0.08, dur=3.5, arm="right"):
    return _jpath_move([0, 0, dz], dur, "lift", arm=arm)


# ------------------------------------------------------------------ 双臂侧抓
# 收敛的结论（固化，别改回去）：
#   * 侧抓（tilt 50~70）左右臂都能用，**不需要 pose 流**（pose 只支持右臂），
#     全程关节目标 jpath；这样左臂也能走同一条流水线；
#   * 夹爪开到 u=1.0（≈94 mm）：u=0.88（82.6 mm）时指体内净宽只有 ~58 mm，
#     抓 53 mm 的海绵会每边只剩 3~4 mm，斜着下去会顶在物体上沿"停住"；
#   * 高物体（> 6 cm）抓**顶面往下 5.5 cm**（上部三分之一），矮物体抓顶面下 8 mm；
#   * 抓稳后**先竖直抬升、不要马上去 demo**：demo 位爪尖 z 比抓取点低，
#     吊着的东西会刮到台面（罐子就是这么掉的）；
#   * 合爪用力反馈 force_thr=0.9（0.6 只能轻触，走两步就滑）。
# 17 号（left_wrist_pitch）按用户要求回**旧 demo 值** -0.0219；其余保持手摆位姿。
LEFT_QDEMO = [0.608, -0.5397, -0.1657, -2.0106, 0.8944, -0.0419, 0.0052]
# 旧（折叠）demo 保留一份：只当 **IK 种子**用，扩大解空间，避免"换了观察位之后
# 顶抓突然 IK 无解"。泡沫顶抓在旧种子上可行、在新种子上不可行。
LEGACY_DEMO = {"right": [0.441502, 1.051438, -0.092537, 1.814817, -0.463449, -0.179566, 0.021857],
               "left": [0.4415, -1.0514, 0.0925, -1.8148, 0.4634, 0.1796, -0.0219]}
ARM_DEMO = {"right": QDEMO, "left": LEFT_QDEMO}
ARM_GRIP_KEY = {"right": "gripper_mm", "left": "left_gripper_mm"}


# ---------------------------------------------------------------- 抓取深度
# tip 帧（*_gripper_tip_middle_link 原点）比指骨最低点**还高 ~7.3 mm**
# （grasp_finger_geometry 实测：tip_middle z=0.23318 / finger z_min=0.22586），
# 而指垫又在指尖往上 —— 所以"tip 到达物体顶面"时指垫整段还在物体上方。
# 固定"顶面下 8 mm"对矮目标等于没吃到本体（INC-02）。
# 实测量取 FP 柔性指垫网格（右指 36570 顶点，FK 最低点）= **16.3 mm**，
# 旧值 7.3 mm 只覆盖了"指骨"、没算张开的指体。矮物件（h<40mm）按旧值规划会让
# 指尖实际比台面低 3 mm，会怼到台面。
FINGER_TIP_DROP = 0.0163


def depth_check(img_path, tag="close"):
    """**闭爪前**用 Depth-Anything 看两指之间到底有没有东西。

    动机（用户两次要求）：连续空夹时，闭爪门的判据只有 FK 位置和开度，
    而这两者都建立在"目标坐标是对的"这个前提上。DA 给的是**图像上的局部凸起**，
    与坐标无关，可以当作一个独立的旁证。

    做法：取画面中心偏下（两指之间）与左侧纸箱区域比较相对深度。
    有物体时指间应明显更"近"（DA 输出值更大）。

    注意：DA 是**相对深度**，绝对值无意义；只看**局部差值**。
    """
    import os, subprocess, tempfile
    if not os.path.exists(DA_MODEL) or not os.path.exists(DA_EXEC):
        return {"ok": False, "reason": "DA 模型或运行时不在此平台"}
    out = tempfile.mkdtemp(prefix=f"da_{tag}_")
    try:
        r = subprocess.run([DA_EXEC, "infer", "--model_file", DA_MODEL,
                            "--input_file", str(img_path), "--enable_dump", "true"],
                           cwd=out, capture_output=True, text=True, timeout=90)
        f = os.path.join(out, "model_infer_output_0_depth.bin")
        if not os.path.exists(f):
            return {"ok": False, "reason": "DA 无输出", "stderr": (r.stderr or "")[-160:]}
        d = np.fromfile(f, dtype=np.float32).reshape(252, 448)
        S = 448.0 / 1280.0          # 腕图 1280x720 -> 448x252 等比

        def bx(u0, v0, u1, v1):
            return d[int(v0 * S):int(v1 * S), int(u0 * S):int(u1 * S)]

        center = bx(560, 520, 720, 700)      # 两指之间
        lside = bx(300, 540, 470, 700)       # 左侧纸箱（同距离参照）
        diff = float(center.mean() - lside.mean())
        noise = float(center.std())
        return {"ok": True, "center": round(float(center.mean()), 4),
                "side": round(float(lside.mean()), 4),
                "diff": round(diff, 4), "noise": round(noise, 4),
                "snr": round(diff / (noise + 1e-9), 2),
                "verdict": ("object" if diff > 2.0 * noise else "empty?"),
                "image": str(img_path)}
    except Exception as exc:  # noqa: BLE001
        return {"ok": False, "reason": f"{type(exc).__name__}: {exc}"}


def _width_along(target, d_world):
    """物体沿某个世界方向的真实宽度（米）—— 给 `lateral_from_edges` 当尺度基准。

    新测量基准需要"物体自身的已知宽度"。点云只给两个主轴上的 extent
    （long/short），所以把给定方向投影到这两个主轴上做加权：
        W(d) = |d·u_long|·extent_long + |d·u_short|·extent_short
    圆柱（可乐罐）两个 extent 理论相等，取到哪个都不吃亏；方盒取到的是投影宽度，
    偏保守但不至于离谱。
    """
    d = np.asarray(d_world, float)[:2]
    n = float(np.linalg.norm(d))
    if not np.isfinite(n) or n < 1e-9:
        return float(target.get("extent_short_m") or target.get("extent_long_m") or 0.05)
    d = d / n
    la = np.asarray(target.get("long_axis_xy", [1.0, 0.0]), float)[:2]
    ln = float(np.linalg.norm(la))
    la = la / ln if ln > 1e-9 else np.array([1.0, 0.0])
    sa = np.array([-la[1], la[0]])
    el = float(target.get("extent_long_m") or 0.0)
    es = float(target.get("extent_short_m") or 0.0)
    if el <= 0.0 and es <= 0.0:
        return 0.05
    if el <= 0.0:
        el = es
    if es <= 0.0:
        es = el
    w = abs(float(d @ la)) * el + abs(float(d @ sa)) * es
    return float(w) if w > 1e-3 else 0.05


def grasp_bite(target, min_bite=0.005, frac=0.45, table_clear=0.012):
    """返回"从 z_top 往下吃多少米"。

    高物体（>60 mm）：55 mm（上部 1/3，沿用 固化结论）；
    矮物体：0.45*h，并受两个上限约束 ——
      * 不能吃到物体底面以下：bite ≤ h - 0.004（否则指垫在物体下方合空）；
      * 指骨最低点不能压台面：bite ≤ (z_top - z_table) - table_clear - FINGER_TIP_DROP。
    旧规则矮物体固定 8 mm，实测两臂都因稳态跟踪误差停在顶面附近而夹空。
    `table_clear` 6 mm → **12 mm**。泡沫只有 24.7 mm 高，按 6 mm 算出的
    抓取深度让指尖最低点离箱面只剩 6 mm；实测下探时阻抗补偿堆到 25 mm（`adapted_m`），
    等于**顶着箱子往前推，把箱子推走了**。留 12 mm 才有余量，宁可浅咬。
    """
    ztop = float(target["z_top"])
    h = float(target.get("height_m") or 0.0)
    if h > 0.06:
        return 0.055
    z_tab = target.get("z_table")
    z_tab = float(z_tab) if z_tab is not None else ztop - max(h, 0.02)
    cap = min(max(h - 0.004, 0.004),
              max(0.004, (ztop - z_tab) - table_clear - FINGER_TIP_DROP))
    return float(min(max(frac * h, min_bite), cap))


def joint_lag(arm, q_cmd):
    """逐关节「指令 vs 实测」跟踪误差（rad），顺序 = 该臂 7 关节。

    用户提出：夹爪戳到桌面/顶住桌子时，最末几个关节（wrist_pitch，左 17/右 27）
    会先"掉队"，用**关节角差**比 TCP 残差更直接。返回值可直接当接触判据：
    连续若干拍某个关节 lag 超过阈值（实测自由下探 <0.01 rad，顶住时 >0.05 rad），
    即为接触/卡住。
    """
    try:
        qm = state()[arm]
    except Exception:  # noqa: BLE001
        return None
    if qm is None:
        return None
    return [round(float(c) - float(m), 4) for c, m in zip(q_cmd, qm)]


# 下探的分段接触判据结果（增量式，见 _jpath_until）。
#   {"contact": bool, "votes": [...], "ratios": [...]}
_LAST_DESCEND: dict = {"contact": False, "votes": [], "ratios": []}


def descend_contact() -> dict:
    """最近一次 `_jpath_until` 的接触判据结果（增量式 Δq 比值）。"""
    return dict(_LAST_DESCEND)


def _jpath_until(kin, R, arm, q_tgt, p_tgt, rounds=3, tol=0.008, max_adapt=0.03,
                 chunks=1):
    """反复 jpath 到 p_tgt；**稳定残留（阻抗下垂/跟踪误差）按残留量往下补目标**。

    右臂在该伸展位稳态差 15~25 mm、左臂 3~8 mm。只重发同一个关节目标
    永远到不了 —— 看起来"够不着"，其实只是"没压"。这里把目标沿 -z 补上残差再发。
    返回 (q_used, tip_attained, dist, adapted_m)。
    """
    q = np.asarray(q_tgt, float)
    p = np.asarray(p_tgt, float)
    adapted = 0.0
    _LAST_DESCEND["contact"] = False
    _LAST_DESCEND["votes"] = []
    _LAST_DESCEND["ratios"] = []
    tip = kin.fk(np.array(state()[arm]))[0]
    d = 9.9
    # **分段走点**：只发一个终点时，运控在关节空间走直线，指尖会鼓出十几~二十几毫米
    # （实测 tilt=55 竖直下探 6 cm：单段横偏 24.5 mm，分 5 段 7.5 mm，分 9 段 1.8 mm）。
    # 这里先用 A（cartesian_line）解出直线上的关节序列，再按段下发，让指尖真的走直线。
    if chunks and chunks > 1:
        try:
            from . import planner as _PL          # 延迟导入：planner 依赖本模块
            q_now = np.array(state()[arm], float)
            p_now = kin.fk(q_now)[0]
            line = _PL.cartesian_line(kin, R, q_now, p_now, p, step=0.005)
            if line["ok"] and len(line["joints"]) > 2:
                idx = np.linspace(0, len(line["joints"]) - 1, int(chunks) + 1).astype(int)[1:]
                _prev = q_now
                _prev_meas = np.asarray(state()[arm], float)
                for k, i in enumerate(idx):
                    _qs = np.asarray(line["joints"][i], float)
                    # dur 按**这一段自己要走的关节量**自适应（实测可用速度 ~0.35 rad/s）：
                    # 固定 4.0 s 会让短段被拉得很长、段间空档更明显。
                    _span = float(np.max(np.abs(_qs - _prev)))
                    _dur = float(np.clip(_span / 0.30 + 0.5, 0.8, 4.0))
                    call({"cmd": "jpath", "arm": arm,
                          "q": [float(v) for v in _qs],
                          "dur": _dur, "label": f"seg{k}"})
                    # 接触判据（用户方案）：看**增量**而不是绝对 lag。
                    # 自由下探 Δq_meas/Δq_cmd ≈ 1；顶住桌面时 Δq_cmd 还在走、Δq_meas≈0。
                    # 只统计后 3 个关节（wrist_yaw/roll/pitch，承力最敏感的是 wrist_pitch）。
                    try:
                        _qm = np.asarray(state()[arm], float)
                        _dcmd = _qs - _prev
                        _dm = _qm - _prev_meas
                        _ratio = [abs(float(c)) / max(abs(float(m)), 1e-4)
                                  for c, m in zip(_dcmd[-3:], _dm[-3:])]
                        _LAST_DESCEND["ratios"].append([round(float(v), 2) for v in _ratio])
                        _moved = float(np.max(np.abs(_dm[-3:])))
                        _want = float(np.max(np.abs(_dcmd[-3:])))
                        _vote = bool(_want > 0.008 and _moved < 0.2 * _want)
                        _LAST_DESCEND["votes"].append(_vote)
                        if _vote and len(_LAST_DESCEND["votes"]) >= 2 and \
                                all(_LAST_DESCEND["votes"][-2:]):
                            _LAST_DESCEND["contact"] = True
                            _prev_meas = _qm
                            _prev = _qs
                            break
                        _prev_meas = _qm
                    except Exception:  # noqa: BLE001
                        pass
                    _prev = _qs
                    time.sleep(0.01)
                if _LAST_DESCEND["contact"]:
                    # 已判接触：不再走后续分段/补压，直接返回当前指尖位置
                    tip_c = kin.fk(np.array(state()[arm]))[0]
                    return q, tip_c, float(np.linalg.norm(tip_c - p)), adapted
        except Exception as exc:  # noqa: BLE001
            pass
    for _ in range(max(1, rounds)):
        call({"cmd": "jpath", "arm": arm, "q": q.tolist(), "dur": 8.0,
              "label": "side_until"})
        time.sleep(0.35)
        tip = kin.fk(np.array(state()[arm]))[0]
        d = float(np.linalg.norm(tip - p))
        if d < tol:
            break
        dz = float(tip[2] - p[2])            # >0 = 还高着
        if dz <= 0.004 or adapted + dz > max_adapt:
            break
        cand = p.copy()
        cand[2] -= dz
        q2, ep, _ = kin.ik(cand, R, q, iters=400)
        if ep > 0.008:
            break
        q, adapted = q2, adapted + dz
    return q, tip, d, adapted


# ---------------------------------------------------------------- IK 缓存
# 扫姿态时同一个体素会被反复求解（外层 6 倾角×2 方向×3 深度×多颗种子 =
# 几百~上千次 IK，单次规划 30~90 s）。按 **2 cm 体素 + 10° 姿态桶** 存"某个位置/姿态
# 至少存在一个解"，并保留最多 3 个不同分支的解，取**离种子最近**的那个返回，
# 避免"缓存把不同 IK 分支混用"导致 pre→grasp 路径跳变。
IK_CACHE_ENABLED = True
IK_CACHE_VOXEL = 0.02
# 实测：`Kin.ik` 的 iters 是 **Python 级阻尼最小二乘轮数**，每轮都调 pinocchio，
# 单次 ≈ 0.5~1.3 ms/轮 ⇒ iters=400 的一次 IK 要 ~0.5 s。`_side_grasp_solutions` 跑 40~100 次
# 就是 20 s+。冷启动 120 轮已足够收敛，热启动（缓存解当种子）40 轮即可。
IK_ITERS_COLD = 120
IK_ITERS_WARM = 40
IK_CACHE_ANG = math.radians(10.0)
IK_CACHE_PER_KEY = 3
_IK_CACHE: dict = {}
_IK_STAT = {"hit": 0, "miss": 0, "nearest": 0}


def ik_cache_stats():
    return {**_IK_STAT, "keys": len(_IK_CACHE), "enabled": IK_CACHE_ENABLED}


def ik_cache_clear():
    _IK_CACHE.clear()
    _IK_STAT.update({"hit": 0, "miss": 0, "nearest": 0})


def _ik_key(kin, p, R):
    v = tuple(np.round(np.asarray(p, float) / IK_CACHE_VOXEL).astype(int))
    R = np.asarray(R, float)
    yaw = round(math.atan2(R[1, 0], R[0, 0]) / IK_CACHE_ANG)
    tilt = round(math.acos(max(-1.0, min(1.0, -float(R[2, 2])))) / IK_CACHE_ANG)
    return (getattr(kin, "arm", "?"), v, int(yaw), int(tilt))


def _ik_cached(kin, p, R, seed, iters=IK_ITERS_COLD, tol=0.002):
    """带缓存的 IK：**缓存只当热启动种子，绝不当结论**。

    注意（自己踩的坑）：键是 2 cm 体素，缓存解可能对应 1.7 cm 外的点；
    直接返回它会得到"残差 0"的假可行解。所以命中后必须用 40 轮**精修 + 验残差**，
    精修不过就退回冷启动真解。
    """
    p = np.asarray(p, float)
    if not IK_CACHE_ENABLED:
        q, ep, _ = kin.ik(p, R, seed, iters=iters)
        return q, ep
    key = _ik_key(kin, p, R)
    seed = np.asarray(seed, float)
    hit = _IK_CACHE.get(key)
    if hit:
        q0 = min(hit, key=lambda q: float(np.abs(np.asarray(q) - seed).max()))
        q, ep, _ = kin.ik(p, R, np.asarray(q0, float), iters=IK_ITERS_WARM)
        if ep <= tol:
            _IK_STAT["hit"] += 1
            arr = _IK_CACHE.setdefault(key, [])
            if len(arr) < IK_CACHE_PER_KEY:
                arr.append(np.array(q, float))
            return q, ep
    _IK_STAT["miss"] += 1
    q, ep, _ = kin.ik(p, R, seed, iters=iters)
    if ep <= tol:
        arr = _IK_CACHE.setdefault(key, [])
        if len(arr) < IK_CACHE_PER_KEY:
            arr.append(np.array(q, float))
    return q, ep


def _side_grasp_solutions(target, arm, tilts=(70, 65, 60, 75, 80, 55, 50, 40, 30, 20), signs=(-1, 1),
                          min_margin=0.02, max_pos_err=0.015):
    """给一条臂找"侧向抓取"的 (pre, grasp) 关节解，按关节余量降序返回。

    `max_pos_err` 取 15 mm：8 mm 会把"刚好抓得到"的解压死在边界上（grasp 残差 8.5 mm 就
    被判无解）。执行期还有两层纠偏：`_jpath_until` 按残留往下补（最多 30 mm）、侧抓前有
    腕相机闭环居中（±40 mm）。真正该卡的"贴边/饱和"交给 `_sat_joints`。
    """
    kin = Kin(arm=arm)
    cx = float(target["center_world"][0])
    cy = float(target["center_world"][1])
    ztop = float(target["z_top"])
    h = float(target.get("height_m") or 0.0)
    # 注：曾在这里对 h<40 mm 一刀切禁侧抓，会把唯一可行的 tilt=70 解也杀掉
    # （矮目标顶抓常无解、侧抓反而可行，见 INC-13）。
    # 真正该做的是把 FINGER_TIP_DROP 修正到实测 16.3 mm——`grasp_bite` 已经据此把
    # 咬深压到 4 mm（指尖离台面 9.7 mm），侧抓对矮物件事实上是安全的，故不再一刀切。
    gz = ztop - grasp_bite(target)
    oas = []
    oa = target.get("opening_axis_xy")
    if oa:
        oas.append([float(oa[0]), float(oa[1])])
    oas += [[1.0, 0.0], [0.0, 1.0], [0.6, -0.8]]
    # 用户问："seed 不能变化吗" —— 能，而且应该变。
    # 原来写死 demo_q，导致第二步必须回 demo 才能拿到同一个 IK 分支（否则路径差 18 cm）。
    # 现在优先用**当前关节**当 seed：臂停在 pre 时直接就地解，分支天然连续，不用回 demo。
    # 上一步改成"用当前关节当 seed"后，两步流程里**两次规划的种子不同**
    # （第一次在 demo、第二次在 pre），同一目标解出来的 tilt 会从 70° 变成 75° ——
    # 两个步骤用的就不是同一个姿态了。规划必须**可复现**，所以 seed 固定回 demo_q；
    # "第二步不回 demo" 由 home_before=False 保证（臂本来就停在 q_pre 上）。
    demo = np.array(ARM_DEMO[arm], float)
    out = []
    for oa_i in oas:
        for tilt in tilts:
            for s in signs:
                R_, quat, info = make_orientation(oa_i, tilt, s)
                a = np.asarray(info["approach"], float)
                gp = np.array([cx, cy, gz])
                # 用户指出：pre 离目标太近（只后退 9cm、抬高 2.3cm），
                # 张开的夹爪指头会直接怼到目标上（实测把罐子碰下桌）。
                # 后退到 13cm，且保证 pre 至少比 grasp 高 5cm。
                _BACK = 0.13
                pp = gp - a * _BACK
                if pp[2] < gp[2] + 0.05:
                    pp = np.array([pp[0], pp[1], gp[2] + 0.05])
                qp, ep = _ik_cached(kin, pp, R_, demo, iters=IK_ITERS_COLD)
                if ep > max_pos_err:
                    continue
                qg, eg = _ik_cached(kin, gp, R_, qp, iters=IK_ITERS_COLD)
                if eg > max_pos_err:
                    continue
                # margin 判据原本形同虚设——ik() 把关节硬裁到 qmin+pad，
                # 饱和解的 margin 恒等于 pad(0.02)，永远"刚好达标"。真正该拒的是**贴边**：
                # 贴边 = 求解器本来想越过限位、被裁回来了。
                if _sat_joints(kin, qp) or _sat_joints(kin, qg):
                    continue
                m = min(kin.margin(qp), kin.margin(qg))
                if m < min_margin:
                    continue
                out.append({"arm": arm, "tilt_deg": tilt, "sign": s,
                            "opening_axis": list(oa_i), "margin": round(float(m), 4),
                            "q_pre": qp, "q_grasp": qg, "pre": pp, "grasp": gp,
                            "approach": a, "R": R_, "grasp_tip_z": gz})
                # 性能：单次 Kin.ik ≈0.5 s，全枚举要几百次（实测重判 133 s）。
                # margin 已经 >=0.15 就够好了（AGENTS §3⑪ 建议门限 0.10），直接收工。
                if m >= max(0.15, float(min_margin)):
                    out.sort(key=lambda r: -r["margin"])
                    return out
    # **投放友好**优先——tilt>=65 的侧抓解排前面（低 tilt 在底座上方转运
    # 常无 IK 解），同一档内再按关节余量降序。pre 与 grasp 都走这个顺序，保证一致。
    out.sort(key=lambda r: (float(r.get("tilt_deg") or 0) < 65.0, -float(r["margin"])))
    return out


def choose_arm(target, prefer=None):
    """按"目标在哪一侧 + 该臂有没有可行侧抓解"选臂。

    返回 {"arm": "left"|"right"|None, "side", "margins", "reason"}。
    """
    sols = {a: _side_grasp_solutions(target, a, tilts=(60, 65, 70, 55))
            for a in ("left", "right")}
    feas = {a: (sols[a][0]["margin"] if sols[a] else None) for a in sols}
    side = "left" if float(target["center_world"][0]) >= -0.02 else "right"
    if prefer in ("left", "right") and feas.get(prefer) is not None:
        arm, why = prefer, "指定臂可行"
    elif feas.get(side) is not None and feas[side] >= 0.02:
        arm, why = side, "目标在该臂一侧且 IK 可行"
    else:
        cand = {a: m for a, m in feas.items() if m is not None}
        if not cand:
            return {"arm": None, "side": side, "margins": feas,
                    "reason": "两臂都没有可行的侧抓 IK 解（目标超出工作空间）"}
        arm = max(cand, key=cand.get)
        why = "同侧臂不可行，用另一侧"
    return {"arm": arm, "side": side, "margins": feas, "reason": why,
            "plan": {k: sols[arm][0][k] for k in ("tilt_deg", "sign", "opening_axis",
                                                  "margin", "grasp_tip_z")}}



def pick_arm_for_demo(target, opening_mm=83.0):
    """**只选臂**，不定方式（方式留到三角化之后、用校正过的 xy 再定）。

    用户指出：原来第②步就用头相机那个偏 5 cm 的 xy 去判侧/顶，判废了直接
    `no_feasible_combo` 卡死，连三角化都走不到。这里只回答"哪条臂送 demo 更靠谱"：
    对每条臂在一组 tilt 上解 pre 位 IK，取最小残差比较**可达性**，不看饱和、不看方式。
    """
    zt = float(target["z_top"])
    h = float(target.get("height_m") or 0.0)
    dz = max(PRE_DZ, h + 0.05)
    p_pre = np.array([float(target["center_world"][0]),
                      float(target["center_world"][1]), zt + dz])
    oa = target.get("opening_axis_xy") or [1.0, 0.0]
    oas = [[float(oa[0]), float(oa[1])], [-float(oa[1]), float(oa[0])],
           [1.0, 0.0], [0.0, 1.0], [0.6, -0.8]]
    out = {}
    for arm in ("left", "right"):
        kin = Kin(arm=arm)
        best = (9e9, None, None)
        for t in (0, 20, 30, 40, 50, 55, 60, 65, 70):
            for sgn in (-1, 1):
                try:
                    R, _q, _i = make_orientation(oas[0], t, sgn)
                except Exception:  # noqa: BLE001
                    continue
                for _oa in oas:
                    try:
                        R, _q, _i = make_orientation(_oa, t, sgn)
                        seed = np.array(ARM_DEMO[arm], float)
                        q, ep, er = kin.ik(p_pre, R, seed, iters=250)
                    except Exception:  # noqa: BLE001
                        continue
                    if ep < best[0]:
                        best = (float(ep), t, _oa)
                    if ep <= 0.02:
                        break
                if best[0] <= 0.02:
                    break
            if best[0] <= 0.02:
                break
        out[arm] = {"pos_err": round(best[0], 4) if best[0] < 8 else None,
                    "tilt": best[1], "opening_axis": best[2]}
    # **先按侧别**，再比残差。
    # 原来只看 IK 残差 → 右侧目标被判给左臂（残差更小但构型不合理），
    # 结果左臂要跨身体中线去够右侧目标：pre 可达 ≠ 抓取构型合理，tri 重判时
    # right 侧抓 margin 0.205 反而优于 left 的 0.191（用户当场指出）。
    # 规则：同侧臂可达（pos_err ≤ 0.02）就用同侧；同侧不可行才跨侧。
    x = float(target["center_world"][0])
    home_side = "left" if x >= -0.02 else "right"          # 与 choose_arm 旧规则一致
    other = "right" if home_side == "left" else "left"
    e_home = out[home_side]["pos_err"] if out[home_side]["pos_err"] is not None else 9.9
    e_other = out[other]["pos_err"] if out[other]["pos_err"] is not None else 9.9
    if e_home <= 0.02:
        arm_pick = home_side
        why = f"同侧臂（x={x:+.3f}→{home_side}）可达 err={e_home:.4f}"
    elif e_other <= 0.02:
        arm_pick = other
        why = f"同侧不可达（err={e_home:.4f}），跨侧用 {other}（err={e_other:.4f}）"
    else:
        arm_pick = home_side if e_home <= e_other else other
        why = f"两侧都勉强：{home_side} err={e_home:.4f} / {other} err={e_other:.4f}"
    return {"arm": arm_pick, "per_arm": out, "home_side": home_side, "why": why,
            "note": "只选臂（同侧优先，跨侧仅在同侧不可行时）；侧/顶在三角化之后由 choose_arm_strategy 决定"}

def choose_arm_strategy(target, arm=None, strategy=None, opening_mm=83.0,
                        min_margin=0.02, avoid=None):
    """**联合枚举 (臂, 抓取方式)**，按可行性排序。

    为什么必须联合：抓取方式（顶抓/侧抓）是**技能**，与用哪条臂无关；而可达性
    又与方式强耦合 —— 同一个目标可能"左臂顶抓够不到、右臂侧抓够得到"。
    先定臂再定方式，会把可行组合提前排除掉（可乐罐就是这种：左臂顶抓 IK 无解，
    但它不是臂不够长，而是高圆柱顶抓姿态本身不可行）。

    返回 {"options": [...], "best": {...} | None}
    """
    opts = []
    # ---- 侧抓：看 IK 解与余量 ----
    for a in ("left", "right"):
        try:
            sols = _side_grasp_solutions(target, a, min_margin=min_margin)
        except Exception as exc:  # noqa: BLE001
            opts.append({"arm": a, "strategy": "side", "ok": False, "score": -1.0,
                         "why": f"侧抓求解异常 {type(exc).__name__}"})
            continue
        if sols:
            m = float(sols[0]["margin"])
            _pre = sols[0].get("pre")
            _pz = float(_pre[2]) if _pre is not None else 0.0
            if _pz > PRE_Z_MAX + 0.005:
                opts.append({"arm": a, "strategy": "side", "ok": False, "score": -1.0,
                             "tilt_deg": sols[0].get("tilt_deg"),
                             "why": f"侧抓 pre z={_pz:.3f} 超出可达上限 {PRE_Z_MAX:.2f}"})
            else:
                opts.append({"arm": a, "strategy": "side", "ok": m >= min_margin,
                             "score": m, "tilt_deg": sols[0].get("tilt_deg"),
                             "pre": [round(float(v), 4) for v in sols[0]["pre"]],
                             "grasp": [round(float(v), 4) for v in sols[0]["grasp"]],
                             "why": f"侧抓 IK 可行 margin={m:.3f}"})
        else:
            opts.append({"arm": a, "strategy": "side", "ok": False, "score": -1.0,
                         "why": "侧抓无 IK 解（超出该臂可达）"})
    # 性能：单次 Kin.ik ≈0.5 s，顶抓枚举（10 倾角×2 方向×3 seed×3 轴）要
    # 100 s+。侧抓若已有 margin≥0.15 的解，就**不再枚举顶抓**——多那点余量不值得。
    _side_best = max([float(o.get("score") or -1) for o in opts
                      if o["strategy"] == "side" and o["ok"]] or [-1.0])
    # 这条"侧抓够好就跳过顶抓"的快速返回**绕过了下面的 keep 过滤和
    # "矮物体禁侧抓"规则** —— 矮目标被它判成侧抓后，下探会压到箱面。
    # 矮物体一律不走这个捷径，必须进顶抓枚举 + 规则。
    _h_fast = float(target.get("height_m") or 0.0)
    _low_obj = 0.0 < _h_fast < 0.015
    # 用户规则：**同侧臂优先**。目标靠近哪一侧，就先枚举该侧的顶抓/侧抓；
    # 只有该侧两者都不可行，才换另一侧。不能因为对侧侧抓 margin 好就跳过同侧顶抓。
    _cx = float((target.get("center_world") or [0.0])[0])
    _near = "left" if _cx >= 0 else "right"
    _near_side_ok = any(o["strategy"] == "side" and o["ok"] and o["arm"] == _near
                        for o in opts)
    if _side_best >= 0.15 and not _low_obj and _near_side_ok:
        for a in ("left", "right"):
            opts.append({"arm": a, "strategy": "top", "ok": False, "score": -1.0,
                         "why": f"顶抓跳过：侧抓已有 margin={_side_best:.3f}"})
        ok_opts = [o for o in opts if o["ok"]]
        ok_opts.sort(key=lambda o: (0 if o["arm"] == _near else 1, -o["score"]))
        return {"options": ok_opts + [o for o in opts if not o["ok"]],
                "best": ok_opts[0], "n_ok": len(ok_opts)}
    # ---- 顶抓：看 plan 的 IK 结果与形状可行性 ----
    for a in ("left", "right"):
        # 顶抓也要**换开口轴再试**。点云给的开合轴有噪声，直接用它会让
        # 腕 yaw 顶到限位（实测 right_wrist_yaw 精确卡在 -1.57+0.02）→ 判"顶抓不可行"，
        # 于是一块 28 mm 的泡沫变成四种组合全废。按其垂直方向再解一次，多半就通了。
        _oas = []
        _oa0 = target.get("opening_axis_xy")
        if _oa0:
            _oas.append([float(_oa0[0]), float(_oa0[1])])
            _oas.append([-float(_oa0[1]), float(_oa0[0])])   # 垂直方向
        # 点云给的轴向噪声可达 10°+，直接把腕顶到限位；像侧抓那样再兜几组固定轴向
        _oas += [[1.0, 0.0]]   # 只用 3 组（目标轴/垂直轴/世界x），5 组会让重判慢 2 倍
        pl = None
        for _oa in _oas:
            _t = dict(target)
            _t["opening_axis_xy"] = _oa
            try:
                _p = plan(_t, arm=a)
            except Exception as exc:  # noqa: BLE001
                _p = {"ok": False, "reason": f"求解异常 {type(exc).__name__}"}
            if pl is None or (bool(_p.get("ok")) and not bool(pl.get("ok"))):
                pl = _p
            if bool(_p.get("ok")):
                pl = _p
                break
        if pl is None:
            opts.append({"arm": a, "strategy": "top", "ok": False, "score": -1.0,
                         "why": "顶抓求解异常"})
            continue
        g = pl.get("graspable") or {}
        ik_ok = bool(pl.get("ok"))
        shape_ok = bool(g.get("ok", True))
        marg = 0.0
        for cand in (pl.get("pose_candidates") or []):
            marg = max(marg, float((cand.get("ik") or {}).get("margin") or 0.0))
        # **pre 位姿本身的可达性**也要进判据。
        # 顶抓的 pre 在目标正上方 z_top+dz（高瓶子 dz=height+0.05），实测 160 mm 瓶子
        # pre z=0.782 —— IK 解得出，但臂物理上只到 ~0.655，走 4 个 try 全废。
        _pz_why = None
        _pp = pl.get("pre_pose")
        if _pp and float(_pp[2]) > PRE_Z_MAX + 0.005:
            _pz_why = f"顶抓 pre z={float(_pp[2]):.3f} 超出可达上限 {PRE_Z_MAX:.2f}"
            ik_ok = False
        ok = ik_ok and shape_ok
        why = ("顶抓可行" if ok else
               (_pz_why if _pz_why else
                ("形状不允许顶抓：" + "；".join(g.get("reasons") or [])) if not shape_ok
                else f"顶抓 IK 未通过（{pl.get('reason') or '余量不足'}）"))
        _pv = pl.get("pre_pose")
        opts.append({"arm": a, "strategy": "top", "ok": ok,
                     "score": (marg if ok else -1.0),
                     "pre": ([round(float(v), 4) for v in _pv] if _pv else None),
                     "grasp": ([round(float(v), 4) for v in
                                (target.get("center_world") or [])[:3]]
                               if target.get("center_world") else None),
                     "why": why})

    # ---- 双臂净空（SKILL §2.2，见 INCIDENTS INC-24）----
    # avoid = 另一条臂 park 到 hang 后的占位点（调用方用 stack.HANG 的 FK 算好传进来）。
    # 候选 pre/grasp 离它太近就否掉：空闲臂退开都躲不及，说明这条组合本身不可用。
    if avoid:
        _clear = 0.15
        for _o in opts:
            if not _o.get("ok"):
                continue
            _pts = avoid.get("right" if _o["arm"] == "left" else "left") or []
            _cand = [np.asarray(_o[k], float) for k in ("pre", "grasp") if _o.get(k)]
            if not _cand or not _pts:
                continue
            _dm = min(float(np.linalg.norm(_c - np.asarray(_q, float)))
                      for _c in _cand for _q in _pts)
            if _dm < _clear:
                _o["ok"] = False
                _o["score"] = -1.0
                _o["why"] = (f"与另一条臂 park 位冲突（最小间距 {_dm * 1000:.0f} mm "
                             f"< {_clear * 1000:.0f}）")

    # ---- 过滤调用方的硬性要求 ----
    def keep(o):
        if arm in ("left", "right") and o["arm"] != arm:
            return False
        if strategy in ("top", "side") and o["strategy"] != strategy:
            return False
        return True
    opts = [o for o in opts if keep(o)]
    # 用户要求：**矮物体必须顶抓**。
    # 泡沫只有 28 mm 高时，侧抓的抓取深度受"指尖离台面 ≥12 mm"限制，手指实际上是在
    # 箱面高度横插——实测把爪子插进箱子、把桌子推走。所以：
    #   height < 40 mm ⇒ 侧抓一律判不可行；顶抓不可行就**报告并停**，不许退回侧抓。
    try:
        _h = float(target.get("height_m") or 0.0)
    except Exception:  # noqa: BLE001
        _h = 0.0
    if 0.0 < _h < 0.015 and strategy not in ("side",):
        for o in opts:
            if o["strategy"] == "side" and o["ok"]:
                o["ok"] = False
                o["score"] = -1.0
                o["why"] = f"矮物体({_h*1000:.0f}mm)禁用侧抓：手指会压到箱面/台面"
    ok_opts = [o for o in opts if o["ok"]]
    ok_opts.sort(key=lambda o: -o["score"])
    all_sorted = ok_opts + [o for o in opts if not o["ok"]]
    return {"options": all_sorted, "best": (ok_opts[0] if ok_opts else None),
            "n_ok": len(ok_opts)}


def measure_region(bbox, drop_offset=0.10):
    """像素框 → 世界系的容器中心/尺寸（把框内可见表面反投影）。

    用途：`grasp_place` 需要 container={center,extent,z}；透明托盘检测不出来时，
    人工/模型给一个像素框，这个函数把框内（桌面/容器底面）点云反投影成世界坐标。
    """
    from .perception import grab_head, head_extrinsics
    x0, y0, x1, y1 = [int(v) for v in bbox]
    color, depth, K = grab_head()
    h, w = depth.shape[:2]
    x0, x1 = max(0, x0), min(w, x1)
    y0, y1 = max(0, y0), min(h, y1)
    d = depth[y0:y1, x0:x1].astype(np.float32) / 1000.0
    ys, xs = np.mgrid[y0:y1, x0:x1]
    good = (d > 0.15) & (d < 1.5) & np.isfinite(d)
    if good.sum() < 100:
        return {"ok": False, "reason": f"框内有效深度点太少（{int(good.sum())}）"}
    zs = d[good]; xs = xs[good]; ys = ys[good]
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    pc = np.column_stack([(xs - cx) * zs / fx, (ys - cy) * zs / fy, zs])
    Rwc, twc = head_extrinsics()
    pw = (Rwc @ pc.T).T + twc
    zmed = float(np.median(pw[:, 2]))
    sel = np.abs(pw[:, 2] - zmed) < 0.02          # 只取同一层（容器底面/桌面）
    pw = pw[sel] if sel.sum() > 100 else pw
    cxw, cyw = float(np.median(pw[:, 0])), float(np.median(pw[:, 1]))
    sx = float(np.percentile(pw[:, 0], 95) - np.percentile(pw[:, 0], 5))
    sy = float(np.percentile(pw[:, 1], 95) - np.percentile(pw[:, 1], 5))
    # 框只覆盖盒内底一条窄带时 extent 会缩到 1/3、center 偏 5 cm，
    # 后续 plan_place 沿 -y 探到盒外 → 误判"投放不可达"。这里显式告警。
    _warn = None
    _short = min(sx, sy)
    if _short < 0.06:
        _warn = (f"容器可见面最短边只有 {_short*1000:.0f} mm（<60 mm）：框选可能只覆盖了一部分，"
                 "center/extent 都不可信；请把整块盒内底框进来再喂给 plan_place")
    return {"ok": True, "bbox": [x0, y0, x1, y1], "n": int(len(pw)),
            "center": [round(cxw, 4), round(cyw, 4)],
            "extent": [round(sx, 4), round(sy, 4)],
            "warning": _warn,
            "z": round(zmed + drop_offset, 4), "z_surface": round(zmed, 4),
            "container": {"center": [round(cxw, 4), round(cyw, 4)],
                          "extent": [round(sx, 4), round(sy, 4)],
                          "z": round(zmed + drop_offset, 4)},
            "hint": "把 container 直接喂给 grasp_reach / grasp_place"}


def _ik_any(kin, xyz, seed, tilts=(60, 70, 50, 80, 45), signs=(-1, 1)):
    """在若干 tilt/方向里找一个能到 xyz 的 IK 解（返回 err, q, R）。"""
    best = (9.9, None, None)
    for tilt in tilts:
        for s in signs:
            R_, _, _ = make_orientation([1.0, 0.0], tilt, s)
            q, ep, _ = kin.ik(np.array(xyz, float), R_, seed, iters=500)
            if ep < best[0]:
                best = (ep, q, R_)
    return best


def probe_reachable(container, arm="left", z=None, n=3, max_err=0.012, min_margin=0.03):
    """在容器可见内部按 n×n 网格探 IK，返回**可达子区**而不是单点结论。

    container: {"center":[x,y], "extent":[sx,sy], "z": 投放高度}
              或 {"bbox_xy":[x0,x1,y0,y1], "z":...}
    只试容器中心点就报"不可达"是错的（中心在 -0.65，
    近边内侧 -0.54 可达）。判定必须扫一片、并报出可达边界。
    """
    kin = Kin(arm=arm)
    if "bbox_xy" in container:
        x0, x1, y0, y1 = [float(v) for v in container["bbox_xy"]]
    else:
        cx, cy = [float(v) for v in container["center"]]
        sx, sy = [float(v) for v in container.get("extent", [0.14, 0.14])]
        x0, x1, y0, y1 = cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2
    zz = float(z if z is not None else container.get("z", 0.58))
    demo = np.array(ARM_DEMO[arm], float)
    pts, best = [], None
    for i in range(n):
        for j in range(n):
            fx = 0.5 if n <= 1 else i / (n - 1)
            fy = 0.5 if n <= 1 else j / (n - 1)
            x = x0 + (x1 - x0) * fx
            y = y0 + (y1 - y0) * fy
            ep, q, R_ = _ik_any(kin, [x, y, zz], demo)
            ok = bool(ep <= max_err and q is not None and kin.margin(q) >= min_margin)
            rec = {"xy": [round(x, 3), round(y, 3)], "ok": ok,
                   "err": round(float(ep), 4),
                   "margin": round(float(kin.margin(q)), 3) if q is not None else None}
            if ok and (best is None or rec["margin"] > best["margin"]):
                best = {"xy": [x, y], "q": q, "R": R_, "margin": rec["margin"],
                        "err": rec["err"]}
            pts.append(rec)
    okp = [p for p in pts if p["ok"]]
    out = {"ok": bool(best), "arm": arm, "z": zz, "n_ok": len(okp),
           "n_total": len(pts), "points": pts,
           "reach_y_min": min(p["xy"][1] for p in okp) if okp else None,
           "reach_y_max": max(p["xy"][1] for p in okp) if okp else None}
    cxm, cym = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    if best:
        out["best"] = {"xy": [round(best["xy"][0], 3), round(best["xy"][1], 3)],
                       "margin": round(best["margin"], 3), "err": best["err"]}
        out["center_offset_mm"] = round(float(np.hypot(best["xy"][0] - cxm,
                                                      best["xy"][1] - cym)) * 1000, 1)
    else:
        # 整片都不可达：给出"往机器人方向挪多少"的量化建议
        shift = max(0.0, y1 - (-0.52))
        out["suggest_shift_m"] = round(float(shift), 3)
        out["suggest"] = f"容器最近边 y={y1:.3f}，超出该臂可达（约 -0.52）；往机器人方向挪 {shift*100:.0f} cm 再试"
    return out


def probe_throw(container, arm="left", obj_extent_y=0.08, rim_z=None,
                z_clear_min=0.035, z_clear_max=0.18, target_frac=0.85, n_x=3,
                max_err=0.012, tilts=(60, 70, 50), iters=180):
    """「扔进去」可达性：**不要求指尖进入容器内部**，只要求手里那条东西能越过盒内前壁。

    两个关键修正：
    1. 旧 `probe_reachable` 在**固定 z** 上探、只在 container footprint 内取点、按 margin 排序。
       实测可达深度和高度强相关：x≈±0.1 处 `最深 y ≈ z − 1.10`（z=0.55→y−0.53，z=0.64→y−0.56，
       两臂对称）。所以"这个高度到不了盒子中心" ≠ "盒子够不着"——抬高了就能更往里伸。
    2. 判据从"指尖能否到容器中心"改成**物体越过内前壁后落在盒口内的比例**：
       `frac = 0.5 + 越沿量 / 物体沿 y 的边长`（夹在物体中心时）。
       旧逻辑选出的点正好压在盒沿上（frac=0.5），一半在里一半在外，所以船弹出去掉丢了。

    策略：给定目标比例 target_frac（默认 0.85），沿 z **升序二分**找"能达到该比例的**最低**高度"
    —— 尽量低放，减少自由落体导致的弹跳。
    返回 best = {xy, z_drop, inside_frac, crossed_mm, margin, err}
    """
    kin = Kin(arm=arm)
    if "bbox_xy" in container:
        x0, x1, y0, y1 = [float(v) for v in container["bbox_xy"]]
    else:
        cx, cy = [float(v) for v in container["center"]]
        sx, sy = [float(v) for v in container.get("extent", [0.14, 0.14])]
        x0, x1, y0, y1 = cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2
    rim_y = y1                                     # 盒内前壁（朝机器人一侧）
    if rim_z is None:
        rim_z = float(container.get("rim_z", float(container.get("z", 0.56)) - 0.055))
    rim_z = float(rim_z)
    ext = max(0.02, float(obj_extent_y))
    demo = np.array(ARM_DEMO[arm], float)
    xs = np.linspace(x0 + 0.012, x1 - 0.012, max(1, n_x))

    def ik_at(x, y, z):
        # 注意：**先挑"可行的"，再挑"残差小的"**。
        # 之前只保留残差最小的那一个解再判饱和：如果最小残差解正好贴限位，
        # 就直接判不可达，把其它倾角下真正可行的解丢掉了（投放探针因此整片报"不可达"）。
        best_bad, bad_q, bad_R = 9.9, None, None
        for t in tilts:
            for sg in (-1, 1):
                Rt, _, _ = make_orientation([1.0, 0.0], t, sg)
                qq, ee, _ = kin.ik(np.array([x, y, z], float), Rt, demo, iters=iters)
                ee = float(np.atleast_1d(ee)[0])
                if ee <= max_err and qq is not None and not _sat_joints(kin, qq):
                    return ee, qq, Rt, True
                if ee < best_bad:
                    best_bad, bad_q, bad_R = ee, qq, Rt
        return best_bad, bad_q, bad_R, False

    def lowest_z(x, y):
        """在 [rim+zmin, rim+zmax] 里从低到高找**能到 y 的最低 z**（低放更稳，不能到返回 None）。

        旧实现先要求**最高档** z 可达再二分：可"够得着"的高度区间是有限的，最高档往往正好
        超出臂的可达高度，于是一个点都不试、整片报"不可达"。改成自下而上扫，命中即返回。
        """
        zs = np.arange(rim_z + z_clear_min, rim_z + z_clear_max + 1e-9, 0.01)
        for z in zs:
            ep, q, R_, ok = ik_at(x, y, float(z))
            if ok:
                return float(z), ep, q, R_
        return None

    pts = []
    for frac_try in (target_frac, 0.78, 0.70, 0.62, 0.55):
        y_need = rim_y - (frac_try - 0.5) * ext          # 达到该比例所需的 y
        for x in xs:
            got = lowest_z(float(x), float(y_need))
            if got is None:
                pts.append({"xy": [round(float(x), 3), round(float(y_need), 3)],
                            "ok": False, "frac_target": frac_try})
                continue
            z, ep, q, R_ = got
            crossed = rim_y - float(y_need)
            frac = float(np.clip(0.5 + crossed / ext, 0.0, 1.0))
            rec = {"xy": [round(float(x), 3), round(float(y_need), 3)],
                   "ok": True, "frac_target": frac_try, "z_drop": round(float(z), 4),
                   "inside_frac": round(frac, 3),
                   "crossed_mm": round(crossed * 1000, 1),
                   "err": round(float(ep), 4),
                   "drop_height_mm": round((z - rim_z) * 1000, 1),
                   "margin": round(float(kin.margin(q)), 3)}
            pts.append(rec)
        good = [p_ for p_ in pts if p_.get("ok") and p_["frac_target"] == frac_try]
        if good:
            good.sort(key=lambda p_: (p_["z_drop"], -p_["margin"]))
            best = dict(good[0], q=q, R=R_)
            return {"ok": True, "arm": arm, "rim_z": round(rim_z, 4),
                    "rim_inner_y": round(rim_y, 4), "obj_extent_y": ext,
                    "best": {k: best[k] for k in ("xy", "z_drop", "inside_frac", "crossed_mm",
                                                  "err", "drop_height_mm", "margin")},
                    "q_drop": best["q"], "R_drop": best["R"],
                    "achieved_frac_target": frac_try, "pts": pts}
    return {"ok": False, "arm": arm, "rim_z": round(rim_z, 4),
            "rim_inner_y": round(rim_y, 4), "obj_extent_y": ext, "pts": pts,
            "suggest": "沿 -y 连 55% 越沿都做不到：把盒子往机器人方向挪，或降低盒壁"}


def _best_z_high(kin, xy, z_from, z_to, min_margin=0.02):
    """在同一个 xy 上，从 z_from 往下找一个高位可解点（高位横移不能超出可达范围）。"""
    for z in np.arange(z_from, z_to, -0.01):
        ep, q, _ = _ik_any(kin, [xy[0], xy[1], float(z)], np.array(ARM_DEMO[kin.arm], float))
        if ep <= 0.012 and q is not None and not _sat_joints(kin, q):
            return float(z)
    return None


def plan_place(container, arm="auto", z_high=None, drop_lift=0.12,
               mode="throw", obj_extent_y=0.08, rim_z=None):
    """给定容器，选臂 + 选落点 + 高位路径高度。不动臂。

    mode="throw"（默认，起）：按"物体越过盒内前壁的比例"选点，
        不要求指尖进入容器内部；
    mode="center"：旧行为（probe_reachable，按 margin 选 container 内部可达点）。
    """
    arms = [arm] if arm in ("left", "right") else ["left", "right"]
    # 容器尺寸合理性：extent 太小 → 投放探针会跑到盒外，得出假的"不可达"
    _cw = None
    try:
        _ext = [float(v) for v in (container.get("extent") or [])] if isinstance(container, dict) else []
        if _ext and min(_ext) < 0.06:
            _cw = (f"容器 extent 最短边仅 {min(_ext)*1000:.0f} mm（<60 mm）：测量偏小会让"
                   "投放探针沿 -y 找到盒外点，得出假的不可达；请重新框整盒内底。")
    except Exception:  # noqa: BLE001
        _cw = None
    if mode == "throw":
        tcands = []
        for a in arms:
            pr = probe_throw(container, a, obj_extent_y=obj_extent_y, rim_z=rim_z)
            if pr.get("ok"):
                tcands.append((pr["best"]["inside_frac"], pr["best"]["margin"] or 0.0, a, pr))
        if not tcands:
            pr = probe_throw(container, arms[0], obj_extent_y=obj_extent_y, rim_z=rim_z)
            return {"ok": False, "mode": "throw",
                    "reason": "两臂都扔不进去（沿 -y 没有可达点）", "probe": pr}
        tcands.sort(key=lambda t: (-t[0], -t[1]))
        frac, m, a, pr = tcands[0]
        zd = float(pr["best"]["z_drop"])
        kin_a = Kin(arm=a)
        zh = float(z_high) if z_high is not None else None
        if zh is None:
            zh = _best_z_high(kin_a, pr["best"]["xy"], zd + drop_lift, zd + 0.03)
        if zh is None:                       # 连高位都解不出：直接用 z_drop 横移
            zh = zd + 0.03
        return {"ok": True, "arm": a, "mode": "throw",
                "drop_xy": pr["best"]["xy"], "z_drop": zd, "z_high": zh,
                "margin": m, "inside_frac": frac,
                "crossed_mm": pr["best"]["crossed_mm"],
                "rim_z": pr["rim_z"], "rim_inner_y": pr["rim_inner_y"],
                "reach_y_range": [pr["best"]["xy"][1], pr["best"]["xy"][1]],
                **({"container_warning": _cw} if _cw else {}),
                "probe": pr}

    cands = []
    for a in arms:
        pr = probe_reachable(container, a)
        if pr.get("ok"):
            cands.append((pr["best"]["margin"], a, pr))
    if not cands:
        pr = probe_reachable(container, arms[0])
        return {"ok": False, "reason": "两臂都到不了容器的可见内部", "probe": pr}
    cands.sort(key=lambda t: -t[0])
    m, a, pr = cands[0]
    zd = float(pr["z"])
    zh = float(z_high if z_high is not None else zd + drop_lift)
    return {"ok": True, "arm": a, "drop_xy": pr["best"]["xy"], "z_drop": zd,
            "z_high": zh, "margin": pr["best"]["margin"],
            "reach_y_range": [pr.get("reach_y_min"), pr.get("reach_y_max")],
            "center_offset_mm": pr.get("center_offset_mm"),
            **({"container_warning": _cw} if _cw else {}), "probe": pr}


def place(container, arm="auto", dry_run=False, settle=0.5,
          mode="throw", obj_extent_y=0.08, rim_z=None):
    """把**当前夹着的东西**放进容器：可达落点 + 高位抬升/横移/下落/抬回。

    mode="throw"（默认）：扔进去——按"物体越过盒内前壁的比例"选点，落到盒口内就松手；
    mode="center"：旧行为（指尖进容器内部的 margin 最大点）。

    手里必须已经夹着东西（开度 10~82 mm），否则直接拒绝。
    """
    rep = {"mode": "place"}
    pl = plan_place(container, arm, mode=mode, obj_extent_y=obj_extent_y, rim_z=rim_z)
    rep["plan"] = {k: pl[k] for k in ("ok", "arm", "drop_xy", "z_drop", "z_high",
                                      "margin", "reach_y_range", "reason", "mode",
                                      "inside_frac", "crossed_mm", "rim_z")
                   if k in pl}
    if not pl.get("ok"):
        rep.update({"ok": False, "reason": pl.get("reason", "place 无解"),
                    "probe": pl.get("probe")})
        return rep
    if dry_run:
        rep.update({"ok": True, "dry_run": True})
        return rep
    a = pl["arm"]
    kin = Kin(arm=a)
    gkey = ARM_GRIP_KEY[a]
    st = state()
    held = float(st.get(gkey) or 0.0)
    rep["held_before"] = held
    if not (10.0 < held < 82.0):
        rep.update({"ok": False, "reason": f"手里没夹东西（{held:.1f} mm）"})
        return rep
    cur = kin.fk(st[a])[0]
    steps = []
    z_hi = float(pl["z_high"])
    e1, q1, R1 = _ik_any(kin, [cur[0], cur[1], z_hi], st[a])
    while e1 > 0.02 and z_hi > pl["z_drop"] + 0.03:      # 高位够不着就往下降一点
        z_hi -= 0.01
        e1, q1, R1 = _ik_any(kin, [cur[0], cur[1], z_hi], st[a])
    if e1 > 0.02:
        rep.update({"ok": False, "reason": f"抬到高位 IK 失败 {e1:.3f}"})
        return rep
    pl["z_high"] = z_hi
    # 轻/滑目标在快速抬升时会从指间滑落 → 抬升/横移放慢，加速度减半。
    call({"cmd": "jpath", "arm": a, "q": q1.tolist(), "dur": 12.0, "label": "place_high"})
    steps.append({"step": " lift", "err": round(float(e1), 4)})
    z_hi = float(pl["z_high"])
    e2, q2, R2 = _ik_any(kin, [pl["drop_xy"][0], pl["drop_xy"][1], z_hi], q1)
    while e2 > 0.02 and z_hi > pl["z_drop"] + 0.03:
        z_hi -= 0.01
        e2, q2, R2 = _ik_any(kin, [pl["drop_xy"][0], pl["drop_xy"][1], z_hi], q1)
    if e2 > 0.02:
        rep.update({"ok": False, "reason": f"高位横移 IK 失败 {e2:.3f}", "steps": steps})
        return rep
    pl["z_high"] = z_hi
    call({"cmd": "jpath", "arm": a, "q": q2.tolist(), "dur": 10.0, "label": "place_move"})
    steps.append({"step": "traverse", "err": round(float(e2), 4)})
    e3, q3, _ = _ik_any(kin, [pl["drop_xy"][0], pl["drop_xy"][1], pl["z_drop"]], q2)
    if e3 > 0.02:
        rep.update({"ok": False, "reason": f"下落 IK 失败 {e3:.3f}", "steps": steps})
        return rep
    call({"cmd": "jpath", "arm": a, "q": q3.tolist(), "dur": 5.0, "label": "place_drop"})
    steps.append({"step": "drop", "err": round(float(e3), 4)})
    time.sleep(0.3)
    op = open_gripper(0.88, arm=a)
    steps.append({"step": "open", "opening_mm": op.get("opening_mm")})
    time.sleep(settle)
    e4, q4, _ = _ik_any(kin, [pl["drop_xy"][0], pl["drop_xy"][1], pl["z_high"]], q3)
    if e4 < 0.02:
        call({"cmd": "jpath", "arm": a, "q": q4.tolist(), "dur": 5.0, "label": "place_high2"})
        steps.append({"step": "back_high", "err": round(float(e4), 4)})
    # （用户要求）：投放后**先竖直抬手、再水平后撤**，最后才回 demo。
    # 松手瞬间指尖还在盒沿/盒内物上方，直接 goto demo 的关节插值会横扫过去碰到别的东西。
    try:
        _q_now = np.array(state()[a], float)
        _p_now, _R_now = kin.fk(_q_now)
        _z_safe = max(SAFE_TRAVEL_Z, float(_p_now[2]))
        _q_up, _e_up, _ = kin.ik([float(_p_now[0]), float(_p_now[1]), _z_safe],
                                 _R_now, _q_now, iters=250)
        if _e_up <= 0.02:
            call({"cmd": "jpath", "arm": a, "q": _q_up.tolist(), "dur": 5.0,
                  "label": "place_lift_safe"})
            steps.append({"step": "lift_safe", "err": round(float(_e_up), 4)})
            time.sleep(0.3)
            # ② 在安全 z 上沿 +y（朝机器人）后撤 100 mm，离开盒口/盒内物上方
            _q_mid = np.array(state()[a], float)
            _p2, _R2 = kin.fk(_q_mid)
            _q_back, _e_back, _ = kin.ik([float(_p2[0]), float(_p2[1]) + 0.10, float(_p2[2])],
                                         _R2, _q_mid, iters=250)
            if _e_back <= 0.02:
                call({"cmd": "jpath", "arm": a, "q": _q_back.tolist(), "dur": 4.0,
                      "label": "place_retreat"})
                steps.append({"step": "retreat", "err": round(float(_e_back), 4)})
            else:
                steps.append({"step": "retreat", "skipped": f"IK {_e_back:.3f}"})
        else:
            steps.append({"step": "lift_safe", "skipped": f"IK {_e_up:.3f}"})
    except Exception as exc:      # noqa: BLE001
        steps.append({"step": "lift_safe", "error": str(exc)})
    call({"cmd": "goto", "arm": a, "q": ARM_DEMO[a], "tol": 0.03, "timeout": 60})
    steps.append({"step": "demo"})
    rep.update({"ok": True, "steps": steps, "arm": a,
                "drop_xy": pl["drop_xy"], "z_drop": pl["z_drop"]})
    if "inside_frac" in pl:
        rep["inside_frac"] = pl["inside_frac"]
        rep["crossed_mm"] = pl.get("crossed_mm")
    return rep


def place_on_block(base_xy, z_base, offset_m, arm="left", gap_m=0.004,
                   hover_m=0.05, dry_run=False, hover_only=False):
    """把**手里夹着的方块**摞到 `z_base`（下层顶面）上；全程关节通道直线。

    `offset_m` = tip_z − 方块底面，抓取时实测：
        offset = height_m − (z_top − grasp_check.tip_z)
    **必须传实测值**，不要用旧常量（旧脚本写死 64 mm 正是 §1 点名的流程外做法）。

    顺序（同 §2.3/§2.5）：竖直抬到安全高度 → 同高平移 → 竖直下落到
    底面距下层顶面 gap → 低力松爪 → 竖直抬 → 后撤。下落段用 `_jpath_until`
    的接触判据（压不动就停），碰到就退 8 mm 再松爪，不硬压。
    """
    ensure_running()
    arm = "left" if arm == "left" else "right"
    kin = Kin(arm=arm)
    q0 = np.asarray(state()[arm], float)
    p0, R0 = kin.fk(q0)
    held0 = float(state().get(ARM_GRIP_KEY[arm]) or 0.0)
    bx, by = float(base_xy[0]), float(base_xy[1])
    zt = float(z_base)
    rep = {"arm": arm, "held_before_mm": round(held0, 2),
           "base_xy": [round(bx, 4), round(by, 4)], "z_base": round(zt, 4),
           "offset_m": round(float(offset_m), 4), "gap_mm": round(gap_m * 1000, 1),
           "tip_start": [round(float(v), 4) for v in p0], "steps": []}
    if not (15.0 < held0 < 82.0):
        rep.update(ok=False, reason=f"手里没东西（开度 {held0:.1f} mm）")
        return rep
    # 转运高度：**从 z_hi 起每 2 cm 往下一档**，取第一个“底座上方有 IK 解”的高度。
    # 抓取构型 tilt=60 时，右臂在 z=0.61 够不到底座上方 (0.010,-0.341)，
    # move_above IK 残差 43 mm → 投放直接失败；同一动作在低 3 cm 处 ik 只有几 mm。
    # 注意每段仍然是纯竖直/纯水平：先在**当前 xy 竖直**升/降到转运高度，再水平移过去。
    z_rel = zt + float(offset_m) + gap_m
    z_hi = zt + float(offset_m) + max(float(hover_m), 0.03)
    # 下限从 +3 cm 放到 +1 cm、步长 1 cm —— tilt=60 的构型在底座上方
    # 常连 +3 cm 都无解（现场 0.596~0.616 全灭），而块底离底座 1 cm 转运仍然安全。
    z_min = zt + float(offset_m) + 0.01
    z_move, q_move, move_tries = None, None, []
    z_try = z_hi
    while z_try >= z_min - 1e-6:
        q_try, e_try, _ = kin.ik([bx, by, z_try], R0, q0, iters=400)
        move_tries.append({"z": round(float(z_try), 3),
                           "ik_mm": round(float(e_try) * 1000.0, 1)})
        if e_try <= 0.015:
            z_move, q_move = float(z_try), q_try
            break
        z_try -= 0.01
    rep["move_tries"] = move_tries
    if z_move is None:
        rep.update(ok=False,
                   reason=(f"move_above 不可达：底座上方 z∈[{z_min:.3f},{z_hi:.3f}] 全部无 IK 解"
                           "（先竖直、后水平；不允许斜线）"))
        return rep
    rep["z_move"] = round(z_move, 3)
    pts = [("set_transit_z", [p0[0], p0[1], z_move], 4),
           ("move_above", [bx, by, z_move], 8),
           ("lower", [bx, by, z_rel], 8)]
    if dry_run:
        for name, p, _ in pts:
            q, ep, _ = kin.ik(np.array(p, float), R0, q0, iters=400)
            rep["steps"].append({"label": name, "target": [round(v, 4) for v in p],
                                 "ik_mm": round(float(ep) * 1000, 1), "dry": True})
        rep["ok"] = all(s["ik_mm"] <= 15 for s in rep["steps"])
        return rep
    for name, p, chunks in pts:
        p = np.asarray(p, float)
        q, ep, _ = kin.ik(p, R0, q0, iters=400)
        if ep > 0.015:
            rep.update(ok=False, reason=f"{name}: IK 残差 {ep * 1000:.0f} mm")
            return rep
        qu, tip, d, ad = _jpath_until(kin, R0, arm, q, p, chunks=chunks, rounds=2)
        contact = bool(_LAST_DESCEND.get("contact"))
        rep["steps"].append({"label": name, "target": [round(v, 4) for v in p],
                             "tip": [round(float(v), 4) for v in tip],
                             "err_mm": round(float(d) * 1000, 1),
                             "ik_mm": round(float(ep) * 1000, 1),
                             "adapted_mm": round(float(ad) * 1000, 1),
                             "contact": contact})
        q0 = np.asarray(state()[arm], float)
        if contact:
            p2, R2 = kin.fk(q0)
            up = np.array([p2[0], p2[1], p2[2] + 0.008])
            q3, ep3, _ = kin.ik(up, R2, q0, iters=300)
            if ep3 <= 0.02:
                _jpath_until(kin, R2, arm, q3, up, chunks=3, rounds=1)
            rep["steps"][-1]["backoff_mm"] = 8.0
            break
        if name == "lower" and d > 0.02:
            rep.update(ok=False, reason=f"下落到位差 {d * 1000:.0f} mm")
            return rep
    if hover_only:
        # 用户要求：先**悬停在底座正上方不松爪**，交给第三视角测“手里方块 vs 底座”
        # 的偏差，再按修正后的 xy 投放一次。这里只走 抬+移到上方，不下降、不合爪/松爪。
        rep["hover_only"] = True
        rep["ok"] = True
        return rep
    rep["release"] = open_gripper(0.95, arm=arm)
    time.sleep(0.8)
    rep["held_after_mm"] = round(float(state().get(ARM_GRIP_KEY[arm]) or 0.0), 2)
    # （用户要求，SKILL §0.4）：松爪后**先竖直抬到可达安全高度，再同高后撤**，
    # 不许一边横移一边下降。旧代码只抬 80 mm 就交给 goto demo，指尖从方块顶扫过去，
    # 把已放置的目标扫倒（INC-21）。
    q4 = np.asarray(state()[arm], float)
    p4, R4 = kin.fk(q4)
    z_try = max(SAFE_TRAVEL_Z, float(p4[2]))
    z_lo = max(float(p4[2]) + 0.03, 0.55)
    q5, z_lift, lift_tries = None, float(p4[2]), []
    while z_try >= z_lo - 1e-6:
        q_try, e_try, _ = kin.ik([float(p4[0]), float(p4[1]), z_try], R4, q4, iters=300)
        lift_tries.append({"z": round(float(z_try), 3), "ik_err": round(float(e_try), 4)})
        if e_try <= 0.02:
            q5, z_lift = q_try, float(z_try)
            break
        z_try -= 0.02
    rep["lift_tries"] = lift_tries
    if q5 is not None:
        call({"cmd": "jpath", "arm": arm, "q": q5.tolist(), "dur": 4.0,
              "label": "place_block_lift"})
        time.sleep(0.4)
    p5 = kin.fk(np.asarray(state()[arm], float))[0]
    rep["lifted_tip"] = [round(float(v), 4) for v in p5]
    ok_lift = bool(q5 is not None and float(p5[2]) >= z_lift - 0.01)
    rep["lift_z"] = round(z_lift, 3)
    if ok_lift:
        ok_clear, clear = _clear_back(kin, arm, dy=DEFAULT_CLEAR_DY,
                                      label="place_block_clear")
    else:
        ok_clear, clear = False, {"skipped": "竖直抬高未完成"}
    rep["clear"] = clear
    rep["ok"] = bool((rep["held_after_mm"] > 60.0 or rep["held_after_mm"] < 15.0)
                     and ok_lift and ok_clear)
    if not (ok_lift and ok_clear):
        rep["reason"] = (f"投放已松爪，但收手没走完（lift={ok_lift} clear={ok_clear}）："
                         "停在当前高度，不 goto demo / 不水平移动")
        return rep
    # 收手三步之三（SKILL §0.4）：水平移开之后**回 demo 观察位**。
    # 用户指出：旧版只做到“抬+移开”就返回，臂悬在工作区上方；
    # 下一轮 demo 只动“被选中的那条臂”，另一条就一直不归位。这里补上，
    # 并且**先抬后撤再 demo**，路径净空（demo 在桌沿之后）。
    try:
        rep["demo"] = home(hang=False, arms=(arm,)).get("goto_demo", {}).get(arm)
    except Exception as exc:      # noqa: BLE001
        rep["demo_error"] = f"{type(exc).__name__}: {exc}"
    p6 = kin.fk(np.asarray(state()[arm], float))[0]
    rep["demo_tip"] = [round(float(v), 4) for v in p6]
    return rep


def _extent_along(target, axis):
    """物体沿某个水平方向的投影宽度（用长/短边 + 长轴方向算包络）。"""
    L = float(target.get("extent_long_m") or 0.0) or float(target.get("extent_short_m") or 0.04)
    S = float(target.get("extent_short_m") or 0.0) or L
    la = target.get("long_axis_xy")
    if la is None:
        return max(L, S)
    la = np.asarray(la, float)
    n = float(np.hypot(la[0], la[1])) or 1.0
    la = la / n
    sa = np.array([-la[1], la[0]])
    ax = np.asarray(axis, float)
    ax = ax / (float(np.hypot(ax[0], ax[1])) or 1.0)
    return float(L * abs(float(ax @ la)) + S * abs(float(ax @ sa)))


def _arm_pose_sane(kin, arm, table_z=0.4425, clear=0.06):
    """诊断用：臂是否已在"干净姿态"（指尖高出桌面 clear 米）。

    注意：**不再用它来跳过 demo**。回 demo 是硬要求，
    这里只把结果记进报告，便于回溯"这次是在什么姿态下出发的"。
    """
    p, _ = kin.fk(np.array(state()[arm], float))
    return bool(float(p[2]) > table_z + clear), np.round(p, 4).tolist()


def _retreat_up(kin, arm, R=None, dz=0.12, q_seed=None):
    """失败时**先竖直抬离桌面**再返回，绝不让臂贴着桌面直接扫回 demo。

    侧抓失败后臂停在低位抓取点，随后任何回 demo 的动作都是关节空间直线，指尖会从
    桌面上方横着扫过去（见 INC-07 / INC-21）。这里先沿 +z 抬 dz 再走。
    """
    try:
        st = start()
        q_cur = np.array(q_seed if q_seed is not None else st[arm], float)
        p0 = kin.fk(q_cur)[0]
        Rr = R if R is not None else kin.fk(q_cur)[1]
        lifted = False
        for z_add in (dz, dz * 0.6, dz * 0.3):
            tgt = np.array([p0[0], p0[1], p0[2] + z_add], float)
            q, ep, _ = kin.ik(tgt, Rr, q_cur, iters=250)
            if ep <= 0.02:
                call({"cmd": "jpath", "arm": arm, "q": q.tolist(),
                      "dur": 4.0, "label": "retreat_up"})
                time.sleep(0.3)
                lifted = True
                break
        if not lifted:      # 连竖直抬都不行：至少把夹爪张开，避免勾住东西
            try:
                open_gripper(0.88, arm=arm)
            except Exception:  # noqa: BLE001
                pass
        return {"ok": lifted, "tip_before": np.round(p0, 4).tolist()}
    except Exception as exc:  # noqa: BLE001
        return {"ok": False, "error": f"{type(exc).__name__}: {exc}"}


def grasp_side_arm(target, arm, img_dir=None, dry_run=False, open_u=1.0,
                   force_thr=0.9, lift_steps=(0.04, 0.09), settle=1.5,
                   home_before=True, min_margin=0.02, max_pos_err=0.008,
                   vision="none", uv_hint=None,
                   stop_at_pre=False):
    """单臂侧抓完整流程：demo → 开爪 → pre → 下探 → 力反馈合爪 → 竖直抬升验证。

    ⚠️ **回 demo 不能省**（用户明确要求；也是 固化的约定）：
    抓取前的 demo 让臂从"干净起点"出发，避免带着上一个动作的别扭姿态直接下探。
    实测 demo 一步要 14~20 s，曾试过 skip_demo 开关来提速，**已按用户要求删除**。
    提速只能从 IK 轮数/缓存这类不改变动作语义的地方拿。
    """
    t_start = time.time()
    rep = {"arm": arm, "mode": "side", "steps": [], "timing": {}}
    try:
        st = start()
        rep["start"] = {"state": st.get("state"), "bridge": st.get("bridge_mode")}
    except Exception as exc:  # noqa: BLE001
        rep.update({"ok": False, "reason": f"motion service not ready: {exc}"})
        return rep
    t0 = time.time()
    sols = _side_grasp_solutions(target, arm, min_margin=min_margin, max_pos_err=max_pos_err)
    rep["timing"]["plan_s"] = round(time.time() - t0, 2)
    if not sols:
        rep.update({"ok": False,
                    "reason": "侧抓无 IK 解：目标可能超出该臂可达范围（先摇臂或换臂）"})
        return rep
    sol = sols[0]
    rep["plan"] = {"tilt_deg": sol["tilt_deg"], "sign": sol["sign"],
                   "opening_axis": sol["opening_axis"], "margin": sol["margin"],
                   "pre": np.round(sol["pre"], 4).tolist(),
                   "grasp": np.round(sol["grasp"], 4).tolist(),
                   "grasp_tip_z": round(sol["grasp_tip_z"], 4)}
    if dry_run:
        rep.update({"ok": True, "dry_run": True})
        return rep
    kin = Kin(arm=arm)
    gkey = ARM_GRIP_KEY[arm]
    if home_before:
        t0 = time.time()
        _sane, tip_now = _arm_pose_sane(kin, arm)
        # ★ 回 demo 之前**必须先竖直抬到安全高度**。
        # goto 是关节空间插值，从抓取位到 demo 的 j1/j4/j5 变化可达 60~100°，
        # 末端会画大弧横扫 —— 实测把纸箱撞歪（z_table 从 0.506 变 0.546）。
        try:
            if tip_now is not None and float(tip_now[2]) < SAFE_TRAVEL_Z:
                rep["safe_lift"] = _jpath_move(
                    [0.0, 0.0, SAFE_TRAVEL_Z - float(tip_now[2])],
                    3.0, "safe_lift", arm=arm)
        except Exception as exc:  # noqa: BLE001
            rep["safe_lift"] = {"error": f"{type(exc).__name__}: {exc}"}
        rep["demo"] = call({"cmd": "goto", "arm": arm, "q": ARM_DEMO[arm],
                            "tol": 0.03, "timeout": 60})
        rep["demo"]["tip_before"] = tip_now
        rep["demo"]["pose_was_sane"] = _sane
        rep["steps"].append("demo")
        rep["timing"]["demo_s"] = round(time.time() - t0, 2)
    t0 = time.time()
    # **每次新 grasp 都重新开爪并回读实际开度**。
    # 旧逻辑"缓存开度 ≥60 mm 就直接复用"在上一轮 close 后 state 仍旧时会让夹爪
    # 闭着下探（现场出现过闭爪硬怼）。任何情况下不允许"以为已开"就下探。
    _need_mm = min(78.0, _extent_along(target, sol["opening_axis"][:2]) * 1000.0 + 6.0)
    op = open_gripper(open_u, arm=arm)
    time.sleep(0.2)
    _mm0 = (state() or {}).get(ARM_GRIP_KEY[arm])
    try:
        _mm_open = float(op.get("opening_mm") if op.get("opening_mm") is not None else (_mm0 or 0.0))
    except (TypeError, ValueError):
        _mm_open = 0.0
    if _mm_open < _need_mm:                    # 给夹爪一次重开的机会
        op = open_gripper(open_u, arm=arm)
        time.sleep(0.3)
        _mm0 = (state() or {}).get(ARM_GRIP_KEY[arm])
        try:
            _mm_open = float(op.get("opening_mm") if op.get("opening_mm") is not None else (_mm0 or 0.0))
        except (TypeError, ValueError):
            _mm_open = 0.0
    rep["open"] = {"opening_mm": round(_mm_open, 2), "required_mm": round(_need_mm, 1),
                   "aborted": op.get("aborted"), "forced": True}
    rep["steps"].append("open")
    rep["timing"]["open_s"] = round(time.time() - t0, 2)
    if not op.get("opened") or _mm_open < _need_mm:
        rep.update({"ok": False,
                    "reason": f"夹爪未张开/不足：实测 {_mm_open:.1f} mm < 需要 {_need_mm:.1f} mm，禁止下探"})
        return rep
    if not op.get("opened"):
        rep.update({"ok": False, "reason": f"夹爪张不到位：{op.get('aborted')}"})
        return rep
    # ---- pre ----
    t0 = time.time()
    q_used, tip, d, adapted = _jpath_until(kin, sol["R"], arm, sol["q_pre"], sol["pre"], chunks=1)
    rep["timing"]["pre_s"] = round(time.time() - t0, 2)
    rep["pre"] = {"tip": np.round(tip, 4).tolist(), "err_m": round(d, 4),
                  "adapted_m": round(adapted, 4),
                  "finger_low_z": round(float(tip[2]) - FINGER_TIP_DROP, 4)}
    rep["steps"].append("pre")
    # 末端 DA 深度探针：**纯观察**，不参与任何判定、不影响运动。
    # 默认常开（LITE_DA_PROBE=0 关闭），每次给一张 RGB+深度的拼图。
    if os.environ.get("LITE_DA_PROBE", "1") != "0":
        rep.setdefault("da_probes", []).append(_da_probe("pre", arm, img_dir))
    if d > 0.02:
        rep["retreat"] = _retreat_up(kin, arm, sol["R"], q_seed=state()[arm])
        rep.update({"ok": False, "reason": f"pre 未到位（{d * 1000:.0f} mm），目标可能超出可达范围"})
        return rep
    # ---- 停在 pre（供外部给 uv 用）：拍一张 pre 位腕图返回，不动臂 ----
    if stop_at_pre:
        rep["stopped_at_pre"] = True
        try:
            fr = wrist_freeze(img_dir, "side_pre", arm=arm)
            rep["image"] = fr.get("image")
            rep["gripper_px"] = gripper_center_px(fr.get("img"))
            rep["z_plane"] = float(target["z_top"])
            rep["next"] = ("请 dsh 看 image 给出目标中心像素 uv，然后带 vision='cloud' + "
                           "uv=[u,v] 再调一次 grasp_execute（prefer 仍可为 auto）")
        except Exception as exc:  # noqa: BLE001
            rep["image_error"] = f"{type(exc).__name__}: {exc}"
        rep["ok"] = True
        return rep
    # ---- pre 位视觉居中（与顶抓同等的技能；补齐）----
    _vision_abort = None
    if vision in ("cloud", "board", "tri") and uv_hint and img_dir is not None:
        try:
            # ===== 重写：换测量基准 + 修"自洽盲走"（可乐罐事故后）=====
            # 图像复盘（run_1795148030 的 side_vision0/1/2）：
            #   vision0 罐心 u=489（夹爪中轴 683）→ 实测 lateral=77 mm（**这个测量是对的**）
            #   vision1 走完 77 mm 后罐心 u=661 → 已经**正对夹爪**，本该就此下探
            #   vision2 又走 79 mm → 罐心 u=800，罐子被左指扫倒
            # 根因不是测量错，是**循环每轮复用同一个 uv**：腕相机是 eye-in-hand，
            # 臂走多少，同一个像素读出来的世界点就走多少 → lateral 恒 77→79→77，
            # |lateral| 永远不为 0，于是三轮朝同一方向盲走 18 cm。
            # 新逻辑：**世界点只解一次**，之后按这个固定世界目标算残余 → 单调递减，
            # 再加一条"发出去没明显下降就停手"的保护，物理上不可能再盲走。
            # 测量基准同时可切：bbox（双边+已知宽度，不做平面求交，通用）或单点 uv（兼容）。
            if vision == "tri":
                # 固化：**规划已经完成**（臂/方式都定了），这里只做测量。
                # 三角化只用 内参 + 外参旋转 + FK 光心，不碰外参平移（头相机 xy 差 5~6 cm
                # 就是"向前推太远、把目标顶倒"的根因）。直接用实测 xy 当下探目标。
                _tuv = [float(uv_hint[0]), float(uv_hint[1])]
                _tri = triangulate_target(_tuv, arm=arm, baseline_mm=60.0, img_dir=img_dir,
                                          tag="side_tri", settle_s=15.0, to_demo=False)
                _moved_back = False
                try:
                    _bv = _tri.get("baseline_vec") or [-0.060, 0.0, 0.0]
                    _jpath_move([-float(_bv[0]), -float(_bv[1]), -float(_bv[2])], 3.0,
                                  "tri_baseline_back", arm=arm)
                    _moved_back = True
                except Exception:  # noqa: BLE001
                    pass
                if not _tri.get("ok"):
                    _vision_abort = f"三角化失败：{_tri.get('reason')}"
                else:
                    _gxy = [float(_tri["world"][0]), float(_tri["world"][1]),
                            float(sol["grasp"][2])]
                    _q3, _e3, _ = kin.ik(np.asarray(_gxy, float), sol["R"],
                                         np.asarray(state()[arm], float), iters=400)
                    if _e3 < 0.02:
                        sol["grasp"] = _gxy
                        sol["q_grasp"] = _q3
                    else:
                        _vision_abort = f"三角化点 IK 残差 {_e3*1000:.0f} mm，不采用"
                    rep["vision_center"] = {
                        "ok": True, "mode": "tri", "tri": _tri,
                        "moved_back": _moved_back,
                        "head_xy_sol": [round(float(v), 4) for v in sol["grasp"][:2]],
                        "grasp_xy": [round(float(v), 4) for v in _gxy[:2]],
                        "iters": [], "abort": _vision_abort}
                raise _VisionSkip()
            _fr0 = wrist_freeze(img_dir, "side_vision0", arm=arm)
            _q0 = np.asarray(state()[arm], float)
            _wid = None
            if len(uv_hint) == 4:
                _u0, _v0, _u1, _v1 = [float(v) for v in uv_hint]
                _Rc0 = kin.fk(_q0, f"{arm}_wrist_camera_link")[1]
                _wid = _width_along(target, _Rc0[:, 0])   # 图像 u 方向（相机 x 轴）上的真实宽度
                out = lateral_from_edges(_fr0["img"], _q0, kin,
                                         _u0, _u1, 0.5 * (_v0 + _v1), _wid)
            elif len(uv_hint) == 2:
                # 兼容单点 uv：只在该点确实落在 z=z_top 平面上时才准（罐盖/方块顶面）
                out = wrist_offset(_fr0["img"], _q0, kin, float(target["z_top"]),
                                   {"ok": True, "u": float(uv_hint[0]),
                                    "v": float(uv_hint[1]), "source": "dsh"})
            else:
                out = {"ok": False, "reason": "uv 需为 [u,v] 或 bbox [u0,v0,u1,v1]"}
            lm = out.get("lateral_mm")
            _vc_iters = [{"it": 0, "lateral_mm": lm,
                          "width_mm": (round(_wid * 1000, 1) if _wid else None),
                          "dist_m": out.get("dist_m"),
                          "image": _fr0.get("image")}]
            _pw = out.get("foam_world")
            if not out.get("ok"):
                _vision_abort = f"轮廓测量失败：{out.get('reason')}"
            _k = 0
            while _vision_abort is None and _pw is not None and lm is not None and _k < 3:
                if abs(float(lm)) <= 4.0:
                    break
                if abs(float(lm)) > 120.0:
                    _vision_abort = f"横向偏差 {float(lm):.0f} mm > 120 mm，判为误检，不横移"
                    break
                _ax = np.asarray(sol["opening_axis"][:2], float)
                _n = float(np.linalg.norm(_ax))
                _ax = _ax / _n if _n > 1e-9 else np.array([1.0, 0.0])
                _sh = (float(lm) / 1000.0) * _ax
                # 关键修正：**横移前必须先抬到 z_top 之上**。
                # pre 高度对高物体（可乐罐 147 mm）正好在罐口 —— 本次实测指尖 0.5541
                # 比罐顶 0.5581 还低 4 mm，任何横移都是贴着罐口横扫，罐子直接被推走
                # （两次事故都是这个机制，不是测量错）。
                _pt0, _ = kin.fk(np.asarray(state()[arm], float))
                _z_safe = max(float(target["z_top"]) + 0.05, float(_pt0[2]))
                _lift = float(_z_safe - _pt0[2])
                if _lift > 0.003:
                    _jpath_move([0.0, 0.0, _lift], 2.0, "side_vision_lift", arm=arm)
                _jpath_move([float(_sh[0]), float(_sh[1]), 0.0], 2.5,
                              f"side_vision_{_k}", arm=arm)
                if _lift > 0.003:
                    _jpath_move([0.0, 0.0, -_lift], 2.0, "side_vision_lower", arm=arm)
                _q2, _ep2, _ = kin.ik(np.asarray(sol["grasp"], float) + [_sh[0], _sh[1], 0],
                                      sol["R"], np.asarray(state()[arm], float), iters=400)
                if _ep2 < 0.012:
                    sol["grasp"] = list(np.asarray(sol["grasp"], float) + [_sh[0], _sh[1], 0])
                    # 只挪了 grasp 点、没换 q_grasp，`_jpath_until` 会拿
                    # **旧关节**去追**新笛卡尔点** → 两相矛盾，实测差 77 mm 停住。
                    sol["q_grasp"] = _q2
                _k += 1
                _ptf, _Rtf = kin.fk(np.asarray(state()[arm], float))
                lm_new = round(float((np.asarray(_pw, float) - _ptf) @ _Rtf[:, 0]) * 1000.0, 1)
                _vc_iters.append({"it": _k, "lateral_mm": lm_new})
                # 单调性保护：发出去 lm、回来没明显下降 ⇒ 运动没兑现，停手而不是继续走
                # 只在**残差还大**时才判不收敛。7~10 mm 已在横向容错（±15 mm）
                # 以内，硬中止反而白跑（实测 7.3→10.1 mm 就被掐掉）。
                if abs(lm_new) > 0.8 * abs(float(lm)) and abs(lm_new) > 15.0:
                    _vision_abort = f"居中不收敛（{float(lm):.0f} → {lm_new:.0f} mm），停手"
                    lm = lm_new
                    break
                lm = lm_new
            rep["vision_center"] = {"ok": (out or {}).get("ok"), "lateral_mm": lm,
                                    "target_world": _pw,
                                    "width_mm": (round(_wid * 1000, 1) if _wid else None),
                                    "iters": _vc_iters, "abort": _vision_abort}
        except _VisionSkip:
            pass
        except Exception as exc:  # noqa: BLE001
            rep["vision_center"] = {"error": f"{type(exc).__name__}: {exc}"}
    if _vision_abort:
        rep.update({"ok": False, "reason": f"侧抓居中失败：{_vision_abort}"})
        return rep
    # 用户要求：**删掉预闭爪，全程最大开度抓取**。
    # 不再有预闭爪：保持开爪状态到闭爪。
    # 末端接近阶段第 2 个位姿（居中之后、下探之前）再跑一次 DA
    if os.environ.get("LITE_DA_PROBE", "1") != "0":
        rep.setdefault("da_probes", []).append(_da_probe("post_center", arm, img_dir))
    # ---- grasp ----
    for name, q, p in (("grasp", sol["q_grasp"], sol["grasp"]),):
        t0 = time.time()
        # 6 → 9 段。实测 6cm 下探横偏 6mm→1.8mm，且每段更短、起停幅度更小。
        q_used, tip, d, adapted = _jpath_until(kin, sol["R"], arm, q, p, chunks=9)
        rep["timing"][f"{name}_s"] = round(time.time() - t0, 2)
        rep[name] = {"tip": np.round(tip, 4).tolist(), "err_m": round(d, 4),
                     "adapted_m": round(adapted, 4),
                     "finger_low_z": round(float(tip[2]) - FINGER_TIP_DROP, 4)}
        rep["steps"].append(name)
        if name == "grasp":
            # 这次到底有没有把**指肉体**送到顶面以下：夹空排障第一看这个数
            # 接触判据：末段关节的跟踪误差 —— 顶住桌面时 wrist_pitch 先掉队
            try:
                _jl = joint_lag(arm, q)
                rep["joint_lag_rad"] = _jl
                rep["joint_lag_max"] = None if _jl is None else round(max(abs(v) for v in _jl), 4)
            except Exception:  # noqa: BLE001
                pass
            rep["grasp_check"] = {
                "tip_z": round(float(tip[2]), 4),
                "finger_low_z": round(float(tip[2]) - FINGER_TIP_DROP, 4),
                "z_top": round(float(target["z_top"]), 4),
                "finger_below_top_mm": round(
                    (float(target["z_top"]) - (float(tip[2]) - FINGER_TIP_DROP)) * 1000, 1),
                "planned_bite_mm": round(grasp_bite(target) * 1000, 1),
            }
        if d > 0.02:
            rep["retreat"] = _retreat_up(kin, arm, sol["R"], q_seed=state()[arm])
            rep.update({"ok": False,
                        "reason": f"{name} 未到位（{d * 1000:.0f} mm），目标可能超出可达范围"})
            return rep
    # ★ 闭爪前：用 Depth-Anything 做一次"指间有没有东西"的独立检查
    try:
        _fr = wrist_freeze(img_dir, "close", arm=arm)
        if _fr.get("image"):
            rep["depth_check"] = depth_check(_fr["image"])
    except Exception as exc:  # noqa: BLE001
        rep["depth_check"] = {"ok": False, "reason": f"{type(exc).__name__}: {exc}"}
    t0 = time.time()
    cl = close_gripper(step=0.02, force_thr=force_thr, arm=arm)
    rep["close"] = {"opening_mm": cl.get("opening_mm"), "effort": cl.get("effort")}
    rep["timing"]["close_s"] = round(time.time() - t0, 2)
    rep["steps"].append("close")
    time.sleep(0.6)
    held = float(state().get(gkey) or 0.0)
    rep["held_mm"] = held
    if not (15.0 < held < 82.0):
        rep["retreat"] = _retreat_up(kin, arm, sol["R"], q_seed=state()[arm])
        rep.update({"ok": False, "reason": f"空夹（{held:.2f} mm）：目标不在两指之间"})
        return rep
    lifts = []
    for dz in lift_steps:
        p = sol["grasp"] + np.array([0.0, 0.0, float(dz)])
        q, ep, _ = kin.ik(p, sol["R"], sol["q_grasp"], iters=400)
        if ep > 0.012:
            break
        call({"cmd": "jpath", "arm": arm, "q": q.tolist(), "dur": 5.0, "label": "side_lift"})
        time.sleep(0.3)
        h = float(state().get(gkey) or 0.0)
        lifts.append({"dz": float(dz), "held_mm": h})
        if h < 15.0:
            break
    rep["lift"] = lifts
    rep["steps"].append("lift")
    time.sleep(settle)
    held = float(state().get(gkey) or 0.0)
    rep["held_mm"] = held
    rep["ok"] = bool(15.0 < held < 82.0)
    rep["timing"]["total_s"] = round(time.time() - t_start, 2)
    rep["timing"]["ik_cache"] = ik_cache_stats()
    if not rep["ok"]:
        rep["retreat"] = _retreat_up(kin, arm, sol["R"], q_seed=state()[arm])
        rep["reason"] = "抬升过程中打滑（不要带着物体去 demo，先查夹持高度/力度）"
    return rep



# ---------------------------------------------------------------- 容器内目标
# 盒内衬上那只船被当成"盒外散船"抓（面积最大），side 无解后退回 top，
# 而 top 的 pre/descend 正好扫过真正目标躺着的位置，把它扫下桌子。
# 规则：**容器内部的目标一律不抓**。盒子/托盘 footprint 用 [x0,x1,y0,y1,rim_z] 给。
def in_any_container(target, boxes):
    """target 是否落在某个容器 footprint 内（rim_z 给了还要 z_top ≤ rim_z）。返回命中框或 None。"""
    if not boxes:
        return None
    try:
        cx = float(target["center_world"][0])
        cy = float(target["center_world"][1])
        zt = float(target.get("z_top") or 0.0)
    except Exception:  # noqa: BLE001
        return None
    for b in boxes:
        if b is None or len(b) < 4:
            continue
        x0, x1, y0, y1 = [float(v) for v in b[:4]]
        rim = float(b[4]) if len(b) > 4 else None
        # rim 只用来排除"飞在容器上方"的误判，所以留 3 cm 余量：
        # 容器里的东西可能坐在内衬/垫板上，z_top 会略高于盒沿（实测船在衬里上 0.493 vs 盒沿 0.485）
        if x0 <= cx <= x1 and y0 <= cy <= y1 and (rim is None or zt <= rim + 0.03):
            return [round(v, 4) for v in b[:5]]
    return None


# ------------------------------------------------------------------ 完整流水线
def _grasp_top_impl(target, img_dir=None, tilt_deg=None, pre_dz=PRE_DZ, y_bias=0.0,
                    dry_run=False, lat_tol_mm=LAT_TOL_MM, roll_deg=0.0, try_poses=2,
                    arm="right", min_margin=0.02, max_pos_err=0.008, stop_at_pre=False,
                    home_before=True,
                    vision="board", uv_hint=None):
    """**顶抓**（pre 在目标正上方 → 腕相机居中 → 受保护下探）。左右臂通用。

    ⚠️ `route="top"` **不等于"竖直向下抓"**：它只表示 pre 在目标正上方、随后竖直下探；
    夹爪的姿态仍是 `plan()` 扫出来的**斜插角**（默认 40~70°）。要竖直顶抓必须显式传
    `tilt_deg=0`（B1 修好后 0 才生效）。

    原来只有右臂能走这条有反馈的路，左臂只能走关节空间斜插
    （`_jpath_until(chunks=1)`，无笛卡尔直线、无路径校验、无任何测量），
    会从物体上方横着扫过去（见 INC-21）。
    """
    arm = "left" if arm == "left" else "right"
    rep = {"arm": arm, "tilt_deg": tilt_deg, "y_bias": y_bias, "steps": []}
    # 记录各阶段耗时（只加字段，不改行为）——用户要求定位"到点了却不闭爪"
    import time as _time
    _t_run = _time.time()
    rep["timing"] = {}
    if img_dir:
        Path(img_dir).mkdir(parents=True, exist_ok=True)
    try:
        st = start()
        rep["start"] = {"state": st["state"], "bridge": st["bridge_mode"]}
    except Exception as exc:  # noqa: BLE001
        rep["ok"] = False
        rep["reason"] = f"motion service not ready: {exc}"
        return rep
    # ① 先回 demo（夹爪可能停在某个半开"卡滞"位，先让臂到位再动爪）
    # 用户要求：`home_before=False` 时**跳过这一步**——
    # 两步流程的第二步臂已经在 pre 位了，再回 demo 纯属浪费（约 20 s）。
    if home_before:
        # ★ 同 grasp_side_arm：关节空间 goto 前先竖直抬到安全高度，
        # 否则 j1/j4/j5 大角度旋转会让末端画弧扫地（实测撞歪纸箱）
        try:
            _kin0 = Kin(arm=arm)
            _tip0 = _kin0.fk(np.asarray(state()[arm], float))[0]
            if float(_tip0[2]) < SAFE_TRAVEL_Z:
                rep["safe_lift"] = _jpath_move(
                    [0.0, 0.0, SAFE_TRAVEL_Z - float(_tip0[2])], 3.0, "safe_lift", arm=arm)
        except Exception as exc:  # noqa: BLE001
            rep["safe_lift"] = {"error": f"{type(exc).__name__}: {exc}"}
        rep["demo"] = call({"cmd": "goto", "arm": arm, "q": ARM_DEMO[arm],
                            "tol": 0.035, "timeout": 70})
        rep["steps"].append("demo")
    else:
        rep["demo"] = {"skipped": "home_before=False（沿用当前位姿）"}
    # ② demo 之后的夹爪规程：
    #    先**力反馈闭合**（验证能闭、并把回差/卡滞归零到机械基准），
    #    再按**归一化开度**张开到抓取开度。
    # 用户要求：夹爪在 demo 就完全张开，这里**不再做"合一下再开"的循环**；
    # 只有实测没张开（<60 mm）时才补一次 cycle。
    _mm_t = (state() or {}).get(ARM_GRIP_KEY[arm])
    if _mm_t is not None and float(_mm_t) >= 60.0:
        cyc = {"ok": True, "open": {"opened": True, "opening_mm": _mm_t},
               "closed_mm": None, "opened_mm": _mm_t, "aborted": None,
               "skipped": "demo 已全开"}
    else:
        cyc = gripper_cycle(0.88, arm=arm)
    rep["gripper_cycle"] = {k: cyc.get(k) for k in ("ok", "closed_mm", "opened_mm", "aborted", "skipped")}
    rep["open"] = cyc["open"]
    rep["steps"].append("gripper_cycle")
    if not cyc.get("ok") or not cyc["open"].get("opened"):
        # 张不到位的夹爪绝不能去抓：两次都是"读数异常仍继续"才弄坏 3D 件
        rep["ok"] = False
        rep["reason"] = f"夹爪张不到位：{cyc.get('aborted') or cyc.get('opened_mm')}"
        return rep
    pl = plan(target, tilt_deg, pre_dz, y_bias, roll_deg=roll_deg, arm=arm)
    rep["plan"] = {k: pl[k] for k in ("pre_pose", "pre_quat", "ik_query", "target_center",
                                      "height_m", "grasp_tip_z", "graspable",
                                      "tilt_deg", "sign", "orientation_info",
                                      "pose_candidates")}
    # ★ **先验可达，再动臂**。
    # 顶抓残差大且关节饱和时，旧代码仍进入 move_pre（tries=5、
    # 单段 dur=18 s、max_total=140 s），两个候选姿态白等 ~4 min（外层 timeout 300 s）。
    # 这里直接按 plan() 的 ok（best pos_err≤0.03 且不饱和）拒掉，不进入 move_pre。
    if not pl.get("ok"):
        _pc = [{"tilt": c.get("tilt_deg"), "sign": c.get("sign"),
                "pos_err": (c.get("ik") or {}).get("pos_err"),
                "saturated": (c.get("ik") or {}).get("saturated")}
               for c in (pl.get("pose_candidates") or [])]
        rep["pose_gate"] = {"ok": False, "best": pl.get("ik"), "candidates": _pc}
        rep["ok"] = False
        rep["reason"] = ("顶抓姿态全部不可达（best pos_err="
                         f"{(pl.get('ik') or {}).get('pos_err')}，阈值 0.03；"
                         "见 pose_gate/pose_candidates）——未进入 move_pre；"
                         "换臂/换侧抓或把目标挪近")
        rep["timing"]["total_s"] = round(_time.time() - _t_run, 2)
        if dry_run:
            rep["dry_run"] = True
        return rep
    if dry_run:
        rep["ok"] = True
        rep["dry_run"] = True
        return rep

    # pre 到不到位是"姿态选得对不对"的硬指标：不到就换下一个候选姿态（换 tilt / 换方向）
    tried = []
    ok_pre = False
    cands = [{"tilt_deg": pl["tilt_deg"], "sign": pl["sign"],
              "quat": pl["pre_quat"], "info": pl["orientation_info"]}]
    for c in pl["pose_candidates"][1:]:
        q = c.get("quat")
        if q is None:      # 兼容旧结构：按 tilt/sign 重算一次
            _, q, _ = make_orientation(target["opening_axis_xy"], c["tilt_deg"], c["sign"])
        cands.append({"tilt_deg": c["tilt_deg"], "sign": c["sign"],
                      "quat": q, "info": c["info"]})
    for c in cands[:try_poses]:
        pl["pre_quat"] = c["quat"]
        r = move_pre(pl, arm=arm)
        tried.append({"tilt_deg": c["tilt_deg"], "sign": c["sign"],
                      "err": r["err"], "stable": r["stable"]})
        rep["pre"] = r
        if r["err"] <= 0.03:
            pl["tilt_deg"], pl["sign"] = c["tilt_deg"], c["sign"]
            pl["orientation_info"] = c["info"]
            ok_pre = True
            break
        # 没到位就抬回 pre 高度再来（避免在低位换姿态刮到东西）
        _jpath_move([0, 0, 0.03], 2.0, "retry_lift", arm=arm)
    rep["pre_tries"] = tried
    rep["timing"]["pre_s"] = round(_time.time() - _t_run, 2)
    rep["steps"].append("pre")
    # 末端 DA 深度探针：**纯观察**，不参与任何判定、不影响运动。
    # 默认常开（LITE_DA_PROBE=0 关闭），每次给一张 RGB+深度的拼图。
    if os.environ.get("LITE_DA_PROBE", "1") != "0":
        rep.setdefault("da_probes", []).append(_da_probe("pre", arm, img_dir))
    if not ok_pre:
        rep["ok"] = False
        rep["reason"] = f"pre 姿态都没有到位（误差 {[t['err'] for t in tried]}），换 tilt/方向或检查可达性"
        return rep
    # top 路线也要支持"停在 pre 拍腕图"（原来只有侧抓支持，
    # 导致两步抓取在 top 路线上根本拿不到 pre 位腕图）。
    if stop_at_pre:
        rep["stopped_at_pre"] = True
        try:
            fr = wrist_freeze(img_dir, "top_pre", arm=arm)
            rep["image"] = fr.get("image")
            rep["gripper_px"] = gripper_center_px(fr.get("img"))
            rep["z_plane"] = float(target["z_top"])
            rep["next"] = ("请 dsh 看 image 给出目标中心像素 uv，然后带 vision='cloud' + "
                           "uv=[u,v] 再调一次 grasp_execute")
        except Exception as exc:  # noqa: BLE001
            rep["image_error"] = f"{type(exc).__name__}: {exc}"
        rep["ok"] = True
        return rep
    zt = target["z_top"]
    # 居中的"找像素"一步可以改由 dsh 给（vision="cloud" + uv_hint）：板端颜色检测器
    # 是按特定配色标定的，换目标必然失效。云端模式只换"找像素"，`wrist_offset` 的
    # 像素→世界几何仍由板端算（见 INC-22）。
    rep["vision"] = vision
    if vision == "none":
        # 目标 xy 已由**远位腕图**修正过（refine_target_wrist），pre 位不再做视觉微调：
        # 这里贴得太近相机看不见，板端检测器又会框到背景杂物，任何横移都是错的。
        rep["center"] = {"ok": True, "skipped": True,
                         "reason": "vision=none：目标 xy 已由远位腕图修正"}
    elif vision == "cloud":
        # 这里原来 iters=3 + timeout=None —— 第 0 轮用 dsh 给的 uv 做完，
        # 第 1 轮就去 CV.ask **永久等云端答复**（实测卡死 5 分钟零动作）。
        # 改成单轮 + 10 s 超时：给过 uv 就只做一次修正，绝不可能再挂死。
        rep["center"] = center_lateral_cloud(
            zt, img_dir, tol_mm=CENTER_TOL_MM, arm=arm, iters=1, timeout=10.0,
            pre_answer=({"uv": uv_hint} if uv_hint else None))
    else:
        rep["center"] = center_lateral(zt, img_dir, tol_mm=CENTER_TOL_MM, arm=arm)
    # **居中必须过 4 mm 判据**。之前 center_lateral_cloud 只测不判，
    # 顶抓 lateral=-30.7 mm / centered=false 还继续下探+闭爪，结果空夹。
    # 居中没到 4 mm 或 centered=false ⇒ 禁止下探/闭爪，直接竖退。
    _cm = rep["center"] or {}
    if not _cm.get("skipped"):
        try:
            _latf = float(_cm.get("lateral_mm")) if _cm.get("lateral_mm") is not None else None
        except (TypeError, ValueError):
            _latf = None
        if (not _cm.get("centered")) or (_latf is not None and abs(_latf) > CENTER_TOL_MM):
            try:
                rep["retreat"] = _retreat_up(kin, arm, sol["R"], q_seed=state()[arm])
            except Exception as _re:  # noqa: BLE001
                rep["retreat_error"] = f"{type(_re).__name__}: {_re}"
            rep.update({"ok": False,
                        "reason": (f"居中失败（lateral={_cm.get('lateral_mm')} mm，"
                                   f"centered={_cm.get('centered')}），禁止下探/闭爪；已竖退")})
            return rep
    rep["steps"].append("center")
    if os.environ.get("LITE_DA_PROBE", "1") != "0":
        rep.setdefault("da_probes", []).append(_da_probe("post_center", arm, img_dir))
    # cloud 模式下**不做板端腕图量测**：检测器不适用，硬用量到的是背景杂物。
    # 下探的闭爪门控改由 FK 位置保证（descend_joint 的 joint-space descent + fk_ok）。
    _mf = None
    if vision in ("cloud", "none"):
        _mf = (lambda d, t, z: {"ok": False, "agree": False, "reliable": False,
                                "reason": "cloud 模式：不做板端腕图量测，闭爪判据用 FK"})
    _t_desc = _time.time()
    rep["descend"] = descend_joint(pl, target, img_dir, arm=arm, measure_fn=_mf)
    rep["timing"]["descend_s"] = round(_time.time() - _t_desc, 2)
    if not rep["descend"].get("hist"):
        rep["descend_joint_failed"] = rep["descend"]
        # `descend()` 是**右臂专属**（内部 Kin()/state()["right"] 写死）。
        # 左臂绝不能退回去 —— 那样会用右腕的读数做闭爪判定（实测报了 lateral −204 mm）。
        if arm == "right":
            rep["descend"] = descend(zt, img_dir, lat_tol_mm=lat_tol_mm,
                                     floor_z=pl.get("grasp_tip_z"))
            # 回退路径也可能无解（IK 残差过大），此时 rep["final"] 是 None，
            # 下面的 fin.get(...) 会 AttributeError。这里直接按"下探不可达"收口。
            if not rep["descend"].get("hist"):
                rep["ok"] = False
                rep["reason"] = ("下探不可达（descend_joint 与 descend 都无解）："
                                 + str((rep.get("descend_joint_failed") or {}).get("reason"))
                                 + " / " + str(rep["descend"].get("reason")))
                rep["steps"].append("descend")
                return rep
        else:
            rep["descend"] = {"ok": False, "reason": "left-arm descend_joint failed; "
                                                     "拒绝退回右臂专用 descend()", "hist": []}
            rep["ok"] = False
            rep["reason"] = ("左臂 descend_joint 无解（不会退回右臂 descend）: "
                             + str(rep["descend_joint_failed"].get("reason")))
            return rep
    rep["steps"].append("descend")
    fin = rep["descend"]["final"]
    lat = (fin.get("wrist") or {}).get("lateral_mm")
    reliable = bool(fin.get("reliable")) and bool((fin.get("wrist") or {}).get("agree"))
    # 第二判据：离线 IK + 关节插值下探时，位置是由 FK 保证的，不依赖腕相机
    fk_ok = False
    if rep["descend"].get("reason") == "joint-space descent":
        try:
            tip_now, _ = Kin(arm=arm).fk(state()[arm])
            want_z = rep["descend"]["solve"]["used_tip_z"]
            fk_err = float(np.linalg.norm(np.array(tip_now) -
                                          np.array([target["center_world"][0],
                                                    target["center_world"][1], want_z])))
            fk_ok = fk_err <= 0.015
            fin["fk_tip_err"] = round(fk_err, 5)
        except Exception:  # noqa: BLE001
            fk_ok = False
    fk_ok = fk_ok or (rep["descend"].get("reason") == "joint-space descent"
                      and (fin.get("fk_tip_err") or 9) <= 0.012)
    can_close = fk_ok or (lat is not None and abs(lat) <= lat_tol_mm and reliable)
    rep["close_gate"] = {"lateral_mm": lat, "reliable": reliable,
                         "fk_position_ok": fk_ok, "allowed": can_close}
    if not can_close:
        rep["ok"] = False
        rep["reason"] = (f"lateral {lat} mm / reliable={reliable} / fk_ok={fk_ok} "
                         f"未达闭爪条件，未闭爪（避免推走目标）")
        return rep
    _t_close = _time.time()
    rep["close"] = close_gripper(arm=arm)
    rep["timing"]["close_s"] = round(_time.time() - _t_close, 2)
    rep["steps"].append("close")
    _t_lift = _time.time()
    rep["lift"] = lift(arm=arm)
    rep["timing"]["lift_s"] = round(_time.time() - _t_lift, 2)
    rep["timing"]["total_s"] = round(_time.time() - _t_run, 2)
    rep["steps"].append("lift")
    # （用户定的判据）：**夹持确认以夹爪反馈为准**——合爪的 held + 开度，
    # 再看抬升后开度有没有继续变小（滑到细端/只剩尖端夹住）；腕图只做交叉校验，
    # 夹爪反馈说夹住了就不必再用视觉确认。实测：椒合爪 30.8 mm，5 分钟后滑到 5.95 mm，
    # 旧代码仍报 ok=True，直到 place 才被 10~82 mm 的判据挡下来。
    try:
        _op_close = float((rep.get("close") or {}).get("opening_mm") or 0.0)
        _op_now = float((state() or {}).get(ARM_GRIP_KEY[arm]) or 0.0)
        rep["grip_hold"] = {"opening_close_mm": round(_op_close, 2),
                            "opening_now_mm": round(_op_now, 2),
                            "drop_mm": round(_op_close - _op_now, 2),
                            "stable": bool(_op_close > 15.0 and _op_now > 10.0
                                           and (_op_close - _op_now) < 5.0)}
    except Exception as exc:  # noqa: BLE001
        rep["grip_hold"] = {"error": f"{type(exc).__name__}: {exc}"}
    rep["ok"] = bool(rep["close"].get("held"))
    rep["held"] = rep["ok"]
    if not rep["ok"]:
        rep["reason"] = "闭爪开度 ~0.1 mm（空夹）：目标不在两指之间或高度不足"
    elif not (rep.get("grip_hold") or {}).get("stable", True):
        rep["ok"] = False
        rep["reason"] = (f"抬升后开度 {_op_now:.1f} mm（合爪时 {_op_close:.1f} mm）："
                         "物体在指间滑动/只剩细端夹住，不能带去投放")
    # （用户口径，非对称规则）：
    #   夹爪反馈**为正**（held 且 grip_hold.stable）-> 可以不用视觉确认；
    #   反馈**为负/含糊** -> **必须**补一张腕图，用来区分「空夹」和「托在指垫上被带走」。
    # 反例：椒合爪 9.19 mm（力度没上升，held=false），抬升时却托在指垫上被带走，
    # 现场看图以为"夹中了"，其实一搬就掉。
    if not rep.get("ok"):
        try:
            fr = wrist_freeze(img_dir, "verify_after_close", arm=arm)
            _op = float((rep.get("close") or {}).get("opening_mm") or 0.0)
            rep["verify_image"] = fr.get("image")
            rep["verify"] = {
                "gripper": {"opening_mm": _op,
                            "held": bool((rep.get("close") or {}).get("held")),
                            "effort": (rep.get("close") or {}).get("effort"),
                            "grip_hold_stable": (rep.get("grip_hold") or {}).get("stable")},
                "hint": ("指垫开度 <10 mm 且力度未上升 -> 大概率空夹；"
                         "若腕图里物体贴在指垫外侧/下方 -> 是托着走，不是夹住"),
                "image": fr.get("image"),
            }
        except Exception as exc:  # noqa: BLE001
            rep["verify"] = {"error": f"{type(exc).__name__}: {exc}"}
    return rep


# ------------------------------------------------------------------ 对外入口
def refine_target_wrist(target, arm="auto", img_dir=None, tag="wref", uv=None,
                        z_plane=None, max_shift=0.03):
    """用**腕相机远位观测**修正目标的 xy（两步在环）。

    为什么放在远位：腕相机光轴大致沿工具接近方向 —— 贴到目标正上方（pre）时目标
    会掉出视场（实测 tilt70 完全看不见、tilt40 只在最下缘露一角且 IK 饱和），
    但在 **demo 位能看全整个工作区**（两条船都清楚）。所以"目标在哪个像素"在远位问，
    算出来的世界点直接用来**修正目标的 xy**，不需要臂先悬到目标上方。

    uv 为空 ⇒ 回 demo 并冻结一帧腕图，返回 image 让 dsh 看；
    uv 给了 ⇒ 在 demo 位重新冻结同一视角的一帧，用这个 uv 求 pixel→world，
              返回修正后的 target（可直接喂 grasp_execute）。

    安全：腕-头两个来源的 xy 差超过 max_shift 就**拒绝采用**（多半是 uv 给错或相机标定漂了）。
    默认 30 mm —— 头相机本身精度约 15 mm，腕相机若能用于修正，两者应在一个量级内吻合。
    左腕外参有约 10° 俯仰误差，两者差 73 mm，被这条拦住。
    """
    pick = None
    arm_ = arm if arm in ("left", "right") else "right"
    if arm not in ("left", "right"):
        pick = choose_arm(target)
        arm_ = pick.get("arm") or "right"
    zt = float(z_plane if z_plane is not None else target["z_top"])
    home(hang=False)
    if uv is None:
        fr = wrist_freeze(img_dir, tag, arm=arm_)
        st = state()
        tip = Kin(arm=arm_).fk(st[arm_])[0]
        return {"ok": False, "need": "uv", "arm": arm_, "auto_arm": pick,
                "image": fr.get("image"), "frame_shape": fr.get("shape"),
                "z_plane": zt, "tip": [round(float(v), 4) for v in tip],
                "hint": ("请 dsh 看这张**腕图**（demo 远位，画面底部是夹爪两指），"
                         "给出目标中心像素 uv=[u,v]；然后带同一个 tag + uv 再调一次，"
                         "会返回修正 xy 后的 target")}
    m = measure_cloud(img_dir, tag, zt, arm=arm_,
                      pre_answer={"uv": [float(uv[0]), float(uv[1])]})
    if not m.get("ok"):
        return {"ok": False, "arm": arm_, "auto_arm": pick,
                "reason": m.get("reason") or "腕图量测失败", "raw": m}
    fw, tp = m["foam_world"], m["tip"]
    head_xy = [float(v) for v in target["center_world"][:2]]
    d_wrist_move = float(np.hypot(fw[0] - tp[0], fw[1] - tp[1]))
    d_head = float(np.hypot(fw[0] - head_xy[0], fw[1] - head_xy[1]))
    out = {"ok": True, "arm": arm_, "auto_arm": pick, "foam_world": fw, "tip": tp,
           "z_plane": zt, "lateral_mm": m.get("lateral_mm"),
           "fore_aft_mm": m.get("fore_aft_mm"),
           "dist_tip_to_target_mm": round(d_wrist_move * 1000, 1),
           "head_vs_wrist_mm": round(d_head * 1000, 1),
           "image": m.get("annotated") or (m.get("answer") or {}).get("image")}
    if d_head > max_shift:
        out.update({"ok": False,
                    "reason": (f"腕相机算出的 xy 与头相机相差 {d_head*1000:.0f} mm "
                               f"（>{max_shift*1000:.0f} mm），拒绝采用——先查 uv 或相机标定")})
        return out
    tgt = dict(target)
    tgt["center_world"] = [round(float(fw[0]), 5), round(float(fw[1]), 5),
                           float(target["center_world"][2])]
    tgt["center_from"] = "wrist"
    tgt["center_head_xy"] = head_xy
    out["target"] = tgt
    out["next"] = "把返回的 target 直接喂 grasp_execute(target=target)"
    return out


def servo_look(arm="left", img_dir=None, tag="servo", to_demo=True, settle_s=15.0):
    """**图像闭环第①步**：回 demo（或就地）拍一帧腕图，交给 dsh 指出目标像素。

    只用两个通用要素：
      * 目标像素 —— 由 dsh 看图决定（任意目标都行，不做类型判断）；
      * 夹爪中轴像素 —— `gripper_center_px` 自动检（粉色是机械臂自身特征）。
    不依赖内参、外参、z_plane，也不需要目标是什么的假设。
    """
    arm = "left" if arm == "left" else "right"
    ensure_running()          # DWELL 时 goto 会被静默拒绝，先强制 RUNNING
    if to_demo:
        # 只回**自己这条臂**。原来 home(hang=False) 默认两臂都回 demo，
        # 抓左臂时右臂也被抬起来再放下（用户现场指出两次）。
        home(hang=False, arms=(arm,))
        # AGENTS §3③：三角定位/伺服拍摄前必须等 15 s，否则臂还在晃、拍到的像素会漂。
        # 这里没等就拍，抓到的是 home 途中的画面（tip z=0.238 vs
        # demo 的 0.544），据此得出的"demo 位相机朝天"是彻头彻尾的误判。
        time.sleep(float(settle_s))
    fr = wrist_freeze(img_dir, tag, arm=arm)
    gp = gripper_center_px(fr.get("img"))
    st = state()
    tip = Kin(arm=arm).fk(np.asarray(st[arm], float))[0]
    return {"ok": True, "arm": arm, "image": fr.get("image"),
            "frame_shape": fr.get("shape"),
            "gripper_px": gp, "tip": [round(float(v), 4) for v in tip],
            "tip_axis": "世界系；servo_move 会沿世界 x/y 平移这个点",
            "next": "请 dsh 看 image，给出目标中心像素 uv=[u,v]；然后调 grasp_servo_move(uv=...)"}


def _match_subpix(im, tpl, half, thresh=0.30, center=None, win=260):
    """模板匹配 + 抛物线亚像素。

    `center` 给了就**只在它附近 win 像素的窗口里搜** —— 关键：整幅图搜时，均匀的
    纸箱背景会把相关峰顶到别处（实测 y- 方向给出 −165 px 的假位移）。
    """
    import cv2
    ox, oy = 0, 0
    if center is not None:
        H, W = im.shape[:2]
        x0 = max(0, int(center[0]) - half - win)
        y0 = max(0, int(center[1]) - half - win)
        x1 = min(W, int(center[0]) + half + win)
        y1 = min(H, int(center[1]) + half + win)
        img = im[y0:y1, x0:x1]
        ox, oy = x0, y0
    else:
        img = im
    if img.shape[0] < tpl.shape[0] or img.shape[1] < tpl.shape[1]:
        return None, 0.0
    r = cv2.matchTemplate(img, tpl, cv2.TM_CCOEFF_NORMED)
    _mn, mx, _ml, ml = cv2.minMaxLoc(r)
    if mx < thresh:
        return None, float(mx)
    x, y = int(ml[0]), int(ml[1])
    fx, fy = float(x), float(y)
    if 0 < x < r.shape[1] - 1:
        den = float(r[y, x - 1] - 2 * r[y, x] + r[y, x + 1])
        if abs(den) > 1e-9:
            fx += 0.5 * float(r[y, x - 1] - r[y, x + 1]) / den
    if 0 < y < r.shape[0] - 1:
        den = float(r[y - 1, x] - 2 * r[y, x] + r[y + 1, x])
        if abs(den) > 1e-9:
            fy += 0.5 * float(r[y - 1, x] - r[y + 1, x]) / den
    return np.array([fx + half + ox, fy + half + oy], float), float(mx)


def servo_move(target_uv, arm="left", img_dir=None, tag="servo", probe_mm=0.03,
               max_mm=0.25, dur=2.5, patch=80, damping=0.5, thresh=0.40):
    """**图像闭环**：把目标像素推到夹爪中轴上（不依赖任何标定）。

    腕相机刚性装在夹爪上 ⇒ 夹爪像素是常数，**变的是目标** → 用模板匹配跟踪目标。

    两次调优后的关键点：
      * 探测 4 个方向（±x/±y），**搜索限定在目标附近窗口**（否则均匀背景会误匹配）；
      * 某方向匹配失败**不整体放弃**，用所有成功样本做最小二乘拟合 J；
      * 步长 ×0.5 阻尼；亚像素插值；收敛判据 20 px。
    """
    import cv2
    arm = "left" if arm == "left" else "right"
    tag = tag or "servo"

    def shoot(name):
        fr = wrist_freeze(img_dir, tag + "_" + name, arm=arm)
        return fr.get("img")

    im0 = shoot("0")
    if im0 is None:
        return {"ok": False, "reason": "取图失败"}
    gp = gripper_center_px(im0)
    if gp is None:
        return {"ok": False, "reason": "找不到夹爪（粉色）"}
    half = max(20, int(patch) // 2)
    u0, v0 = float(target_uv[0]), float(target_uv[1])
    x0, y0 = int(round(u0)) - half, int(round(v0)) - half
    H, W = im0.shape[:2]
    if x0 < 0 or y0 < 0 or x0 + 2 * half >= W or y0 + 2 * half >= H:
        return {"ok": False, "reason": f"目标 uv {target_uv} 太靠边，无法取模板"}
    tpl = im0[y0:y0 + 2 * half, x0:x0 + 2 * half].copy()
    cur = np.array([u0, v0], float)

    obs, used = [], []
    for axis in (0, 1):
        for sgn in (1, -1):
            v3 = [0.0, 0.0, 0.0]
            v3[axis] = float(sgn) * float(probe_mm)
            _jpath_move(v3, dur, f"probe_{'xy'[axis]}{'+' if sgn > 0 else '-'}", arm=arm)
            time.sleep(0.25)
            imx = shoot(f"p{'xy'[axis]}{'p' if sgn > 0 else 'm'}")
            mv, sc = (None, 0.0)
            if imx is not None:
                mv, sc = _match_subpix(imx, tpl, half, thresh, center=cur)
            _jpath_move([-v3[0], -v3[1], 0.0], dur, "probe_back", arm=arm)
            time.sleep(0.2)
            rec = {"axis": "xy"[axis], "sign": sgn, "score": round(float(sc), 3)}
            if mv is None:
                rec["skip"] = "匹配失败"
                used.append(rec)
                continue
            dpx = mv - cur
            rec["d_px"] = dpx.round(1).tolist()
            # 物理上限剔除：probe_mm 的位移在 ~0.5 m 处顶多几十像素，
            # 超过 150 px 必是误匹配（实测 y- 方向会给出 −220 px 的假位移，
            # 一个这样的离群点就能把最小二乘的 J 拽偏一个量级）。
            if float(np.linalg.norm(dpx)) > 150.0:
                rec["skip"] = "位移异常，疑似误匹配"
                used.append(rec)
                continue
            used.append(rec)
            obs.append((np.array([v3[0], v3[1]]), dpx))

    res = {"ok": True, "arm": arm, "gripper_px": gp, "target_px": cur.round(1).tolist(),
           "probes": used, "damping": damping, "n_ok_probes": len(obs)}
    if len(obs) < 2:
        res.update(ok=False, reason="有效探测不足 2 个（模板匹配全失败）")
        return res
    A = np.array([o[0] for o in obs], float)
    B = np.array([o[1] for o in obs], float)
    if np.linalg.matrix_rank(A) < 2:
        res.update(ok=False, reason="有效探测方向共线")
        return res
    J = np.linalg.lstsq(A, B, rcond=None)[0].T          # (2,2) px/m
    res["J_px_per_m"] = J.round(1).tolist()
    det = float(np.linalg.det(J))
    if abs(det) < 1e-6:
        res.update(ok=False, reason=f"雅可比退化 {J.round(1).tolist()}")
        return res
    aim_u = float(gp.get("u_aim", gp["u"]))
    aim_v = float(gp.get("v_aim", gp["v"]))
    # 瞄准点是**两指尖所在的线**，不是爪体中心：推到爪体中心会被夹爪自身遮挡，
    # 而且物理上夹不到（见 perception.gripper_center_px 的注释）。
    err = np.array([aim_u - cur[0], aim_v - cur[1]], float)
    res["aim_px"] = [round(aim_u, 1), round(aim_v, 1)]
    step = np.linalg.solve(J, err) * float(damping)
    n = float(np.linalg.norm(step))
    if n > max_mm:
        step *= max_mm / n
    _jpath_move([float(step[0]), float(step[1]), 0.0], max(dur, n / 0.04), "servo_move", arm=arm)
    time.sleep(0.3)
    im1 = shoot("1")
    after, sc1 = (None, 0.0)
    if im1 is not None:
        after, sc1 = _match_subpix(im1, tpl, half, thresh, center=cur)
        res["match_score_after"] = round(float(sc1), 3)
    res["applied_mm"] = [round(float(v), 4) for v in step]
    res["err_px_before"] = err.round(1).tolist()
    if after is not None:
        e1 = np.array([aim_u - after[0], aim_v - after[1]], float)
        res["target_px_after"] = after.round(1).tolist()
        res["err_px_after"] = e1.round(1).tolist()
        res["converged"] = bool(np.linalg.norm(e1) <= 20.0)
        res["improved"] = bool(np.linalg.norm(e1) < np.linalg.norm(err))
    else:
        res["converged"] = False
        res["improved"] = False
    st = state()
    tip = Kin(arm=arm).fk(np.asarray(st[arm], float))[0]
    res["tip"] = [round(float(v), 4) for v in tip]
    res["next"] = ("converged=true → 用 tip 的 xy 抓；否则看新图再给一次 uv 重复")
    return res


def _ray_from_px(u, v, K, D):
    """像素 -> 相机系单位射线方向。"""
    import cv2
    pts = np.array([[[float(u), float(v)]]], dtype=np.float32)
    und = cv2.undistortPoints(pts, K, D.reshape(-1, 1) if D is not None else None)
    d = np.array([float(und[0, 0, 0]), float(und[0, 0, 1]), 1.0], float)
    return d / np.linalg.norm(d)


def _closest_point_two_rays(p1, d1, p2, d2):
    """两条射线的最近点（最小二乘）。返回 (点, 两射线间距)。"""
    a = d1 @ d1; b = d1 @ d2; c = d2 @ d2
    w = p1 - p2
    d = d1 @ w; e = d2 @ w
    den = a * c - b * b
    if abs(den) < 1e-9:
        return (p1 + p2) / 2.0, 0.0
    t1 = (b * e - c * d) / den
    t2 = (a * e - b * d) / den
    q1 = p1 + t1 * d1
    q2 = p2 + t2 * d2
    return (q1 + q2) / 2.0, float(np.linalg.norm(q1 - q2))


def _shift_tip(kin, arm, dvec, dur, label):
    """按当前 tip + 世界位移解 IK 并走 jpath（**关节通道**），返回实测起点/终点。

    为什么不用相对位姿原语：本机侧抓构型下它会返回 ok=true 而一步没走（reference §4 #1），
    基线变成 0 → 深度直接飞。这里用 FK 实测前后位姿，基线以实测差为准。
    """
    q0 = np.asarray(state()[arm], float)
    p0, R0 = kin.fk(q0)
    tgt = np.asarray(p0, float) + np.asarray(dvec, float)
    q1, e, _ = kin.ik(tgt, R0, q0, iters=300)
    if e <= 0.02:
        call({"cmd": "jpath", "arm": arm, "q": q1.tolist(), "dur": dur, "label": label})
        time.sleep(0.3)
    q1b = np.asarray(state()[arm], float)
    p1, _ = kin.fk(q1b)
    return q1b, np.asarray(p0, float), np.asarray(p1, float), float(e)


def _klt_track(gray_prev, gray_now, pts, win=21, fb_tol=1.0):
    """Lucas-Kanade 光流跟踪 + **前向-后向校验**。

    光流只在上一帧位置附近的窗口里搜，天然带几何先验；整图相关没有这个约束，
    会在全图范围里锁到"外观相似"的另一处。见 INCIDENTS INC-23。
    """
    import cv2
    if pts is None or len(pts) < 4:
        return None, None
    p = np.asarray(pts, np.float32).reshape(-1, 1, 2)
    crit = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01)
    p1, s1, _ = cv2.calcOpticalFlowPyrLK(gray_prev, gray_now, p, None,
                                         winSize=(win, win), maxLevel=3, criteria=crit)
    p0b, s2, _ = cv2.calcOpticalFlowPyrLK(gray_now, gray_prev, p1, None,
                                          winSize=(win, win), maxLevel=3, criteria=crit)
    fb = np.linalg.norm(p0b.reshape(-1, 2) - np.asarray(pts, np.float32).reshape(-1, 2), axis=1)
    ok = (s1.reshape(-1) > 0) & (s2.reshape(-1) > 0) & (fb < float(fb_tol))
    return p1.reshape(-1, 2), ok


def _homog_pts(H, pts):
    """用 3x3 单应把点列搬过去（齐次坐标归一化）。"""
    P = np.asarray(pts, float).reshape(-1, 2)
    q = np.hstack([P, np.ones((len(P), 1))]) @ np.asarray(H, float).T
    w = np.where(np.abs(q[:, 2]) < 1e-9, 1e-9, q[:, 2])
    return q[:, :2] / w[:, None]


def _pick_spread(pts, resp=None, n=140):
    """把候选点按**空间网格**稀释到 n 个：每格取响应最强的一个。

    为什么不是"取离 uv 最近的 n 个"：那样所有点会挤在 uv 附近一小块，仿射变换只能
    拟合到那一小块；ORB 的点数又天然跟着纹理强度走（光滑段几乎没有点），两类偏置叠加
    就会让点堆在目标的一角。按网格取能保证点在**整个目标范围**里铺开。
    """
    pts = np.asarray(pts, float).reshape(-1, 2)
    if len(pts) <= n:
        return pts, resp
    if resp is None:
        resp = np.ones(len(pts), np.float32)
    resp = np.asarray(resp, float)
    x0, y0 = pts.min(0)
    x1, y1 = pts.max(0)
    k = int(max(2, np.ceil(np.sqrt(float(n)))))
    ix = np.clip(((pts[:, 0] - x0) / max(x1 - x0, 1e-6) * k).astype(int), 0, k - 1)
    iy = np.clip(((pts[:, 1] - y0) / max(y1 - y0, 1e-6) * k).astype(int), 0, k - 1)
    cell = iy * k + ix
    keep = []
    for c in np.unique(cell):
        idx = np.where(cell == c)[0]
        keep.append(int(idx[np.argmax(resp[idx])]))
    keep = keep[:n]
    return pts[keep], (resp[keep] if resp is not None else None)


def _tri_mark(im, pts, uv, color, label, box=None):
    """把"对应点"画出来存档：角点=实心点，目标 uv=十字+圆圈。"""
    import cv2
    out = np.asarray(im, np.uint8).copy()
    _c = tuple(int(v) for v in color)
    if box is not None:
        cv2.rectangle(out, (int(box[0]), int(box[1])), (int(box[2]), int(box[3])), (0, 190, 0), 2)
    if pts is not None:
        for p in np.asarray(pts, float).reshape(-1, 2):
            cv2.circle(out, (int(round(p[0])), int(round(p[1]))), 3, _c, -1)
    if uv is not None:
        u, v = int(round(float(uv[0]))), int(round(float(uv[1])))
        cv2.circle(out, (u, v), 13, _c, 2)
        cv2.drawMarker(out, (u, v), _c, cv2.MARKER_CROSS, 30, 2)
    cv2.putText(out, str(label), (10, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.85, _c, 2, cv2.LINE_AA)
    return out


def triangulate_target(target_uv, arm="left", baseline_mm=60.0,
                       img_dir=None, tag="tri", patch=100, patch_source="default",
                       thresh=0.5, settle_s=15.0, to_demo=True, steps=6, mask=None):
    """**多视角特征三角化**（替代旧的两视角灰度模板相关；见 INCIDENTS INC-23）。

    0) 目标区域由 dsh 定：`mask` 给**目标轮廓多边形**（或 bbox）时只在该范围内提点，
       没给才退回 `patch` 方块——方块必然会圈进桌面，桌面角点会把仿射变换带偏；
    1) A 视角在目标范围内用 **ORB 角点**（不足则 Shi-Tomasi）提特征；
    2) 沿相机 x 轴分 `steps` 小步移动，**每步抓一帧**，逐步用 **KLT 光流 +
       前向-后向校验** 跟踪同一批角点；
    3) 用角点拟合 A→第 k 帧的相似/仿射变换（尺度/旋转/透视），把 dsh 的 uv 投到第 k 帧；
    4) 所有视角射线做**最小二乘求交**，`ray_gap_mm` = 交点到各射线的最大距离；
    5) 独立判据：三角化深度 vs 头相机粗距离（`depth_check_mm`，门限见
       `LITE_TRI_DEPTH_TOL_MM`）。

    **z 一律用头相机 `z_top`**，tri 的 z 只作诊断（SKILL §2.6）。
    """
    arm = "left" if arm == "left" else "right"
    ensure_running()
    from .perception import wrist_intr
    intr = wrist_intr(arm)
    K = np.asarray(intr["K"], float)
    D = np.asarray(intr["D"], float).reshape(-1)
    d = _img_dir(img_dir)
    kin = Kin(arm=arm)
    if to_demo:
        home(hang=False)
    time.sleep(float(settle_s))
    cam = f"{arm}_wrist_camera_link"

    fr0 = wrist_freeze(img_dir, tag + "_v00", arm=arm)
    im0 = fr0.get("img")
    if im0 is None:
        return {"ok": False, "reason": "A 视角取图失败"}
    H, W = im0.shape[:2]
    half = max(10, int(patch) // 2)
    u0, v0 = float(target_uv[0]), float(target_uv[1])
    x0, y0 = int(round(u0)) - half, int(round(v0)) - half
    if x0 < 0 or y0 < 0 or x0 + 2 * half >= W or y0 + 2 * half >= H:
        return {"ok": False, "reason": f"目标 uv {target_uv} 太靠边"}

    qA = np.asarray(state()[arm], float)
    pA, RA = kin.fk(qA, cam)
    base_mm_cmd = float(baseline_mm)
    base_mm = base_mm_cmd
    edge = min(u0, v0, W - u0, H - v0)
    if edge < 60:
        base_mm = min(base_mm, 40.0)
    _bx = np.array([float(RA[0, 0]), float(RA[1, 0]), 0.0])
    _bn = float(np.linalg.norm(_bx))
    _bx = _bx / _bn if _bn > 1e-6 else np.array([1.0, 0.0, 0.0])
    _bvec = _bx * (base_mm / 1000.0)

    import cv2
    n_steps = int(max(2, min(10, steps)))
    dvec = [float(_bvec[0]) / n_steps, float(_bvec[1]) / n_steps, 0.0]

    g0 = cv2.cvtColor(im0, cv2.COLOR_BGR2GRAY)
    roi = np.zeros_like(g0)
    # 目标范围：dsh 给的多边形/框优先；没给才用 uv 周围的方块（会圈进背景）
    # 提点范围 = **uv 周围的 patch 方块**（绿框）。dsh 的轮廓只在逐帧跟踪时用来过滤
    # 落在目标外的点，不参与提点范围（用户要求：点从方块里提，不要铺满整块轮廓）。
    roi[max(0, y0):min(H, y0 + 2 * half), max(0, x0):min(W, x0 + 2 * half)] = 255
    _poly = None
    if mask:
        try:
            _m = np.asarray(mask, float)
            if _m.ndim == 2 and _m.shape[0] == 2 and _m.shape[1] == 2:
                _p0, _p1 = _m[0], _m[1]
                _poly = np.array([[_p0[0], _p0[1]], [_p1[0], _p0[1]],
                                  [_p1[0], _p1[1]], [_p0[0], _p1[1]]])
            elif _m.ndim == 2 and _m.shape[0] >= 3 and _m.shape[1] == 2:
                _poly = _m
        except Exception:  # noqa: BLE001
            _poly = None
    mask_source = "patch_box+poly_filter" if _poly is not None else "patch_box"
    det_src = "orb"
    pts = None
    resp = None
    try:
        kps = cv2.ORB_create(nfeatures=600, fastThreshold=6).detect(g0, roi)
        if kps:
            pts = np.array([k.pt for k in kps], np.float32)
            resp = np.array([k.response for k in kps], np.float32)
    except Exception:  # noqa: BLE001
        pts = None
    if pts is None or len(pts) < 12:
        det_src = "shitomasi"
        gft = cv2.goodFeaturesToTrack(g0, maxCorners=200, qualityLevel=0.01,
                                      minDistance=6, mask=roi, blockSize=5)
        pts = (np.asarray(gft, np.float32).reshape(-1, 2) if gft is not None else None)
        resp = None
    # 方块内点多了就取离 uv 最近的 140 个（方块本身就是目标范围，不会混进桌面）
    if pts is not None and len(pts) > 140:
        dd = np.linalg.norm(pts - np.array([u0, v0], np.float32), axis=1)
        keep = np.argsort(dd)[:140]
        pts = pts[keep]
        resp = (resp[keep] if resp is not None else None)
    if pts is None or len(pts) < 8:
        return {"ok": False,
                "reason": (f"目标 ROI 内角点不足（{det_src} 只找到 "
                           f"{0 if pts is None else len(pts)} 个）：换更有纹理的点/"
                           "加大 --patch，或先动臂换观察位")}

    views = [{"tag": "A", "q": qA, "uv": [u0, v0], "score": 1.0, "img": im0,
              "pts": pts.copy(), "reproj_px": 0.0,
              "pcam": np.asarray(pA, float).round(4).tolist()}]
    gray_prev = g0
    pts_cur = pts.copy()
    idx0 = np.arange(len(pts))
    track_fail = None
    steps_ms = []
    for k in range(1, n_steps + 1):
        q1, _p0, _p1, e = _shift_tip(kin, arm, dvec, 1.6, f"tri_step{k}")
        steps_ms.append(round(float(e) * 1000, 1))
        # 位移必须**实测**：IK 没兑现时 `_shift_tip` 会原地不动，再抓帧只会得到重复视角
        _pc, _ = kin.fk(np.asarray(q1, float), cam)
        _pc = np.asarray(_pc, float)
        _prev = np.asarray(views[-1].get("pcam"), float)
        _moved = float(np.linalg.norm(_pc - _prev))
        if _moved < 0.002:
            track_fail = f"第 {k} 步腕相机只动了 {_moved * 1000:.1f} mm（臂没兑现）"
            break
        time.sleep(0.9)
        frk = wrist_freeze(img_dir, f"{tag}_v{k:02d}", arm=arm)
        imk = frk.get("img")
        if imk is None:
            track_fail = f"第 {k} 帧取图失败"
            break
        gk = cv2.cvtColor(imk, cv2.COLOR_BGR2GRAY)
        nxt, ok = _klt_track(gray_prev, gk, pts_cur)
        n_ok = 0 if nxt is None else int(np.sum(ok))
        if nxt is None or n_ok < 8:
            track_fail = f"第 {k} 帧跟踪只剩 {n_ok} 个角点"
            break
        pts_cur = nxt[ok]
        idx0 = idx0[ok]
        src = pts[idx0].astype(np.float32)
        dst = pts_cur.astype(np.float32)
        # 用**相似变换**（4 自由度）。不用单应：点落在曲面的一小片时，单应能把 2D 残差
        # 压到 1 px 却把 uv 外推错（实测深度一致差 62 mm）；相似变换残差大一点但外推稳。
        M, _inl = cv2.estimateAffinePartial2D(src, dst, method=cv2.LMEDS)
        if M is None:
            track_fail = f"第 {k} 帧相似变换拟合失败"
            break
        Hm = np.vstack([M, [0.0, 0.0, 1.0]])
        if _poly is not None and len(src) > 10:
            # 多边形跟着目标一起搬到第 k 帧；落在其外的点多半是桌面/背景，剔掉后重拟合
            _w = _homog_pts(Hm, _poly)
            _inner = []
            for _i, _p in enumerate(dst):
                if cv2.pointPolygonTest(np.int32(np.round(_w)), (float(_p[0]), float(_p[1])), False) >= 0:
                    _inner.append(_i)
            if 8 <= len(_inner) < len(src):
                src, dst = src[_inner], dst[_inner]
                idx0 = idx0[_inner]
                pts_cur = pts_cur[_inner]
                _M2, _inl2 = cv2.estimateAffinePartial2D(src, dst, method=cv2.LMEDS)
                if _M2 is not None:
                    Hm = np.vstack([_M2, [0.0, 0.0, 1.0]])
        pred = _homog_pts(Hm, src)
        res_px = float(np.median(np.linalg.norm(pred - dst, axis=1)))
        _h3 = Hm @ np.array([u0, v0, 1.0])
        uvk = _h3[:2] / (_h3[2] if abs(_h3[2]) > 1e-9 else 1.0)
        views.append({"tag": f"v{k}", "q": np.asarray(q1, float),
                      "uv": [float(uvk[0]), float(uvk[1])],
                      # score = 1 − 残差/16  ⇔  score≥0.5 等价于"中位重投影残差 ≤8 px"
                      "score": float(np.clip(1.0 - res_px / 16.0, 0.0, 1.0)),
                      "img": imk, "pts": pts_cur.copy(), "reproj_px": round(res_px, 2),
                      "pcam": _pc.round(4).tolist()})
        gray_prev = gk

    if len(views) < 2:
        return {"ok": False, "reason": f"多视角跟踪失败：{track_fail or '只有 1 帧'}",
                "n_features": int(len(pts)), "detector": det_src}

    rays = []
    for v in views:
        p, Rc = kin.fk(np.asarray(v["q"], float), cam)
        dirv = Rc @ _ray_from_px(float(v["uv"][0]), float(v["uv"][1]), K, D)
        nn = float(np.linalg.norm(dirv)) or 1.0
        rays.append((np.asarray(p, float), dirv / nn))
    A_ = np.zeros((3, 3))
    b_ = np.zeros(3)
    for p, dv in rays:
        M_ = np.eye(3) - np.outer(dv, dv)
        A_ += M_
        b_ += M_ @ p
    try:
        P = np.linalg.lstsq(A_, b_, rcond=None)[0]
    except Exception:  # noqa: BLE001
        P = np.mean([p for p, _ in rays], axis=0)
    dl = [float(np.linalg.norm(np.cross(np.asarray(P, float) - p, dv))) for p, dv in rays]
    max_gap = max(dl) if dl else 0.0
    depthA = float(np.linalg.norm(np.asarray(P, float) - np.asarray(pA, float)))
    reproj = [float(v.get("reproj_px") or 0.0) for v in views[1:]]
    med_reproj = float(np.median(reproj)) if reproj else 0.0
    quality = float(np.clip(1.0 - med_reproj / 16.0, 0.0, 1.0))

    # ---- 存档：A/B 对应点、每帧、一小段视频 ----
    marked = {}
    try:
        box = (x0, y0, x0 + 2 * half, y0 + 2 * half)
        vA = views[0]
        vB = views[-1]
        _lab_a = "A %s n=%d uv=(%.0f,%.0f)" % (det_src, len(vA["pts"]), u0, v0)
        _lab_b = "%s tracked n=%d reproj=%.2fpx score=%.2f" % (
            vB["tag"], len(vB["pts"]), float(vB["reproj_px"]), float(vB["score"]))
        imA_m = _tri_mark(vA["img"], vA["pts"], vA["uv"], (0, 255, 0), _lab_a,
                          box=(box if _poly is None else None))
        imB_m = _tri_mark(vB["img"], vB["pts"], vB["uv"], (0, 0, 255), _lab_b)
        if _poly is not None:
            cv2.polylines(imA_m, [np.int32(np.round(_poly))], True, (0, 255, 255), 2)
            try:
                _A2, _ii = cv2.estimateAffinePartial2D(views[0]["pts"].astype(np.float32),
                                                       views[-1]["pts"].astype(np.float32),
                                                       method=cv2.LMEDS)
                if _A2 is not None:
                    _w2 = _homog_pts(np.vstack([_A2, [0.0, 0.0, 1.0]]), _poly)
                    cv2.polylines(imB_m, [np.int32(np.round(_w2))], True, (0, 255, 255), 2)
            except Exception:  # noqa: BLE001
                pass
        pA_m = os.path.join(d, f"{tag}_A_marked.jpg")
        pB_m = os.path.join(d, f"{tag}_B_marked.jpg")
        pP_m = os.path.join(d, f"{tag}_match.jpg")
        cv2.imwrite(pA_m, imA_m)
        cv2.imwrite(pB_m, imB_m)
        cv2.imwrite(pP_m, np.hstack([imA_m, imB_m]))
        # 每帧都要标上它自己的 uv（这样能直接看出 uv 是怎么随视角走的）
        tiny = []
        writer = None
        try:
            pV = os.path.join(d, f"{tag}_track.mp4")
            writer = cv2.VideoWriter(pV, cv2.VideoWriter_fourcc(*"mp4v"), 5.0, (W, H))
        except Exception:  # noqa: BLE001
            writer = None
            pV = None
        for k, v in enumerate(views):
            _lab = "%s uv=(%.0f,%.0f)" % (v["tag"], float(v["uv"][0]), float(v["uv"][1]))
            fr = _tri_mark(v["img"], v["pts"], v["uv"], (255, 160, 0), _lab)
            if writer is not None:
                try:
                    writer.write(fr)
                except Exception:  # noqa: BLE001
                    pass
            tiny.append(cv2.resize(fr, (W // 4, H // 4)))
        if writer is not None:
            try:
                writer.release()
            except Exception:  # noqa: BLE001
                pass
        pM = os.path.join(d, f"{tag}_frames.jpg")
        cv2.imwrite(pM, np.hstack(tiny))
        marked = {"A": pA_m, "B": pB_m, "pair": pP_m, "frames": pM, "video": pV,
                  "note": "A=绿(ORB角点+uv) B=红(跟踪后角点+投影uv)；frames/video 是整段"}
    except Exception as exc:  # noqa: BLE001
        marked = {"error": f"{type(exc).__name__}: {exc}"}

    res = {"ok": True, "arm": arm, "world": [round(float(v), 4) for v in P],
           "n_views": len(views), "method": "multiview_orb_klt",
           "baseline_vec": [round(float(v), 4) for v in _bvec],
           "baseline_mm_cmd": base_mm_cmd, "baseline_mm_used": base_mm,
           "baseline_mm_meas": round(float(np.linalg.norm(
               np.asarray(views[-1]["pcam"], float) - np.asarray(views[0]["pcam"], float))) * 1000, 1),
           "step_mm": round(base_mm / n_steps, 1), "steps": n_steps,
           "depth_mm": round(depthA * 1000, 1),
           "ray_gap_mm": round(max_gap * 1000, 1),
           "uv": {views[0]["tag"]: [round(views[0]["uv"][0], 1), round(views[0]["uv"][1], 1)],
                  views[-1]["tag"]: [round(views[-1]["uv"][0], 1), round(views[-1]["uv"][1], 1)]},
           "match_score": {views[0]["tag"]: 1.0, views[-1]["tag"]: round(quality, 3)},
           "n_features": int(len(idx0)), "detector": det_src,
           "mask_source": mask_source, "polygon": (np.round(_poly, 1).tolist()
                                                   if _poly is not None else None),
           "affine_reproj_px": round(med_reproj, 2),
           "view_uv": {v["tag"]: [round(v["uv"][0], 1), round(v["uv"][1], 1)] for v in views},
           "q_A": [float(x) for x in qA],
           "step_err_mm": steps_ms, "track_fail": track_fail,
           "patch_px": int(patch), "patch_source": str(patch_source),
           "marked": marked, "z_used": "head_camera",
           "note": "world = 多视角射线最小二乘；**z 不可信，调用方只用 xy**（§2.6）"}
    if quality < thresh:
        res["warn"] = f"跟踪残差偏大（score={quality:.3f} < {thresh}），对应点可能不可信"
    if max_gap > 0.02:
        res["warn"] = (res.get("warn", "") +
                       f" 射线残差 max={max_gap*1000:.0f} mm（门限 20 mm）").strip()
    return res


def _auto_patch_px(target, arm):
    """模板边长按目标**表观像素尺寸**定（SKILL §2.6）：patch ≈ 1.25 × ext·fx/d。

    只用内参 + FK 光心 + 目标几何，不碰外参平移；拿不到就返回 None（退回旧默认 100）。
    返回 (patch_px, 目标表观宽度 px)。
    """
    try:
        from .perception import wrist_intr
        fx = float(wrist_intr(arm)["K"][0][0])
        kin = Kin(arm=arm)
        pc, _ = kin.fk(np.asarray(state()[arm], float), f"{arm}_wrist_camera_link")
        c = np.asarray(target.get("center_world") or [0.0, 0.0, 0.0], float)
        d = float(np.linalg.norm(c - pc))
        ext = min(float(target.get("extent_short_m") or 0.04),
                  float(target.get("extent_long_m") or 0.04))
        obj_px = ext * fx / max(d, 0.05)
        return int(np.clip(round(1.25 * obj_px), 24, 140)), round(obj_px, 1)
    except Exception:  # noqa: BLE001
        return None, None


def refine_target_by_tri(target, uv, arm="left", img_dir=None, tag="tri_fix",
                         baseline_mm=60.0, patch=None, settle_s=15.0, steps=6,
                         depth_tol_mm=None, mask=None):
    """**固化三角化**：只把目标的 **xy** 换成双视角实测值；**z 一律保留头相机 `z_top`**。

    - 回原位用 `jpath` 回 A 视角关节值（旧的相对位姿原语已删除）；
    - tri 只覆盖 xy（§2.6）；tri 的 z 仅作诊断（`dz_mm`），**不再回写 `z_top`**；
    - 下探深度靠 §2.3 的 `z_floor` + 接触反馈兜底；头 z 偏差按 §0.5 #8 复核；
    - `patch=None` → 按目标表观像素尺寸自动定（`_auto_patch_px`）；显式给 = operator 覆盖。
    """
    obj_px = None
    if patch is None:
        patch_px, obj_px = _auto_patch_px(target, arm)
        patch_source = "auto" if patch_px else "default"
        patch_px = int(patch_px or 100)
    else:
        patch_px, patch_source = int(np.clip(int(patch), 20, 200)), "operator"
    tri = triangulate_target(uv, arm=arm, baseline_mm=baseline_mm,
                             img_dir=img_dir, patch=patch_px,
                             patch_source=patch_source,
                             tag=tag, settle_s=settle_s, to_demo=False,
                             steps=steps, mask=mask)
    if not tri.get("ok"):
        return {"ok": False, "tri": tri, "reason": "三角化失败"}
    try:
        qA = tri.get("q_A")
        if qA is not None:
            call({"cmd": "jpath", "arm": arm, "q": [float(v) for v in qA],
                  "dur": 5.0, "label": "tri_back"})
            time.sleep(0.4)
    except Exception as exc:  # noqa: BLE001
        tri["back_error"] = f"{type(exc).__name__}: {exc}"

    # ---- 三角化 xy 的独立一致性判据（SKILL §2.6）----
    # 做法：把三角化出的点（**用头相机的 z_top**，tri 的 z 不可信）投到头相机图里，
    # 读那个像素的**深度**，和"头相机光心到该点的距离"比。
    # 为什么不用头相机的 `center_world`：它是个**质心**，对细长目标会离 uv 点很远
    # （细长目标上差 10 cm 很常见），拿它当"同一个点"会把质心偏移算成三角化误差。
    # 深度图是逐像素的独立测距，和 uv 点在同一个位置，与被测目标的形状无关。
    try:
        _fr = target.get("frame") or {}
        _dpath = _fr.get("depth") or ""
        _kpath = _fr.get("K_file") or ""
        _zz = float(target.get("z_top") or target["center_world"][2])
        _tol = float(depth_tol_mm if depth_tol_mm is not None else
                     (os.environ.get("LITE_TRI_DEPTH_TOL_MM") or 35.0))
        # 只有"顶面接近平面"的目标才用这条判据：曲面/穹顶目标（例如果实）在同一像素上
        # 头相机测到的是曲面更低处，和"z_top 平面上的点"本来就差几十毫米，
        # 拿它当"对应点漂移"会误杀。以目标框内深度跨度 >25 mm 判定为曲面 → 跳过并注明。
        _curved = False
        try:
            _bb = target.get("cloud_bbox") or target.get("bbox_px")
            if _dpath and os.path.exists(_dpath) and _bb and len(_bb) == 4:
                _Dc = np.load(_dpath).astype(float)
                _z0, _z1 = int(min(_bb[1], _bb[3])), int(max(_bb[1], _bb[3]))
                _x0, _x1 = int(min(_bb[0], _bb[2])), int(max(_bb[0], _bb[2]))
                _w = _Dc[max(0, _z0):_z1, max(0, _x0):_x1]
                _w = _w[_w > 0]
                if _w.size > 50:
                    _mm = _w * 1000.0 if _w.max() < 20 else _w
                    _spread = float(np.percentile(_mm, 95) - np.percentile(_mm, 5))
                    tri["head_depth_spread_mm"] = round(_spread, 1)
                    _curved = _spread > 25.0
        except Exception:  # noqa: BLE001
            _curved = False
        if _curved:
            tri["depth_check_ok"] = None
            tri["depth_check_note"] = (f"目标表面深度跨度 {tri.get('head_depth_spread_mm')} mm"
                                       "（曲面），头相机深度不参与判据")
        if _dpath and os.path.exists(_dpath) and _kpath and os.path.exists(_kpath) and not _curved:
            from .perception import head_extrinsics
            _R, _t = head_extrinsics()
            _Kh = np.load(_kpath)
            _Dm = np.load(_dpath).astype(float)
            _p = np.array([float(tri["world"][0]), float(tri["world"][1]), _zz])
            _pc = _R.T @ (_p - np.asarray(_t, float).reshape(3))
            if _pc[2] > 0.05:
                _uvh = _Kh @ _pc
                _uh, _vh = int(round(_uvh[0] / _uvh[2])), int(round(_uvh[1] / _uvh[2]))
                _h, _w = _Dm.shape[:2]
                if 0 <= _uh < _w and 0 <= _vh < _h:
                    _win = _Dm[max(0, _vh - 3):_vh + 4, max(0, _uh - 3):_uh + 4]
                    _win = _win[_win > 0]
                    if _win.size >= 4:
                        _meas = float(np.median(_win))
                        _meas = _meas * 1000.0 if _meas < 20 else _meas    # m -> mm
                        _pred = float(np.linalg.norm(_p - np.asarray(_t, float).reshape(3))) * 1000.0
                        _dc = round(abs(_meas - _pred), 1)
                        tri["head_uv"] = [_uh, _vh]
                        tri["head_depth_mm"] = round(_meas, 1)
                        tri["depth_pred_mm"] = round(_pred, 1)
                        tri["depth_check_mm"] = _dc
                        tri["depth_tol_mm"] = _tol
                        tri["depth_check_ok"] = bool(_dc <= _tol)
                        if not tri["depth_check_ok"]:
                            tri["warn"] = (tri.get("warn", "") +
                                           f" 头相机深度与三角化不符 {_dc:.0f} mm"
                                           f"（门限 {_tol:.0f}）").strip()
    except Exception as exc:  # noqa: BLE001
        tri["depth_check_error"] = f"{type(exc).__name__}: {exc}"

    t2 = dict(target)
    hx, hy = float(target["center_world"][0]), float(target["center_world"][1])
    z_head = float(target.get("z_top") or target["center_world"][2])
    z_tri = float(tri["world"][2])
    dz_mm = (z_tri - z_head) * 1000.0        # 仅诊断：tri 的 z 不可信，不回写
    t2["center_world"] = [round(float(tri["world"][0]), 4),
                          round(float(tri["world"][1]), 4),
                          float(target["center_world"][2])]
    t2["xy_source"] = "triangulate"
    t2["z_source"] = target.get("z_source") or "head_camera"
    return {"ok": True, "target": t2, "tri": tri,
            "head_xy": [round(hx, 4), round(hy, 4)],
            "tri_xy": [round(float(tri["world"][0]), 4), round(float(tri["world"][1]), 4)],
            "shift_mm": round(float(np.hypot(tri["world"][0] - hx,
                                             tri["world"][1] - hy)) * 1000, 1),
            "dz_mm": round(dz_mm, 1), "z_from_tri": False,
            "z_source": "head_camera",
            "n_features": tri.get("n_features"), "detector": tri.get("detector"),
            "depth_check_mm": tri.get("depth_check_mm"),
            "depth_check_ok": tri.get("depth_check_ok"),
            "affine_reproj_px": tri.get("affine_reproj_px"),
            "marked": tri.get("marked"),
            "patch_px": patch_px, "patch_source": patch_source, "obj_px": obj_px}


QUAT_GRASP_DEFAULT = [0.898069790056665, -0.12191987955558142,
                      -0.056852173518102664, 0.41877682066107463]


def probe_z(x, y, arm="left", z_start=0.62, step_mm=5.0, max_steps=14,
            dur=14.0):
    """**三自由度分工里的"高度"那一环**：把臂移到 (x,y) 上方，再接触下探。

    x 由 DINO 横向闭环给、y 由三角定位给；这里只负责**不依赖任何标定地量出顶面高度**。
    """
    arm = "left" if arm == "left" else "right"
    plan_d = {"pre_pose": [float(x), float(y), float(z_start)],
              "pre_quat": list(QUAT_GRASP_DEFAULT)}   # 左臂抓取朝向（tilt 50°, sign -1）
    mv = move_pre(plan_d, dur=dur, tol=0.020, tries=4, arm=arm)
    if not mv.get("ok"):
        return {"ok": False, "reason": f"移动到上方失败: {mv.get('reason')}",
                "move": mv}
    c = descend_until_contact(arm=arm, step_mm=step_mm, max_steps=max_steps)
    c["above"] = mv.get("actual")
    return c


def descend_until_contact(arm="left", step_mm=6.0, max_steps=12, stall_mm=4.0,
                          backoff_mm=3.0):
    """**接触下探**：一点点往下走，直到夹爪碰到东西。

    旧版读 `rr["error"]`（字段名其实叫 `err`），所以每一步都读到 0、
    永远判不出接触，还白走 14 步。现在**直接用 FK 实测下降量**判断：
    命令降 step_mm 但实际只降了不到 40% ⇒ 被东西挡住了 ⇒ 接触。
    这不依赖任何返回字段，也不依赖标定。
    """
    arm = "left" if arm == "left" else "right"
    kin = Kin(arm=arm)
    z0 = float(kin.fk(np.asarray(state()[arm], float))[0][2])
    trace = []
    for i in range(int(max_steps)):
        p_before = np.asarray(kin.fk(np.asarray(state()[arm], float))[0], float)
        _jpath_move([0.0, 0.0, -float(step_mm) / 1000.0], 1.2,
                      f"contact_{i}", arm=arm)
        p_after = np.asarray(kin.fk(np.asarray(state()[arm], float))[0], float)
        dz = (float(p_before[2]) - float(p_after[2])) * 1000.0     # 实际下降 mm
        trace.append({"i": i, "dz_mm": round(dz, 1),
                      "z": round(float(p_after[2]), 4)})
        if dz < float(step_mm) * 0.4:                              # 降不动 ⇒ 接触
            _jpath_move([0.0, 0.0, float(backoff_mm) / 1000.0], 1.0,
                          "contact_backoff", arm=arm)
            tip = kin.fk(np.asarray(state()[arm], float))[0]
            return {"ok": True, "contacted": True, "steps": i + 1,
                    "tip": [round(float(v), 4) for v in tip],
                    "z_top_est": round(float(p_after[2]), 4),
                    "descended_mm": round((z0 - float(p_after[2])) * 1000, 1),
                    "trace": trace}
    tip = kin.fk(np.asarray(state()[arm], float))[0]
    return {"ok": True, "contacted": False, "steps": int(max_steps),
            "tip": [round(float(v), 4) for v in tip],
            "descended_mm": round((z0 - float(tip[2])) * 1000, 1),
            "trace": trace, "note": "走到上限仍未接触，可能目标不在正下方"}



def _da_probe(tag, arm, img_dir, uv=None):
    """末端接近阶段：**只读**地在当前位姿跑一次 Depth-Anything。

    不动机器人、不下发任何指令。由环境变量 `LITE_DA_PROBE=1` 打开。
    """
    import os
    import subprocess
    import tempfile

    import cv2
    if not (os.path.exists(DA_MODEL) and os.path.exists(DA_EXEC)):
        return {"ok": False, "reason": "DA 模型/运行时不在此平台"}
    try:
        fr = wrist_freeze(img_dir, f"da_{tag}", arm=arm)
        out = tempfile.mkdtemp(prefix=f"dap_{tag}_")
        r = subprocess.run([DA_EXEC, "infer", "--model_file", DA_MODEL,
                            "--input_file", fr["image"], "--enable_dump", "true"],
                           cwd=out, capture_output=True, text=True, timeout=120)
        f = os.path.join(out, "model_infer_output_0_depth.bin")
        if not os.path.exists(f):
            return {"ok": False, "reason": "DA 无输出", "rc": r.returncode}
        d = np.fromfile(f, dtype=np.float32).reshape(252, 448)
        S = 448.0 / 1280.0
        res = {"ok": True, "tag": tag, "image": fr.get("image"),
               "dmin": round(float(d.min()), 3), "dmax": round(float(d.max()), 3)}
        if uv:
            def win(u, v, half=40):
                u0, u1 = max(0, int((u - half) * S)), min(447, int((u + half) * S))
                v0, v1 = max(0, int((v - half) * S)), min(251, int((v + half) * S))
                return d[v0:v1, u0:u1]
            t = win(uv[0], uv[1]); ref = win(420, 620, 60)
            res.update({"target_mean": round(float(t.mean()), 3),
                        "target_std": round(float(t.std()), 3),
                        "ref_mean": round(float(ref.mean()), 3),
                        "diff": round(float(t.mean() - ref.mean()), 3),
                        "snr": round(float((t.mean() - ref.mean()) / (ref.std() + 1e-9)), 2)})
        dn = (d - d.min()) / (d.max() - d.min() + 1e-9)
        col = cv2.applyColorMap((dn * 255).astype(np.uint8), cv2.COLORMAP_INFERNO)
        png = os.path.join(img_dir or "/tmp", f"da_{tag}_view.jpg")
        cv2.imwrite(png, np.vstack([cv2.resize(fr["img"], (1280, 720)),
                                    cv2.resize(col, (1280, 720), interpolation=cv2.INTER_NEAREST)]))
        res["view"] = png
        return res
    except Exception as exc:  # noqa: BLE001
        return {"ok": False, "reason": f"{type(exc).__name__}: {exc}"}



def grasp(target, img_dir=None, tilt_deg=None, pre_dz=PRE_DZ, y_bias=0.0,
          dry_run=False, lat_tol_mm=LAT_TOL_MM, roll_deg=0.0, try_poses=2,
          arm="auto", min_margin=0.02, max_pos_err=0.015, containers=None,
          prefer="auto", vision="none", uv_hint=None, stop_at_pre=False,
          home_before=True):
    """从"已识别目标"到"闭爪+抬升验证"的完整流程。

    重构：**抓取方式（顶抓/侧抓）是技能，与用哪条臂无关**；而可达性
    又与方式强耦合，所以先把 (臂 × 方式) 联合枚举、按可行性排序，再执行。
    `prefer="auto"` 是默认：高圆柱会自动选侧抓，块/板选顶抓，臂按可达性选。

    （本函数 曾因一次批量替换被误删，此处按原逻辑重建。）
    """
    # 运控在 DWELL 时 goto 会被静默拒绝，先强制 RUNNING 再动。
    ensure_running()
    pick = None
    if arm not in ("left", "right") or prefer not in ("top", "side"):
        _combo = choose_arm_strategy(
            target,
            arm=(arm if arm in ("left", "right") else None),
            strategy=(prefer if prefer in ("top", "side") else None))
        _best = _combo.get("best")
        if not _best:
            return {"ok": False, "route": "no_feasible_combo",
                    "reason": "两臂 × 顶抓/侧抓 都没有可行组合（见 combos）",
                    "combos": _combo.get("options")}
        arm, prefer = _best["arm"], _best["strategy"]
        pick = _combo
    # **容器内目标直接拒绝**（事故）
    hit_box = in_any_container(target, containers or target.get("container_boxes"))
    if hit_box is not None:
        return {"ok": False, "arm": arm, "rejected": "inside_container",
                "hit_container": hit_box, "route": "rejected",
                "reason": (f"目标在容器内（bbox={hit_box}），拒绝抓取。"
                           f"盒内物体不是「散在台面上的目标」；强行抓会退回 top 模式盲扫，"
                           f"把旁边真正的目标扫下桌。请用 exclude_boxes 过滤候选后重选。")}
    if prefer == "top":
        top = _grasp_top_impl(target, img_dir=img_dir, tilt_deg=tilt_deg, pre_dz=pre_dz,
                              y_bias=y_bias, dry_run=dry_run, lat_tol_mm=lat_tol_mm,
                              roll_deg=roll_deg, try_poses=try_poses, arm=arm,
                              min_margin=min_margin, max_pos_err=max_pos_err,
                              vision=vision, uv_hint=uv_hint,
                              stop_at_pre=bool(stop_at_pre),
                              home_before=bool(home_before))
        top["route"] = "top"
        top["auto_arm"] = pick
        top["chosen"] = pick
        return top
    side = grasp_side_arm(target, arm, img_dir=img_dir, dry_run=dry_run,
                          min_margin=min_margin, max_pos_err=max_pos_err,
                          vision=vision, uv_hint=uv_hint,
                          stop_at_pre=bool(stop_at_pre),
                          home_before=bool(home_before))
    side["chosen_by"] = "auto(枚举)" if pick else "requested"
    side["chosen"] = pick
    side["route"] = "side"
    side["auto_arm"] = pick
    # auto 判定要求侧抓时，侧抓失败就到此为止（顶抓对高圆柱物理不可行）
    if prefer == "side" and not side.get("ok") and not dry_run:
        side["route"] = "side_only"
        side["no_top_fallback"] = "高圆柱/顶抓不可行：不做顶抓回退"
        return side
    if side.get("ok") or dry_run or arm == "left":
        return side
    top = _grasp_top_impl(target, img_dir=img_dir, tilt_deg=tilt_deg, pre_dz=pre_dz,
                          y_bias=y_bias, dry_run=dry_run, lat_tol_mm=lat_tol_mm,
                          roll_deg=roll_deg, try_poses=try_poses, arm=arm,
                          min_margin=min_margin, max_pos_err=max_pos_err)
    top["route"] = "top_fallback"
    top["side_attempt"] = {k: side.get(k) for k in ("ok", "reason", "plan", "grasp_check")}
    top["auto_arm"] = pick
    top["chosen"] = pick
    return top


def servo_dino(arm="left", aim_px=None, target_uv=None, iters=4, probe_mm=0.04,
               damping=0.6, tol_px=15.0, dur=2.5, max_total_mm=120.0,
               min_score=0.70, min_y_response=700.0, axes="x", grid=20,
               frame_wh=(1280, 720)):
    """**DINO 图像伺服**：把目标像素推到夹爪中轴（不依赖标定、不依赖模板匹配）。

    （重建：本函数曾被一次批量区间替换误删，与 `descend_until_contact` 同批。）

    四条硬约束（少一条就会把臂甩出 40 cm，实测把泡沫扫飞过）：
      1. **只闭环横向 u**。y 方向响应只有 ~−400 px/m，反解要 125 mm 位移，不具备闭环条件。
      2. **累计位移上限** `max_total_mm`。
      3. **跟踪守卫**：score < `min_score` 立即中止。
      4. **工作区边界**：tip 越界立即中止。

    `target_uv` 给了就**自动把 DINO 的 query 重锁到该格**（不依赖 yaml 里写死的 query）。
    ⚠️ DINO 独占腕相机，`aim_px` 必须由调用方提前用 `servo_look` 测好。
    """
    from .dino_tracker import DinoTracker
    if not aim_px:
        return {"ok": False, "reason": "需要 aim_px=[u,v]（先调 grasp_servo_look 取）"}
    aim = np.asarray(aim_px, float)[:2]
    trk = DinoTracker()
    st = trk.start()
    if not st.get("ok"):
        return {"ok": False, "reason": st.get("reason"), "detail": st}
    try:
        # 目标格每次识别后动态重锁，不写死
        lock_info = None
        if target_uv:
            gx, gy = trk.uv_to_grid(float(target_uv[0]), float(target_uv[1]),
                                    width=int(frame_wh[0]), height=int(frame_wh[1]),
                                    grid=int(grid))
            lock_info = {"target_uv": [float(target_uv[0]), float(target_uv[1])],
                         "grid": [gx, gy]}
            trk.relock(gx, gy)
        cur = trk.latest(timeout=2.0)
        if cur is None:
            return {"ok": False, "reason": "DINO 无输出"}
        p0 = np.array([cur["px"], cur["py"]], float)

        J = np.zeros((2, 2))
        probes = []
        for axis in (0, 1):
            v3 = [0.0, 0.0, 0.0]
            v3[axis] = float(probe_mm)
            _jpath_move(v3, dur, f"dino_probe_{'xy'[axis]}", arm=arm)
            time.sleep(0.45)
            a2 = trk.latest(timeout=1.5)
            _jpath_move([-v3[0], -v3[1], 0.0], dur, "dino_probe_back", arm=arm)
            time.sleep(0.3)
            if a2 is None:
                return {"ok": False, "reason": "探测时 DINO 无输出", "probes": probes}
            d = np.array([a2["px"], a2["py"]], float) - p0
            J[:, axis] = d / float(probe_mm)
            probes.append({"axis": "xy"[axis], "d_px": d.round(1).tolist(),
                           "score": round(float(a2["score"]), 3)})

        res = {"ok": True, "arm": arm, "aim_px": aim.round(1).tolist(),
               "query_lock": lock_info, "J_px_per_m": J.round(1).tolist(),
               "probes": probes, "dino_startup": st, "axes": axes, "tol_px": tol_px,
               "max_total_mm": max_total_mm, "min_score": min_score}
        if abs(float(J[0, 0])) < 100.0:
            res.update(ok=False, reason=f"u 方向响应也太弱 {J[0,0]:.0f} px/m")
            return res
        y_ok = abs(float(J[1, 1])) >= float(min_y_response)
        res["y_closed_loop"] = bool(y_ok and "y" in str(axes))
        if not res["y_closed_loop"]:
            res["note"] = (f"y 响应 {J[1,1]:.0f} px/m < {min_y_response:.0f} → 不闭环前后，"
                           "只修横向")

        total = np.zeros(2)
        limit = float(max_total_mm) / 1000.0
        trail, stop_reason = [], None
        for it in range(int(iters)):
            cur = trk.latest(timeout=1.5)
            if cur is None:
                stop_reason = "DINO 无输出"
                break
            if float(cur["score"]) < float(min_score):
                stop_reason = f"score {cur['score']:.2f} < {min_score}（跟踪不可信）"
                break
            err = aim - np.array([cur["px"], cur["py"]], float)
            trail.append({"it": it, "px": [round(cur["px"], 1), round(cur["py"], 1)],
                          "err": err.round(1).tolist(), "score": round(float(cur["score"]), 3)})
            if float(np.linalg.norm(err)) <= float(tol_px):
                break
            step = np.zeros(2)
            step[0] = err[0] / float(J[0, 0]) * float(damping)
            if res["y_closed_loop"]:
                step[1] = err[1] / float(J[1, 1]) * float(damping)
            n = float(np.linalg.norm(step))
            if n > 0.08:
                step *= 0.08 / n
            if float(np.linalg.norm(total + step)) > limit:
                stop_reason = (f"累计位移 {np.linalg.norm(total + step)*1000:.0f} mm "
                               f"达到上限 {max_total_mm:.0f}")
                break
            _jpath_move([float(step[0]), float(step[1]), 0.0], max(dur, n / 0.04),
                          f"dino_servo_{it}", arm=arm)
            total += step
            time.sleep(0.45)
            stq = state()
            tip = Kin(arm=arm).fk(np.asarray(stq[arm], float))[0]
            if not (-0.60 <= float(tip[1]) <= -0.15) or abs(float(tip[0])) > 0.38:
                stop_reason = f"tip 越界 {np.round(tip,3).tolist()} → 停止"
                break
        res["iters"] = trail
        res["total_mm"] = [round(float(v), 4) for v in total]
        if stop_reason:
            res["stop_reason"] = stop_reason
        cur = trk.latest(timeout=1.5)
        if cur is not None:
            e = aim - np.array([cur["px"], cur["py"]], float)
            res["err_px_final"] = e.round(1).tolist()
            res["converged"] = bool(float(np.linalg.norm(e)) <= float(tol_px))
            res["target_px_final"] = [round(cur["px"], 1), round(cur["py"], 1)]
        else:
            res["converged"] = False
        stq = state()
        tip = Kin(arm=arm).fk(np.asarray(stq[arm], float))[0]
        res["tip"] = [round(float(v), 4) for v in tip]
        return res
    finally:
        trk.stop()


def look_wrist(target, arm="auto", img_dir=None, tag="wrist", tilt_deg=None):
    """**两步流程第①步**：把臂移到目标上方（pre），冻结一帧腕图交给 dsh 看。

    之后 dsh 给出目标中心像素 uv=[u,v]，再调
    `grasp_execute(target, prefer=..., arm=..., vision="cloud", uv=uv)`。

    为什么分两步：`cloud_vision.ask()` 是"发出去然后阻塞等答案"，而调用方（dsh）此刻
    正被同一个工具调用阻塞，没法同时看图并回答。所以把"看图"提到工具外面。

    重写：本函数的函数体曾被一次误操作替换成 `grasp()` 的副本，引用了
    `prefer`/`containers` 等未定义变量，调用即抛 `UnboundLocalError`
    （记录见 `/root/lite_ws/_gray_foam_grasp_issue.md` §6）。现在只做
    「plan → 到 pre → 拍图」三件事，不碰抓取分支。
    """
    pick = None
    if arm not in ("left", "right"):
        pick = choose_arm(target)
        arm = pick.get("arm") or "right"
    pl = plan(target, arm=arm, tilt_deg=tilt_deg)
    if not pl.get("ok"):
        return {"ok": False, "arm": arm,
                "reason": f"pre 位姿无解（该臂够不到或姿态不可行）",
                "plan": {k: pl.get(k) for k in ("tilt_deg", "sign", "pre_pose",
                                                "grasp_tip_z", "ik", "reason")}}
    mv = move_pre(pl, arm=arm)
    if not mv.get("ok"):
        return {"ok": False, "arm": arm, "reason": "pre 未到位", "plan": pl, "move": mv}
    fr = wrist_freeze(img_dir, tag, arm=arm)
    return {"ok": True, "arm": arm, "auto_arm": pick,
            "plan": {k: pl.get(k) for k in ("tilt_deg", "sign", "opening_axis",
                                            "pre_pose", "pre_quat", "grasp_tip_z")},
            "image": fr.get("image"), "frame_shape": fr.get("shape"),
            "z_plane": float(target["z_top"]),
            "pre_err": mv.get("err"), "pre_actual": mv.get("actual"),
            "next": ("请 dsh 看 image 给目标中心像素 uv=[u,v]，然后 "
                     "grasp_execute(target, prefer=<同>, arm=<同>, vision='cloud', uv=[u,v])")}


# ------------------------------------------------------------------ 抽搐/卸力自检
def diagnose_motion(root_dir=None):
    """四阶段定量自检（不需要模型，只看关节曲线）：

    A 冻结保持 8 s   -> 漂移应 < 0.02 rad（否则是"卸力"）
    B 单关节阶跃 0.1 -> 峰值速度应 < 0.6 rad/s（否则是"抽搐"）
    C 保持 4 s
    D 故意停发 1 s   -> 下垂应 < 0.01 rad，且恢复无回跳
    """
    import threading
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import MultiThreadedExecutor
    from sensor_msgs.msg import JointState
    from move_msgs.msg import MoveTarget, MoveTargetArray
    from .motion_service import RIGHT, LEFT, RATE

    rclpy.init()
    node = Node("lite_grasp_diag")
    lock = threading.Lock()
    meas = {}
    trace = []
    pub = node.create_publisher(MoveTargetArray, "/lite_move_controller/task_target", 20)
    tgt = {"left": None, "right": None}
    on = {"v": False}

    def cb(msg):
        with lock:
            meas.update(dict(zip(msg.name, msg.position)))
            if all(n in meas for n in LEFT + RIGHT):
                trace.append([time.monotonic()] + [meas[n] for n in LEFT + RIGHT])

    node.create_subscription(JointState, "/joint_states", cb, 20)

    def pub_loop():
        nxt = time.monotonic()
        seq = 0
        while rclpy.ok():
            now = time.monotonic()
            if now < nxt:
                time.sleep(min(nxt - now, 0.002))
                continue
            nxt = max(nxt + 1 / RATE, now)
            if not on["v"]:
                continue
            with lock:
                lt, rt = tgt["left"], tgt["right"]
                seq += 1
            if not lt or not rt:
                continue
            msg = MoveTargetArray()
            stamp = node.get_clock().now().to_msg()
            for arm, q in (("left", lt), ("right", rt)):
                it = MoveTarget()
                it.header.stamp = stamp
                it.header.frame_id = "world_root"
                it.arm = arm
                it.frame_id = "world_root"
                it.target_type = MoveTarget.TARGET_JOINTS
                it.joint_positions = [float(v) for v in q]
                it.params_valid = False
                it.timeout_ms = 1000.0
                it.sequence = seq
                msg.targets.append(it)
            pub.publish(msg)

    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    threading.Thread(target=pub_loop, daemon=True).start()
    time.sleep(1.5)
    out = {}
    try:
        pos = dict(meas)
        with lock:
            tgt["left"] = [pos[n] for n in LEFT]
            tgt["right"] = [pos[n] for n in RIGHT]
        on["v"] = True
        time.sleep(0.8)
        call({"cmd": "enable"})
        time.sleep(1.5)
        a0 = dict(meas)
        time.sleep(8.0)
        a1 = dict(meas)
        out["A_hold_drift_rad"] = round(max(abs(a1[n] - a0[n]) for n in RIGHT), 5)
        with lock:
            tgt["right"] = list(tgt["right"])
        idx = RIGHT.index("right_shoulder_pitch")
        with lock:
            tgt["right"][idx] += 0.10
        t_b = time.monotonic()
        time.sleep(6.0)
        seg = [r for r in trace if r[0] >= t_b]
        vmax = 0.0
        for p, q in zip(seg, seg[1:]):
            dt = q[0] - p[0]
            if dt > 1e-4:
                vmax = max(vmax, abs(q[1 + 7 + idx] - p[1 + 7 + idx]) / dt)
        out["B_step_peak_rad_s"] = round(vmax, 3)
        time.sleep(4.0)
        c0 = dict(meas)
        on["v"] = False
        time.sleep(1.0)
        d1 = dict(meas)
        on["v"] = True
        time.sleep(0.5)
        d2 = dict(meas)
        out["D_gap_sag_rad"] = round(max(abs(d1[n] - c0[n]) for n in RIGHT), 5)
        out["D_resume_jump_rad"] = round(max(abs(d2[n] - c0[n]) for n in RIGHT), 5)
        out["verdict"] = {
            "droop_ok": out["A_hold_drift_rad"] < 0.02 and out["D_gap_sag_rad"] < 0.01,
            "twitch_ok": out["B_step_peak_rad_s"] < 0.6,
        }
        out["trace_samples"] = len(trace)
    finally:
        on["v"] = False
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except Exception:  # noqa: BLE001
            pass
    if root_dir:
        Path(root_dir).mkdir(parents=True, exist_ok=True)
        (Path(root_dir) / "diag_motion.json").write_text(json.dumps(out, indent=2))
        (Path(root_dir) / "diag_trace.json").write_text(json.dumps(
            [[round(r[0] - trace[0][0], 4)] + [round(v, 6) for v in r[1:]] for r in trace]))
    return out


# ================================================================ 云端在环识别
# 用户要求：**初始目标识别在云端做，夹爪修正用的腕图也交云端分析**，板端不做识别。
# 板端职责收窄成：出冻结帧 -> 等云端结论 -> 像素变点云变世界坐标 -> 规划执行。
def _img_dir(img_dir):
    if img_dir is None:
        return None
    p = Path(img_dir)
    p.mkdir(parents=True, exist_ok=True)
    return p


def head_freeze(img_dir=None, tag="head", jpeg_quality=92):
    """取一帧头相机并**冻结**（rgb jpg + depth npy 一起落盘）。

    冻结是关键：云端看得是这张图，板端算 3D 用的也必须是这张图的深度，
    否则"框"和"深度"对不上（历史事故：用旧帧的框去套新帧）。
    """
    import cv2
    from .perception import grab_head
    img, depth, K = grab_head()
    d = _img_dir(img_dir)
    out = {"ok": True, "shape": list(img.shape), "K": np.asarray(K, float).tolist()}
    if d is not None:
        jpg = d / f"{tag}.jpg"
        cv2.imwrite(str(jpg), img, [int(cv2.IMWRITE_JPEG_QUALITY), int(jpeg_quality)])
        npy = d / f"{tag}_depth.npy"
        np.save(npy, depth)
        np.save(d / f"{tag}_K.npy", np.asarray(K, float))   # 复用冻结帧时内参也得在
        out.update({"image": str(jpg), "depth": str(npy),
                    "K_file": str(d / f"{tag}_K.npy")})
    return out


def detect_target_cloud(img_dir=None, tag="detect", spec=None, timeout=None,
                        roi=None, min_points=60, label_hint=None,
                        reuse_frame=False, reuse_answer=False):
    """**云端识别目标位置** → 板端框内点云算 3D。返回 target 可直接喂 plan()。

    reuse_frame : 复用已落盘的冻结帧（重算几何时用，保证"同一张图"，臂动了也不影响）
    reuse_answer: 复用已有云端回复（换算法/改几何参数时不必再问云端）
    """
    import cv2
    from . import cloud_vision as CV
    from . import targets as TGT
    d = _img_dir(img_dir)
    if reuse_frame and d is not None and (d / f"{tag}.jpg").exists() \
            and (d / f"{tag}_depth.npy").exists():
        Kmeta = None
        fr = {"ok": True, "image": str(d / f"{tag}.jpg"), "depth": str(d / f"{tag}_depth.npy"),
              "reused": True}
    else:
        fr = head_freeze(img_dir, tag)
    if "image" not in fr:
        return {"ok": False, "reason": "head_freeze 需要 img_dir 才能落盘给云端", "frame": fr}
    img = cv2.imread(fr["image"])
    depth = np.load(fr["depth"])
    K = np.asarray(fr.get("K") or np.load(str(d / f"{tag}_K.npy")), float)
    fr["K"] = K.tolist()
    fr["shape"] = list(img.shape)
    if reuse_answer:
        ap = CV.inbox() / f"{tag}.ans.json"
        ans = json.loads(ap.read_text()) if ap.exists() else {}
        if not ans:
            return {"ok": False, "reason": "没有可复用的云端回复", "frame": fr}
        ans["ok"] = ans.get("ok", True)
        ans["_reused"] = True
    else:
        ans = CV.ask(tag, fr["image"], "head", spec=spec or {
        "task": "在桌面场景里找出要抓的目标，只回答它的像素框（目标类别由调用方决定）",
        "format": "bbox=[x0,y0,x1,y1]（本图实际分辨率）",
        }, meta={"shape": fr["shape"], "hint": label_hint}, timeout=timeout)
    bb = CV.bbox_of(ans, "head")
    if bb is None:
        return {"ok": False, "reason": ans.get("reason") or "云端未给出有效 bbox",
                "answer": ans, "frame": fr}
    tg = TGT.target_from_bbox(img, depth, K, bbox=bb, polygon=ans.get("polygon"),
                              roi=roi, min_points=min_points,
                              label=ans.get("label") or label_hint,
                              save_to=(None if img_dir is None else
                                       str(Path(img_dir) / f"{tag}_geom.jpg")))
    tg["answer"] = ans
    tg["frame"] = fr
    return tg


def detect_target_dsh(img_dir=None, tag="dsh", bbox=None, polygon=None, label=None,
                      roi=None, min_points=60, save_to=None):
    """**dsh 云端检测目标** → 板端只在该像素框内做几何（不做"这是什么"的判断）。

    `config/vision.env` 里的 `deepseek-chat` 是**纯文本模型**，看不了图
    （`grasp_classify` 因此对 16 个候选全返回 unknown/0.2）。所以云端检测走"两步在环"：
      ① bbox 为空 ⇒ 冻结一帧头相机图写盘，返回 image/shape，等 dsh 看图给出像素框；
      ② bbox 给了 ⇒ **复用同一张冻结帧**（深度/K 都是那张图的）算 3D，绝不用新帧套旧框。

    板端职责只剩：冻结帧 -> 框内取深度点 -> 反投影 -> 拟合桌面 -> 出 target。
    """
    import cv2
    from . import targets as TGT
    d = _img_dir(img_dir)
    fr = head_freeze(img_dir, tag)
    if "image" not in fr:
        return {"ok": False, "reason": "需要 img_dir 才能把冻结帧落盘", "frame": fr}
    img = cv2.imread(fr["image"])
    fr["shape"] = list(img.shape)
    # 注意：target 字典里的 "shape" 是**几何形状**（block/slab/...），
    # 图像的尺寸必须叫 frame_shape，否则会把它覆盖掉（实测踩过）。
    out = {"ok": False, "source": "dsh", "frame": fr,
           "image": fr["image"], "frame_shape": list(img.shape),
           "K": np.asarray(fr["K"], float).tolist()}
    if not bbox and not polygon:
        out["need"] = "bbox"
        out["hint"] = ("请 dsh 看这张冻结帧，给出目标的像素框 bbox=[x0,y0,x1,y1]，"
                       "坐标按本图实际分辨率；可选一个 polygon 让几何更紧。"
                       "拿到框后带着 bbox + 同一个 tag 再调一次即可")
        return out
    depth = np.load(fr["depth"])
    K = np.asarray(fr["K"], float)
    tg = TGT.target_from_bbox(img, depth, K, bbox=bbox, polygon=polygon, roi=roi,
                              min_points=min_points, label=label, save_to=save_to)
    if not tg.get("ok"):
        return {**out, "ok": False, "reason": tg.get("reason") or "框内几何失败",
                "geom": tg}
    tg.update({"ok": True, "source": "dsh", "frame": fr, "image": fr["image"],
               "frame_shape": list(img.shape)})
    return tg


def wrist_freeze(img_dir=None, tag="wrist", arm="right"):
    """抓一帧腕相机给云端看（同一张图既给云端也用来算几何）。"""
    d = _img_dir(img_dir)
    path = None if d is None else d / f"{tag}.jpg"
    img = grab_wrist(None if path is None else str(path), arm=arm)
    return {"ok": True, "image": None if path is None else str(path),
            "img": img, "shape": list(img.shape), "arm": arm}


def measure_cloud(img_dir=None, tag="wrist", z_plane=None, arm="right",
                  timeout=None, spec=None, pre_answer=None):
    """**云端在腕图里指出目标中心** → 板端像素→世界→工具系横向偏移。

    pre_answer：**外部已经给出的答案**（如 dsh 看图给的 {"uv":[u,v]}），
        给了就**不走信箱阻塞等待**（`CV.ask` 会先删旧答案再阻塞，所以"先写再问"行不通）。
        这条是为"dsh 在环"的两步流程准备的：dsh 先看冻结帧、给出 uv，
        再带着 uv 调一次，板端只做像素→世界的几何。
    """
    import cv2
    from . import cloud_vision as CV
    if z_plane is None:
        raise ValueError("z_plane required (use target z_top)")
    st = state()
    kin = Kin(arm=arm)
    q = st[arm] if arm in st else st["right"]
    fr = wrist_freeze(img_dir, tag, arm=arm)
    if pre_answer is not None:
        ans = dict(pre_answer)
        ans.setdefault("ok", True)
        ans["_external"] = True
    else:
        ans = CV.ask(tag, fr["image"], "wrist", spec=spec or {
        "task": "这是夹爪腕相机画面（画面下方是夹爪两指，黄线是夹爪中轴）",
        "ask": "给出要抓的物体上、正对夹爪中轴的那个点",
        "format": "uv=[u,v]（本图实际分辨率）",
        }, meta={"shape": fr["shape"], "gripper_mm": st.get(ARM_GRIP_KEY[arm])},
            timeout=timeout)
    uv = CV.bbox_of(ans, "wrist")
    if uv is None:
        return {"ok": False, "reason": ans.get("reason") or "云端未给出目标像素",
                "answer": ans, "frame": fr}
    det = {"ok": True, "u": float(uv[0]), "v": float(uv[1]), "source": "cloud"}
    img = fr["img"]                      # 用**同一张**冻结帧算几何
    out = wrist_offset(img, q, kin, z_plane, det)
    out["answer"] = ans
    out["gripper_mm"] = st.get(ARM_GRIP_KEY[arm])
    out["label"] = ans.get("label")
    if out.get("ok") and fr.get("image"):
        _h, _w = img.shape[:2]
        _cx = int(round(out["k"][0, 2]))
        cv2.line(img, (_cx, 0), (_cx, _h), (0, 255, 255), 1)       # 夹爪中轴
        cv2.drawMarker(img, (int(det["u"]), int(det["v"])), (255, 0, 0),
                       cv2.MARKER_CROSS, 28, 2)                     # 云端给的点
        cv2.putText(img, f"cloud u={det['u']:.0f} v={det['v']:.0f} "
                         f"lat={out['lateral_mm']:.0f}mm",
                    (12, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        cv2.imwrite(str(Path(fr["image"]).with_name(Path(fr["image"]).stem + "_ann.jpg")), img)
        out["annotated"] = str(Path(fr["image"]).with_name(
            Path(fr["image"]).stem + "_ann.jpg"))
    return out


def measure2_cloud(img_dir=None, tag="wrist", z_plane=None, arm="right", timeout=None,
                   pre_answer=None):
    """云端量两次（两帧），差 ≤ 8 mm 才认为可信。

    pre_answer 给了就**只量一次**（同一个外部答案没有"两帧一致性"可言），
    直接标 agree=True —— 外部给的 uv 是可复现的，不是随机采样的读数。
    """
    if pre_answer is not None:
        m = measure_cloud(img_dir, tag, z_plane, arm=arm, timeout=timeout,
                          pre_answer=pre_answer)
        m["agree"] = bool(m.get("ok"))
        m["lat_prev"] = m.get("lateral_mm")
        return m
    a = measure_cloud(img_dir, tag + "_a", z_plane, arm=arm, timeout=timeout)
    time.sleep(0.35)
    b = measure_cloud(img_dir, tag + "_b", z_plane, arm=arm, timeout=timeout)
    if a.get("ok") and b.get("ok"):
        b["agree"] = abs(a["lateral_mm"] - b["lateral_mm"]) <= 8.0
        b["lat_prev"] = a["lateral_mm"]
    else:
        b["agree"] = False
        b["reason_a"] = a.get("reason")
    return b


def center_lateral_cloud(z_plane, img_dir=None, tol_mm=CENTER_TOL_MM, iters=3, lift=0.03,
                         gain=0.9, arm="right", timeout=None, pre_answer=None):
    """腕图**交云端**分析的横向居中。动作逻辑与 center_lateral 完全一致：
    先抬起再横移，避免末端怼着目标修正。

    pre_answer={"uv":[u,v]} 时：dsh 已经在冻结帧上指过目标，直接用它算一次横向偏差。
    """
    arm = "left" if arm == "left" else "right"
    hist = []
    for i in range(iters):
        m = measure2_cloud(img_dir, f"center_i{i}", z_plane, arm=arm, timeout=timeout,
                           pre_answer=pre_answer if i == 0 else None)
        hist.append({k: m.get(k) for k in ("ok", "lateral_mm", "agree", "reason",
                                           "reason_a", "label")})
        if not m.get("ok"):
            return {"ok": False, "reason": "云端量测失败", "hist": hist}
        if m.get("agree") and abs(m["lateral_mm"]) <= tol_mm:
            return {"ok": True, "centered": True, "lateral_mm": m["lateral_mm"], "hist": hist}
        shift = float(np.clip(gain * m["lateral_mm"] / 1000.0, -0.04, 0.04))
        if abs(shift) < 0.003:
            return {"ok": True, "centered": True, "lateral_mm": m["lateral_mm"], "hist": hist}
        st = state()
        p0, R0 = Kin(arm=arm).fk(st[arm] if arm in st else st["right"])
        dxw = (R0[:, 0] * shift).tolist()
        for name, dv in (("lift", [0, 0, lift]), ("shift", dxw), ("lower", [0, 0, -lift])):
            _jpath_move(dv, 2.0, f"ccenter_{i}_{name}", arm=arm)
    return {"ok": True, "centered": False, "lateral_mm": hist[-1].get("lateral_mm"),
            "hist": hist}
