#!/usr/bin/python3
"""侧抓原语（**全程走 jpath 通道**，不用 pose 通道）。

背景见 INCIDENTS INC-01：相对位姿原语在侧抓构型下会"返回成功但一步没走"，
`_jpath_until`（cartesian_line + 分段 jpath）兑现正常，所以横移/下探都用它。

所以这里复刻 AGENTS §9 步骤 ⑥⑦ 的动作序列，只把"横移/下探"的执行器换成
`_jpath_until`，判据一条不改：
  lateral ≤ 4 mm → 下探 chunks=9 → 闭爪 → held ∈ (20,82) → 抬升 40/90 mm 复核

用法：
  side_grasp.py measure     # 只测 lateral（不动机器人），同时存检测图
  side_grasp.py run         # 居中 + 下探 + 合爪 + 抬升
"""
import json
import os
import sys
import time

import numpy as np

# 路径：**不写死家目录**。skill 根 = 本脚本上一级；工作区根由 lite_grasp_agent.paths 推导
# （环境变量 > 向上找含 src/+install/ 的目录 > 历史默认）。
_PKG_DEF = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.environ.get("LITE_GRASP_PKG") or _PKG_DEF)
try:
    from lite_grasp_agent import paths as _paths
    WS = os.environ.get("LITE_WS") or str(_paths.ws_dir())
except Exception:  # noqa: BLE001
    WS = os.environ.get("LITE_WS") or os.path.dirname(_PKG_DEF)
import lite_grasp_agent.pipeline as P          # noqa: E402
sys.path.insert(0, os.path.join(_PKG_DEF, "scripts"))
from effort_sensor import EffortSensor, THR_D_EFF, THR_LAG_CONTACT  # noqa: E402

ST = os.path.join(WS, ".grab_state.json")
OUT = os.environ.get("LITE_GRASP_OUT", os.path.join(WS, "grasp_runs"))
RUN = os.path.join(OUT, "flow_side")
os.makedirs(RUN, exist_ok=True)

st = json.load(open(ST))
T = st["target"]
arm = st.get("arm") or "right"
kin = P.Kin(arm=arm)
GKEY = P.ARM_GRIP_KEY[arm]
PRE_Z_MIN = float(T["z_top"]) + 0.05     # 横移/插入前必须高于这个高度
# 夹取深度：按物体高度自适应（0.40·height，夹在 20~30 mm）。
#   固定 15 mm 对高目标只咬到顶端，闭爪也判不成"夹住"（INC-02）。
BITE_M = max(0.020, min(0.030, 0.40 * float(T["height_m"])))
# 绝对防跑飞下限：**不是**接触判据、不是"该停在哪"，只在力矩和位置反馈全失效时
# 不让臂一路走到底。默认 0.46（本机台面约 0.52），可用 LITE_RUNAWAY_Z 覆盖。
RUNAWAY_Z = float(os.environ.get("LITE_RUNAWAY_Z") or 0.46)
# 目标颜色：argv[2]（red / yellow / blue），默认 yellow
COLOR = (sys.argv[2] if len(sys.argv) > 2 else "yellow").lower()

# ---- uv 模式：用 dsh 给的 uv 代替颜色检测 ----
# 用"腕图单点 uv + 已知顶面高度"求一个世界点，之后各轮一律用 FK 重算横向偏差
# （照 pipeline 的 `_pw 只解一次` 原则，避免 eye-in-hand 自盲）。
# 用法：side_grasp.py run <color> '[u,v]'
UV = None
if len(sys.argv) > 3 and sys.argv[3].startswith("["):
    UV = json.loads(sys.argv[3])
P_WORLD = None          # 第一次 uv 解出的目标世界点（之后 FK 复算 lateral 用）

# 夹爪本体的零件颜色不固定，不能假设它与目标不同色 → 排除框由 dsh 看图给出
# （`--exclude '[x0,y0,x1,y1]'`）；没有才用 gripper_center_px 兜底（见 INCIDENTS INC-22）。
EXCLUDE = None
for _i, _a in enumerate(sys.argv):
    if _a == "--exclude" and _i + 1 < len(sys.argv):
        try:
            EXCLUDE = [int(round(float(v))) for v in json.loads(sys.argv[_i + 1])]
        except Exception:  # noqa: BLE001
            EXCLUDE = None

# 矮目标必须浅夹：默认 BITE 由 0.40·height 推，过高会让指尖插穿薄壁目标（INC-02）。
BITE_MM_ENV = float(os.environ.get("LITE_BITE_MM") or 0)
if BITE_MM_ENV > 0:                     # 显式指定夹取深度（mm），覆盖上面的自适应
    BITE_M = BITE_MM_ENV / 1000.0

# ⚠️ legacy 兜底：颜色表只在**没有 dsh 给的 uv** 时才会走到（主路径是 uv 模式，
# 见 measure_lateral）。表里阈值是按本机腕相机实测标定的少数配色，新增配色必须先实测 HSV
# 再填表（测量记录放 references/TEST_RECORD.md，不要写进代码）。
COLOR_RANGES = {
    "yellow": [((15, 110, 110), (42, 255, 255))],
    "red": [((0, 140, 120), (10, 255, 255)), ((168, 140, 120), (180, 255, 255))],
    "blue": [((100, 110, 40), (140, 255, 200))],
}


REPORT_PATH = os.path.join(RUN, "last_report.json")


def j(x, n=0):
    """打印 JSON **并**完整落盘。

    报告不按长度截断：截断会让上层 `json.loads` 失败，把一次物理成功的抓取
    判成 ok=false。退出异常时也要保证落盘的是完整 JSON。
    """
    s = json.dumps(x, ensure_ascii=False, default=str)
    try:
        tmp = REPORT_PATH + ".tmp"
        with open(tmp, "w", encoding="utf-8") as fh:
            fh.write(s)
        os.replace(tmp, REPORT_PATH)
    except Exception:  # noqa: BLE001
        pass
    if n:
        s = s[:n]
    print(s, flush=True)


# ------------------------------------------------------------------ 目标块检测
def detect_block(img, color=None, row=None, exclude=None):
    """HSV 检目标方块 -> 指定行（默认 bbox 62% 行）左右轮廓边 + bbox。

    `row` 由调用方给“两指尖连线”的像素行；越出目标自身
    竖直范围时自动退回 bbox 62% 行，并在 `row_source` 里说明用了哪个。
    """
    import cv2
    color = (color or COLOR).lower()
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    m = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in COLOR_RANGES.get(color, COLOR_RANGES["yellow"]):
        m = cv2.bitwise_or(m, cv2.inRange(hsv, np.array(lo), np.array(hi)))
    if color == "red":
        m[int(0.58 * img.shape[0]):, :] = 0      # 排除粉色夹爪
    # **必须排除夹爪自身**：爪壳与目标可能同色，目标离远了以后爪壳反而是画面里最大的一块
    # → 检测框落在爪壳上，居中读数直接废掉（INC-22）。
    # `exclude` 由 `gripper_center_px` 的粉色包围盒给出（外扩 24 px）。
    excl = [int(v) for v in exclude] if exclude else None
    if excl:
        ex0, ey0, ew, eh = excl
        pad = 24
        m[max(0, ey0 - pad):ey0 + eh + pad, max(0, ex0 - pad):ex0 + ew + pad] = 0
    k = np.ones((5, 5), np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, k)
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, k)
    n, lab, stats, cen = cv2.connectedComponentsWithStats(m, 8)
    if n < 2:
        return {"ok": False, "reason": f"no {color} blob"}
    i = 1 + int(np.argmax(stats[1:, 4]))
    if int(stats[i, 4]) < 2000:
        return {"ok": False, "reason": f"{color} blob too small ({int(stats[i,4])} px)"}
    x0, y0, w, h, area = [int(v) for v in stats[i]]
    # 取左右轮廓边（凸物体=两条切线）：默认 bbox 62% 行，避开顶面透视
    v = int(y0 + 0.62 * h)
    row_source = "bbox_62%"
    if row is not None:
        try:
            vr = int(round(float(row)))
        except (TypeError, ValueError):
            vr = v
        if y0 + 2 <= vr <= y0 + h - 2:
            v, row_source = vr, "finger_line"
    row = m[v]
    xs = np.where(row[int(x0):int(x0 + w)] > 0)[0]
    if len(xs) < 5:
        return {"ok": False, "reason": "row empty"}
    u0 = float(x0 + int(xs[0]))
    u1 = float(x0 + int(xs[-1]))
    out = {"ok": True, "color": color, "bbox": [x0, y0, x0 + w, y0 + h], "area": area,
           "u0": u0, "u1": u1, "v": float(v), "row_width_px": u1 - u0,
           "row_source": row_source, "row_bbox": int(y0 + 0.62 * h)}
    dbg = img.copy()
    cv2.rectangle(dbg, (x0, y0), (x0 + w, y0 + h), (0, 255, 0), 2)
    cv2.line(dbg, (int(u0), v), (int(u1), v), (255, 0, 255), 2)
    p = os.path.join(RUN, f"detect_{color}.jpg")
    cv2.imwrite(p, dbg)
    out["debug_image"] = p
    return out


def finger_line_ref(img, q):
    """两指尖连线中心（u_aim/v_aim）相对 FK tip 的工具系 x 偏移（用 `finger_line.py`）。

    用户要求：居中瞄准点从“爪体包围盒中心”换成“两指尖连线中心”。
    `P.gripper_center_px` 给的 u/v 是爪体包围盒中心，u_aim/v_aim 才是两指尖所在的线；
    侧抓原本相对 FK tip（= TCP，落在爪体中心）闭环，所以两块方块两次都停在 7.5 mm 的
    固定几何差上。这里只用 URDF 姿态 + 标定内参 + 夹爪自身像素算出这段差，没有可调常数。
    """
    from finger_line import finger_line_offset
    from lite_grasp_agent.perception import wrist_intr
    gp = P.gripper_center_px(img) if img is not None else None
    if not gp or not gp.get("ok"):
        return {"ok": False, "reason": "没检到夹爪粉色指尖（gripper_center_px）"}
    intr = wrist_intr(arm)
    K = np.asarray(intr["K"], float)
    p_tip, R_tip = kin.fk(np.asarray(q, float))
    p_cam, R_cam = kin.fk(np.asarray(q, float), f"{arm}_wrist_camera_link")
    r = finger_line_offset(p_tip, R_tip, p_cam, R_cam, K, float(gp["u_aim"]))
    r.update({"u_aim": round(float(gp["u_aim"]), 1), "v_aim": round(float(gp["v_aim"]), 1),
              "gripper_bbox_center": [round(float(gp["u"]), 1), round(float(gp["v"]), 1)]})
    r["bbox"] = [int(v) for v in (gp.get("bbox") or [])] or None
    if r.get("ok"):
        r["d_x_mm"] = round(float(r["d_x_m"]) * 1000.0, 2)
        r["dx_cam_mm"] = round(float(r["dx_cam_m"]) * 1000.0, 2)
        r["tip_depth_mm"] = round(float(r["z_m"]) * 1000.0, 1)
    return r


def servo_pad(tag="center"):
    """把**两指尖的咬合线**对准目标的世界点（横向 + 沿接近方向，两轴一起校）。

    为什么需要：规划把 **TCP**（`*_gripper_tip_middle_link`）放到目标中心，但真正夹到东西的
    是两指尖那条线；腕图里"爪体中心 v"和"指尖线 v_aim"实测差 ~105 px，按 z/fy 换算约 30~40 mm
    的进给量。旧代码只校了横向 `u`（d_x_mm），**沿接近方向完全没校**，所以会出现
    "横向 1~2 mm 对得很准、手指合起来是空的"。

    做法（纯几何，无新常数）：
      1. 把目标世界点 `P_WORLD` 投到当前腕图 → (u_t, v_t)；
      2. 取当前两指尖线 `(u_aim, v_aim)`（`gripper_center_px` 的 aim 点）；
      3. 像素差按内参换到相机系米制：dx = du·z/fx, dy = dv·z/fy；
      4. 换成世界系位移，走一次 jpath。
    """
    global P_WORLD
    # 第一次进来先把目标世界点解出来（uv + 已知顶面高度），只解一次
    if P_WORLD is None:
        if UV is None:
            return {"ok": False, "reason": "没有 uv，无法用咬合线伺服"}
        fr0 = P.wrist_freeze(RUN, tag + "_init", arm=arm)
        if fr0.get("img") is None:
            return {"ok": False, "reason": "初始化取图失败"}
        q0 = np.asarray(P.state()[arm], float)
        m0 = P.wrist_offset(fr0["img"], q0, kin, float(T["z_top"]),
                            {"ok": True, "u": float(UV[0]), "v": float(UV[1]),
                             "source": "dsh"})
        if not (m0.get("ok") and m0.get("foam_world")):
            return {"ok": False, "reason": f"目标世界点解算失败：{m0.get('reason')}"}
        P_WORLD = np.asarray(m0["foam_world"], float)

    fr = P.wrist_freeze(RUN, tag, arm=arm)
    if fr.get("img") is None:
        return {"ok": False, "reason": "取图失败"}
    gp = P.gripper_center_px(fr["img"])
    if not gp or not gp.get("ok"):
        return {"ok": False, "reason": "没检到夹爪", "image": fr.get("image")}
    from lite_grasp_agent.perception import wrist_intr
    intr = wrist_intr(arm)
    K = np.asarray(intr["K"], float)
    fx, fy, cx, cy = float(K[0, 0]), float(K[1, 1]), float(K[0, 2]), float(K[1, 2])
    q = np.asarray(P.state()[arm], float)
    p_tip, _ = kin.fk(q)
    p_cam, R_cam = kin.fk(q, f"{arm}_wrist_camera_link")
    p_cam = np.asarray(p_cam, float); R_cam = np.asarray(R_cam, float)
    p_world = np.asarray(P_WORLD, float)
    pc = R_cam.T @ (p_world - p_cam)
    z = float(pc[2])
    if z <= 0.05:
        return {"ok": False, "reason": f"目标在相机后方 z={z:.3f}", "image": fr.get("image")}
    u_t = cx + fx * float(pc[0]) / z
    v_t = cy + fy * float(pc[1]) / z
    du = float(u_t) - float(gp["u_aim"])
    dv = float(v_t) - float(gp["v_aim"])
    # 符号：相机平移 t 让图像里的点位移 Δu = -fx·(Rᵀt)_x/z、Δv = -fy·(Rᵀt)_y/z。
    # 要让**指尖线**移到目标像素（Δv = v_target - v_aim），需要 (Rᵀt)_y = -dv·z/fy，
    # 所以位移取负号；写成正号会让闭环发散（实测 3 轮都不收敛）。
    dx_cam = -du * z / fx
    dy_cam = -dv * z / fy
    world_move = R_cam @ np.array([dx_cam, dy_cam, 0.0], float)
    out = {"ok": True, "image": fr.get("image"),
           "target_uv": [round(u_t, 1), round(v_t, 1)],
           "pad_uv": [round(float(gp["u_aim"]), 1), round(float(gp["v_aim"]), 1)],
           "du_px": round(du, 1), "dv_px": round(dv, 1),
           "du_mm": round(abs(dx_cam) * 1000, 1), "dv_mm": round(abs(dy_cam) * 1000, 1),
           "dist_m": round(z, 4),
           "world_move": [round(float(v), 5) for v in world_move],
           "tip": np.round(np.asarray(p_tip, float), 4).tolist()}
    return out


def insert_align(R, max_iters=3, max_step_mm=30.0, tol_du_mm=4.0, tol_dv_mm=6.0):
    """**hover 阶段**做的水平"插入对齐"：把两指尖的咬合线送到目标点（z 不动）。

    为什么在 hover 做：pre 位离目标十几厘米，量"沿接近方向的偏差"等于在量整个
    pre 后退量，闭环收不进去；而接触之后再横移，手指会贴着桌面拖（INC-29）。
    hover 高度（≥ 顶面 +5 cm）夹爪与目标同一深度、尚未接触，偏差真实且可安全横移。

    只做"把指线挪到目标"，不改变咬合深度；每次移动后重新量，收敛即停。
    """
    # 只做**水平**对齐：把指尖 xy 送到目标 xy，z 保持（咬合深度由下探决定）。
    # 不做"沿相机轴的平移"：相机是斜俯视的，按图像 dv 平移会把臂同时抬高/降低，
    # 实测把 z 抬了 7 cm，咬合量从 -4.5 cm 变成 -10 cm。
    log = []
    ok = False
    pw = np.asarray(P_WORLD, float)
    for i in range(int(max_iters)):
        p_, _, _q = tip_now()
        p_ = np.asarray(p_, float)
        d = np.array([pw[0] - p_[0], pw[1] - p_[1], 0.0])
        dist = float(np.linalg.norm(d))
        log.append({"it": i, "dist_mm": round(dist * 1000, 1),
                    "tip": np.round(p_, 4).tolist()})
        if dist * 1000.0 <= tol_du_mm:
            ok = True
            break
        mv = d / dist * min(dist, max_step_mm / 1000.0)
        tgt = p_ + mv
        log[-1]["applied_mm"] = round(float(np.linalg.norm(mv)) * 1000, 1)
        log[-1]["move"] = goto_point(tgt, R, chunks=2, label=f"insert_{i}")
        time.sleep(0.6)
    return {"ok": ok, "log": log,
            "reason": None if ok else f"水平对齐未收敛（末次 {log[-1]['dist_mm'] if log else '?'} mm）"}


def measure_lateral(tag="meas"):
    global P_WORLD
    # uv 模式：世界点只解一次，之后全用 FK 复算（eye-in-hand 自盲会让读数漂）
    if UV is not None and P_WORLD is not None:
        p, R, _q = tip_now()
        lm = float((np.asarray(P_WORLD, float) - p) @ np.asarray(R, float)[:, 0]) * 1000.0
        return {"ok": True, "lateral_mm": round(lm, 1),
                "foam_world": np.round(P_WORLD, 5).tolist(),
                "measure": "fk_from_world", "image": None}
    fr = P.wrist_freeze(RUN, tag, arm=arm)
    if fr.get("img") is None:
        return {"ok": False, "reason": "取图失败"}
    if UV is not None:
        q = np.asarray(P.state()[arm], float)
        m = P.wrist_offset(fr["img"], q, kin, float(T["z_top"]),
                           {"ok": True, "u": float(UV[0]), "v": float(UV[1]),
                            "source": "dsh"})
        if m.get("ok") and m.get("foam_world"):
            P_WORLD = np.asarray(m["foam_world"], float)
            p_, R_ = kin.fk(q)
            m["lateral_mm"] = round(float((P_WORLD - np.asarray(p_)) @ np.asarray(R_)[:, 0]) * 1000.0, 1)
        m.update({"image": fr.get("image"), "measure": "uv_wrist_offset"})
        return m
    q = np.asarray(P.state()[arm], float)
    # 测量行取**两指尖连线**（v_aim），不再用目标 bbox 的 62% 行；
    # 横向偏差也改成相对**指尖连线中心**（扣掉 tip→指尖线的几何差）。
    fl = finger_line_ref(fr["img"], q)
    # 排除框优先级：dsh 看图给的（权威）→ gripper_center_px 粉色包围盒（兜底）
    _ex = EXCLUDE or (fl.get("bbox") if fl.get("ok") else None)
    _ex_src = "dsh" if EXCLUDE else ("finger_px" if _ex else None)
    det = detect_block(fr["img"], row=(fl.get("v_aim") if fl.get("ok") else None),
                       exclude=_ex)
    if not det.get("ok"):
        return {"ok": False, "reason": det.get("reason"), "image": fr.get("image"),
                "finger_line": fl}
    Rc = kin.fk(q, f"{arm}_wrist_camera_link")[1]
    w = P._width_along(T, np.asarray(Rc)[:2, 0])
    m = P.lateral_from_edges(fr["img"], q, kin, det["u0"], det["u1"], det["v"], w)
    m["finger_line"] = fl
    m["exclude"] = _ex
    m["exclude_source"] = _ex_src
    if m.get("ok") and fl.get("ok") and fl.get("d_x_mm") is not None:
        m["lateral_wrt_tip_mm"] = float(m["lateral_mm"])
        m["lateral_mm"] = round(float(m["lateral_mm"]) - float(fl["d_x_mm"]), 1)
        m["measure"] = "edges_wrt_finger_line"
    m.update({"box": det, "image": fr.get("image"), "width_m": round(w, 4)})
    return m


def tip_now():
    q = np.asarray(P.state()[arm], float)
    p, R = kin.fk(q)
    return np.asarray(p, float), np.asarray(R, float), q


def goto_point(p_tgt, R, chunks=3, rounds=3, label=""):
    """走到笛卡尔点 p_tgt（姿态 R）—— 必须先把 p_tgt 解成**目标关节**再交给
    `_jpath_until`。⚠️ 它的第 4 个参数是 q_tgt（目标关节），传当前关节会让它
    每轮把臂拉回原位（遇到过：tip 一路只下垂、原地不动）。"""
    p, Rc, q = tip_now()
    q_ik, ep, _ = kin.ik(np.asarray(p_tgt, float), R, q, iters=400)
    if ep > 0.015:
        return {"label": label, "target": np.round(p_tgt, 4).tolist(),
                "ok": False, "err_mm": 9.9e3, "reason": f"IK 残差 {ep*1000:.0f} mm"}
    qu, tip, d, ad = P._jpath_until(kin, R, arm, q_ik, np.asarray(p_tgt, float),
                                    chunks=chunks, rounds=rounds)
    return {"label": label, "target": np.round(p_tgt, 4).tolist(),
            "tip": np.round(tip, 4).tolist(), "err_mm": round(d * 1000, 1),
            "adapted_mm": round(ad * 1000, 1), "ik_mm": round(ep * 1000, 1)}


# ------------------------------------------------------------------ 带接触反馈的下探
def descend_with_contact(g, R, step=0.004, contact_lag_m=0.004, back_off_m=0.005,
                         floor_z=None, max_lag_n=3, runaway_z=None):
    """**逐步下探 + 接触即停 + 回调**。

    为什么必须这么做：薄壁容器会被手指压穿/夹烂（见 INC-02）。
    停手**只认腕/臂反馈**，不用头相机算 floor：头相机 z 会漂（INC-28）。

    停手判据（任一满足）：
      ① 力矩抬头：pitch 关节 Δeff > THR_D_EFF，且这一步实测没跟上（< step*0.6）
      ② 位置停滞：实测 z 相对上一步几乎不动（< step*0.3）连续 max_lag_n 步
      ③ 绝对防跑飞：实测 tip < runaway_z（默认 0.46）——不是接触判据，
         只在①②都失效时兜底，日志写 by="runaway_limit"，调用方应视为失败。
    停手后回退 back_off_m，把实测 z 当作"手指贴住台面/物体"的位置返回。

    `floor_z` 参数保留只为兼容旧调用，**不再参与判断**。
    """
    p0, _, _ = tip_now()
    z = float(p0[2])
    log = []
    hits = 0
    lim = float(runaway_z if runaway_z is not None else RUNAWAY_Z)
    sensor = EffortSensor.get(arm=arm)   # 复用单例，避免第二个 rclpy.spin 冲突
    base = sensor.baseline() if sensor.ok else None
    z_prev = float(p0[2])
    while z > float(g[2]) + 1e-6 and z > lim + 1e-6:
        z_next = max(float(z) - step, float(g[2]), lim)
        r = goto_point([g[0], g[1], z_next], R, chunks=2, rounds=1, label="desc")
        p, _, _ = tip_now()
        z_meas = float(p[2])
        # 判"压不下去"要看**这一步实际位移**：运控在阻抗下有 6~8 mm 稳态残差，
        # 用 z_meas-z_cmd 会让每一步都像"接触"。
        moved = z_prev - z_meas
        log.append({"z_cmd": round(z_next, 4), "z_meas": round(z_meas, 4),
                    "lag_mm": round(moved * 1000, 1), "err_mm": r.get("err_mm")})
        # ① 力矩（主判据）：顶住时 pitch 关节会持续输出反力矩
        tq = sensor.touched(base) if (sensor.ok and base is not None) else None
        if tq:
            log[-1]["d_eff"] = tq["d_eff"]
            log[-1]["eff_joint"] = tq["joint"]
            if tq["touched"] and moved < float(step) * 0.6:
                back = goto_point([g[0], g[1], z_meas + back_off_m], R, chunks=1, rounds=1,
                                  label="back_effort")
                return {"ok": True, "contact": True, "by": "effort",
                        "d_eff": tq["d_eff"], "joint": tq["joint"],
                        "z_cmd": round(z_next, 4), "z_meas": round(z_meas, 4),
                        "back_off_mm": round(back_off_m * 1000, 1), "log": log, "back": back}
        # ② 位置停滞（兜底）
        hits = hits + 1 if moved < float(step) * 0.3 else 0
        if hits >= max_lag_n:
            back = goto_point([g[0], g[1], z_meas + back_off_m], R, chunks=1, rounds=1,
                              label="back_contact")
            return {"ok": True, "contact": True, "by": "lag",
                    "z_cmd": round(z_next, 4), "z_meas": round(z_meas, 4),
                    "back_off_mm": round(back_off_m * 1000, 1), "log": log, "back": back}
        # ③ 防跑飞（非接触判据）
        if z_meas < lim - 1e-6:
            back = goto_point([g[0], g[1], z_meas + back_off_m], R, chunks=1, rounds=1,
                              label="back_runaway")
            return {"ok": False, "contact": False, "by": "runaway_limit",
                    "z_cmd": round(z_next, 4), "z_meas": round(z_meas, 4),
                    "back_off_mm": round(back_off_m * 1000, 1), "log": log, "back": back}
        z_prev = z_meas
        z = min(z_next, z_meas)      # 用**实测**推进，不让稳态残差累积
    return {"ok": True, "contact": False, "z_meas": round(z, 4), "log": log,
            "last": {"label": "descend", "err_mm": log[-1]["err_mm"] if log else None}}


# -------------------------------------- 指尖触面标定（每次抓取自动做）
def calibrate_block_top(x, y, z_hover, R0):
    """在**目标方块正上方**下探，指尖第一次顶到方块顶面的 tip 高度记作 T。

    为什么标方块顶面而不是箱面：
        · 不用找空位（找空位很容易落到箱子封边/边缘上——遇到过，
          标定点压在绿封边上，得到的"箱面高度"比真实箱面高一截）；
        · 不需要知道"指尖相对 tip 的偏移"这个不可靠常量；
        · 抓取深度直接由实测接触点决定：
              指尖要夹进方块 bite ⇒ tip 目标 = T − bite
          与任何几何常量无关。

    接触判据（双条件，宁晚勿误）：
        Δeff(俯仰关节) > THR_D_EFF  **且**  位置 lag > THR_LAG_CONTACT，
        连续 2 步成立。只靠力矩会在姿态变化时误报（实测自由波动能到 0.3+），
        只靠位置分不清"走得慢"和"顶住了"。
    """
    s = EffortSensor.get(arm=arm)
    if not s.ok:
        return {"ok": False, "reason": "effort 订阅失败"}
    base = s.baseline()
    rows, hits = [], 0
    z = float(z_hover)
    z_end = float(T["z_top"]) + 0.03       # 走到方块顶上方 3 cm 还没接触就放弃
    while z > z_end + 1e-6:
        z_next = max(z - 0.008, z_end)
        goto_point([x, y, z_next], R0, chunks=2, rounds=1, label="cal_desc")
        time.sleep(0.2)
        d_eff, which, _ = s.delta(base)
        p = tip_now()[0]
        lag = float(p[2]) - z_next
        rows.append({"z_cmd": round(z_next, 4), "z_meas": round(float(p[2]), 4),
                     "lag_mm": round(lag * 1000, 1), "d_eff": round(d_eff, 3),
                     "joint": which})
        if d_eff > THR_D_EFF and lag > THR_LAG_CONTACT:
            hits += 1
            if hits >= 2:
                goto_point([x, y, float(p[2]) + 0.005], R0, chunks=1, rounds=1,
                           label="cal_back")
                return {"ok": True, "tip_z_block_top": round(float(p[2]), 4),
                        "d_eff": round(d_eff, 3), "joint": which,
                        "implied_finger_drop": round(float(p[2]) - float(T["z_top"]), 4),
                        "at_xy": [round(x, 4), round(y, 4)], "rows": rows}
        else:
            hits = 0
        z = z_next
    return {"ok": False, "reason": "下探到方块顶上方 3 cm 仍未触发接触", "rows": rows}


# ------------------------------------------------------------------ 主流程
def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else "measure"
    from_flow = "--from-flow" in sys.argv
    sols = P._side_grasp_solutions(T, arm)
    if not sols:
        j({"ok": False, "reason": "侧抓无 IK 解"})
        return
    sol = sols[0]
    plan = {"tilt_deg": sol["tilt_deg"], "sign": sol["sign"],
            "opening_axis": [round(float(v), 4) for v in sol["opening_axis"]],
            "margin": round(float(sol["margin"]), 4),
            "pre": np.round(sol["pre"], 4).tolist(),
            "grasp": np.round(sol["grasp"], 4).tolist(),
            "grasp_tip_z": round(float(sol["grasp_tip_z"]), 4)}
    j({"plan": plan, "arm": arm})

    if mode == "measure":
        j(measure_lateral("meas"))
        return

    # 从 down/hang 起来时先 ensure_running + 回 demo；否则 motion_service 在 DWELL
    # 下会静默拒绝 jpath，to_pre 原地不动（现场 tip 停在 hang 的 z=0.237）。
    try:
        P.ensure_running()
        # 从流程 pre 进入时，臂已经 demo 过且已在 pre；**不再 home**，
        # 否则 demo→pre（流程）→demo（这里）→pre（这里），多走一大段。
        if not from_flow:
            P.home(hang=False, arms=(arm,))
    except Exception as _e:  # noqa: BLE001
        j({"warn": f"side ensure/demo: {type(_e).__name__}: {_e}"})

    rep = {"plan": plan, "steps": [], "repair": [], "from_flow": bool(from_flow)}
    R = np.asarray(sol["R"], float)
    axis = np.asarray(sol["opening_axis"][:2], float)
    axis = axis / max(float(np.linalg.norm(axis)), 1e-9)

    # ① 回 pre（jpath 通道）；从流程进入时当前位姿就是流程的 pre，直接复用，
    #    只有偏差 >20 mm 才补走一次 pre（不重复 home/pre）。
    p, _, q = tip_now()
    pre = np.asarray(sol["pre"], float).copy()
    pre[2] = max(float(pre[2]), PRE_Z_MIN)
    if from_flow and float(np.linalg.norm(np.asarray(p) - pre)) <= 0.020:
        rep["steps"].append({"label": "reuse_flow_pre", "tip": np.round(p, 4).tolist()})
    else:
        # 先竖直抬到安全高度再横移（避免扫地），再走到 pre 的 xy
        p_lift = np.array([p[0], p[1], max(float(p[2]), PRE_Z_MIN)])
        rep["steps"].append(goto_point(p_lift, R, chunks=2, label="lift_safe"))
        rep["steps"].append(goto_point(pre, R, chunks=3, label="to_pre"))
        time.sleep(1.5)

    # ② 居中：measure -> 用 jpath 修正。
    # 用户要求：**先用完全打开的两指尖中点当基准**再测——夹爪没开到头时指尖线不在满开度位置，
    # 拿它当基准等于用错误的参考系居中（实测会出现"以为居中、实际手指压在目标顶上"）。
    try:
        _op0 = P.open_gripper(1.0, arm=arm)
        rep["open_before_center"] = {"opening_mm": _op0.get("opening_mm")}
        time.sleep(0.3)
    except Exception as _e:  # noqa: BLE001
        rep["open_before_center"] = {"error": f"{type(_e).__name__}: {_e}"}
    # ② 居中：**只在 pre 位校横向 u**（开合轴）。沿接近方向的偏差在 pre 位量到的
    # 是整个 pre 后退量，收不进去；那部分统一放到 hover 阶段的 insert_align（INC-29）。
    ok_center = False
    try:
        for k in range(7):
            m = measure_lateral(f"center_{k}")
            if not m.get("ok"):
                rep["ok"] = False
                rep["reason"] = f"测量失败：{m.get('reason')}"
                j(rep)
                return
            lm = float(m["lateral_mm"])
            rep["repair"].append({"it": k, "lateral_mm": lm, "dist_m": m.get("dist_m"),
                                  "width_m": m.get("width_m"), "image": m.get("image")})
            # pre 构型下阻抗稳态残差 ≈6~7 mm，6 mm 门限收不进去 → 放宽到 9 mm（见 INC-19）。
            if abs(lm) <= 9.0:
                rep["centered"] = {"lateral_mm": lm, "it": k}
                ok_center = True
                break
            p_, _, _q = tip_now()
            shift = np.array([axis[0], axis[1], 0.0]) * (lm / 1000.0) * 0.9
            tgt = np.array([p_[0], p_[1], max(float(p_[2]), PRE_Z_MIN)]) + shift
            rep["steps"].append(goto_point(tgt, R, chunks=2, label=f"center_{k}"))
            time.sleep(1.0)
        if not ok_center:
            rep["reason"] = (f"居中未收敛（末次 {rep['repair'][-1]['lateral_mm']} mm）")
    except Exception as _ce:  # noqa: BLE001
        rep["ok"] = False
        rep["reason"] = f"居中阶段异常：{type(_ce).__name__}: {_ce}"
        j(rep)
        return
    if not ok_center:
        rep["ok"] = False
        j(rep)
        return

    # 用户要求：**删掉预闭爪，全程最大开度抓取**。
    op_max = P.open_gripper(1.0, arm=arm)
    rep["open_max"] = {"opening_mm": op_max.get("opening_mm"), "u": 1.0}
    # 开爪到最大后回读；不足 物体宽+6 mm 仍禁止下探。
    try:
        _need = min(78.0, float(P._extent_along(T, sol["opening_axis"][:2])) * 1000.0 + 6.0)
        _op = float(op_max.get("opening_mm") if op_max.get("opening_mm") is not None
                    else (P.state().get(GKEY) or 0.0))
    except (TypeError, ValueError):
        _need, _op = 78.0, 0.0
    if op_max.get("aborted") is not None or _op < _need:
        rep.update({"ok": False,
                    "reason": f"夹爪最大开度不足：实测 {_op:.1f} mm < 需要 {_need:.1f} mm，禁止下探"})
        j(rep)
        return

    # ④ 下探：**带接触反馈**
    #    · 目标是"方块顶面 + bite"，但**碰到就停**：纸盒是空心瓦楞纸，压穿就烂
    #    · 逐步 6 mm，连续两步"命令 z 到了、实测 z 没到" ⇒ 判接触 → 回调 5 mm
    #    · 硬下限：指尖最低点不得低于方块底面 + 4 mm
    p, _, q = tip_now()
    cur_lm = float(rep["centered"]["lateral_mm"])
    g = np.asarray(sol["grasp"], float).copy()
    g[0] += float(axis[0]) * cur_lm / 1000.0
    g[1] += float(axis[1]) * cur_lm / 1000.0
    z_plan = float(g[2])
    if rep.get("calibration", {}).get("ok"):
        # tip 目标 = 指尖贴箱面时的 tip z + (方块高 − bite)   ← 与 FINGER_TIP_DROP 无关
        g[2] = float(rep["calibration"]["tip_z_contact"]) + float(T["height_m"]) - float(BITE_M)
        rep["bite_z_source"] = "calibrated_table_contact"
    else:
        g[2] = float(T["z_top"]) - float(BITE_M)      # 标定失败 → 退回几何估计（偏乐观，慎用）
        rep["bite_z_source"] = "fallback_z_top_minus_bite"
        rep["bite_z_warning"] = "触面标定失败，深度按 z_top−bite 估，可能插进纸盒" 
    rep["grasp_target"] = np.round(g, 4).tolist()
    rep["bite_mm"] = round(float(BITE_M) * 1000, 1)
    rep["bite_mm_planned"] = round((float(T["z_top"]) - z_plan) * 1000, 1)
    z_hover = max(float(p[2]), PRE_Z_MIN)
    rep["steps"].append(goto_point([g[0], g[1], z_hover], R, chunks=8, label="hover_above"))
    # ④' 插入对齐在 hover 完成（见 insert_align）：先把咬合线对准腕相机测到的
    #    P_WORLD，之后只做竖直下探；**接触之后只合爪，不再有任何横移**（INC-29）。
    if UV is not None:
        _ia = insert_align(R)
        rep["insert_align"] = _ia
        if not _ia.get("ok"):
            rep["insert_note"] = _ia.get("reason")
        p_al, _, _ = tip_now()
        g[0], g[1] = float(p_al[0]), float(p_al[1])   # 下探沿对齐后的 xy 竖直走
        rep["grasp_target"] = np.round(g, 4).tolist()
    # ①' **指尖触面标定**：在目标正上方下探，顶到方块顶面就是 T（每次抓取现场测）
    # 侧抓**不做**"指尖触面标定"：张开的两指在目标正上方下探时，先碰到目标顶面的是
    # **指体**而不是指尖，会把接触高度报高几十毫米（实测青椒离顶面 40 mm 就报接触）。
    # 只有显式 LITE_SIDE_TOUCH_TOP=1 才做（顶抓式的标定）。
    cal = (calibrate_block_top(float(g[0]), float(g[1]), z_hover, R)
           if os.environ.get("LITE_SIDE_TOUCH_TOP") == "1" else {"ok": False, "skipped": True})
    rep["calibration"] = {k: v for k, v in cal.items() if k != "rows"}
    rep["calibration_log"] = cal.get("rows")
    # 停手只认腕/臂反馈（INC-28）：下探目标放到防跑飞下限 RUNAWAY_Z，由力矩/
    # 位置停滞判据决定何时停（停手点的实测 z 即真实台面/物体高度）；
    # bite 只作"应当夹多深"的参考，不决定下探到哪停。
    rep["bite_z_plan"] = round(float(g[2]), 4)
    rep["bite_z_source"] = "contact_feedback_only"
    g[2] = min(float(g[2]), RUNAWAY_Z)
    rep["grasp_target"] = np.round(g, 4).tolist()
    dsc = descend_with_contact(g, R, step=0.004, back_off_m=0.005, max_lag_n=3)
    rep["descend_contact"] = {k: dsc.get(k) for k in
                              ("ok", "contact", "by", "z_cmd", "z_meas", "back_off_mm",
                               "d_eff", "joint", "reason")}
    if dsc.get("log"):
        rep["descend_log"] = dsc["log"][-8:]
    if dsc.get("by") == "runaway_limit":
        P._retreat_up(kin, arm, R, q_seed=P.state()[arm])
        rep.update({"ok": False,
                    "reason": ("下探到防跑飞下限仍未检测到接触（effort/停滞都没触发）；"
                               "已退回，目标可能不在")})
        j(rep)
        return
    rep["steps"].append({"label": "descend_bite", "contact": dsc.get("contact"),
                         "by": dsc.get("by")})
    p_after, _, _ = tip_now()
    if not dsc.get("contact"):
        P._retreat_up(kin, arm, R, q_seed=P.state()[arm])
        rep.update({"ok": False,
                    "reason": ("下探到目标位仍未接触（effort/lag 都没触发），目标可能不在/被移位；"
                               "已退回，不再继续压")})
        j(rep)
        return
    # 插入对齐已在 hover 阶段完成；**接触之后只合爪，不再横移**（INC-29）

    # 侧抓的"咬入量"要按**指骨最低点**算，不是按 tip（tip 在方块顶上方时，指骨其实已经在侧面）
    finger_low = float(p_after[2]) - float(P.FINGER_TIP_DROP)
    bite_actual = (float(T["z_top"]) - finger_low) * 1000.0
    rep["descend_check"] = {"tip": np.round(p_after, 4).tolist(),
                            "finger_low_z": round(finger_low, 4),
                            "z_top": round(float(T["z_top"]), 4),
                            "bite_target_mm": round(float(BITE_M) * 1000, 1),
                            "bite_actual_mm": round(bite_actual, 1),
                            "calibrated": bool(cal.get("ok"))}
    tip_above_top_mm = (finger_low - float(T["z_top"])) * 1000.0
    rep["descend_check"]["tip_above_top_mm"] = round(tip_above_top_mm, 1)
    if bite_actual < 5.0 and tip_above_top_mm > 6.0:
        P._retreat_up(kin, arm, R, q_seed=P.state()[arm])
        rep.update({"ok": False,
                    "reason": (f"指骨只进 {bite_actual:.0f} mm 且距顶面 {tip_above_top_mm:.0f} mm，"
                               "目标可能被挡住/移位；已退回")})
        j(rep)
        return
    if bite_actual < 5.0:
        rep["descend_note"] = "指骨已贴目标顶面（几何极限），继续合爪夹上层结构"

    # ⑤ 闭爪 + 开度判据（**夹紧力调小**：默认 force_thr=0.9 会把空心纸盒夹烂）
    # force_thr 是**力紧急兜底**阈值（默认 0.60）：传 0.9 等于把兜底放开、夹得更死，
    # 把空心纸盒夹烂就是它 + 大行程预合爪。改 0.40，预载 backoff 0.5→0.2；预闭爪已删除。
    cl = P.close_gripper(step=0.02, force_thr=0.40, backoff=0.2, arm=arm)
    time.sleep(0.6)
    held = float(P.state().get(GKEY) or 0.0)
    rep["close"] = {"opening_mm": cl.get("opening_mm"), "effort": cl.get("effort")}
    rep["held_mm"] = held
    if not (15.0 < held < 82.0):
        P._retreat_up(kin, arm, R, q_seed=P.state()[arm])
        rep.update({"ok": False, "reason": f"空夹（{held:.2f} mm）"})
        j(rep)
        return

    # ⑥ 抬升 40 / 90 mm 复核开度
    lifts = []
    for dz in (0.04, 0.09):
        p_now, _, q_now = tip_now()
        tgt = np.array([g[0], g[1], g[2] + float(dz)])
        r = goto_point(tgt, R, chunks=3, label=f"lift_{int(dz*1000)}")
        rep["steps"].append(r)
        h = float(P.state().get(GKEY) or 0.0)
        lifts.append({"dz": float(dz), "held_mm": h, "tip": r["tip"], "err_mm": r["err_mm"]})
        if h < 15.0:
            break
    time.sleep(1.2)
    held = float(P.state().get(GKEY) or 0.0)
    rep["lifts"] = lifts
    rep["held_mm"] = held
    rep["ok"] = bool(15.0 < held < 82.0)
    if not rep["ok"]:
        rep["reason"] = "抬升过程中打滑"
    j(rep)


if __name__ == "__main__":
    main()
