#!/usr/bin/python3
"""近距离 2D 闭环：用腕图 uv → 世界点，把夹爪对到目标正上方，再拍一张复核。

为什么必须做：薄壳目标（29x20mm）用远位三角化的 xy 直接下探，
两个来源差 39mm > 物体宽度，必然夹空并把容器被顶跑。
判据：修正后残差必须 < 目标最小边/3 才允许下探。

用法：refine_pick.py <u> <v> [z_plane]
输出：after image（dsh 看图确认）+ 残差
"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, "/root/lite_grasp_agent")
import lite_grasp_agent.pipeline as P          # noqa: E402

OUT = os.environ.get("LITE_GRASP_OUT", "/root/grasp_runs")
RUN = os.path.join(OUT, "flow_refine")
os.makedirs(RUN, exist_ok=True)
st = json.load(open("/root/lite_ws/.grab_state.json"))
T = st["target"]
arm = st.get("arm") or "left"
kin = P.Kin(arm=arm)
# 支持两种调用：
#   refine_pick.py <u> <v> [z_plane]
#   refine_pick.py auto:white|auto:warm [z_plane]
ARG1 = sys.argv[1]
AUTO = ARG1.split(":")[1] if ARG1.startswith("auto:") else None


def detect_auto(img):
    """自动找目标中心像素（腕图）。white=高亮低饱和（容器是褐色高饱和）；
    warm=高饱和暖色（H≈0..15 或 165..180）。"""
    import cv2
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    if AUTO == "white":
        m = cv2.inRange(hsv, np.array([0, 0, 170]), np.array([180, 55, 255]))
        # 白色薄壁容器也在画面里（都在上方），只保留画面下半部分（目标靠夹爪一侧）
        m[: int(0.45 * img.shape[0]), :] = 0
    else:   # warm
        m = cv2.bitwise_or(cv2.inRange(hsv, np.array([0, 120, 120]), np.array([16, 255, 255])),
                           cv2.inRange(hsv, np.array([160, 120, 120]), np.array([180, 255, 255])))
        m[: int(0.40 * img.shape[0]), :] = 0
    k = np.ones((7, 7), np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, k)
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, k)
    n, lab, st, cen = cv2.connectedComponentsWithStats(m, 8)
    if n < 2:
        return None
    i = 1 + int(np.argmax(st[1:, 4]))
    if int(st[i, 4]) < 400:
        return None
    return float(cen[i][0]), float(cen[i][1]), int(st[i, 4])


if AUTO:
    _fr0 = P.wrist_freeze(RUN, "auto0", arm=arm)
    _d = detect_auto(_fr0["img"])
    if not _d:
        j({"ok": False, "reason": f"自动检测失败（{AUTO}）", "image": _fr0.get("image")})
        sys.exit(1)
    u, v = _d[0], _d[1]
else:
    u, v = float(sys.argv[1]), float(sys.argv[2])
if AUTO:
    z_plane = float(sys.argv[2]) if len(sys.argv) > 2 else float(T["z_top"])
else:
    z_plane = float(sys.argv[3]) if len(sys.argv) > 3 else float(T["z_top"])


def tp():
    q = np.asarray(P.state()[arm], float)
    p, R = kin.fk(q)
    return np.asarray(p, float), np.asarray(R, float), q


def j(x, n=2500):
    print(json.dumps(x, ensure_ascii=False, default=str)[:n], flush=True)


def go(p_tgt, R, chunks=3, rounds=2, label=""):
    p0, _, q0 = tp()
    q_ik, ep, _ = kin.ik(np.asarray(p_tgt, float), R, q0, iters=400)
    if ep > 0.015:
        return {"label": label, "ok": False, "ik_mm": round(ep * 1000, 1)}
    qu, tip, d, ad = P._jpath_until(kin, R, arm, q_ik, np.asarray(p_tgt, float),
                                    chunks=chunks, rounds=rounds)
    return {"label": label, "tip": np.round(tip, 4).tolist(), "err_mm": round(d * 1000, 1)}


def main():
    fr = P.wrist_freeze(RUN, "refine0", arm=arm)
    p, R, q = tp()
    m = P.wrist_offset(fr["img"], q, kin, z_plane,
                       {"ok": True, "u": u, "v": v, "source": "dsh"})
    if not m.get("ok"):
        j({"ok": False, "reason": m.get("reason")})
        return
    world = np.asarray(m["foam_world"], float)
    dx, dy = float(world[0] - p[0]), float(world[1] - p[1])
    rep = {"uv_used": [round(u, 1), round(v, 1)], "auto": AUTO,
           "target_world_from_uv": np.round(world, 4).tolist(),
           "tip_before": np.round(p, 4).tolist(),
           "residual_mm": [round(dx * 1000, 1), round(dy * 1000, 1)]}
    if abs(dx) > 0.001 or abs(dy) > 0.001:
        rep["move"] = go([p[0] + dx, p[1] + dy, p[2]], R, chunks=3, rounds=2, label="refine")
    time.sleep(0.6)
    fr2 = P.wrist_freeze(RUN, "refine1", arm=arm)
    p2, _, _ = tp()
    m2 = P.wrist_offset(fr2["img"], q, kin, z_plane,
                        {"ok": True, "u": u, "v": v, "source": "dsh"})
    if m2.get("ok"):
        w2 = np.asarray(m2["foam_world"], float)
        rep["after"] = {"tip": np.round(p2, 4).tolist(),
                        "residual_mm": [round((w2[0] - p2[0]) * 1000, 1),
                                        round((w2[1] - p2[1]) * 1000, 1)]}
    rep["image"] = fr2.get("image")
    rep["target_size_mm"] = [round(float(T.get("extent_short_m", 0)) * 1000, 1),
                             round(float(T.get("extent_long_m", 0)) * 1000, 1)]
    rep["ok"] = True
    j(rep)


if __name__ == "__main__":
    import time
    main()
