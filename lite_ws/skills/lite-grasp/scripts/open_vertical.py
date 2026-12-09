#!/usr/bin/python3
"""**真正的垂直顶抓**：到目标正上方 + 垂直姿态（approach=[0,0,-1]）+ 拍腕图。

为什么不复用 plan()：它的倾角候选是 45~70°，没有 0°，所以"顶抓"实际是斜插
（approach 的 z 分量只有 -0.42）。矮物体必须垂直下探，否则每步 10 mm 里有 9 mm
是横向推动（撞飞薄壳目标就是这个机制）。

用法：open_vertical.py [lift_m]
输出：pre 位腕图路径 + 实际 tip
"""
import json
import os
import sys
import time

import numpy as np

sys.path.insert(0, "/root/lite_grasp_agent")
import lite_grasp_agent.pipeline as P          # noqa: E402

OUT = os.environ.get("LITE_GRASP_OUT", "/root/grasp_runs")
RUN = os.path.join(OUT, "flow_vert")
os.makedirs(RUN, exist_ok=True)
st = json.load(open("/root/lite_ws/.grab_state.json"))
T = st["target"]
arm = st.get("arm") or "left"
kin = P.Kin(arm=arm)
LIFT = float(sys.argv[1]) if len(sys.argv) > 1 else 0.10


def j(x, n=2000):
    print(json.dumps(x, ensure_ascii=False, default=str)[:n], flush=True)


def tp():
    q = np.asarray(P.state()[arm], float)
    p, R = kin.fk(q)
    return np.asarray(p, float), np.asarray(R, float), q


def go(p_tgt, R, chunks=4, rounds=2):
    p0, _, q0 = tp()
    q_ik, ep, _ = kin.ik(np.asarray(p_tgt, float), R, q0, iters=400)
    if ep > 0.015:
        return {"ok": False, "ik_mm": round(ep * 1000, 1)}
    qu, tip, d, ad = P._jpath_until(kin, R, arm, q_ik, np.asarray(p_tgt, float),
                                    chunks=chunks, rounds=rounds)
    return {"tip": np.round(tip, 4).tolist(), "err_mm": round(d * 1000, 1)}


def main():
    oa = T.get("opening_axis_xy") or [1.0, 0.0]
    R, quat, info = P.make_orientation(oa, tilt_deg=0.0, sign=-1)
    tx, ty, tz = float(T["center_world"][0]), float(T["center_world"][1]), float(T["z_top"])
    pre = [tx, ty, tz + LIFT]
    rep = {"arm": arm, "orientation": info, "pre_target": [round(v, 4) for v in pre],
           "target_xy": [round(tx, 4), round(ty, 4)], "z_top": round(tz, 4)}
    if abs(info["approach"][2] + 1.0) > 1e-3:
        rep["warn"] = "approach 的 z 分量不是 -1，姿态不是垂直"
    # ① 先竖直抬到安全高度、再平移到目标正上方（避免斜着扫过）
    p0, _, _ = tp()
    go([p0[0], p0[1], max(float(p0[2]), 0.62)], R, chunks=3)
    r1 = go([tx, ty, max(float(p0[2]), 0.62)], R, chunks=8)
    r2 = go(pre, R, chunks=4)
    rep["steps"] = {"move_above": r1, "to_pre": r2}
    time.sleep(0.8)
    fr = P.wrist_freeze(RUN, "vert_pre", arm=arm)
    p, _, _ = tp()
    rep["tip_now"] = np.round(p, 4).tolist()
    rep["image"] = fr.get("image")
    rep["ok"] = True
    j(rep)


if __name__ == "__main__":
    main()
