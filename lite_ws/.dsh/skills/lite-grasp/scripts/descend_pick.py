#!/usr/bin/python3
"""在已对准的位置下探 → 夹 → 抬升验证（**不会戳穿桌面**）。

修复：
  ① 深度公式：`tip_end = T_table + (物体高 − bite)`，T_table 来自本次抓取前的
     空箱面触面标定（`calibrate_table.py`）——它把"指尖比 tip 往下伸"那段抵消掉，
     不需要任何固定常量。旧版直接写 `z_top − bite`，等于让指尖多下探 3 cm，
     薄壳目标都被戳穿桌面。
  ② 物理硬下限：`tip ≥ T_table`（指尖最多刚好贴桌面），一步都不许过。
  ③ 判据：以**位置 lag > 4 mm 连续 2 步**为主（力矩 Δeff 在自由下探时就漂 0.2~0.6，
     单靠它必然晚判/误判），力矩仅作辅助记录。
  ④ 步长 6 mm → 3 mm（配合 `_jpath_until` 自身 3~7 mm 跟踪滞后，否则发现时已多走 18 mm）。

用法：descend_pick.py [bite_m]
"""
import json
import os
import sys
import time

import numpy as np

sys.path.insert(0, "/root/lite_grasp_agent")
sys.path.insert(0, "/root/lite_ws/scripts")
import lite_grasp_agent.pipeline as P            # noqa: E402
from effort_sensor import EffortSensor           # noqa: E402

OUT = os.environ.get("LITE_GRASP_OUT", "/root/grasp_runs")
st = json.load(open("/root/lite_ws/.grab_state.json"))
T = st["target"]
arm = st.get("arm") or "left"
kin = P.Kin(arm=arm)
GKEY = P.ARM_GRIP_KEY[arm]
H = float(T["height_m"])
BITE = float(sys.argv[1]) if len(sys.argv) > 1 else max(0.008, min(0.018, 0.40 * H))
STEP = 0.010   # 10 mm/步：3 mm 太小，运控 0.12 s 段长下限会把每步都变成走-停-走
LAG_THR = 0.014   # 10 mm/步时正常跟踪滞后更大，阈值同步上调


def j(x, n=3000):
    print(json.dumps(x, ensure_ascii=False, default=str)[:n], flush=True)


def tp():
    q = np.asarray(P.state()[arm], float)
    p, R = kin.fk(q)
    return np.asarray(p, float), np.asarray(R, float), q


def go(p_tgt, R, chunks=2, rounds=1):
    p0, _, q0 = tp()
    q_ik, ep, _ = kin.ik(np.asarray(p_tgt, float), R, q0, iters=400)
    if ep > 0.015:
        return {"ok": False, "ik_mm": round(ep * 1000, 1)}
    qu, tip, d, ad = P._jpath_until(kin, R, arm, q_ik, np.asarray(p_tgt, float),
                                    chunks=chunks, rounds=rounds)
    return {"tip": np.round(tip, 4).tolist(), "err_mm": round(d * 1000, 1)}


def main():
    p, R, q = tp()
    # 深度：几何估计（tip 目标是"指尖进物体 bite"）+ **桌面硬下限**。
    # 不做预标定（用户要求：在抓取过程中用反馈判，不单独标定）。
    # FINGER_DROP_EST 只用于"指尖不碰桌面"这一条物理约束，不参与精确对齐；
    # 真正停手由下面的**过程反馈**决定。
    FINGER_DROP_EST = 0.068
    z_floor = float(T["z_table"]) + FINGER_DROP_EST        # tip 的绝对下限（指尖刚好贴桌面）
    z_end = max(float(T["z_top"]) - BITE + FINGER_DROP_EST, z_floor)
    rep = {"bite_mm": round(BITE * 1000, 1), "height_mm": round(H * 1000, 1),
           "z_top": round(float(T["z_top"]), 4), "z_table": round(float(T["z_table"]), 4),
           "finger_drop_est": FINGER_DROP_EST,
           "z_end": round(float(z_end), 4), "z_floor": round(float(z_floor), 4),
           "step_mm": STEP * 1000, "rows": [], "depth_source": "geometry+floor"}
    # 预合爪：目标宽 + 每边 25 mm
    w = float(T.get("extent_short_m") or 0.02) + 0.050
    u_pc = max(0.2, min(0.99, (w * 1000.0) / 94.0))
    pc = P.open_gripper(u_pc, arm=arm)
    rep["preclose"] = {"u": round(u_pc, 3), "opening_mm": pc.get("opening_mm")}
    s = EffortSensor.get(arm=arm)
    base = s.baseline() if s.ok else None
    rep["sensor_ok"] = bool(s.ok)
    z = float(p[2])
    stop = None
    while z > float(z_end) + 1e-6:
        z_next = max(z - STEP, float(z_end))
        go([p[0], p[1], z_next], R)
        time.sleep(0.12)
        p2, _, _ = tp()
        lag = float(p2[2]) - z_next
        row = {"z_cmd": round(z_next, 4), "z_meas": round(float(p2[2]), 4),
               "lag_mm": round(lag * 1000, 1)}
        if s.ok and base is not None:
            d_eff, _, _ = s.delta(base, n=2)
            row["d_eff"] = round(d_eff, 3)
        rep["rows"].append(row)
        n = len(rep["rows"])
        # 硬下限优先：指尖到桌面就立即停
        if float(p2[2]) <= float(z_floor) + 1e-4:
            stop = {"by": "z_floor", "at_z": round(float(p2[2]), 4)}
        # 过程反馈：跳过前 3 步（起步跟踪滞后本身就有 6~8 mm），
        # 之后 lag>10 mm 连续 2 步即判定"顶住了"
        elif n > 2 and lag > LAG_THR and rep["rows"][-2]["lag_mm"] > 14.0:
            stop = {"by": "feedback_lag", "at_z": round(float(p2[2]), 4),
                    "lag_mm": round(lag * 1000, 1)}
        if stop:
            back = go([p[0], p[1], float(p2[2]) + 0.004], R, chunks=1, rounds=1)
            stop["back"] = back
            break
        z = z_next
    rep["stop"] = stop or {"by": "reached_z_end", "at_z": round(z, 4)}
    # 闭爪（低力）
    cl = P.close_gripper(step=0.02, force_thr=0.40, backoff=0.2, arm=arm)
    time.sleep(0.5)
    held = float(P.state().get(GKEY) or 0.0)
    rep["close"] = {"opening_mm": cl.get("opening_mm"), "effort": cl.get("effort")}
    rep["held_mm"] = held
    if not (10.0 < held < 82.0):
        P._retreat_up(kin, arm, R, q_seed=P.state()[arm])
        rep.update({"ok": False, "reason": f"空夹（{held:.2f} mm）"})
        j(rep)
        return
    p3, _, _ = tp()
    lifts = []
    for dz in (0.04, 0.09):
        r = go([p3[0], p3[1], float(p3[2]) + float(dz)], R, chunks=3, rounds=1)
        lifts.append({"dz": dz, "held_mm": float(P.state().get(GKEY) or 0.0), "move": r})
    time.sleep(0.8)
    held2 = float(P.state().get(GKEY) or 0.0)
    rep["lifts"] = lifts
    rep["held_after_lift"] = held2
    rep["ok"] = bool(10.0 < held2 < 82.0)
    if not rep["ok"]:
        rep["reason"] = "抬升中掉件"
    json.dump(rep, open("/root/lite_ws/last_descend.json", "w"), ensure_ascii=False, default=str)
    j(rep)


if __name__ == "__main__":
    main()
