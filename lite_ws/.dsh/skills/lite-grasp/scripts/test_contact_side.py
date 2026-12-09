#!/usr/bin/python3
"""用**侧抓倾斜姿态**验证"压到薄壁容器面"的力矩特征。

为什么不能用直立姿态：demo 直立姿态下右臂竖直下探，指尖到 ~0.49 就到工作空间
边界了（Δeff 0.675、lag 10 mm 先触发），根本压不到箱面 0.428。抓取用的是
tilt=70° 的倾斜姿态，臂能伸得更低。

流程：伪造一个"容器中央空位"的 target（只为让规划器给出侧抓姿态）→ 到 pre →
沿竖直方向逐步下探到箱面附近，用 EffortSensor 判据，触发即停并抬 5 mm。
"""
import json
import sys
import time

import numpy as np

sys.path.insert(0, "/root/lite_grasp_agent")
sys.path.insert(0, "/root/lite_ws/scripts")
import lite_grasp_agent.pipeline as P            # noqa: E402
from effort_sensor import EffortSensor, THR_D_EFF  # noqa: E402

ARM = sys.argv[1] if len(sys.argv) > 1 else "right"
X = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
Y = float(sys.argv[3]) if len(sys.argv) > 3 else -0.40
Z_FLOOR = float(sys.argv[4]) if len(sys.argv) > 4 else 0.442   # 箱面 0.428 + 1.4 cm
STEP = 0.006
Z_TABLE = 0.428

kin = P.Kin(arm=ARM)
TGT = {"center_world": [X, Y, 0.486], "z_top": 0.486, "height_m": 0.06,
       "opening_axis_xy": [1.0, 0.0], "long_axis_xy": [0.0, 1.0],
       "extent_long_m": 0.05, "extent_short_m": 0.05,
       "shape": "block", "height_mm": 60.0}


def j(x, n=2500):
    print(json.dumps(x, ensure_ascii=False, default=str)[:n], flush=True)


def tp():
    q = np.asarray(P.state()[ARM], float)
    p, R = kin.fk(q)
    return np.asarray(p, float), np.asarray(R, float), q


def go(p_tgt, R, chunks=4, rounds=2, label=""):
    p0, _, q0 = tp()
    q_ik, ep, _ = kin.ik(np.asarray(p_tgt, float), R, q0, iters=400)
    if ep > 0.015:
        return {"label": label, "target": np.round(p_tgt, 4).tolist(), "ok": False,
                "reason": f"IK {ep*1000:.0f} mm"}
    qu, tip, d, ad = P._jpath_until(kin, R, ARM, q_ik, np.asarray(p_tgt, float),
                                    chunks=chunks, rounds=rounds)
    return {"label": label, "target": np.round(p_tgt, 4).tolist(),
            "tip": np.round(tip, 4).tolist(), "err_mm": round(d * 1000, 1)}


def main():
    sols = P._side_grasp_solutions(TGT, ARM)
    if not sols:
        j({"ok": False, "reason": "侧抓无 IK 解"})
        return
    sol = sols[0]
    R = np.asarray(sol["R"], float)
    pre = np.asarray(sol["pre"], float)
    j({"plan": {"tilt": sol["tilt_deg"], "margin": round(float(sol["margin"]), 3),
                "pre": np.round(pre, 4).tolist(),
                "grasp": np.round(np.asarray(sol["grasp"]), 4).tolist()},
       "z_table_assumed": Z_TABLE, "z_floor": Z_FLOOR})
    # 到 pre
    r_pre = go([X, Y, max(float(pre[2]), float(tp()[0][2]))], R, chunks=6, rounds=2, label="to_pre")
    j({"to_pre": r_pre})
    time.sleep(0.8)
    # 力矩基线
    s = EffortSensor(arm=ARM)
    base = s.baseline()
    j({"sensor_ok": s.ok, "base_eff": [round(v, 3) for v in base]})
    rows = []
    p, _, _ = tp()
    z = float(p[2])
    hit = None
    while z > Z_FLOOR + 1e-6:
        z_next = max(z - STEP, Z_FLOOR)
        go([X, Y, z_next], R, chunks=2, rounds=1, label="desc")
        time.sleep(0.2)
        d_eff, which, dv = s.delta(base)
        p, _, _ = tp()
        row = {"z_cmd": round(z_next, 4), "z_meas": round(float(p[2]), 4),
               "finger_low": round(float(p[2]) - P.FINGER_TIP_DROP, 4),
               "above_table_mm": round((float(p[2]) - P.FINGER_TIP_DROP - Z_TABLE) * 1000, 1),
               "lag_mm": round((float(p[2]) - z_next) * 1000, 1),
               "d_eff": round(d_eff, 3), "joint": which}
        rows.append(row)
        j(row)
        if d_eff > THR_D_EFF:
            hit = row
            break
        z = z_next
    out = {"rows": rows, "hit": hit, "thr": THR_D_EFF}
    p, R2, _ = tp()
    if hit:
        back = go([X, Y, float(p[2]) + 0.005], R2, chunks=1, rounds=1, label="back_off")
        out["stop"] = {"by": "effort", "z_meas": hit["z_meas"],
                       "finger_low": hit["finger_low"],
                       "above_table_mm": hit["above_table_mm"],
                       "d_eff": hit["d_eff"], "joint": hit["joint"],
                       "back_off_mm": 5.0, "tip_after_back": back.get("tip")}
    else:
        out["stop"] = {"by": "reached_floor", "z_meas": round(float(p[2]), 4),
                       "finger_low": round(float(p[2]) - P.FINGER_TIP_DROP, 4),
                       "above_table_mm": round((float(p[2]) - P.FINGER_TIP_DROP - Z_TABLE) * 1000, 1),
                       "max_d_eff": max([r["d_eff"] for r in rows] or [0])}
    j({"RESULT": out})


if __name__ == "__main__":
    main()
