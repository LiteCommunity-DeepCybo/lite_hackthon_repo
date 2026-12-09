#!/usr/bin/python3
"""验证「靠关节力矩判断夹爪压到桌面，触发就停并抬起一点」。

与 `side_grasp.descend_with_contact` 用**同一套判据**（EffortSensor + 位置兜底），
只是不抓东西——用来在空箱面上标定/验证阈值。

用法：
    test_contact.py <arm> <x> <y> <z_end_m> [step_mm]
例：
    test_contact.py right 0.0 -0.40 0.435
"""
import json
import sys
import time

import numpy as np

sys.path.insert(0, "/root/lite_grasp_agent")
sys.path.insert(0, "/root/lite_ws/scripts")
import lite_grasp_agent.pipeline as P            # noqa: E402
from effort_sensor import EffortSensor, THR_D_EFF  # noqa: E402

ARM = sys.argv[1] if len(sys.argv) > 1 and sys.argv[1] in ("left", "right") else "right"
X = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
Y = float(sys.argv[3]) if len(sys.argv) > 3 else -0.40
Z_END = float(sys.argv[4]) if len(sys.argv) > 4 else 0.435
STEP = float(sys.argv[5]) / 1000.0 if len(sys.argv) > 5 else 0.006
Z_SAFE = 0.58

kin = P.Kin(arm=ARM)


def j(x, n=1200):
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
    p0, R, q0 = tp()
    j({"start_tip": np.round(p0, 4).tolist(), "arm": ARM, "thr": THR_D_EFF,
       "xy": [X, Y], "z_end": Z_END, "step_mm": STEP * 1000})
    # ① 先抬到安全高度、再平移到目标 xy（避免贴着箱面横扫）
    up = go([p0[0], p0[1], max(float(p0[2]), Z_SAFE)], R, chunks=3, rounds=2, label="lift")
    side = go([X, Y, max(float(p0[2]), Z_SAFE)], R, chunks=8, rounds=2, label="move_xy")
    j({"pre": [up, side]})
    time.sleep(0.8)
    # ② 取力矩基线
    s = EffortSensor(arm=ARM)
    if not s.ok:
        j({"ok": False, "reason": "effort 订阅失败（/joint_states 没数据？）"})
        return
    base = s.baseline()
    j({"sensor_ok": True, "base_eff": [round(v, 3) for v in base]})
    # ③ 逐步下探
    rows = []
    hits = 0
    z = float(tp()[0][2])
    hit = None
    while z > Z_END + 1e-6:
        z_next = max(z - STEP, Z_END)
        go([X, Y, z_next], R, chunks=2, rounds=1, label="desc")
        time.sleep(0.2)
        d_eff, which, dv = s.delta(base)
        p, _, _ = tp()
        row = {"z_cmd": round(z_next, 4), "z_meas": round(float(p[2]), 4),
               "finger_low": round(float(p[2]) - P.FINGER_TIP_DROP, 4),
               "lag_mm": round((float(p[2]) - z_next) * 1000, 1),
               "d_eff": round(d_eff, 3), "joint": which}
        rows.append(row)
        j(row)
        hits = hits + 1 if d_eff > THR_D_EFF else 0
        if hits >= 2:
            hit = row
            break
        z = z_next
    out = {"rows": rows, "hit": hit, "thr": THR_D_EFF}
    if hit:
        # ④ 停手 + 抬起 5 mm（用户要求"回调一点"）
        p, R2, _ = tp()
        back = go([X, Y, float(p[2]) + 0.005], R2, chunks=1, rounds=1, label="back_off")
        out["stop"] = {"by": "effort", "at_z_meas": hit["z_meas"],
                       "d_eff": hit["d_eff"], "joint": hit["joint"],
                       "back_off_mm": 5.0, "back": back}
    else:
        p, _, _ = tp()
        out["stop"] = {"by": "reached_z_end", "z_meas": round(float(p[2]), 4),
                       "max_d_eff": max([r["d_eff"] for r in rows] or [0])}
    j({"RESULT": out})


if __name__ == "__main__":
    main()
