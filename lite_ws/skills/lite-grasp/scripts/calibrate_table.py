#!/usr/bin/python3
"""在**目标旁的空箱面**上做一次"指尖触面"标定，得到 T_table。

为什么：下探深度如果按 `tip = z_top − bite` 算，就漏了"指尖比 tip 往下伸"那段，
矮物体会直接戳穿桌面（薄壳目标被戳倒就是这么来的）。

用标定值算深度则完全不依赖那个偏移量：
    指尖要停"物体顶面以下 bite" ⇒
    tip_end = T_table + (物体高 − bite)
其中 T_table = 指尖刚好贴桌面时的 tip 高度。

标定点选法：从目标朝**容器中心**偏移 0.10 m（避开容器封边和其他物体）。
判据与下探一致：位置 lag 主导 + 力矩辅助，步长 4 mm。
"""
import json
import os
import sys
import time

import numpy as np

sys.path.insert(0, "/root/lite_grasp_agent")
sys.path.insert(0, "/root/lite_ws/scripts")
import lite_grasp_agent.pipeline as P            # noqa: E402
from effort_sensor import EffortSensor, THR_D_EFF   # noqa: E402

OUT = os.environ.get("LITE_GRASP_OUT", "/root/grasp_runs")
st = json.load(open("/root/lite_ws/.grab_state.json"))
T = st["target"]
arm = st.get("arm") or "left"
kin = P.Kin(arm=arm)
BOX_CENTER = (0.016, -0.400)          # 目标之间的空台面（也可由参数覆盖）
Z_SAFE = 0.58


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
    cx = float(sys.argv[1]) if len(sys.argv) > 1 else BOX_CENTER[0]
    cy = float(sys.argv[2]) if len(sys.argv) > 2 else BOX_CENTER[1]
    p0, R, q0 = tp()
    rep = {"calib_xy": [cx, cy], "target_xy": [round(float(T["center_world"][0]), 4),
                                              round(float(T["center_world"][1]), 4)],
           "z_table_cloud": round(float(T["z_table"]), 4), "rows": []}
    # ① 抬到安全高度 → 平移到标定点
    go([p0[0], p0[1], max(float(p0[2]), Z_SAFE)], R, chunks=3)
    go([cx, cy, max(float(p0[2]), Z_SAFE)], R, chunks=8)
    time.sleep(0.5)
    # ② 逐步下探，lag 主导
    s = EffortSensor.get(arm=arm)
    base = s.baseline() if s.ok else None
    rep["sensor_ok"] = bool(s.ok)
    z = float(tp()[0][2])
    z_floor = float(T["z_table"]) + 0.005      # 不许低于点云台面 5 mm
    prev_z = z
    while z > z_floor + 1e-6:
        z_next = max(z - 0.004, z_floor)
        go([cx, cy, z_next], R, chunks=2, rounds=1)
        time.sleep(0.15)
        p, _, _ = tp()
        lag = float(p[2]) - z_next
        row = {"z_cmd": round(z_next, 4), "z_meas": round(float(p[2]), 4),
               "lag_mm": round(lag * 1000, 1)}
        if s.ok and base is not None:
            d_eff, which, _ = s.delta(base)
            row.update({"d_eff": round(d_eff, 3)})
        rep["rows"].append(row)
        # 判据：lag > 10 mm 连续 2 步。（4 mm 步长下"正常跟踪滞后"就有 6~8 mm，
        # 用 4 mm 阈值会在**刚起步**就误判接触——实测把 T_table 报成 0.578）
        if lag > 0.010 and len(rep["rows"]) >= 2 and rep["rows"][-2]["lag_mm"] > 10.0:
            rep.update({"ok": True, "T_table": round(float(p[2]), 4),
                        "by": "lag", "lag_mm": round(lag * 1000, 1)})
            break
        z = z_next
    else:
        rep.update({"ok": False, "reason": "下探到台面下限仍未接触",
                    "T_table": round(float(z_floor), 4)})
    # ②' 合理性校验：指尖偏移必须在 3~11 cm 之间，否则判标定无效
    if rep.get("ok"):
        off = float(rep["T_table"]) - float(T["z_table"])
        rep["implied_offset_mm"] = round(off * 1000, 1)
        if not (0.030 <= off <= 0.110):
            rep["ok"] = False
            rep["reason"] = f"标定值不合理（隐含指尖偏移 {off*1000:.0f} mm，应在 30~110）"
    # ③ 抬起
    p, R2, _ = tp()
    go([cx, cy, float(p[2]) + 0.10], R2, chunks=3, rounds=1)
    json.dump(rep, open("/root/lite_ws/last_calib.json", "w"), ensure_ascii=False, default=str)
    j(rep)


if __name__ == "__main__":
    main()
