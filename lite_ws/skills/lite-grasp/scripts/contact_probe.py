#!/usr/bin/python3
"""用**电机力矩（关节 effort）**标定"夹爪压到桌面"的判据。

背景：夹爪碰到薄壁容器面后还在往下使劲，把空心薄壁容器夹烂。
位置法（命令到了、实测没到）有滞后、也分不清"没走到"和"压到软东西"；
用户的方案是对的方向：**直接看电机力矩**。

数据源：`/joint_states` 的 `effort` 字段（motion_service 内部也是这么取的，
但 `status()` 没把它暴露出来，所以这里自己订阅）。

用法：
    contact_probe.py                 # 从当前位姿开始，竖直下探 12 cm，5 mm/步
    contact_probe.py <z_end> <step_mm>
输出：每步的 z / 7 个关节 effort / max|Δeff|（相对起始基线），并给建议阈值。
"""
import json
import sys
import threading
import time

import numpy as np

sys.path.insert(0, "/root/lite_grasp_agent")
import lite_grasp_agent.pipeline as P               # noqa: E402

LEFT = ["left_shoulder_pitch", "left_shoulder_roll", "left_shoulder_yaw",
        "left_elbow_pitch", "left_wrist_yaw", "left_wrist_roll", "left_wrist_pitch"]
RIGHT = ["right_shoulder_pitch", "right_shoulder_roll", "right_shoulder_yaw",
         "right_elbow_pitch", "right_wrist_yaw", "right_wrist_roll", "right_wrist_pitch"]

ARM = sys.argv[1] if len(sys.argv) > 1 and sys.argv[1] in ("left", "right") else "right"
Z_END = float(sys.argv[2]) if len(sys.argv) > 2 else 0.44
STEP = float(sys.argv[3]) / 1000.0 if len(sys.argv) > 3 else 0.005
NAMES = LEFT if ARM == "left" else RIGHT

# ---------------- 订阅关节 effort ----------------
import rclpy                                       # noqa: E402
from rclpy.node import Node                        # noqa: E402
from sensor_msgs.msg import JointState             # noqa: E402

rclpy.init()
node = Node("lite_contact_probe")
_lock = threading.Lock()
_state = {"eff": {}, "pos": {}, "t": 0.0}


def _cb(msg):
    with _lock:
        _state["eff"] = dict(zip(msg.name, msg.effort))
        _state["pos"] = dict(zip(msg.name, msg.position))
        _state["t"] = time.monotonic()


node.create_subscription(JointState, "/joint_states", _cb, 20)
threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
time.sleep(1.0)


def eff_vec(n=3, dt=0.03):
    """取 n 次平均，压掉单帧噪声。"""
    acc = np.zeros(len(NAMES))
    for _ in range(n):
        with _lock:
            v = [float(_state["eff"].get(k, 0.0)) for k in NAMES]
        acc += np.array(v)
        time.sleep(dt)
    return acc / max(1, n)


def tip_now():
    q = np.asarray(P.state()[ARM], float)
    p, R = P.Kin(arm=ARM).fk(q)
    return np.asarray(p, float), np.asarray(R, float), q


def go(p_tgt, R, chunks=2, rounds=1):
    kin = P.Kin(arm=ARM)
    p0, _, q0 = tip_now()
    q_ik, ep, _ = kin.ik(np.asarray(p_tgt, float), R, q0, iters=400)
    if ep > 0.015:
        return None, ep
    qu, tip, d, ad = P._jpath_until(kin, R, ARM, q_ik, np.asarray(p_tgt, float),
                                    chunks=chunks, rounds=rounds)
    return d, ep


def main():
    # 可选的"先移到某 xy"参数：probe left/right <z_end> <step_mm> [x y]
    if len(sys.argv) > 5:
        x, y = float(sys.argv[4]), float(sys.argv[5])
        p, R, _ = tip_now()
        d, ep = go([x, y, max(float(p[2]), 0.56)], R, chunks=6, rounds=2)
        print(json.dumps({"pre_move": {"to": [x, y], "err_mm": None if d is None else round(d*1000,1),
                                        "ik_mm": round(ep*1000,1)}}), flush=True)
        time.sleep(0.8)
    p0, R, q0 = tip_now()
    base = eff_vec(5)
    rep = {"arm": ARM, "start_tip": np.round(p0, 4).tolist(),
           "base_eff": [round(float(v), 4) for v in base],
           "base_absmax": round(float(np.max(np.abs(base))), 4),
           "step_mm": round(STEP * 1000, 1), "rows": []}
    z = float(p0[2])
    print(json.dumps({k: v for k, v in rep.items()}, ensure_ascii=False), flush=True)
    max_d = 0.0
    while z > Z_END + 1e-6:
        z_next = max(z - STEP, Z_END)
        d, ep = go([float(p0[0]), float(p0[1]), z_next], R)
        time.sleep(0.25)
        e = eff_vec(3)
        de = e - base
        p, _, _ = tip_now()
        row = {"z_cmd": round(z_next, 4), "z_meas": round(float(p[2]), 4),
               "lag_mm": round((float(p[2]) - z_next) * 1000, 1),
               "d_eff": [round(float(v), 3) for v in de],
               "max_d_eff": round(float(np.max(np.abs(de))), 3),
               "which": NAMES[int(np.argmax(np.abs(de)))]}
        rep["rows"].append(row)
        max_d = max(max_d, row["max_d_eff"])
        print(json.dumps(row, ensure_ascii=False), flush=True)
        z = z_next
    rep["max_d_eff_all"] = round(max_d, 3)
    print(json.dumps({"SUMMARY": {"max_d_eff_all": rep["max_d_eff_all"],
                                  "base_absmax": rep["base_absmax"]}},
                     ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()
