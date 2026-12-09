#!/usr/bin/python3
"""把右臂安全撤回观察位：先竖直抬到 0.62（jpath），再走 ARM_DEMO 关节位。"""
import json
import sys
import time

import numpy as np

sys.path.insert(0, "/root/lite_grasp_agent")
import lite_grasp_agent.pipeline as P          # noqa: E402

arm = sys.argv[1] if len(sys.argv) > 1 else "right"
kin = P.Kin(arm=arm)
q = np.asarray(P.state()[arm], float)
p, R = kin.fk(q)
print("now tip=", np.round(p, 4).tolist())

for z_target in (max(float(p[2]) + 0.14, 0.60),):
    for ok_z in (z_target, z_target - 0.06, z_target - 0.12):
        tgt = np.array([p[0], p[1], float(ok_z)])
        q_ik, ep, _ = kin.ik(tgt, R, q, iters=400)
        if ep <= 0.02:
            print(f"lift to z={ok_z:.3f} ik={ep*1000:.1f}mm")
            P.call({"cmd": "jpath", "arm": arm, "q": q_ik.tolist(),
                    "dur": 5.0, "label": "retire_lift"})
            time.sleep(2.0)
            break
        print(f"  lift z={ok_z:.3f} ik 残差 {ep*1000:.0f} mm，降一档")

q2 = np.asarray(P.state()[arm], float)
print("after lift tip=", np.round(kin.fk(q2)[0], 4).tolist())

r = P.home(hang=False, arms=(arm,))
print(json.dumps({k: (v if k != "goto_demo" else v[arm]) for k, v in r.items()},
                 ensure_ascii=False, default=str)[:800])
time.sleep(1.0)
print("demo tip=", np.round(kin.fk(np.asarray(P.state()[arm], float))[0], 4).tolist())
