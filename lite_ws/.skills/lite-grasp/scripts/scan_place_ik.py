#!/usr/bin/python3
"""扫左臂在右盒内腔上方的 IK（不动臂），判断"够不到"是不是真的。

用法： scan_place_ik.py arm
"""
import json
import sys

import numpy as np

sys.path.insert(0, "/root/lite_grasp_agent")
import lite_grasp_agent.pipeline as P          # noqa: E402

arm = sys.argv[1] if len(sys.argv) > 1 else "left"
kin = P.Kin(arm=arm)
demo = np.array(P.ARM_DEMO[arm], float)

# 右盒内腔：x -0.153..0.031, y -0.5915..-0.5313；内前沿 y=-0.531
xs = [-0.14, -0.10, -0.06, -0.02, 0.02]
ys = [-0.545, -0.535, -0.525, -0.510, -0.495]
zs = [0.55, 0.58, 0.61, 0.64, 0.66]

rows = []
best = None
for x in xs:
    for y in ys:
        for z in zs:
            ep, q, R_ = 9.9, None, None
            for t in (50, 55, 60, 65, 70, 40):
                for sg in (-1, 1):
                    Rt, _, _ = P.make_orientation([1.0, 0.0], t, sg)
                    qq, ee, _ = kin.ik(np.array([x, y, z], float), Rt, demo, iters=500)
                    if ee < ep:
                        ep, q, R_ = ee, qq, Rt
            sat = P._sat_joints(kin, q) if q is not None else ["no_sol"]
            mg = float(kin.margin(q)) if q is not None else -1.0
            ok = bool(ep <= 0.012 and not sat)
            rows.append({"xyz": [x, y, z], "ep": round(float(ep), 4),
                         "sat": sat, "margin": round(mg, 3), "ok": ok})
            if ok and (best is None or mg > best["margin"]):
                best = {"xyz": [x, y, z], "ep": round(float(ep), 4), "margin": round(mg, 3)}

okr = [r for r in rows if r["ok"]]
print(json.dumps({"n": len(rows), "n_ok": len(okr), "best": best,
                  "ok_list": okr[:12],
                  "y_min_ok": min(r["xyz"][1] for r in okr) if okr else None,
                  "x_range_ok": [min(r["xyz"][0] for r in okr),
                                 max(r["xyz"][0] for r in okr)] if okr else None},
                 ensure_ascii=False))
