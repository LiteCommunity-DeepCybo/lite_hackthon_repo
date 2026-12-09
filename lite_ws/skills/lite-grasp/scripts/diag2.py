#!/usr/bin/python3
"""诊断 2：对比 pose 通道（move_relative）与 jpath 通道（_jpath_until）的兑现。

目标：找出侧抓居中里"发了 8 mm 实际只动 1 mm"是哪一层的问题，并给出可用的替代通道。
"""
import json
import os
import sys

_PKG_DEF = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
try:
    from lite_grasp_agent.paths import ws_dir as _wsdir
    _WS_DEF = str(_wsdir())
except Exception:  # noqa: BLE001
    _WS_DEF = os.path.dirname(_PKG_DEF)
import time

import numpy as np

sys.path.insert(0, os.environ.get("LITE_GRASP_PKG") or os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import lite_grasp_agent.pipeline as P          # noqa: E402

ST = os.path.join(os.environ.get("LITE_WS") or _WS_DEF, ".grab_state.json")
st = json.load(open(ST))
arm = st.get("arm") or "right"
kin = P.Kin(arm=arm)


def tip_now():
    q = np.asarray(P.state()[arm], float)
    p, R = kin.fk(q)
    return np.asarray(p, float), np.asarray(R, float), q


p0, R0, q0 = tip_now()
print("start tip=", p0.round(4), "q=", np.round(q0, 3).tolist())

print("\n--- pose 通道 (move_relative +8mm x) ---")
r = P.move_relative([0.008, 0.0, 0.0], 2.5, "diag_pose", arm=arm)
print("return:", json.dumps({k: r.get(k) for k in ("ok", "err", "error", "converged", "cmd")},
                            ensure_ascii=False, default=str))
time.sleep(4.0)
p1, _, q1 = tip_now()
print("after 4s tip=", p1.round(4), " delta_mm=", ((p1 - p0) * 1000).round(1))
print("  dq=", (q1 - q0).round(4).tolist())
time.sleep(4.0)
p1b, _, q1b = tip_now()
print("after 8s tip=", p1b.round(4), " delta_mm=", ((p1b - p0) * 1000).round(1))

print("\n--- jpath 通道 (_jpath_until 回原位) ---")
t0 = time.time()
qu, tipu, d, ad = P._jpath_until(kin, R0, arm, q0, p0, chunks=2)
print(f"_jpath_until -> tip={np.round(tipu,4).tolist()} err={d*1000:.1f} mm "
      f"adapted={ad*1000:.1f} mm  {time.time()-t0:.1f}s")
p2, _, q2 = tip_now()
print("state tip=", p2.round(4), " delta_mm=", ((p2 - p0) * 1000).round(1))
