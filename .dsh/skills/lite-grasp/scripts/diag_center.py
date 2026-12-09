#!/usr/bin/python3
"""诊断侧抓居中不收敛（9 -> 23 mm）到底是测量问题还是执行问题。

只做小步移动（8 mm 沿世界 +x），每步比较两种 lateral：
  lat_img = 用**当前帧图**重新测（lateral_from_edges，用同一 bbox）
  lat_pw  = 用 grasp 里那套"世界点只解一次"的 _pw 与当前 FK 投影
若 lat_img 跟着移动正确下降而 lat_pw 反向 → 测量/投影轴有问题；
若两者都反向 → 执行侧（move_relative 兑现）有问题。

用法：由 run_grab_flow.sh 的环境跑（source ROS + PYTHONPATH）。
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
t = st["target"]
arm = st.get("arm") or "right"
kin = P.Kin(arm=arm)
BBOX = [543, 183, 681, 352]          # 示例：某个 pre 位目标的 bbox，用前按现场图改


def cur():
    q = np.asarray(P.state()[arm], float)
    p, R = kin.fk(q)
    pc, Rc = kin.fk(q, f"{arm}_wrist_camera_link")
    return q, np.asarray(p, float), np.asarray(R, float), np.asarray(pc, float), np.asarray(Rc, float)


def lat_img():
    import os
    d = os.path.join(os.environ.get("LITE_GRASP_OUT", os.path.join(os.environ.get("LITE_WS") or _WS_DEF, "grasp_runs")), "diag")
    os.makedirs(d, exist_ok=True)
    fr = P.wrist_freeze(d, "diag", arm=arm)
    if not fr.get("img") is not None:
        return None
    wid = P._width_along(t, np.asarray(Rc_x())[:2, 0])
    out = P.lateral_from_edges(fr["img"], np.asarray(P.state()[arm], float), kin,
                               BBOX[0], BBOX[2], 0.5 * (BBOX[1] + BBOX[3]), wid)
    out["_img"] = fr.get("image")
    return out


def Rc_x():
    q = np.asarray(P.state()[arm], float)
    return kin.fk(q, f"{arm}_wrist_camera_link")[1]


def lat_pw(pw):
    _, p, R, _, Rc = cur()
    return float((np.asarray(pw, float) - p) @ Rc[:, 0]) * 1000.0


ld = json.load(open(os.path.join(os.environ.get("LITE_WS") or _WS_DEF, "last_grasp.json")))
pw = (ld.get("vision_center") or {}).get("target_world")
print("arm=", arm, "z_top=", t["z_top"], "opening_axis=", (ld.get("plan") or {}).get("opening_axis"))
print("pw(from last grasp)=", pw)

q, p, R, pc, Rc = cur()
print("tip=", p.round(4), "cam=", pc.round(4))
print("tip_x_axis=", R[:, 0].round(3), "cam_x_axis=", Rc[:, 0].round(3), "cam_z=", Rc[:, 2].round(3))

for k in range(3):
    a = lat_pw(pw) if pw else None
    b = lat_img()
    print(f"[{k}] lat_pw={a if a is None else round(a,1)}  lat_img={None if b is None else b.get('lateral_mm')}"
          f"  dist={None if b is None else b.get('dist_m')}  edge={None if b is None else b.get('edge_deg')}"
          f"  wid={None if b is None else b.get('width_mm')}")
    if k == 2:
        break
    p0 = np.asarray(P.state()[arm], float)
    P.move_relative([0.008, 0.0, 0.0], 2.0, f"diag{k}", arm=arm)
    time.sleep(0.6)
    q1, p1, _, _, _ = cur()
    print(f"    move +8mm x: tip {p.round(4)} -> {p1.round(4)}  d={((p1-p)*1000).round(1)} mm")

# 移回
P.move_relative([-0.024, 0.0, 0.0], 3.0, "diag_back", arm=arm)
time.sleep(0.6)
q1, p1, _, _, _ = cur()
print("back tip=", p1.round(4))
