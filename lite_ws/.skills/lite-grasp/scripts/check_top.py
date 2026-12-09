#!/usr/bin/python3
"""单独评估某条臂的**顶抓**规划（绕过 choose_arm_strategy 的侧抓早退）。

用法： check_top.py right|left
"""
import json
import sys

sys.path.insert(0, "/root/lite_grasp_agent")
import lite_grasp_agent.pipeline as P          # noqa: E402

STATE = "/root/lite_ws/.grab_state.json"
arm = sys.argv[1] if len(sys.argv) > 1 else "right"
st = json.load(open(STATE))
t = st["target"]

res = {}
for tag, tilt in (("default", None),):
    try:
        pl = P.plan(t, arm=arm) if tilt is None else P.plan(t, arm=arm, tilts=(tilt,))
    except Exception as exc:  # noqa: BLE001
        pl = {"ok": False, "reason": f"{type(exc).__name__}: {exc}"}
    res[tag] = {
        "ok": pl.get("ok"), "reason": pl.get("reason"),
        "graspable": pl.get("graspable"),
        "pre": pl.get("pre"), "grasp": pl.get("grasp"),
        "pose": pl.get("pose"), "tilt_deg": pl.get("tilt_deg"),
        "n_cand": len(pl.get("pose_candidates") or []),
    }
print(json.dumps(res, ensure_ascii=False, default=str)[:3000])
