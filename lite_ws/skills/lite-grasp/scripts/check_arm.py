#!/usr/bin/python3
"""查询指定臂对当前 state 里目标的可行性（不动臂）。

用法： check_arm.py right|left
"""
import json
import sys

sys.path.insert(0, "/root/lite_grasp_agent")
import lite_grasp_agent.pipeline as P          # noqa: E402

STATE = "/root/lite_ws/.grab_state.json"
arm = sys.argv[1] if len(sys.argv) > 1 else "right"
st = json.load(open(STATE))
t = st["target"]

pd = P.pick_arm_for_demo(t)
rp = P.choose_arm_strategy(t, arm=arm)
print(json.dumps({
    "target_xy": t.get("center_world"), "z_top": t.get("z_top"),
    "pick_arm_for_demo": pd,
    "strategy_for_arm": rp,
}, ensure_ascii=False, default=str)[:3000])
