#!/usr/bin/python3
"""顶抓（vision=none，xy 已由三角化校正）。用于矮物体/薄壳目标这类不能用侧抓的目标。

用法： pick_top.py [arm]
输出：/root/lite_ws/last_pick.json + 摘要
"""
import json
import os
import sys

sys.path.insert(0, "/root/lite_grasp_agent")
import lite_grasp_agent.pipeline as P          # noqa: E402

OUT = os.environ.get("LITE_GRASP_OUT", "/root/grasp_runs")
st = json.load(open("/root/lite_ws/.grab_state.json"))
T = st["target"]
arm = sys.argv[1] if len(sys.argv) > 1 else (st.get("arm") or "left")
prefer = sys.argv[2] if len(sys.argv) > 2 else "top"
run = os.path.join(OUT, "flow_pick")
os.makedirs(run, exist_ok=True)

r = P.grasp(T, img_dir=run, prefer=prefer, arm=arm, vision="none", home_before=True)
json.dump(r, open("/root/lite_ws/last_pick.json", "w"), ensure_ascii=False, default=str)
print(json.dumps({"ok": r.get("ok"), "reason": r.get("reason"), "arm": r.get("arm"),
                  "route": r.get("route"), "plan": r.get("plan"), "pre": r.get("pre"),
                  "grasp": r.get("grasp"), "grasp_check": r.get("grasp_check"),
                  "close": r.get("close"), "held_mm": r.get("held_mm"),
                  "lift": r.get("lift")}, ensure_ascii=False, default=str)[:2200])
