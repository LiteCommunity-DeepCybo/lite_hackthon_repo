#!/usr/bin/python3
"""McpPort 真机冒烟：只读 → arm → 夹爪 → 小关节动作 → disarm。

刻意只做**最小动作面**（单关节 +0.05 rad、夹爪开合），用来验证端口层语义，
不做大范围搬运。大动作要另走 §9 的"先竖直抬到 SAFE_TRAVEL_Z"路线。

用法：source ROS 后直接跑；端点用 LITE_MOTION_URL 覆盖。
"""
import json
import os
import sys
import time

os.environ.setdefault("LITE_MOTION_PORT", "mcp")
sys.path.insert(0, "/root/lite_grasp_agent")

from lite_grasp_agent import motion_port as mp  # noqa: E402


def show(tag, x, n=400):
    print(f"-- {tag}: {json.dumps(x, ensure_ascii=False, default=str)[:n]}", flush=True)


def main():
    port = mp.McpPort()
    step = sys.argv[1] if len(sys.argv) > 1 else "smoke"

    st = port.state()
    show("state", {k: st.get(k) for k in ("gripper_mm", "left_gripper_mm")})
    q_before = [round(st.get(n, 0.0), 4) for n in mp.ARM_JOINTS["right"]]
    show("右臂关节", q_before)

    if step == "readonly":
        return

    show("arm", port._call_tool("arm", {"confirm": True}))

    if step in ("smoke", "gripper"):
        show("gripper open(=1.0)", port.call({"cmd": "gripper", "arm": "right", "u": 1.0}))
        show("gripper close(=0.0)", port.call({"cmd": "gripper", "arm": "right", "u": 0.0}))
        show("gripper open(=1.0)", port.call({"cmd": "gripper", "arm": "right", "u": 1.0}))

    if step == "smoke":
        q = list(q_before)
        q[6] += 0.05                     # 只动腕俯仰 0.05 rad
        t0 = time.time()
        show("goto wrist+0.05", port.call({"cmd": "goto", "arm": "right", "q": q,
                                           "tol": 0.02, "timeout": 30}))
        print(f"   elapsed {time.time()-t0:.1f}s", flush=True)
        st2 = port.state()
        show("右臂关节(后)", [round(st2.get(n, 0.0), 4) for n in mp.ARM_JOINTS["right"]])

    if step == "demo":
        # 大动作（从折叠位走 demo 会扫桌面，AGENTS §9 要求先抬到 SAFE_TRAVEL_Z；
        # 这里默认**不做**，需要显式 step=demo 才走，仅用于观察）
        import numpy as np
        import lite_grasp_agent.pipeline as P
        kin = P.Kin(arm="right")
        tip, _ = kin.fk(np.array([port.state().get(n, 0.0) for n in mp.ARM_JOINTS["right"]]))
        show("tip before", np.round(tip, 4).tolist())
        t0 = time.time()
        show("goto DEMO", port.call({"cmd": "goto", "arm": "right", "q": P.ARM_DEMO["right"],
                                     "tol": 0.03, "timeout": 90}))
        print(f"   elapsed {time.time()-t0:.1f}s", flush=True)
        st3 = port.state()
        tip3, _ = kin.fk(np.array([st3.get(n, 0.0) for n in mp.ARM_JOINTS["right"]]))
        show("tip after", np.round(tip3, 4).tolist())

    show("disarm", port._call_tool("disarm", {}))


if __name__ == "__main__":
    main()
