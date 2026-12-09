#!/usr/bin/python3
"""验证 skill 层 `_jpath_until`（分段笛卡尔 + 补压）在 McpPort 下是否仍成立。

这是拆分里最关键的一条语义：旧 motion_service 的 jpath 是 cartesian_line 分段，
新服务只有 move_joints_linear，补压要由端口 + `_jpath_until` 共同完成。
"""
import os
import sys
import time

os.environ.setdefault("LITE_MOTION_PORT", "mcp")
sys.path.insert(0, "/root/lite_grasp_agent")

import numpy as np  # noqa: E402

from lite_grasp_agent import motion_port as mp  # noqa: E402
import lite_grasp_agent.pipeline as P  # noqa: E402


def tip_of(port, kin):
    q = np.array([float(port.state().get(n, 0.0)) for n in mp.ARM_JOINTS["right"]])
    return kin.fk(q)[0], kin.fk(q)[1], q


def main():
    port = mp.McpPort()
    port._call_tool("arm", {"confirm": True})
    kin = P.Kin(arm="right")
    p0, R0, q0 = tip_of(port, kin)
    print("tip before:", np.round(p0, 4).tolist(), flush=True)

    dz = float(sys.argv[1]) if len(sys.argv) > 1 else -0.03
    p_tgt = p0 + np.array([0.0, 0.0, dz])
    q_tgt, ep, _ = kin.ik(p_tgt, R0, q0, iters=400)
    print(f"小目标 dz={dz:+.3f}  IK err={ep:.4f}", flush=True)
    if ep > 0.012:
        print("IK 不可达，测试终止")
        port._call_tool("disarm", {})
        return
    t0 = time.time()
    _qu, tip, dist, adapted = P._jpath_until(kin, R0, "right", q_tgt, p_tgt, chunks=4)
    print(f"after: {np.round(tip, 4).tolist()}  dist={dist*1000:.1f}mm  "
          f"adapted={adapted*1000:.1f}mm  {time.time()-t0:.1f}s", flush=True)
    print(f"实际 dz = {(tip[2]-p0[2])*1000:+.1f} mm（目标 {dz*1000:+.0f}）", flush=True)
    port._call_tool("disarm", {})


if __name__ == "__main__":
    main()
