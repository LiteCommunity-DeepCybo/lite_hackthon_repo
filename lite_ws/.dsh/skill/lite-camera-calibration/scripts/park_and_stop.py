#!/usr/bin/env python3
"""标定收尾：demo → RETRACT → HANG（慢速平滑），确认到位后卸力并停栈。

铁律 9：禁止从 demo 直接 hang/卸力。位姿取自抓取 skill 的
`grasp_skill.config`（不写死在本 skill）；运动走 motion_service 的 `jpath`，
由运控自己规划一段 C1 连续的 Hermite（不是 50 Hz 小步流）。

用法：
  python3 scripts/park_and_stop.py            # 收尾并停栈
  python3 scripts/park_and_stop.py --no-stop  # 只放臂，不停栈
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import signal
import socket
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve()
WS = None
for _p in HERE.parents:
    if (_p / "src").is_dir() and (_p / "install").is_dir():
        WS = _p
        break
WS = WS or HERE.parents[3]
for _rel in ("skills/skills/grasp", "skills/grasp"):
    if (WS / _rel).is_dir():
        sys.path.insert(0, str(WS / _rel))
        break
_SKILL_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, os.environ.get("LITE_GRASP_PKG", str(_SKILL_DIR.parent / "lite_grasp_skill")))

from grasp_skill import config  # noqa: E402

PORT = 5599
ARM_DEMO = config.ARM_DEMO
RETRACT = config.RETRACT_Q
HANG = config.HANG


def call(req, timeout=240.0):
    s = socket.create_connection(("127.0.0.1", PORT), timeout=5)
    s.settimeout(timeout)
    s.sendall((json.dumps(req) + "\n").encode())
    b = b""
    while not b.endswith(b"\n"):
        c = s.recv(65536)
        if not c:
            break
        b += c
    return json.loads(b.decode())


def jpath(arm, q, label):
    print(f"  {arm} -> {label} ...", flush=True)
    r = call({"cmd": "jpath", "arm": arm, "q": [float(v) for v in q],
              "dur": 20.0, "mode": "smooth", "label": label}, timeout=180.0)
    err = r.get("error", r.get("error_rad"))
    print(f"    ok={r.get('ok')} converged={r.get('converged')} err={err}", flush=True)
    return bool(r.get("ok") or r.get("converged"))


def stop_stack():
    pats = ["lite_grasp_agent.motion_service", "move_controller.launch.py",
            "move_controller_node", "gripper_node", "lite_ik_node",
            "lite_bringup.launch.py", "ros2_control_node", "lite_bridge",
            "robot_state_publisher", "realsense2_camera", "rs_launch.py"]
    me, parent = os.getpid(), os.getppid()

    def procs():
        out = []
        for d in glob.glob("/proc/[0-9]*"):
            pid = int(d.split("/")[-1])
            if pid in (me, parent):
                continue
            try:
                cmd = open(d + "/cmdline", "rb").read().replace(b"\0", b" ").decode(errors="ignore")
            except OSError:
                continue
            if any(p in cmd for p in pats):
                out.append((pid, cmd[:100]))
        return out

    for pid, cmd in procs():
        try:
            os.kill(pid, signal.SIGTERM)
            print(f"  TERM {pid} {cmd}", flush=True)
        except OSError:
            pass
    time.sleep(4)
    for pid, cmd in procs():
        try:
            os.kill(pid, signal.SIGKILL)
            print(f"  KILL {pid} {cmd}", flush=True)
        except OSError:
            pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-stop", action="store_true")
    args = ap.parse_args()

    try:
        st = call({"cmd": "state"}, timeout=10)
    except Exception as exc:  # noqa: BLE001
        print(f"motion service 不可用（{exc}）；先起栈再收尾", file=sys.stderr)
        return 2
    if st.get("state") not in ("RUNNING", "DWELL"):
        print(f"栈状态异常: {st.get('state')}", file=sys.stderr)
        return 2

    for arm in ("left", "right"):
        print(f"== {arm}", flush=True)
        if not jpath(arm, ARM_DEMO[arm], "demo"):
            print(f"  {arm} 回 demo 失败，停止收尾（不卸力）", file=sys.stderr)
            return 3
        if not jpath(arm, RETRACT[arm], "retract"):
            print(f"  {arm} 到 RETRACT 失败，停止收尾（不卸力）", file=sys.stderr)
            return 3
        if not jpath(arm, HANG[arm], "hang_low"):
            print(f"  {arm} 到 HANG 失败，停止收尾（不卸力）", file=sys.stderr)
            return 3

    print("== 两臂已到低位，确认后卸力", flush=True)
    time.sleep(1.5)
    r = call({"cmd": "hang"}, timeout=30)
    print(f"  hang: {json.dumps(r, ensure_ascii=False)[:200]}", flush=True)

    if not args.no_stop:
        print("== 停栈", flush=True)
        stop_stack()
    return 0


if __name__ == "__main__":
    sys.exit(main())
