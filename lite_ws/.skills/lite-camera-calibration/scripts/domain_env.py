#!/usr/bin/env python3
"""解析 ROS_DOMAIN_ID：环境里有就用；没有就调用 preflight.sh domain（zenity 弹窗确认）。

所有会起 rclpy / 相机 / 运控的入口都应在 import ROS 前调用 ensure_domain()，
禁止写死 7 / 42 之类的默认域。
"""
from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path


def ensure_domain() -> str:
    dom = os.environ.get("ROS_DOMAIN_ID", "").strip()
    if dom:
        return dom

    ws = Path(os.environ.get("LITE_WS", Path.home() / "lite_ws")).expanduser()
    pf = Path(os.environ.get("LITE_PREFLIGHT", ws / "scripts/preflight.sh")).expanduser()
    if not pf.exists():
        raise SystemExit(
            "ROS_DOMAIN_ID 未设置，且找不到 preflight.sh；请先 export ROS_DOMAIN_ID=<本机值>")

    r = subprocess.run(["bash", str(pf), "domain", "--fresh"], text=True,
                       capture_output=True)
    if r.returncode != 0:
        sys.stderr.write(r.stderr or "[domain] 用户未确认 domain\n")
        raise SystemExit(3)
    lines = [ln.strip() for ln in r.stdout.splitlines() if ln.strip()]
    if not lines:
        raise SystemExit("[domain] preflight 未返回 domain")
    dom = lines[-1]
    os.environ["ROS_DOMAIN_ID"] = dom
    print(f"[domain] ROS_DOMAIN_ID={dom}")
    return dom
