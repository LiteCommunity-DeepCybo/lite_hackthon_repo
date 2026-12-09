#!/usr/bin/env python3
"""MCP 协议自检（不需要 ROS、不动机械臂、不开相机）。

    PYTHONPATH=/root/lite_calib_agent python3 test/test_mcp_protocol.py

依次查：initialize 握手、tools/list 的 5 个工具与 schema、calib_env_check 能返回结构化结果、
非法工具名会被当成 tool error（而不是把服务打挂）。
"""
from __future__ import annotations

import json
import os
import subprocess
import sys

TOOLS = {"calib_env_check", "calib_capture", "calib_solve", "calib_verify", "calib_apply"}


def main():
    env = dict(os.environ)
    bundle = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    env["PYTHONPATH"] = bundle + (":" + env["PYTHONPATH"] if env.get("PYTHONPATH") else "")
    p = subprocess.Popen([sys.executable, "-m", "lite_calib_agent.mcp_server"],
                         stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                         stderr=subprocess.PIPE, env=env, text=True, bufsize=1)
    import atexit
    atexit.register(lambda: p.poll() is None and p.kill())   # 断言失败也别留下僵尸服务

    def rpc(obj):
        p.stdin.write(json.dumps(obj) + "\n")
        p.stdin.flush()
        line = p.stdout.readline()
        if not line:
            err = p.stderr.read()
            raise SystemExit(f"服务没回包。stderr:\n{err}")
        return json.loads(line)

    def notify(obj):
        """通知没有回包 —— 不能等 readline。"""
        p.stdin.write(json.dumps(obj) + "\n")
        p.stdin.flush()

    init = rpc({"jsonrpc": "2.0", "id": 1, "method": "initialize",
                "params": {"protocolVersion": "2024-11-05",
                           "clientInfo": {"name": "selftest", "version": "0"}}})
    assert init["result"]["serverInfo"]["name"] == "lite-calib-agent", init
    notify({"jsonrpc": "2.0", "method": "notifications/initialized"})

    lst = rpc({"jsonrpc": "2.0", "id": 2, "method": "tools/list"})
    names = {t["name"] for t in lst["result"]["tools"]}
    assert names == TOOLS, f"工具集合不符: {names ^ TOOLS}"
    for t in lst["result"]["tools"]:
        assert t["inputSchema"].get("type") == "object", t
        assert t["description"], t

    env_res = rpc({"jsonrpc": "2.0", "id": 3, "method": "tools/call",
                   "params": {"name": "calib_env_check", "arguments": {}}})
    payload = json.loads(env_res["result"]["content"][0]["text"])
    assert "verdict" in payload and "checks" in payload, payload
    print(f"[ok] initialize / tools/list({len(names)}) / env_check "
          f"-> ok={payload['ok']} verdict={payload['verdict'][:28]}…")

    bad = rpc({"jsonrpc": "2.0", "id": 4, "method": "tools/call",
               "params": {"name": "no_such_tool", "arguments": {}}})
    assert bad["result"]["isError"] is True, bad
    print("[ok] 未知工具返回 isError=true，服务仍存活")

    ping = rpc({"jsonrpc": "2.0", "id": 5, "method": "ping"})
    assert ping["result"] == {}, ping
    print("[ok] ping")

    p.stdin.close()
    p.wait(timeout=10)
    print("MCP 协议自检通过")


if __name__ == "__main__":
    main()
