#!/usr/bin/env python3
"""本地协议自测：initialize / tools/list / tools/call(grasp_env)。

不需要 ROS——因为 mcp_server 对 pipeline/perception 做了延迟导入。
用法：PYTHONPATH=src python3 test/test_mcp_protocol.py
"""
import json
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ENV = {**os.environ, "PYTHONPATH": str(ROOT), "LITE_GRASP_NO_SPAWN": "1",
       "LITE_GRASP_OUT": "/tmp/grasp_runs_test"}


def encode(obj):
    data = json.dumps(obj, ensure_ascii=False).encode()
    return b"Content-Length: " + str(len(data)).encode() + b"\r\n\r\n" + data


def read_msg(f):
    headers = {}
    while True:
        line = f.readline()
        if not line:
            return None
        line = line.strip()
        if not line:
            break
        if b":" in line:
            k, v = line.split(b":", 1)
            headers[k.strip().lower()] = v.strip()
    n = int(headers.get(b"content-length", b"0"))
    return json.loads(f.read(n).decode()) if n else None


def main():
    p = subprocess.Popen([sys.executable, "-m", "lite_grasp_agent.mcp_server"],
                         stdin=subprocess.PIPE, stdout=subprocess.PIPE, env=ENV, cwd=str(ROOT))
    ok = True
    try:
        p.stdin.write(encode({"jsonrpc": "2.0", "id": 1, "method": "initialize",
                              "params": {"protocolVersion": "2024-11-05",
                                         "clientInfo": {"name": "selftest", "version": "1"}}}))
        p.stdin.flush()
        r = read_msg(p.stdout)
        print("initialize:", r["result"]["serverInfo"], "proto", r["result"]["protocolVersion"])

        p.stdin.write(encode({"jsonrpc": "2.0", "method": "notifications/initialized"}))
        p.stdin.write(encode({"jsonrpc": "2.0", "id": 2, "method": "tools/list"}))
        p.stdin.flush()
        r = read_msg(p.stdout)
        tools = r["result"]["tools"]
        print(f"tools/list: {len(tools)} tools")
        for t in tools:
            print(f"  - {t['name']:24s} {t['description'][:44]}")
        names = {t["name"] for t in tools}
        expect = json.loads((ROOT / "lite_grasp_agent" / "tools.json").read_text())
        missing = {t["name"] for t in expect["tools"]} - names
        if missing:
            print("MISSING in server:", missing)
            ok = False

        p.stdin.write(encode({"jsonrpc": "2.0", "id": 3, "method": "tools/call",
                              "params": {"name": "grasp_env", "arguments": {}}}))
        p.stdin.flush()
        r = read_msg(p.stdout)
        payload = json.loads(r["result"]["content"][0]["text"])
        print("tools/call grasp_env:", json.dumps(payload, ensure_ascii=False)[:200])
        if not isinstance(payload, dict):
            ok = False

        p.stdin.write(encode({"jsonrpc": "2.0", "id": 4, "method": "tools/call",
                              "params": {"name": "no_such_tool", "arguments": {}}}))
        p.stdin.flush()
        r = read_msg(p.stdout)
        print("unknown tool -> isError:", r["result"].get("isError"))
        if not r["result"].get("isError"):
            ok = False
    finally:
        try:
            p.stdin.close()
        except Exception:
            pass
        p.wait(timeout=5)
    print("SELFTEST", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
