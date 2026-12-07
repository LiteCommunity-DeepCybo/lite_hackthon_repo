#!/usr/bin/env python3
"""lite_calib_agent 的 MCP 工具服务（stdio JSON-RPC / 可选 HTTP）。

    taskset -c 0-4 python3 -m lite_calib_agent.mcp_server
    taskset -c 0-4 python3 -m lite_calib_agent.mcp_server --http 8766

工具：

| 工具 | 动机械臂 | 作用 |
|---|---|---|
| `calib_env_check` | 否 | 板模型/URDF/现用外参/腕相机设备/运动服务 全项自检 |
| `calib_capture` | **是** | 16 姿态/臂 采腕相机图 → 内参（K/D/rms）+ 顺带 5 算法手眼 |
| `calib_solve` | 否 | 用已采观测换算法 / 固定或扫 fx 重解 |
| `calib_verify` | **是（回已采姿态）** | 头相机当基准的投影验证（new vs urdf vs json） |
| `calib_apply` | 否 | 写回 URDF 与 wrist_camera_handeye.json（默认 dry-run，需 confirm_apply） |

分帧、握手、错误封装与 lite_grasp_agent 的 MCP 完全一致（dsh 已验证）。
"""
from __future__ import annotations

import importlib
import json
import sys
import traceback
from pathlib import Path

SERVER_NAME = "lite-calib-agent"
SERVER_VERSION = "1.0.0"


class _Lazy:
    """延迟导入：ROS 没 source 时 `tools/list` 也能用。"""

    def __init__(self, module):
        self._name = module
        self._mod = None

    def __getattr__(self, item):
        if self._mod is None:
            self._mod = importlib.import_module(self._name, __package__)
        return getattr(self._mod, item)


ENV = _Lazy(".env")
CAP = _Lazy(".capture")
SOL = _Lazy(".solve")
VER = _Lazy(".verify")
APP = _Lazy(".apply")


# ---------------------------------------------------------------- 工具实现
def t_env_check(args):
    return ENV.run(args)


def t_capture(args):
    return CAP.run(args)


def t_solve(args):
    return SOL.run(args)


def t_verify(args):
    return VER.run(args)


def t_apply(args):
    return APP.run(args)


TOOLS = [
    {"name": "calib_env_check",
     "description": "标定前置条件只读自检：board.json、URDF(含 head_camera_joint)、现用外参、"
                    "两只腕相机设备节点、运动服务/机器人状态、pinocchio 环境、已有产物。不动臂、不开相机"
                    "（除非 probe_cameras=true）。先跑这个再谈采图。",
     "inputSchema": {"type": "object", "properties": {
         "probe_cameras": {"type": "boolean", "description": "true 时真的开一次腕相机流试试（默认 false）"}}},
     "handler": t_env_check},

    {"name": "calib_capture",
     "description": "腕相机内参 + 手眼标定采集：每条臂连续走 16 个姿态（1 demo + 12 单关节 ±+ 3 双关节），"
                    "每个姿态采一帧 1280x720 腕相机图、检测 diamond 板，最后同一批观测解内参(fx/fy/cx/cy/D/rms)"
                    "并用 5 种算法解手眼外参；落盘 result.json（含全部观测，之后换算法不必再动臂），结束时复位两臂。"
                    "耗时：单臂约 5~10 分钟，双臂 15~20 分钟。**会驱动机械臂**，必须 confirm_motion=true。",
     "inputSchema": {"type": "object", "properties": {
         "arms": {"type": "array", "items": {"type": "string"},
                  "description": "[\"right\"] / [\"left\"] / [\"left\",\"right\"]，默认 right"},
         "confirm_motion": {"type": "boolean", "description": "必须为 true（双臂上电、周围安全才带）"},
         "min_views": {"type": "integer", "description": "最少有效视角，默认 6"},
         "save_images": {"type": "boolean", "description": "是否把每个视角的图存下来，默认 true"},
         "settle_s": {"type": "number", "description": "到位后等待秒数，默认 0.35"},
         "goto_timeout_s": {"type": "number", "description": "单个 goto 超时，默认 60"}}},
     "handler": t_capture},

    {"name": "calib_solve",
     "description": "用 calib_capture 落盘的观测离线重解，**不动机械臂**：换 5 种手眼算法、"
                    "固定 fx（主点取像素中心，和 530/639.5/359.5 同口径）或扫 fx 看散布/与头相机的差。"
                    "输出 solved.json（含每臂各算法 xyz/rpy/板散布/头机差 + best_method）。",
     "inputSchema": {"type": "object", "properties": {
         "arms": {"type": "array", "items": {"type": "string"}},
         "fx": {"type": "number", "description": "固定焦距；省略=焦距自由"},
         "sweep": {"type": "boolean", "description": "true 时扫 fx（默认中心 fx 或 530，±8%）"},
         "sweep_pct": {"type": "number", "description": "扫描范围百分比，默认 8"},
         "sweep_center": {"type": "number", "description": "扫描中心 fx，默认取 fx 或 530"},
         "result_json": {"type": "string", "description": "观测文件，默认 $LITE_CALIB_OUT/result.json"},
         "out_json": {"type": "string", "description": "输出路径，默认 $LITE_CALIB_OUT/solved.json"}}},
     "handler": t_solve},

    {"name": "calib_verify",
     "description": "拿头相机（URDF 外参）当独立基准验证腕相机外参：头相机给出板 marker 的世界坐标，"
                    "腕臂回到已采的几个姿态重新采图，把世界点投到腕相机像素算误差中位数，"
                    "同时对比 new（标定结果）/ urdf（当前 URDF）/ json（当前外参文件）三套。"
                    "**会驱动机械臂**回到已采姿态，必须 confirm_motion=true。",
     "inputSchema": {"type": "object", "properties": {
         "arms": {"type": "array", "items": {"type": "string"}},
         "poses": {"type": "array", "items": {"type": "integer"},
                   "description": "回到哪几个视角编号（默认 [0,3,5,8,11]）"},
         "confirm_motion": {"type": "boolean"},
         "source": {"type": "string", "description": "结果文件，默认 solved.json>result.json>final.json"}}},
     "handler": t_verify},

    {"name": "calib_apply",
     "description": "把解出的外参（+可选内参）写回 URDF 的 *_wrist_camera_joint origin 和 "
                    "wrist_camera_handeye.json。**默认 dry-run 只打印现值→新值**；"
                    "真写必须再带 confirm_apply=true（会自动备份 *.bak.<时间戳>）。写完要重跑运控/IK 才生效。",
     "inputSchema": {"type": "object", "properties": {
         "dry_run": {"type": "boolean", "description": "默认 true"},
         "confirm_apply": {"type": "boolean", "description": "true 才真的落盘"},
         "arms": {"type": "array", "items": {"type": "string"}},
         "write_urdf": {"type": "boolean", "description": "默认 true"},
         "write_json": {"type": "boolean", "description": "默认 true"},
         "write_intrinsics": {"type": "boolean", "description": "是否把 K/D 一起写入 json，默认 true"},
         "source": {"type": "string", "description": "结果文件，默认 solved.json>result.json>final.json"},
         "urdf": {"type": "string", "description": "URDF 路径，默认 perception.URDF"}}},
     "handler": t_apply},
]
BY_NAME = {t["name"]: t for t in TOOLS}


# ---------------------------------------------------------------- MCP / JSON-RPC
_WIRE = {"mode": None}


def _send(obj):
    data = json.dumps(obj, ensure_ascii=False, default=str)
    if _WIRE["mode"] == "jsonl":
        sys.stdout.write(data + "\n")
    else:
        sys.stdout.write(f"Content-Length: {len(data.encode())}\r\n\r\n{data}")
    sys.stdout.flush()


def _read_message(stream):
    while True:
        line = stream.readline()
        if not line:
            return None
        s = line.strip()
        if not s:
            continue
        if s.startswith(b"{"):
            _WIRE["mode"] = "jsonl"
            return json.loads(s.decode())
        _WIRE["mode"] = "lsp"
        headers = {}
        while s:
            if b":" in s:
                k, v = s.split(b":", 1)
                headers[k.strip().lower()] = v.strip()
            line = stream.readline()
            if not line:
                return None
            s = line.strip()
        n = int(headers.get(b"content-length", b"0"))
        if n <= 0:
            return None
        return json.loads(stream.read(n).decode())


def _tool_result(payload, is_error=False):
    return {"content": [{"type": "text",
                         "text": json.dumps(payload, ensure_ascii=False, default=str)}],
            "isError": bool(is_error)}


def handle(msg):
    method = msg.get("method")
    mid = msg.get("id")
    if method == "initialize":
        return {"jsonrpc": "2.0", "id": mid, "result": {
            "protocolVersion": msg.get("params", {}).get("protocolVersion", "2024-11-05"),
            "capabilities": {"tools": {"listChanged": False}},
            "serverInfo": {"name": SERVER_NAME, "version": SERVER_VERSION}}}
    if method and str(method).startswith("notifications/"):
        return None
    if method == "server/discover":
        return {"jsonrpc": "2.0", "id": mid, "result": {
            "protocolVersion": "2024-11-05",
            "capabilities": {"tools": {"listChanged": False}},
            "serverInfo": {"name": SERVER_NAME, "version": SERVER_VERSION}}}
    if method == "ping":
        return {"jsonrpc": "2.0", "id": mid, "result": {}}
    if method == "tools/list":
        return {"jsonrpc": "2.0", "id": mid, "result": {
            "tools": [{"name": t["name"], "description": t["description"],
                       "inputSchema": t["inputSchema"]} for t in TOOLS]}}
    if method == "tools/call":
        params = msg.get("params", {})
        name = params.get("name")
        args = params.get("arguments", {}) or {}
        tool = BY_NAME.get(name)
        if not tool:
            return {"jsonrpc": "2.0", "id": mid,
                    "result": _tool_result({"ok": False, "error": f"unknown tool {name}"}, True)}
        try:
            return {"jsonrpc": "2.0", "id": mid,
                    "result": _tool_result(tool["handler"](args))}
        except Exception as exc:  # noqa: BLE001
            return {"jsonrpc": "2.0", "id": mid, "result": _tool_result(
                {"ok": False, "error": f"{type(exc).__name__}: {exc}",
                 "trace": traceback.format_exc().splitlines()[-6:]}, True)}
    if method == "shutdown":
        return {"jsonrpc": "2.0", "id": mid, "result": {}}
    return {"jsonrpc": "2.0", "id": mid,
            "error": {"code": -32601, "message": f"method not found: {method}"}}


def main():
    if "--http" in sys.argv:
        from http.server import BaseHTTPRequestHandler, HTTPServer
        port = int(sys.argv[sys.argv.index("--http") + 1])

        class H(BaseHTTPRequestHandler):
            def do_POST(self):
                n = int(self.headers.get("Content-Length", 0))
                rep = handle(json.loads(self.rfile.read(n).decode()))
                body = json.dumps(rep or {}, ensure_ascii=False, default=str).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *a):
                pass

        print(f"[{SERVER_NAME}] http json-rpc on 127.0.0.1:{port}", flush=True)
        HTTPServer(("127.0.0.1", port), H).serve_forever()
        return

    stream = sys.stdin.buffer
    while True:
        msg = _read_message(stream)
        if msg is None:
            break
        rep = handle(msg)
        if rep is not None:
            _send(rep)


if __name__ == "__main__":
    main()
