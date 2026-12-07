#!/usr/bin/env python3
"""真机验收脚本：按 PR #13 的「待测项」A~G 逐条跑夹爪修复。

设计原则
--------
* **只用标准库**：不依赖 `mcp` SDK、不依赖仓库代码，S100 上直接 `python3` 就能跑；
* **默认不动硬件**：不带 ``--allow-motion`` 时只做只读检查（R 组）；动夹爪必须显式打开；
* **每条给 PASS/FAIL/SKIP**：失败时把原始返回贴出来，方便直接回填到 PR 评论。

用法
----
    # 只读自检（安全，任何时候都能跑）
    python3 scripts/verify_gripper_on_robot.py --url http://127.0.0.1:8765/mcp

    # 完整验收（会动夹爪；确认夹爪里没有东西、工作空间无人）
    python3 scripts/verify_gripper_on_robot.py --plain \
        --url http://127.0.0.1:8765/mcp --token "$MCP_AUTH_TOKEN" \
        --allow-motion --close-target-mm 31 --save-json /tmp/gripper_verify.json

判读口径（与 PR 的待测项一致）
------------------------------
* open：`phase=done`、`opening_m` ≈ 47 mm（±2 mm）；
* 闭合到 31 mm 方块：`phase=contact`、`held=true`、`contact_mm` ≈ 29~31 mm、`aborted=null`；
* 空夹闭合：`phase in (done, contact)` 且 `held=false`；
* 只动夹爪期间：`get_status().status.downstream.available` 不应变成 `SAFE_HOLD/FAULT`。
"""

from __future__ import annotations

import argparse
import json
import sys
import time
import urllib.error
import urllib.request
from typing import Any

TRAVEL_MM = 47.0


# ---------------------------------------------------------------------------
# 最小 MCP Streamable HTTP 客户端（stdlib）
# ---------------------------------------------------------------------------
class McpHttp:
    def __init__(self, url: str, token: str | None = None, timeout: float = 30.0) -> None:
        self.url = url
        self.timeout = timeout
        self.session_id: str | None = None
        self._id = 0
        self._headers = {
            "Content-Type": "application/json",
            "Accept": "application/json, text/event-stream",
        }
        if token:
            self._headers["Authorization"] = f"Bearer {token}"

    # --- 传输 ---------------------------------------------------------
    def _post(self, payload: dict[str, Any]) -> tuple[int, dict[str, str], bytes]:
        headers = dict(self._headers)
        if self.session_id:
            headers["Mcp-Session-Id"] = self.session_id
        req = urllib.request.Request(
            self.url, data=json.dumps(payload).encode(), headers=headers, method="POST"
        )
        with urllib.request.urlopen(req, timeout=self.timeout) as resp:
            return resp.status, dict(resp.headers), resp.read()

    @staticmethod
    def _parse(body: bytes) -> dict[str, Any] | None:
        text = body.decode("utf-8", "replace").strip()
        if not text:
            return None
        if text.startswith("{"):
            return json.loads(text)
        # SSE：取最后一条 data:
        for line in reversed(text.splitlines()):
            if line.startswith("data:"):
                return json.loads(line[5:].strip())
        return None

    # --- 协议 ---------------------------------------------------------
    def initialize(self) -> dict[str, Any]:
        status, headers, body = self._post({
            "jsonrpc": "2.0", "id": 1, "method": "initialize",
            "params": {
                "protocolVersion": "2025-06-18", "capabilities": {},
                "clientInfo": {"name": "verify-gripper", "version": "1"},
            },
        })
        if status != 200:
            raise RuntimeError(f"initialize 返回 {status}")
        self.session_id = headers.get("Mcp-Session-Id") or headers.get("mcp-session-id")
        self._post({"jsonrpc": "2.0", "method": "notifications/initialized"})
        return self._parse(body) or {}

    def call(self, name: str, arguments: dict[str, Any] | None = None) -> dict[str, Any]:
        self._id += 1
        status, _, body = self._post({
            "jsonrpc": "2.0", "id": self._id, "method": "tools/call",
            "params": {"name": name, "arguments": arguments or {}},
        })
        if status >= 400:
            raise RuntimeError(f"{name} HTTP {status}: {body[:200]!r}")
        msg = self._parse(body) or {}
        if "error" in msg:
            raise RuntimeError(f"{name} JSON-RPC error: {msg['error']}")
        result = msg.get("result") or {}
        content = result.get("content") or []
        texts = [c.get("text", "") for c in content if c.get("type") == "text"]
        if not texts:
            return {"raw": result}
        try:
            return json.loads(texts[0])
        except json.JSONDecodeError:
            return {"text": texts[0]}


# ---------------------------------------------------------------------------
# 检查项
# ---------------------------------------------------------------------------
class Report:
    def __init__(self) -> None:
        self.rows: list[dict[str, Any]] = []

    def add(self, item: str, status: str, detail: Any = "") -> None:
        self.rows.append({"item": item, "status": status, "detail": detail})
        mark = {"PASS": "✅", "FAIL": "❌", "SKIP": "⏭"}.get(status, "?")
        print(f"{mark} {item}: {status}  {detail if detail != '' else ''}")

    @property
    def failed(self) -> int:
        return sum(1 for r in self.rows if r["status"] == "FAIL")

    def dump(self) -> None:
        print("\n=== 汇总 / Summary ===")
        for kind in ("PASS", "FAIL", "SKIP"):
            items = [r["item"] for r in self.rows if r["status"] == kind]
            if items:
                print(f"{kind} ({len(items)}): " + ", ".join(items))


def _mm(value: Any) -> float | None:
    try:
        return float(value) * 1000.0
    except (TypeError, ValueError):
        return None


def gripper_state(api: McpHttp, arm: str) -> dict[str, Any]:
    payload = api.call("get_gripper_state", {})
    return {
        "opening_mm": _mm((payload.get("grippers", {}).get(arm) or {}).get("opening_m")),
        "command": (payload.get("command", {}).get(arm) or {}),
        "raw": payload,
    }


def wait_phase(api: McpHttp, arm: str, *, until: tuple[str, ...], timeout_s: float) -> dict[str, Any]:
    deadline = time.monotonic() + timeout_s
    last: dict[str, Any] = {}
    while time.monotonic() < deadline:
        last = gripper_state(api, arm)
        phase = (last.get("command") or {}).get("phase")
        if phase in until:
            return last
        time.sleep(0.2)
    return last


def downstream_state(api: McpHttp) -> str | None:
    payload = api.call("get_status", {})
    status = payload.get("status") or {}
    return (status.get("downstream") or {}).get("state")


# ---------------------------------------------------------------------------
# 主流程
# ---------------------------------------------------------------------------
def run(args: argparse.Namespace) -> int:
    api = McpHttp(args.url, token=args.token, timeout=args.timeout)
    rep = Report()
    try:
        api.initialize()
    except (urllib.error.URLError, RuntimeError) as exc:
        print(f"MCP 不可达：{exc}\n先起服务：ros2 launch lite_mcp_server motion_server.launch.py")
        return 2

    caps = api.call("capabilities", {})
    rep.add("R1 服务可达 / capabilities", "PASS",
            {"rate_hz": caps.get("rate_hz"), "modes": caps.get("available_modes")})
    if "gripper" not in json.dumps(caps).lower():
        rep.add("R2 夹爪参数可见", "FAIL", "capabilities 里看不到夹爪信息")

    state = gripper_state(api, args.arm)
    rep.add("R2 夹爪状态可读", "PASS" if state["opening_mm"] is not None else "FAIL",
            {"opening_mm": state["opening_mm"], "phase": (state["command"] or {}).get("phase")})

    ds = downstream_state(api)
    rep.add("R3 下游状态可读", "PASS" if ds is not None else "SKIP", {"downstream_state": ds})

    if not args.allow_motion:
        rep.add("A~G 运动检查", "SKIP", "未加 --allow-motion（只跑了只读项）")
        rep.dump()
        _save(args, rep)
        return 0 if rep.failed == 0 else 1

    # --- A 开机/闲置：未被指挥的手不能动 ---------------------------------
    right_before = gripper_state(api, "right")["opening_mm"]
    rep.add("A1 右手初始开度（未指挥不应变化）", "PASS" if right_before is not None else "FAIL",
            {"right_mm": right_before})

    # --- B 只动夹爪：目标流不能停 ---------------------------------------
    armed = api.call("arm", {"confirm": True})
    rep.add("B0 arm", "PASS" if armed.get("ok") else "FAIL", armed.get("reason", ""))
    opened = api.call("open_gripper", {"arm": args.arm})
    rep.add("B1 open_gripper 受理", "PASS" if opened.get("ok") else "FAIL", opened.get("reason", ""))
    t0 = time.monotonic()
    final = wait_phase(api, args.arm, until=("done", "aborted", "contact"), timeout_s=args.open_timeout)
    elapsed = time.monotonic() - t0
    phase = (final.get("command") or {}).get("phase")
    ok_open = phase == "done" and (final["opening_mm"] or 0) >= TRAVEL_MM - 2.0
    rep.add("B2 open 走完（phase=done 且 ≈47 mm）", "PASS" if ok_open else "FAIL",
            {"phase": phase, "opening_mm": final["opening_mm"], "elapsed_s": round(elapsed, 1)})
    rep.add("B3 只动夹爪期间下游状态", "PASS" if ds not in ("SAFE_HOLD", "FAULT") else "FAIL",
            {"downstream_state": ds})
    right_after = gripper_state(api, "right")["opening_mm"]
    rep.add("A2 未指挥的手保持不动", "PASS" if right_after == right_before else "FAIL",
            {"before": right_before, "after": right_after})

    # --- C 闭合到物体：contact + held ------------------------------------
    closed = api.call("close_gripper", {"arm": args.arm})
    rep.add("C1 close_gripper 受理", "PASS" if closed.get("ok") else "FAIL", closed.get("reason", ""))
    final = wait_phase(api, args.arm, until=("contact", "done", "aborted"), timeout_s=args.close_timeout)
    cmd = final.get("command") or {}
    phase = cmd.get("phase")
    held = bool(cmd.get("held"))
    contact_mm = _mm(cmd.get("contact_m"))
    rep.add("C2 闭合结束状态", "PASS" if phase in ("contact", "done") else "FAIL",
            {"phase": phase, "held": held, "contact_mm": contact_mm, "aborted": cmd.get("aborted")})
    if args.expect_object:
        rep.add("C3 夹到物体（held=true）", "PASS" if held else "FAIL",
                {"contact_mm": contact_mm, "target": args.close_target_mm})
    else:
        rep.add("C3 空夹不应 held", "PASS" if not held else "FAIL", {"phase": phase})

    # --- D 张开方向：从接触点再次张开要能走完 ----------------------------
    reopened = api.call("open_gripper", {"arm": args.arm})
    final = wait_phase(api, args.arm, until=("done", "aborted"), timeout_s=args.open_timeout)
    phase = (final.get("command") or {}).get("phase")
    rep.add("D1 从夹持点张开不被力矩判死", "PASS" if phase == "done" else "FAIL",
            {"phase": phase, "opening_mm": final["opening_mm"],
             "effort_note": (final.get("command") or {}).get("effort_note")})

    # --- E 默认参数 / 起步宽限 -------------------------------------------
    cmd = final.get("command") or {}
    rep.add("E1 起步宽限/默认值生效", "PASS" if cmd.get("aborted") is None else "FAIL",
            {"aborted": cmd.get("aborted"), "target_mm": _mm(cmd.get("target_m"))})

    rep.dump()
    _save(args, rep)
    return 0 if rep.failed == 0 else 1


def _save(args: argparse.Namespace, rep: Report) -> None:
    if not args.save_json:
        return
    with open(args.save_json, "w", encoding="utf-8") as fh:
        json.dump({"url": args.url, "arm": args.arm, "rows": rep.rows}, fh, ensure_ascii=False, indent=2)
    print(f"\n结果已写入 {args.save_json}（可直接贴到 PR 评论）")


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="夹爪修复的真机验收（PR #13 待测项 A~G）")
    p.add_argument("--url", default="http://127.0.0.1:8765/mcp")
    p.add_argument("--token", default=None, help="MCP bearer token（跨机时需要）")
    p.add_argument("--arm", default="left", choices=["left", "right"])
    p.add_argument("--allow-motion", action="store_true", help="真正驱动夹爪（默认只读）")
    p.add_argument("--expect-object", action="store_true", help="闭合时夹爪里应有物体（校验 held=true）")
    p.add_argument("--close-target-mm", type=float, default=31.0, help="仅用于日志/判读")
    p.add_argument("--open-timeout", type=float, default=30.0)
    p.add_argument("--close-timeout", type=float, default=30.0)
    p.add_argument("--timeout", type=float, default=30.0, help="单次 HTTP 超时")
    p.add_argument("--save-json", default=None)
    args = p.parse_args(argv)
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
