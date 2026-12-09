#!/usr/bin/python3
"""运动下发端口层：把 skill 层与运动服务解耦。

背景（架构拆分）：
    原来的 `pipeline.call({"cmd": ...})` 直接连本机私有的 `motion_service`（TCP 5599，
    自造单行 JSON 协议、50 Hz）。那是"能用但私有方言"的一层：没有 MCP 工具面、
    没有仲裁、没有状态机。

    现在把它抽成端口：

        skill 层（pipeline.py，判据/流程一行不改）
              │  call({"cmd": ...})        ← 唯一收口
        ┌─────▼─────────────────────────────────────────┐
        │ LegacyPort：TCP 5599（保持原样，默认，可回滚） │
        │ McpPort   ：lite_mcp_server（MCP streamable-http，30 Hz 单写者）│
        └───────────────────────────────────────────────┘

开关：`LITE_MOTION_PORT=mcp` 时走 McpPort；不设置 = 原样走 legacy（零行为变化）。
      端点用 `LITE_MOTION_URL` 覆盖（默认 http://127.0.0.1:8765/mcp）。

为什么 McpPort 里必须自己实现 wait_converge / 补压：
    lite_mcp_server 是**异步流**接口：`move_joints_linear` 立即返回，到位后按 30 Hz
    重发最后一个目标。它不判断"真的到位"（阻抗控制下稳态会差 15~25 mm），也不补压。
    旧 motion_service 的 `wait_converge`（err<tol 且 still_win 内不动）与
    `_jpath_until`（按残差往下补目标）正是为此存在，所以这两个语义在端口层重建，
    否则 pre/grasp 的 err 会从 ~5 mm 退化到 20~30 mm（实测过一次 20 mm 判失败）。
"""
from __future__ import annotations

import json
import os
import threading
import time
from typing import Any

URL_DEFAULT = "http://127.0.0.1:8765/mcp"
TRAVEL_M = 0.047          # lite_mcp_server 的 GRIPPER_TRAVEL_M（单指行程）

# 抓取技能用的 7 个臂关节（顺序与旧 pipeline 一致；映射时按**名字**，不靠顺序）
ARM_JOINTS = {
    "left": ["left_shoulder_pitch", "left_shoulder_roll", "left_shoulder_yaw",
             "left_elbow_pitch", "left_wrist_yaw", "left_wrist_roll", "left_wrist_pitch"],
    "right": ["right_shoulder_pitch", "right_shoulder_roll", "right_shoulder_yaw",
              "right_elbow_pitch", "right_wrist_yaw", "right_wrist_roll", "right_wrist_pitch"],
}
GRIP_JOINT = {"left": "left_gripper", "right": "right_gripper"}

# 旧协议里会动臂的 cmd（用于 used_arms 记账，与 pipeline._note_arm 一致）
_MOVING = ("goto", "pose", "jpath", "rel", "open", "close", "hang")


class PortError(RuntimeError):
    """端口层拒绝/失败（携带可行动原因，方便上层直接写进 report）。"""


class McpPort:
    """把 skill 层的 `call({"cmd": ...})` 翻译成 lite_mcp_server 的 MCP 工具调用。"""

    def __init__(self, url: str | None = None, connect_timeout: float = 15.0):
        self.url = url or os.environ.get("LITE_MOTION_URL") or URL_DEFAULT
        self.connect_timeout = float(connect_timeout)
        self._lock = threading.Lock()
        self._thread: threading.Thread | None = None
        self._loop = None
        self._client = None
        self._started = threading.Event()
        self._err: str | None = None
        self._caps: dict[str, Any] | None = None
        self._names: list[str] = []
        self._used_arms: set[str] = set()
        self.calls = 0
        self.last_error: str | None = None

    # ---------------------------------------------------------------- 连接管理
    def _ensure(self) -> None:
        if self._started.is_set() and self._client is not None:
            return
        with self._lock:
            if self._started.is_set() and self._client is not None:
                return
            self._started.clear()
            self._err = None
            self._thread = threading.Thread(target=self._run_loop, name="mcp-port", daemon=True)
            self._thread.start()
        if not self._started.wait(self.connect_timeout):
            raise PortError(f"连接 {self.url} 超时（{self.connect_timeout:g}s）")
        if self._client is None:
            raise PortError(f"连接 {self.url} 失败：{self._err}")

    def _run_loop(self) -> None:
        import asyncio

        from mcp.client import Client

        self._loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self._loop)

        async def runner():
            async with Client(self.url) as c:
                self._client = c
                caps = await self._call_raw_async(c, "capabilities", {})
                self._caps = caps or {}
                self._names = list(self._caps.get("joint_names") or [])
                self._started.set()
                await asyncio.Event().wait()      # 连接常驻，直到进程退出

        try:
            self._loop.run_until_complete(runner())
        except Exception as exc:  # noqa: BLE001
            self._err = f"{type(exc).__name__}: {exc}"
            self._client = None
            self._started.set()

    @staticmethod
    async def _call_raw_async(client, name: str, args: dict) -> dict | None:
        res = await client.call_tool(name, args)
        txt = ""
        for block in (res.content or []):
            t = getattr(block, "text", None)
            if t:
                txt = t
                break
        if not txt:
            return None
        try:
            return json.loads(txt)
        except Exception:  # noqa: BLE001
            return {"_raw": txt}

    def _call_tool(self, name: str, args: dict, timeout: float = 180.0) -> dict:
        """同步调用一个 MCP 工具：提交到**连接所在的那个**事件循环（不能另起循环）。"""
        self._ensure()
        if self._loop is None or self._client is None:
            raise PortError(f"{name}: 连接未就绪（{self._err}）")
        import asyncio

        fut = asyncio.run_coroutine_threadsafe(
            self._call_raw_async(self._client, name, args), self._loop)
        try:
            out = fut.result(timeout=timeout)
        except Exception as exc:  # noqa: BLE001
            fut.cancel()
            raise PortError(f"{name} 调用失败：{type(exc).__name__}: {exc}") from exc
        self.calls += 1
        if not out:
            raise PortError(f"{name} 没有返回内容")
        return out

    # ---------------------------------------------------------------- 旧格式 state
    def _joints(self) -> dict[str, dict]:
        r = self._call_tool("get_joint_state", {})
        if not r.get("ok"):
            raise PortError(f"读关节失败：{r.get('reason')}")
        return r.get("joints") or {}

    def state(self) -> dict:
        """旧 motion_service `state` 的等价结构：{joint_name: pos, gripper_mm, ...}。"""
        js = self._joints()
        out: dict[str, Any] = {n: float(v.get("position") or 0.0) for n, v in js.items()}
        for arm, gname in GRIP_JOINT.items():
            g = js.get(gname)
            if g and g.get("position") is not None:
                # opening_m 是单指行程；旧字段 gripper_mm 是两指间距(mm)
                mm = float(g["position"]) * 2.0 * 1000.0
                out["gripper_mm" if arm == "right" else "left_gripper_mm"] = round(mm, 2)
                eff = g.get("effort")
                out["gripper_effort" if arm == "right" else "left_gripper_effort"] = eff
        # 旧格式还带 "left"/"right" 两个 7 关节列表（pipeline 里 state()[arm] 直接用）
        for arm, names in ARM_JOINTS.items():
            out[arm] = [float((js.get(n) or {}).get("position") or 0.0) for n in names]
        out["ok"] = True
        out["state"] = "RUNNING"
        out["bridge_mode"] = "TRACKING"
        return out

    # ---------------------------------------------------------------- 运动原语
    def _send(self, arm: str, q7, dur: float | None = None,
              gripper_m: float | None = None) -> dict:
        cur = self._joints()
        named: dict[str, float] = {}
        for name, val in zip(ARM_JOINTS[arm], [float(v) for v in q7]):
            named[name] = val
        if gripper_m is not None:
            named[GRIP_JOINT[arm]] = float(gripper_m)
        # 另一臂用实测值补齐（lite_mcp_server 要求全臂覆盖）
        for other in ("left", "right"):
            if other == arm:
                continue
            for name in ARM_JOINTS[other]:
                j = cur.get(name)
                if j and j.get("position") is not None:
                    named[name] = float(j["position"])
        # 两个夹爪也必须覆盖（16 维契约；未显式指定时用实测值保持不动）
        for other_arm, gname in GRIP_JOINT.items():
            if gripper_m is not None and other_arm == arm:
                continue
            g = cur.get(gname)
            named[gname] = float(g["position"]) if (g and g.get("position") is not None) else 0.0
        args: dict[str, Any] = {"named": named}
        if dur and dur > 0:
            args["duration_s"] = float(dur)
        r = self._call_tool("move_joints_linear", args)
        if not r.get("ok"):
            raise PortError(f"move_joints_linear 被拒：{r.get('reason')}")
        return r

    def wait_converge(self, arm: str, target_q, tol: float = 0.02, timeout: float = 40.0,
                      settle: float = 0.8, still_win: float = 2.5,
                      still_eps: float = 1.5e-4) -> dict:
        """复刻 motion_service.wait_converge：`err<tol` 且 `still_win` 内几乎不动才算到位。

        为什么必须有：运控在关节目标下实际速度很慢，且阻抗稳态会残留 15~25 mm；
        只发目标不等它，后续测量/下发全在"臂还在爬"的状态下做（教训）。
        """
        names = ARM_JOINTS[arm]
        t0 = time.monotonic()
        hist: list[tuple[float, list[float]]] = []
        err_hist: list[tuple[float, float]] = []
        err = 9.9
        stable = 0.0
        stopped = None
        while time.monotonic() - t0 < timeout:
            js = self._joints()
            q = [float((js.get(n) or {}).get("position") or 0.0) for n in names]
            err = max(abs(a - float(t)) for a, t in zip(q, target_q))
            now = time.monotonic()
            hist.append((now, q))
            while hist and now - hist[0][0] > still_win:
                hist.pop(0)
            if len(hist) >= 2 and now - hist[0][0] >= still_win * 0.9:
                stable = max(abs(a - b) for a, b in zip(hist[-1][1], hist[0][1]))
            err_hist.append((now, err))
            while err_hist and now - err_hist[0][0] > 4.0:
                err_hist.pop(0)
            if err < tol:
                time.sleep(settle)
                stopped = "converged"
                break
            if stable and stable < still_eps:
                stopped = "still"
                break
            # 阻抗控制的静态下垂会让 err 卡在 tol 外（实测 0.028 rad），
            # 而"稳"判据（2.5 s 内 <1.5e-4 rad）在缓慢下垂下永远不满足 →
            # 每个 goto 白等满 timeout（实测下探两步耗掉 ~4 min，夹爪到点却迟迟不闭爪）。
            # 这里加"无进展"早停：起跑 6 s 后，最近 4 s 误差没有实质改善（<0.0015 rad），
            # 且 1.2 s 内关节变化 <0.002 rad，就判定"已停在稳态残差上"，立即返回。
            # 真正的运动（0.1 rad/s 量级）在 4 s 内会走 0.4 rad，绝不会被误判。
            if now - t0 > 6.0 and len(err_hist) >= 2:
                d_err = err - err_hist[0][1]
                q_old = None
                for (tt, qq) in reversed(hist):
                    if now - tt >= 1.2:
                        q_old = qq
                        break
                recent = 0.0 if q_old is None else max(
                    abs(a - b) for a, b in zip(q, q_old))
                if d_err > -0.0015 and recent < 0.002:
                    stopped = "no_progress"
                    break
            time.sleep(0.05)
        return {"ok": True, "converged": bool(err < tol), "error": round(err, 4),
                "stable": round(stable, 6), "stopped": stopped,
                "elapsed": round(time.monotonic() - t0, 2)}

    def _ensure_armed(self) -> None:
        """运动前确认已 arm（lite_mcp_server 的运动工具都要求 armed）。

        旧 motion_service 没有"arm"概念（`start`/`enable` 只保证运控在 RUNNING），
        这里把两者对齐：真正要动的时候确保开关打开，否则工具会被拒。
        """
        st = self._call_tool("get_status", {})
        if (st.get("status") or {}).get("armed"):
            return
        r = self._call_tool("arm", {"confirm": True})
        if not r.get("ok"):
            raise PortError(f"arm 被拒：{r.get('reason')}")

    # ---------------------------------------------------------------- 旧协议翻译
    def call(self, req: dict, timeout: float = 180.0) -> dict:
        cmd = str(req.get("cmd") or "")
        arm = req.get("arm")
        if arm in ("left", "right") and cmd in _MOVING:
            self._used_arms.add(arm)

        if cmd == "state":
            return self.state()

        if cmd == "start":
            # 旧协议的 start = "确保能下发"；新服务对应 arm(confirm=true)。
            # 运控本身的 enable/TRACKING 仍由 stack 层负责（MCP 不碰）。
            self._ensure()
            r = self._call_tool("arm", {"confirm": True})
            # 旧 motion_service 的 start 返回里带 state/bridge_mode，
            # `_grasp_top_impl` 直接 st["state"] —— MCP 端口缺这两个键会 KeyError('state')，
            # 表现为"顶抓路线永远 motion service not ready: 'state'"（侧抓不读它所以没事）。
            ok = bool(r.get("ok"))
            return {"ok": ok, "state": "RUNNING" if ok else "IDLE",
                    "bridge_mode": "TRACKING", "start": r}

        if cmd == "enable":
            return {"ok": True, "note": "enable 由上层的 lite_move_controller service 负责"}

        if cmd == "gripper_state":
            # 顶抓路线会读 gripper_state（legacy 的 motion_service 有此命令），
            # MCP 端口原来直接 PortError。用 state() 里的夹爪开度翻译成旧格式。
            st = self.state()
            a2 = arm if arm in ("left", "right") else "right"
            mm = st.get("gripper_mm" if a2 == "right" else "left_gripper_mm")
            eff = st.get("gripper_effort" if a2 == "right" else "left_gripper_effort")
            return {"ok": True, "arm": a2, "opening_mm": mm,
                    "opening_m": None if mm is None else round(mm / 2000.0, 5),
                    "effort": eff}

        if cmd in ("goto", "jpath"):
            if arm not in ("left", "right"):
                raise PortError(f"{cmd} 需要 arm")
            dur = float(req.get("dur") or 0.0)
            self._ensure_armed()
            self._send(arm, req.get("q") or [], dur=dur if cmd == "jpath" else None)
            w = self.wait_converge(arm, req.get("q") or [],
                                   tol=float(req.get("tol") or 0.02),
                                   timeout=float(req.get("timeout") or 70.0))
            return {"ok": True, **w}

        if cmd in ("gripper", "open", "close"):
            if arm not in ("left", "right"):
                raise PortError(f"{cmd} 需要 arm")
            u = req.get("u")
            if u is None:
                u = 1.0 if cmd == "open" else 0.0
            # 旧协议 u∈[0,1]（1≈94mm 两指间距）；新服务 opening_m 是单指行程
            opening_m = max(0.0, min(TRAVEL_M, float(u) * TRAVEL_M))
            # 夹爪走服务侧的 /gripper/command 通道（本机夹爪不在 joint_target 里，
            # 已实测 joint 第 15/16 维不执行）。服务侧没补通道时会返回失败。
            self._ensure_armed()
            r = self._call_tool("set_gripper", {"arm": arm, "opening_m": opening_m})
            if not r.get("ok"):
                raise PortError(f"set_gripper 被拒：{r.get('reason')}")
            key = "gripper_mm" if arm == "right" else "left_gripper_mm"
            want_mm = opening_m * 2.0 * 1000.0
            t0 = time.monotonic()
            got = None
            while time.monotonic() - t0 < 8.0:
                got = self.state().get(key)
                if got is not None and abs(float(got) - want_mm) < 3.0:
                    break
                time.sleep(0.05)
            return {"ok": got is not None, "opening_mm": got, "want_mm": round(want_mm, 1),
                    "u": float(u), "opening_m": opening_m}

        if cmd == "pose":
            # 顶抓路线（move_pre）走的是 pose 通道；MCP 的 move_pose_linear
            # 走 task_target，与 AGENTS §8 "小位移不兑现" 同源，故这里**自动退化成
            # 关节通道**：pose → Kin.ik → goto+wait_converge，返回旧格式的 err/stable。
            import numpy as _np
            from .perception import Kin as _Kin
            a2 = arm if arm in ("left", "right") else "right"
            p_t = _np.asarray(req.get("p"), float)
            quat = [float(v) for v in (req.get("quat") or [0.0, 0.0, 0.0, 1.0])]
            # ⚠️ perception.quat_from_R 返回的是 pinocchio 的 **[x, y, z, w]**，
            # 不是 [w,x,y,z]（遇到过：按 w 在前解析 → IK 残差 311 mm）
            x, y, z, w = quat[:4]
            R_t = _np.array([
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
            kin = _Kin(arm=a2)
            q0 = _np.asarray(self.state().get(a2) or [0.0] * 7, float)
            q_t, ep, _ = kin.ik(p_t, R_t, q0, iters=600)
            if ep > 0.02:
                return {"ok": False, "err": round(float(ep), 4), "stable": 0.0,
                        "reason": f"pose IK 残差 {ep * 1000:.0f} mm"}
            self._ensure_armed()
            self._send(a2, q_t.tolist(), dur=req.get("dur"))
            w2 = self.wait_converge(a2, q_t.tolist(), tol=0.02,
                                    timeout=max(20.0, float(req.get("dur") or 8.0) * 6))
            return {"ok": True, "err": w2.get("error"), "stable": w2.get("stable"),
                    "channel": "joints(IK)", **w2}

        if cmd == "hang":
            raise PortError("McpPort 未实现 hang：收工请由 stack 层（disarm + 关节到 HANG）负责")

        if cmd == "query":
            return self.state()

        raise PortError(f"McpPort 不支持的 cmd={cmd!r}")

    def used_arms(self) -> set[str]:
        return set(self._used_arms)


# ---------------------------------------------------------------- 单例与开关
_PORT: McpPort | None = None
_PORT_LOCK = threading.Lock()


def mode() -> str:
    return (os.environ.get("LITE_MOTION_PORT") or "legacy").strip().lower()


def get_port() -> McpPort | None:
    """启用 mcp 时返回单例；legacy 返回 None（调用方走原 TCP 逻辑）。"""
    global _PORT
    if mode() != "mcp":
        return None
    with _PORT_LOCK:
        if _PORT is None:
            _PORT = McpPort()
        return _PORT


def reset() -> None:
    """测试用：丢掉单例。"""
    global _PORT
    with _PORT_LOCK:
        _PORT = None
