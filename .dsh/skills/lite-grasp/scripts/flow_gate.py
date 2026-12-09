#!/usr/bin/python3
"""流程闸门（SKILL §1/§3 的机械版）——把"下一步只允许什么"写进状态，越权直接拒绝。

为什么需要：skill 的判据是散文，模型可以绕过（④ `tri` 未过仍跑 ⑤ `pre`）。
这里把合法转移表固化成代码：每个 phase 结束由**代码**记录判据，下一个 phase 入口检查前置；
不在白名单就拒绝（grab_flow 退出码 7），不给"再看看/先试一下"的空间。

状态：`.grab_state.json` 的 `flow` 键（`step` / `ok` / `next_allowed` / 各步判据）。
轨迹：`$LITE_GRASP_OUT/flow_trace.jsonl`，每步一行，机器写、模型改不了结论。

合法转移（默认值；`up`/`down`/`retreat`/`da` 永远允许，属于安全/只读动作）：

    up      → detect
    detect  → plan        （失败：可重拍 detect）
    plan    → demo
    demo    → tri（双视角 60 mm）
    tri     → pre         （门限不过：只能重拍 tri）
    pre     → grasp
    grasp   → place / place_block（两种投放原语）
    place   → detect      （下一轮）
    place_block → detect  （下一轮）
    retreat → detect
    down    → up

任何一步 `ok=false`（除 detect/tri 允许原地重试）→ 只允许 `retreat` / `down`。
"""
from __future__ import annotations

import json
import os
import time

EXIT_REFUSED = 7

# 安全/只读动作：任何状态都允许
ALWAYS = ("up", "down", "retreat", "da")

# 成功后的合法下一步（None = 不记录的状态）
_NEXT = {
    "up": ["detect", "up", "down"],
    "detect": ["plan", "detect", "down", "retreat"],
    "plan": ["demo", "plan", "down", "retreat"],
    "demo": ["tri", "tri2_capture", "demo", "down", "retreat"],
    "tri2_capture": ["tri2_solve", "tri2_capture", "retreat", "down"],
    "tri2_solve": ["pre", "tri2_solve", "retreat", "down"],
    "tri": ["pre", "tri", "down", "retreat"],
    "pre": ["grasp", "pre", "down", "retreat"],
    "grasp": ["place", "place_block", "down", "retreat"],
    "place": ["detect", "down", "retreat"],
    "place_block": ["detect", "down", "retreat"],
    "retreat": ["detect", "down", "up"],
    "down": ["up"],
}

# 失败后允许的下一步（detect/tri 允许原地重试；其它一律先 retreat）
_FAIL_NEXT = {
    "detect": ["detect", "retreat", "down"],
    "tri": ["tri", "retreat", "down"],
    "tri2_capture": ["tri2_capture", "retreat", "down"],
    "tri2_solve": ["tri2_solve", "retreat", "down"],
}

_INIT = ["detect", "up", "down"]


class GateRefused(RuntimeError):
    def __init__(self, phase, step, next_allowed, why):
        self.phase = phase
        self.step = step
        self.next_allowed = list(next_allowed or [])
        self.why = why
        super().__init__(f"{phase} 被闸门拒绝：{why}（只允许 {self.next_allowed}）")

    def as_dict(self):
        return {"ok": False, "gate_refused": True, "phase": self.phase,
                "step": self.step, "next_allowed": self.next_allowed,
                "reason": self.why,
                "hint": ("按 SKILL §0.-1.x：上一步没过就只能走 next_allowed 里的命令；"
                         "不要改坐标/换坐标系/换测量方式去凑")}


class Gate:
    """读写 `.grab_state.json` 的 flow 键；不碰其它字段（由 grab_flow 自己 save）。"""

    def __init__(self, state_path, out_dir=None):
        self.state_path = state_path
        self.out_dir = out_dir or os.path.dirname(state_path) or "."
        self.trace_path = os.path.join(self.out_dir, "flow_trace.jsonl")

    # ---------------------------------------------------------------- 状态
    @staticmethod
    def blank():
        return {"step": None, "ok": None, "round": 0,
                "next_allowed": list(_INIT), "at": None, "steps": {}}

    def get(self, st):
        f = st.get("flow")
        if not isinstance(f, dict) or not f.get("next_allowed"):
            return self.blank()
        f.setdefault("steps", {})
        return f

    # ---------------------------------------------------------------- 检查
    def require(self, phase, st):
        """不合法就抛 GateRefused；合法返回当前 flow。"""
        f = self.get(st)
        if phase in ALWAYS:
            return f
        # 诊断动作：只在"臂已到观察位/目标已定"的窗口里允许
        if phase == "da_sweep" and f.get("step") in ("demo", "tri", "pre"):
            return f
        if phase in (f.get("next_allowed") or []):
            return f
        step = f.get("step")
        if step is None:
            why = "还没开始：先 ⓪/①（up → detect → …）"
        elif f.get("ok") is False:
            why = f"上一步 {step} 判据没过（ok=false）"
        else:
            why = f"上一步是 {step}，不能跳过中间的步骤"
        raise GateRefused(phase, step, f.get("next_allowed"), why)

    # ---------------------------------------------------------------- 记录
    def record(self, phase, ok, st, **detail):
        """记录某一步的判据，计算下一步白名单，并写 trace。返回新的 flow。"""
        f = self.get(st)
        ok = bool(ok)
        detail = {k: v for k, v in detail.items() if v is not None}
        prev = f.get("step")
        if phase == "up" and ok:
            f = self.blank()
            f["round"] = 0
        if phase == "detect" and ok:
            f["round"] = int(f.get("round") or 0) + 1
        f["step"] = phase
        f["ok"] = ok
        f["steps"][phase] = {"ok": ok, **detail,
                             "at": time.strftime("%Y-%m-%d %H:%M:%S")}
        f["next_allowed"] = (list(_NEXT.get(phase) or []) if ok
                             else list(_FAIL_NEXT.get(phase) or ["retreat", "down"]))
        f["at"] = time.strftime("%Y-%m-%d %H:%M:%S")
        st["flow"] = f
        self._trace(phase, ok, prev, detail, f)
        return f

    def _trace(self, phase, ok, prev, detail, f):
        line = {"ts": time.strftime("%Y-%m-%dT%H:%M:%S"), "phase": phase,
                "ok": ok, "prev": prev, "round": f.get("round"),
                "detail": detail, "next_allowed": f.get("next_allowed")}
        try:
            os.makedirs(self.out_dir, exist_ok=True)
            with open(self.trace_path, "a") as fh:
                fh.write(json.dumps(line, ensure_ascii=False, default=str) + "\n")
        except Exception:  # noqa: BLE001
            pass

    # ---------------------------------------------------------------- 展示
    def summary(self, st):
        f = self.get(st)
        return {"step": f.get("step"), "ok": f.get("ok"),
                "next_allowed": f.get("next_allowed"),
                "round": f.get("round"), "at": f.get("at")}
