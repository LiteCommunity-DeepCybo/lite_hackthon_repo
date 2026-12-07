"""30 Hz 运行时：``ControlLoop`` + ``MoveControllerSink`` + 两个 agent 源。

agent 的指令频率是 0.01 Hz 级别，这里把它变成 30 Hz 的目标流：

    timer 30 Hz ─► ControlLoop.tick()
                     ├─ SourceArbiter 选路（session.mode: pose / joints）
                     ├─ ActionSource.poll() → 每拍一小步
                     └─ MoveControllerSink.send() → /lite_move_controller/{task,joint}_target
"""

from __future__ import annotations

import threading
import time
from typing import Any, Callable

from dcpolicy.clock import Clock, MonotonicClock
from dcpolicy.runtime import ControlLoop, ControlMode, MemoryRecorder, SourceArbiter, TickResult
from dcpolicy.sink import CommandSink

from .session import MotionSession
from .sources import AgentJointSource, AgentPoseSource


class AgentRuntime:
    def __init__(
        self,
        *,
        session: MotionSession,
        sink: CommandSink,
        clock: Clock | None = None,
        rate_hz: float = 30.0,
        recorder=None,
        state_provider=None,
    ) -> None:
        if rate_hz <= 0:
            raise ValueError(f"rate_hz={rate_hz} 必须为正")
        self.session = session
        # 只读状态源（关节/末端/夹爪），由部署侧注入；None 时状态工具会明确报错
        self.state_provider = state_provider
        # 由 ②（call_policy_tools）在策略接管关节通道时置位；① 的运动工具据此拒绝指令
        self.active_policy: str | None = None
        self.clock = clock or MonotonicClock("control")
        self.rate_hz = float(rate_hz)
        self.sink = sink

        self.pose_source = AgentPoseSource(session, self.clock)
        self.joint_source = AgentJointSource(session, self.clock)

        # 部署可能只接了一条下游通道（例如只接 task_target 的位姿模式），
        # 所以只把 sink 真正接受的源注册进仲裁器。
        pose_ok = sink.accepts(self.pose_source.schema)
        joint_ok = sink.accepts(self.joint_source.schema)
        if not (pose_ok or joint_ok):
            raise ValueError(
                "sink 既不接受位姿目标也不接受关节目标：\n"
                f"  pose : {self.pose_source.schema.describe()}\n"
                f"  joint: {self.joint_source.schema.describe()}"
            )
        self.available_modes: tuple[str, ...] = tuple(
            mode for mode, ok in (("pose", pose_ok), ("joints", joint_ok)) if ok
        )
        # 抽象层的仲裁器只有两个"槽"；这里约定 POLICY=位姿、TELEOP=关节。
        # （需要第三种来源时再扩展仲裁器，而不是在服务层绕开它。）
        self.arbiter = SourceArbiter(
            policy=self.pose_source if pose_ok else None,
            teleop=self.joint_source if joint_ok else None,
            clock=self.clock,
            hold_ticks=1,
        )
        self.loop = ControlLoop(
            sink,
            self.arbiter,
            clock=self.clock,
            recorder=recorder if recorder is not None else MemoryRecorder(),
        )
        self._last_tick: TickResult | None = None
        self._thread: threading.Thread | None = None
        self._running = False

    # --- 单拍 -----------------------------------------------------------
    def sync_mode(self) -> None:
        """按 session.mode 选路；该模式没接下游时退回可用模式。"""
        mode = self.session.mode if self.session.mode in self.available_modes else self.available_modes[0]
        desired = ControlMode.POLICY if mode == "pose" else ControlMode.TELEOP
        if self.arbiter.requested is not desired:
            self.arbiter.request(desired, reason=f"session.mode={mode}")

    def tick(self) -> TickResult:
        self.sync_mode()
        self._last_tick = self.loop.tick()
        return self._last_tick

    def run_ticks(self, n: int, *, advance: float | None = None) -> list[TickResult]:
        """确定性驱动（测试/回放用）：不 sleep，按 `advance` 推进假时钟。"""
        results = []
        for _ in range(n):
            results.append(self.tick())
            if advance is not None and hasattr(self.clock, "advance"):
                self.clock.advance(advance)  # type: ignore[attr-defined]
            elif advance is not None:
                time.sleep(advance)
        return results

    # --- 线程 -----------------------------------------------------------
    def start(self) -> None:
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="agent-runtime", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=3.0)
        self._thread = None
        try:
            self.sink.stop()
        except Exception:  # 停止路径不抛
            pass

    @property
    def running(self) -> bool:
        return self._running

    def _loop(self) -> None:
        period = 1.0 / self.rate_hz
        while self._running:
            started = time.perf_counter()
            try:
                self.tick()
            except Exception:  # 单拍异常不应杀掉 30 Hz 流
                pass
            elapsed = time.perf_counter() - started
            time.sleep(max(0.0, period - elapsed))

    # --- 状态 -----------------------------------------------------------
    def downstream(self) -> dict[str, Any]:
        tick = self._last_tick
        if tick is None or tick.feedback is None:
            return {"available": False}
        fb = tick.feedback
        return {
            "available": True,
            "state": fb.state,
            "authorized": fb.authorized,
            "active_source": fb.active_source,
            "saturated_joints": list(fb.saturated_joints),
            "residuals": {arm: list(v) for arm, v in fb.residuals.items()},
            "counters": dict(fb.counters),
            "should_hold": fb.should_hold,
        }

    def status(self) -> dict[str, Any]:
        payload = self.session.status()
        payload["downstream"] = self.downstream()
        payload["runtime"] = {
            "running": self.running,
            "rate_hz": self.rate_hz,
            "available_modes": list(self.available_modes),
            "mode_slot": self.arbiter.mode.value,
            "loop": self.loop.stats(),
        }
        tick = self._last_tick
        payload["last_tick"] = (
            None
            if tick is None
            else {
                "dropped": tick.dropped,
                "warnings": list(tick.warnings),
                "obs_age": tick.obs_age,
            }
        )
        return payload


_ = Callable  # 保留 typing 依赖
