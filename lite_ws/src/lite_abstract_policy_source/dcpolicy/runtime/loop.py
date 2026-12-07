"""L7：控制环 —— 一拍的定义只有一处。

    obs      = sink.read()
    mode,cmd = arbiter.pick(obs, now)      # 谁有权下发
    cmd      = pipeline(cmd, obs)          # 表示转换（可选）
    applied  = sink.send(cmd)              # 唯一出口
    recorder.record(...)                   # 记生效值

时间戳盖章在**调度侧**完成：``t_target = now``。生产侧的 ``t_predict`` 来自它自己的
单调时钟，跨进程不可直接比较，所以判断只做"这份动作有多旧"（``t_predict`` 或
sink 回传的 ``t_applied``），不做"两台机器的绝对时刻对齐"。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Protocol

from ..clock import Clock
from ..errors import ContractError
from ..hooks import NULL_SAFETY_HOOK, SafetyHook
from ..pipeline import Pipeline
from ..sink.base import CommandSink
from ..types import ActionPacket, AppliedAction, SinkFeedback
from .arbiter import ControlMode, SourceArbiter


@dataclass(frozen=True)
class TickResult:
    index: int
    now: float
    mode: ControlMode
    requested: ActionPacket | None
    applied: AppliedAction | None
    dropped: str | None = None
    obs_age: float | None = None
    feedback: SinkFeedback | None = None
    warnings: tuple[str, ...] = ()

    @property
    def held(self) -> bool:
        return self.applied is None

    @property
    def clamped(self) -> tuple[int, ...]:
        return self.applied.clamped if self.applied is not None else ()


class Recorder(Protocol):
    def record(self, tick: TickResult) -> None: ...


class MemoryRecorder:
    """默认记录器：便于测试与事后复盘；真机上换成数据集 writer。"""

    def __init__(self) -> None:
        self.ticks: list[TickResult] = []

    def record(self, tick: TickResult) -> None:
        self.ticks.append(tick)

    def __len__(self) -> int:
        return len(self.ticks)


class ControlLoop:
    def __init__(
        self,
        sink: CommandSink,
        arbiter: SourceArbiter,
        *,
        clock: Clock,
        pipeline: Pipeline | None = None,
        recorder: Recorder | None = None,
        guard: SafetyHook | None = None,
        max_stale_frames: int = 6,
    ) -> None:
        # 启动期就断言契约：源能产出的东西，sink 必须能接。
        for mode in (ControlMode.POLICY, ControlMode.TELEOP):
            try:
                source = arbiter.source_for(mode)
            except ContractError:
                continue
            if pipeline is not None:
                pipeline.validate(source.schema, sink.schema)
            elif not sink.accepts(source.schema):
                raise ContractError(
                    f"{mode.value} source 的 schema 与 sink 不兼容，且没有 pipeline 可转换：\n"
                    f"  source: {source.schema.describe()}\n  sink  : {sink.schema.describe()}"
                )
        self._sink = sink
        self._arbiter = arbiter
        self._clock = clock
        self._pipeline = pipeline
        # 不能用 `recorder or ...`：空记录器的 __len__ == 0 会被当成假值丢掉
        self._recorder = recorder if recorder is not None else MemoryRecorder()
        # 30 Hz 下 6 帧 = 200 ms：与运控 target_timeout_ms 同一量级，先自己停
        self._max_stale_frames = int(max_stale_frames)
        self._guard: SafetyHook = guard or NULL_SAFETY_HOOK
        self._index = 0
        self._held = 0
        self._dropped: dict[str, int] = {}

    @property
    def recorder(self) -> Recorder:
        return self._recorder

    def tick(self) -> TickResult:
        # 先取观测再取时刻：保证 now >= t_capture，否则诊断里会出现"负的观测年龄"
        obs = self._sink.read()
        now = self._clock.now()
        obs_age = (now - obs.t_capture) if obs is not None else None
        # 下游反馈先处理：若它已经在报 FAULT/被抢占，这一拍就不该再挑动作下发。
        feedback = self._sink.poll_feedback()
        if feedback is not None:
            self._arbiter.on_feedback(feedback)

        # 只告警、不夹取、不拒动：安全机制在下层，这里只把可疑标注出来给数据集/监控。
        warnings: list[str] = list(self._guard.check_observation(obs)) if obs is not None else []

        mode, packet = self._arbiter.pick(obs, now)
        requested: ActionPacket | None = None
        applied: AppliedAction | None = None
        dropped: str | None = None

        if packet is None:
            self._sink.hold()
            dropped = "no_action"
        else:
            requested = packet
            if self._pipeline is not None:
                requested = self._pipeline(packet, obs)
            warnings.extend(self._guard.check_action(requested))
            if requested.t_target is None:
                requested = requested.with_target(now)
            # 块内节拍由 ModelSource 的 backlog 策略负责；这里只兜底非块动作。
            max_stale = self._max_stale_frames * requested.schema.control_period
            if requested.chunk is None and requested.is_stale(now, max_stale):
                self._sink.hold()
                dropped = "stale"
                self._count("stale")
            else:
                applied = self._sink.send(requested)
                self._arbiter.on_applied(applied)
                if applied.rejected:
                    dropped = applied.dropped
                    self._count(f"rejected:{applied.dropped}")
                elif applied.was_clamped:
                    self._count("clamped")

        if applied is None:
            self._held += 1
            self._count(dropped or "hold")
        result = TickResult(
            index=self._index,
            now=now,
            mode=mode,
            requested=requested,
            applied=applied,
            dropped=dropped,
            obs_age=obs_age,
            feedback=feedback,
            warnings=tuple(warnings),
        )
        self._index += 1
        self._recorder.record(result)
        return result

    def run(self, ticks: int, *, advance: float | None = None) -> list[TickResult]:
        """跑固定拍数（便于确定性测试）；``advance`` 用于让 FakeClock 每拍前进。"""
        results = []
        for _ in range(ticks):
            results.append(self.tick())
            if advance is not None:
                setter = getattr(self._clock, "advance", None)
                if setter is None:
                    raise ContractError("run(advance=...) 需要可推进的时钟（FakeClock）")
                setter(advance)
        return results

    def start(self) -> None:
        self._sink.on_enter()

    def stop(self) -> None:
        self._sink.stop()
        self._sink.on_exit()

    def stats(self) -> dict[str, Any]:
        return {
            "ticks": self._index,
            "held": self._held,
            "dropped": dict(self._dropped),
            "arbiter": self._arbiter.stats(),
            "sink": self._sink.stats(),
        }

    def _count(self, key: str) -> None:
        self._dropped[key] = self._dropped.get(key, 0) + 1
