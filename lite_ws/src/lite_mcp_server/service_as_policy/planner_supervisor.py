"""拉起并监督 MoveIt 的 ``move_group``（方案 B：MCP 自己拉起规划栈）。

为什么必须是独立进程：``move_group`` 是 C++ 节点，``motion_server`` 是 rclpy 进程，
ROS 2 没有把两者装进同一进程的实用方式。所以"自动拉起"= **启动另一个进程并监督它**，
不是把 MoveIt 编进 MCP。

硬规则（都是踩过的坑）：

1. **先探测再拉起**：``/move_action`` 已经可发现就标 ``external``，绝不重复拉起
   ——两个 move_group 抢同名 action，行为不可预测。
2. **不留孤儿**：``prctl(PR_SET_PDEATHSIG)``，MCP 退出时子进程跟着退。**不要**用
   ``start_new_session=True``（那是 ② 策略进程的语义，对规划栈恰好是错的）。
3. **就绪 ≠ 进程存在**：``move_group`` 从 spawn 到 action 可发现要数秒，期间是
   ``starting``；``pose_global`` 只有 ``ready`` 才会出现在能力列表里。
4. **重启要退避且封顶**：超限转 ``unavailable`` 并停止尝试，避免无限刷屏掩盖真故障。
5. **失败可诊断**：``status()`` 给出 state/pid/uptime/restarts/last_error/log 路径。
"""

from __future__ import annotations

import os
import signal
import subprocess
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable


@dataclass
class SupervisorState:
    state: str = "disconnected"  # disconnected|starting|ready|external|crashed|unavailable
    pid: int | None = None
    pgid: int | None = None
    started_at: float | None = None
    restarts: int = 0
    last_error: str = ""
    log_path: str | None = None
    attempts: int = 0

    def to_dict(self) -> dict[str, Any]:
        return {
            "state": self.state,
            "pid": self.pid,
            "pgid": self.pgid,
            "uptime_s": None if self.started_at is None else round(time.monotonic() - self.started_at, 1),
            "restarts": self.restarts,
            "attempts": self.attempts,
            "last_error": self.last_error,
            "log_path": self.log_path,
        }


class PlannerSupervisor:
    """拥有（或被检测到不需要拥有）move_group 的那一份责任。"""

    def __init__(
        self,
        argv: list[str],
        *,
        probe: Callable[[], bool],
        start_timeout_s: float = 60.0,
        restart_max: int = 3,
        log_dir: str | None = None,
        spawn: Callable[..., Any] | None = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        if not argv:
            raise ValueError("planner supervisor 需要启动命令")
        self._argv = list(argv)
        self._probe = probe
        self._start_timeout_s = max(0.0, float(start_timeout_s))
        self._restart_max = max(0, int(restart_max))
        self._log_dir = Path(log_dir) if log_dir else None
        if self._log_dir is not None:
            self._log_dir.mkdir(parents=True, exist_ok=True)
        self._spawn = spawn or self._default_spawn
        self._clock = clock
        self._lock = threading.Lock()
        self._process: Any = None
        self._state = SupervisorState()
        self._backoff_s = 1.0

    # --- 对外 -----------------------------------------------------------
    @property
    def argv(self) -> list[str]:
        return list(self._argv)

    def status(self) -> dict[str, Any]:
        with self._lock:
            self._prune_locked()
            return self._state.to_dict()

    def supervise(self) -> dict[str, Any]:
        """周期调用（1 Hz）：**不阻塞**地维护所有权。存活探测 + 必要时重启。

        与 :meth:`ensure_running` 的分工：这个是 tick 级的看门狗，绝不等待就绪；
        ``ensure_running`` 只在首次拉起时用（会等）。
        """
        with self._lock:
            self._prune_locked()
            if self._probe():
                self._state.state = "ready"
                self._state.last_error = ""
                return self._state.to_dict()
            if self._state.state == "ready":
                # 之前报过 ready，现在探测不到了：进程可能已死（或是别人撤走了服务）
                self._state.state = "crashed"
                self._state.last_error = "探测不到 /move_action：进程可能已退出"
            if self._state.state == "starting" and self._state.started_at is not None:
                waited = self._clock() - self._state.started_at
                if waited > self._start_timeout_s:
                    # 起了但一直没就绪：按失败处理，交给重启/封顶逻辑
                    self._state.state = "crashed"
                    self._state.last_error = f"拉起后 {waited:.0f} s 内没等到就绪"
            if self._state.state in ("crashed", "disconnected") and not self._exhausted_locked():
                self._spawn_locked()
            elif self._exhausted_locked():
                self._state.state = "unavailable"
                self._state.last_error = (
                    f"已尝试 {self._state.attempts} 次仍不可用：{self._state.last_error}"
                )
            return self._state.to_dict()

    def _exhausted_locked(self) -> bool:
        return self._state.attempts > self._restart_max

    def owns_running_process(self) -> bool:
        """是否由我们拉起、且现在真的活着（进程视角，不看 action 图）。"""
        with self._lock:
            self._prune_locked()
            process = self._process
            if process is None:
                return False
            return getattr(process, "poll", lambda: 0)() is None

    def ensure_running(self) -> dict[str, Any]:
        """幂等：已经就绪/外部拥有就直接返回；否则（必要时）拉起并等就绪。"""
        with self._lock:
            self._prune_locked()
            if self._state.state == "ready":
                # 缓存里的 ready 不能直接信：必须复探，否则进程死了也永远报可用
                if self._probe():
                    return self._state.to_dict()
                self._state.state = "crashed"
                self._state.last_error = "缓存为 ready，但探测不到 /move_action"
            if self._probe():
                # 别人已经拉起了：我们不重复拉起，也不负责它的生命周期
                self._state.state = "external"
                self._state.pid = None
                self._state.last_error = ""
                return self._state.to_dict()
            if self._state.state == "unavailable":
                return self._state.to_dict()
            if self._exhausted_locked():
                self._state.state = "unavailable"
                self._state.last_error = (
                    f"已尝试 {self._state.attempts} 次仍未就绪：{self._state.last_error}"
                )
                return self._state.to_dict()
            self._spawn_locked()
            if self._state.state in ("unavailable", "crashed"):
                return self._state.to_dict()

        timeout = self._start_timeout_s
        deadline = self._clock() + timeout
        while self._clock() < deadline:
            if self._probe():
                with self._lock:
                    self._state.state = "ready"
                    self._state.last_error = ""
                    self._backoff_s = 1.0
                return self.status()
            with self._lock:
                if self._state.state == "crashed":
                    return self._state.to_dict()
            time.sleep(0.2)
        with self._lock:
            self._state.state = "starting"  # 还在起着：留给下一次 ensure_running 继续等
            self._state.last_error = f"{timeout:.0f} s 内没等到 {self._argv[-1]} 就绪"
        return self.status()

    def stop(self, *, grace_s: float = 5.0) -> None:
        """停掉**整个进程组**。

        为什么不是 ``process.terminate()``：我们拉起的是 ``ros2 launch``，真正的
        ``move_group`` 是它的**孙进程**。实测（S100，2026-12-02）：只 terminate 直接子进程
        时 ``move_group`` 会被 init 收养并继续占着 ``/move_action``；``ros2 launch``
        收到 SIGTERM 也不会替我们收尾。所以必须按**进程组**杀。
        """
        with self._lock:
            process = self._process
            pgid = self._state.pgid
            self._process = None
            if process is None and pgid is None:
                return
            self._state.state = "disconnected"
            self._state.pid = None
            self._state.pgid = None
            self._state.started_at = None

        try:
            _kill_tree(process, pgid, grace_s)
        except Exception as exc:  # 停止路径不抛
            with self._lock:
                self._state.last_error = f"停止失败：{exc}"

    # --- 内部 -----------------------------------------------------------
    def _spawn_locked(self) -> None:
        self._state.attempts += 1
        self._state.log_path = (
            str(self._log_dir / "move_group.log") if self._log_dir else None
        )
        try:
            # 2026-12-01 实测（S100）：这里原本是 die_with_parent=True（PR_SET_PDEATHSIG），
            # 但 _maybe_autostart_planner 是在**后台线程**里调用的；PDEATHSIG 绑定的是
            # fork 的那个线程，线程一退出子进程立刻被 SIGTERM —— move_group 起来约 10 s
            # 就被杀，supervisor 却仍报 ready（goal 无处可去 → "规划超时"）。
            # 改由 supervisor 自己 poll/退出时清理（_prune_locked + close()）。
            self._process = self._spawn(
                self._argv, log_path=self._state.log_path, die_with_parent=False
            )
        except FileNotFoundError as exc:
            self._state.state = "unavailable"
            self._state.last_error = (
                f"找不到可执行文件（{self._argv[0]}）：{exc}。"
                "S100 上常见原因是没装 moveit_ros_move_group："
                "sudo apt install ros-jazzy-moveit"
            )
            return
        except Exception as exc:
            self._state.state = "crashed"
            self._state.last_error = f"拉起失败：{type(exc).__name__}: {exc}"
            return
        self._state.state = "starting"
        self._state.pid = getattr(self._process, "pid", None)
        self._state.pgid = _process_group(self._state.pid)
        self._state.started_at = self._clock()
        if self._state.attempts > 1:
            self._state.restarts += 1

    def _prune_locked(self) -> None:
        """进程死了要如实反映：不能因为"起过"就报 ready（探针说了算）。"""
        process = self._process
        if process is None:
            return
        code = getattr(process, "poll", lambda: None)()
        if code is None:
            return
        self._process = None
        if self._probe():
            self._state.state = "ready"  # 有人接手了同一个 action，仍算可用
            return
        self._state.state = "crashed"
        self._state.last_error = f"move_group 退出（exit={code}）"
        self._state.pid = None

    @staticmethod
    def _default_spawn(
        argv: list[str], *, log_path: str | None, die_with_parent: bool | None = None
    ) -> Any:
        """拉起 ``argv``，并让它成为**独立进程组的组长**。

        * ``start_new_session=True`` → 子进程 setsid，成为新会话/进程组组长；这样
          ``move_group`` 这类孙进程都在同一个组里，停止时一次 ``killpg`` 全收掉。
        * 不再用 ``preexec_fn`` + ``PR_SET_PDEATHSIG``：该信号绑定的是 **fork 的那个
          线程**（本项目 autostart 在后台线程里 spawn，线程一退出就杀子进程），而且在
          多线程父进程里 ``preexec_fn`` 本身不安全（可能死锁）。
        * ``die_with_parent`` 仅为兼容旧调用保留，**不再生效**。
        """
        _ = die_with_parent
        handle = open(log_path, "a", encoding="utf-8") if log_path else subprocess.DEVNULL
        try:
            return subprocess.Popen(  # noqa: S603 - argv 由部署参数构成
                argv,
                stdout=handle,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        finally:
            if log_path:
                handle.close()


def _process_group(pid: int | None) -> int | None:
    """取子进程的 pgid；``start_new_session=True`` 时它等于 pid。"""
    if pid is None:
        return None
    try:
        return os.getpgid(pid)
    except Exception:
        return pid


def _kill_tree(process: Any, pgid: int | None, grace_s: float) -> None:
    """先 SIGTERM 整个组，等 ``grace_s``；仍在就 SIGKILL。

    组内既有 ``ros2 launch``，也有它拉起的 ``move_group`` —— 只杀直接子进程会留下孤儿
    （真机实测：孤儿会继续占 ``/move_action``，而 supervisor 以为自己在管它）。
    """
    sent = False
    if pgid is not None:
        try:
            os.killpg(pgid, signal.SIGTERM)
            sent = True
        except ProcessLookupError:
            sent = False
        except Exception:
            sent = False
    if not sent and process is not None:
        try:
            process.terminate()  # 退路：至少把直接子进程停掉
        except Exception:
            pass

    deadline = time.monotonic() + max(0.0, float(grace_s))
    while time.monotonic() < deadline:
        if pgid is not None:
            try:
                os.killpg(pgid, 0)  # 组里还有活人？
            except ProcessLookupError:
                return
            except Exception:
                return
        elif process is not None and getattr(process, "poll", lambda: 0)() is not None:
            return
        time.sleep(0.1)

    if pgid is not None:
        try:
            os.killpg(pgid, signal.SIGKILL)
            return
        except Exception:
            pass
    if process is not None:
        try:
            process.kill()
        except Exception:
            pass


_ = field
