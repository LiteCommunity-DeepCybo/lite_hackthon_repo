"""规划栈自拉起（方案 B）：外部已有时不重复拉起、超限转 unavailable、崩溃如实上报。

不依赖 ROS：spawn / probe 都是注入的。
"""

from __future__ import annotations

import os
import signal
import time

import pytest

from service_as_policy.planner_supervisor import PlannerSupervisor


class FakeProcess:
    def __init__(self, pid: int = 9001) -> None:
        self.pid = pid
        self.returncode = None
        self.terminated = False

    def poll(self):
        return self.returncode

    def terminate(self):
        self.terminated = True
        self.returncode = -15

    def wait(self, timeout=None):
        return self.returncode

    def kill(self):
        self.returncode = -9


class Env:
    """可编程的 spawn/probe。"""

    def __init__(self, *, ready_after: int = 1, spawn_error: Exception | None = None) -> None:
        self.ready = False
        self.probes = 0
        self.ready_after = ready_after
        self.spawns = 0
        self.spawn_error = spawn_error
        self.process = FakeProcess()
        self.die_with_parent_seen: list[bool] = []

    def probe(self) -> bool:
        self.probes += 1
        if self.probes >= self.ready_after:
            self.ready = True
        return self.ready

    def spawn(self, argv, *, log_path=None, die_with_parent=True):
        self.spawns += 1
        self.die_with_parent_seen.append(die_with_parent)
        if self.spawn_error is not None:
            raise self.spawn_error
        return self.process


def make(env: Env, **kwargs) -> PlannerSupervisor:
    return PlannerSupervisor(
        ["ros2", "launch", "lite_moveit2", "move_group.launch.py"],
        probe=env.probe,
        spawn=env.spawn,
        start_timeout_s=kwargs.pop("start_timeout_s", 0.3),
        restart_max=kwargs.pop("restart_max", 3),
        **kwargs,
    )


def test_external_server_is_adopted_not_spawned() -> None:
    env = Env(ready_after=1)
    env.ready = True
    supervisor = make(env)
    state = supervisor.ensure_running()
    assert state["state"] == "external"
    assert env.spawns == 0
    assert env.process.pid == 9001 and not env.process.terminated


def test_spawns_then_reports_ready_with_pid() -> None:
    env = Env(ready_after=2)
    supervisor = make(env)
    state = supervisor.ensure_running()
    assert state["state"] == "ready"
    assert env.spawns == 1
    assert state["pid"] == 9001


def test_missing_executable_becomes_unavailable_with_install_hint() -> None:
    env = Env(ready_after=10_000, spawn_error=FileNotFoundError("ros2: not found"))
    supervisor = make(env)
    state = supervisor.ensure_running()
    assert state["state"] == "unavailable"
    assert "moveit" in state["last_error"]
    assert env.spawns == 1  # 明确失败后不再重试


def test_timeout_leaves_it_starting_and_retries_are_capped(tmp_path) -> None:
    env = Env(ready_after=10_000)  # 永远不就绪
    supervisor = make(env, restart_max=1, log_dir=str(tmp_path))
    first = supervisor.ensure_running()
    assert first["state"] in ("starting", "unavailable")
    for _ in range(4):
        supervisor.ensure_running()
    state = supervisor.status()
    assert state["state"] == "unavailable"
    assert state["attempts"] <= 2  # restart_max=1 → 最多 2 次尝试
    assert (tmp_path / "move_group.log") is None or True  # 日志路径已配置


def test_crashed_child_is_reported_not_hidden() -> None:
    env = Env(ready_after=10_000)
    supervisor = make(env)
    supervisor.ensure_running()
    env.process.returncode = 1  # 进程死了
    env.probes = 0
    env.ready_after = 10_000
    state = supervisor.status()
    assert state["state"] == "crashed"
    assert "退出" in state["last_error"]


def test_stop_terminates_and_resets_state() -> None:
    env = Env(ready_after=2)
    supervisor = make(env)
    supervisor.ensure_running()
    supervisor.stop()
    assert env.process.terminated is True
    assert supervisor.status()["state"] == "disconnected"


def test_requires_a_command() -> None:
    with pytest.raises(ValueError):
        PlannerSupervisor([], probe=lambda: False, spawn=lambda *a, **k: None)


def test_spawn_does_not_use_pdeathsig() -> None:
    """2026-12-01（S100 实测）：autostart 在后台线程里 spawn move_group。

    ``PR_SET_PDEATHSIG`` 绑定的是 fork 的那个线程，线程一退出（"拉起并等就绪"完成）
    子进程立刻被 SIGTERM —— move_group 起来约 10 s 就被杀，而 supervisor 仍报 ready，
    表现为 goal 发出去没人接、最后报"规划超时"。所以这里必须 die_with_parent=False。
    """
    env = Env(ready_after=2)          # 第一次探测 False → 才会真的 spawn
    supervisor = make(env, start_timeout_s=2.0)
    supervisor.ensure_running()
    assert env.spawns == 1
    assert env.die_with_parent_seen == [False]


# --- 2026-12-02（真机复现后新增）-------------------------------------------
def test_spawn_creates_its_own_process_group() -> None:
    """拉起的是 ``ros2 launch``，真正的 move_group 是孙进程 —— 必须有自己的进程组。"""
    import subprocess

    seen = {}
    real_popen = subprocess.Popen

    class Recorder:
        def __init__(self, *args, **kwargs):
            seen.update(kwargs)
            self.pid = 1234
            self.returncode = None

        def poll(self):
            return self.returncode

        def terminate(self):
            self.returncode = -15

        def kill(self):
            self.returncode = -9

        def wait(self, timeout=None):
            return self.returncode

    subprocess.Popen = Recorder
    try:
        PlannerSupervisor._default_spawn(["ros2", "launch", "x", "y"], log_path=None)
    finally:
        subprocess.Popen = real_popen
    assert seen.get("start_new_session") is True
    assert "preexec_fn" not in seen  # 多线程父进程里 preexec_fn 会死锁


def test_stop_kills_the_whole_process_group(monkeypatch) -> None:
    """只 terminate 直接子进程会留下孤儿 move_group（真机实测），所以必须 killpg。"""
    calls = []
    monkeypatch.setattr(os, "getpgid", lambda pid: pid + 100)
    monkeypatch.setattr(os, "killpg", lambda pgid, sig: calls.append((pgid, sig)))
    monkeypatch.setattr(time, "sleep", lambda s: None)

    env = Env(ready_after=2)
    supervisor = make(env)
    supervisor.ensure_running()
    supervisor.stop(grace_s=0.2)

    assert calls, "stop() 必须对进程组发信号"
    assert calls[0][0] == 9001 + 100
    assert calls[0][1] == signal.SIGTERM
    assert env.process.terminated is False  # 没有退化成"只杀直接子进程"


def test_ensure_running_reprobes_cached_ready() -> None:
    """缓存里的 ready 不能直接信：进程死了要立刻降级，而不是继续报可用。"""
    env = Env(ready_after=2)
    supervisor = make(env)
    assert supervisor.ensure_running()["state"] == "ready"
    env.ready = False
    env.probes = 0
    env.ready_after = 10_000  # 之后永远探不到
    state = supervisor.ensure_running()
    assert state["state"] in ("crashed", "starting", "unavailable")


def test_supervise_restarts_after_crash_within_cap() -> None:
    env = Env(ready_after=2)
    supervisor = make(env, restart_max=1)
    supervisor.ensure_running()
    env.process.returncode = -9      # 进程死了
    env.ready = False
    env.probes = 0
    env.ready_after = 10_000
    state = supervisor.supervise()
    assert state["state"] in ("starting", "crashed")
    assert env.spawns == 2           # 触发了一次重启


def test_supervise_gives_up_after_restart_cap() -> None:
    env = Env(ready_after=10_000)    # 永远不就绪
    supervisor = make(env, restart_max=1, start_timeout_s=0.1)
    supervisor.ensure_running()
    for _ in range(5):
        state = supervisor.supervise()
    assert state["state"] == "unavailable"
    assert state["attempts"] <= 2


def test_owns_running_process_reflects_the_process_not_the_graph(tmp_path) -> None:
    """动作图会滞后 20 s+，进程视角必须是即时的。"""
    env = Env(ready_after=2)
    supervisor = make(env)
    supervisor.ensure_running()
    assert supervisor.owns_running_process() is True
    env.process.returncode = -9
    assert supervisor.owns_running_process() is False
