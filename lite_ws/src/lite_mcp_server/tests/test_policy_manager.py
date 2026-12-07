"""② 的进程管理：不真的拉起 openpi，用假 spawn/probe 断言行为。"""

from __future__ import annotations

import pathlib
import time

import pytest

from call_policy_tools.manager import PolicyProcessManager
from call_policy_tools.registry import PolicyRegistry


class FakeProcess:
    def __init__(self, pid: int = 4242) -> None:
        self.pid = pid
        self.returncode = None
        self.terminated = False
        self.killed = False

    def poll(self):
        return self.returncode

    def terminate(self):
        self.terminated = True
        self.returncode = -15

    def kill(self):
        self.killed = True
        self.returncode = -9

    def wait(self, timeout=None):
        if self.returncode is None:
            raise TimeoutError("still running")
        return self.returncode


class Spawn:
    def __init__(self, process: FakeProcess | None = None) -> None:
        self.calls: list[dict] = []
        self.process = process or FakeProcess()

    def __call__(self, argv, *, cwd, log_path):
        self.calls.append({"argv": list(argv), "cwd": cwd, "log_path": log_path})
        return self.process


@pytest.fixture()
def registry(tmp_path: pathlib.Path) -> PolicyRegistry:
    ckpt = tmp_path / "ckpt"
    ckpt.mkdir()
    return PolicyRegistry.from_dict(
        {
            "repo_root": str(tmp_path),
            "policies": {
                "pi05": {"config": "pi05_deepcybo_lite", "dir": str(ckpt), "port": 8000},
            },
        }
    )


def _manager(registry, spawn, probe=lambda host, port: False, tmp_path=None):
    return PolicyProcessManager(
        registry, spawn=spawn, probe=probe, log_dir=(tmp_path / "logs") if tmp_path else None
    )


def test_launch_spawns_the_whitelisted_argv(registry, tmp_path) -> None:
    spawn = Spawn()
    manager = _manager(registry, spawn, tmp_path=tmp_path)
    result = manager.launch("pi05")
    assert result["state"] == "starting"
    assert result["pid"] == 4242
    call = spawn.calls[0]
    assert call["cwd"] == registry.repo_root
    assert call["log_path"].endswith("pi05.log")
    assert "--port=8000" in call["argv"]
    assert manager.launches == 1


def test_launch_twice_does_not_spawn_twice(registry, tmp_path) -> None:
    spawn = Spawn()
    manager = _manager(registry, spawn, tmp_path=tmp_path)
    manager.launch("pi05")
    again = manager.launch("pi05")
    assert again["already_running"] is True
    assert len(spawn.calls) == 1


def test_external_server_is_not_spawned_or_claimed(registry, tmp_path) -> None:
    spawn = Spawn()
    manager = _manager(registry, spawn, probe=lambda host, port: True, tmp_path=tmp_path)
    assert manager.launch("pi05")["state"] == "external"
    assert spawn.calls == []
    assert manager.list()["pi05"]["state"] == "external"


def test_stop_terminates_and_forgets(registry, tmp_path) -> None:
    process = FakeProcess()
    manager = _manager(registry, Spawn(process), tmp_path=tmp_path)
    manager.launch("pi05")
    result = manager.stop("pi05")
    assert result["state"] == "stopped"
    assert process.terminated is True
    assert manager.list()["pi05"]["state"] == "stopped"
    assert manager.stop("pi05")["state"] == "not_running"


def test_health_reports_managed_and_latency(registry, tmp_path) -> None:
    up = {"value": False}
    manager = _manager(registry, Spawn(), probe=lambda host, port: up["value"], tmp_path=tmp_path)
    manager.launch("pi05")
    up["value"] = True  # 进程刚起来时还没监听端口，之后才健康
    health = manager.health("pi05")
    assert health["ok"] is True
    assert health["managed"] is True
    assert health["endpoint"] == "ws://127.0.0.1:8000"
    assert health["latency_s"] >= 0.0


def test_unknown_policy_raises_key_error(registry) -> None:
    manager = _manager(registry, Spawn())
    with pytest.raises(KeyError):
        manager.launch("nope")
    with pytest.raises(KeyError):
        manager.stop("nope")


def test_list_reports_stopped_with_endpoint(registry) -> None:
    entry = _manager(registry, Spawn()).list()["pi05"]
    assert entry["state"] == "stopped"
    assert entry["endpoint"] == "ws://127.0.0.1:8000"


_ = time
