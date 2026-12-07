"""Process supervision for openpi policy servers.

``launch_policy`` spawns the registry command as a child process (no shell), keeps
its log, and exposes health via the server's HTTP ``/healthz`` endpoint. Only
processes started here are stopped here; an externally managed server is reported
as ``external`` and left alone.
"""

from __future__ import annotations

import os
import subprocess
import time
import urllib.error
import urllib.request
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Mapping

from .registry import PolicyRegistry, PolicySpec


@dataclass
class RunningPolicy:
    spec: PolicySpec
    process: Any
    started_at: float
    log_path: str | None = None

    @property
    def pid(self) -> int | None:
        return getattr(self.process, "pid", None)

    def alive(self) -> bool:
        poll = getattr(self.process, "poll", None)
        return True if poll is None else poll() is None


def http_healthz(host: str, port: int, *, timeout: float = 1.5) -> bool:
    """openpi's WebsocketPolicyServer answers ``GET /healthz`` with 200."""
    url = f"http://{host}:{port}/healthz"
    try:
        with urllib.request.urlopen(url, timeout=timeout) as response:
            return int(response.status) == 200
    except (urllib.error.URLError, urllib.error.HTTPError, OSError, ValueError):
        return False


class PolicyProcessManager:
    def __init__(
        self,
        registry: PolicyRegistry,
        *,
        log_dir: str | Path | None = None,
        spawn: Callable[..., Any] | None = None,
        probe: Callable[..., bool] | None = None,
        stop_grace_s: float = 5.0,
    ) -> None:
        self._registry = registry
        self._log_dir = Path(log_dir) if log_dir else None
        if self._log_dir is not None:
            self._log_dir.mkdir(parents=True, exist_ok=True)
        self._spawn = spawn or self._default_spawn
        self._probe = probe or http_healthz
        self._stop_grace_s = float(stop_grace_s)
        self._running: dict[str, RunningPolicy] = {}
        self.launches = 0
        self.stops = 0

    # --- 对外 -----------------------------------------------------------
    @property
    def registry(self) -> PolicyRegistry:
        return self._registry

    def list(self) -> dict[str, Any]:
        out: dict[str, Any] = {}
        for name in self._registry.names():
            spec = self._registry.get(name)
            record = self._running.get(name)
            entry: dict[str, Any] = {
                "config": spec.config,
                "dir": spec.directory,
                "endpoint": f"ws://{spec.host}:{spec.port}",
                "state": "stopped",
            }
            if record is not None and record.alive():
                entry.update(
                    {
                        "state": "running",
                        "pid": record.pid,
                        "uptime_s": round(time.monotonic() - record.started_at, 1),
                        "log": record.log_path,
                    }
                )
            elif self._probe(spec.host, spec.port):
                entry["state"] = "external"  # 已在跑但不是本节点拉起的
            out[name] = entry
        return out

    def launch(self, name: str) -> dict[str, Any]:
        spec = self._registry.get(name)  # KeyError -> 上层折成 reason
        if not Path(spec.directory).is_dir():
            raise RuntimeError(f"checkpoint directory missing: {spec.directory}")
        record = self._running.get(name)
        if record is not None and record.alive():
            return {"state": "running", "pid": record.pid, "already_running": True}
        if self._probe(spec.host, spec.port):
            return {"state": "external", "already_running": True}

        argv = self._registry.argv(name)
        log_path = str(self._log_dir / f"{name}.log") if self._log_dir else None
        process = self._spawn(argv, cwd=self._registry.repo_root, log_path=log_path)
        self._running[name] = RunningPolicy(
            spec=spec, process=process, started_at=time.monotonic(), log_path=log_path
        )
        self.launches += 1
        return {"state": "starting", "pid": getattr(process, "pid", None), "argv": argv}

    def stop(self, name: str) -> dict[str, Any]:
        self._registry.get(name)
        record = self._running.pop(name, None)
        if record is None:
            return {"state": "not_running"}
        self.stops += 1
        process = record.process
        try:
            process.terminate()
            try:
                process.wait(timeout=self._stop_grace_s)
            except Exception:
                process.kill()
                process.wait(timeout=self._stop_grace_s)
        except Exception as exc:  # 停止路径不再抛给 agent
            return {"state": "error", "reason": f"{type(exc).__name__}: {exc}"}
        return {"state": "stopped", "pid": record.pid}

    def stop_all(self) -> None:
        for name in list(self._running):
            self.stop(name)

    def health(self, name: str) -> dict[str, Any]:
        spec = self._registry.get(name)
        started = time.monotonic()
        ok = bool(self._probe(spec.host, spec.port))
        record = self._running.get(name)
        return {
            "ok": ok,
            "endpoint": f"ws://{spec.host}:{spec.port}",
            "latency_s": round(time.monotonic() - started, 3),
            "managed": record is not None and record.alive(),
            "pid": None if record is None else record.pid,
        }

    # --- 内部 -----------------------------------------------------------
    @staticmethod
    def _default_spawn(argv: list[str], *, cwd: str, log_path: str | None) -> Any:
        handle = open(log_path, "a", encoding="utf-8") if log_path else subprocess.DEVNULL
        try:
            return subprocess.Popen(  # noqa: S603 - argv 来自白名单注册表
                argv,
                cwd=cwd,
                stdout=handle,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        finally:
            if log_path:
                handle.close()


_ = (os, field, Mapping)
