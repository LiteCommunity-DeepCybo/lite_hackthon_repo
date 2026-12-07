"""Agent-facing tools for policy process management (②).

Same conventions as ①: JSON dicts in and out, never raise, destructive/takeover
actions require an explicit ``confirm=true``, and every docstring is English ASCII
because it becomes the model-visible tool description.

Division of labour: ① turns an instruction into a 30 Hz stream; ② decides *who*
produces the instruction. Both reach the robot through the same ``ActionSource``
contract, so switching policy/agent keeps a single writer on the channel.
"""

from __future__ import annotations

import threading
from dataclasses import dataclass, field
from typing import Any, Callable, Mapping

from dcpolicy.runtime import ControlMode

from .manager import PolicyProcessManager
from .prompt import PromptBook
from .source import PolicyActionSource

Feed = Callable[..., Any]

RESTORE = ("", "agent", "none", "manual")

SAFETY_NOTE = (
    "This server does not clamp or enforce safety limits: lite_move_controller and the "
    "physical e-stop do. Activating a policy only selects which source feeds the 30 Hz "
    "stream; it does not arm the robot."
)


def _ok(**payload: Any) -> dict[str, Any]:
    out = {"ok": True}
    out.update(payload)
    return out


def _fail(reason: str, **payload: Any) -> dict[str, Any]:
    out = {"ok": False, "reason": reason}
    out.update(payload)
    return out


@dataclass
class PolicyTools:
    """Binds the process manager, the registry and the motion runtime."""

    manager: PolicyProcessManager
    runtime: Any
    feeds: Mapping[str, Feed] = field(default_factory=dict)
    prompts: PromptBook = field(default_factory=PromptBook)
    active: str | None = None
    _source: PolicyActionSource | None = None
    _lock: threading.Lock = field(default_factory=threading.Lock, repr=False)

    def __post_init__(self) -> None:
        for name, spec in self.manager.registry.policies.items():
            if spec.default_prompt and not self.prompts.get(name):
                self.prompts.set(name, spec.default_prompt)

    # --- 查询 -----------------------------------------------------------
    def list_policies(self) -> dict[str, Any]:
        """List the policies this deployment is allowed to launch.

        Purpose:
            Show the whitelist of checkpoints plus each one's endpoint, process state
            and current subtask prompt, so the agent knows what it may start.
        Returns:
            Dict with policies (name -> config/dir/endpoint/state/prompt/active) and
            count. State is one of stopped / running / external.
        Limitations:
            - Only registered entries are visible; an arbitrary checkpoint path can
              never be launched, and this tool cannot add entries.
            - "running" means this node spawned the process; "external" means something
              else is already listening on the port and this node will not manage it.
        Use this when:
            - Starting a task, before launch_policy or set_active_policy.
        """
        entries = self.manager.list()
        for name, entry in entries.items():
            entry["prompt"] = self.prompts.get(name)
            entry["active"] = name == self.active
        return _ok(count=len(entries), active=self.active, policies=entries)

    def policy_health(self, name: str) -> dict[str, Any]:
        """Probe one policy server's readiness over its HTTP health endpoint.

        Purpose:
            Answer "is the inference server up and answering right now" before asking
            it for actions.
        Arguments:
            name: registry entry name (see list_policies).
        Returns:
            Dict with ok, endpoint, latency_s, managed (spawned by this node), pid.
        Limitations:
            - A 200 from /healthz proves the HTTP server is alive, not that the
              checkpoint is compiled, on the right device, or producing sane actions.
            - Probing does not start or restart anything.
        Use this when:
            - After launch_policy (poll a few times until ok), or when a policy stream
              stalls and you must tell a dead server from a bad observation.
        """
        try:
            self.manager.registry.get(name)
        except KeyError as exc:
            return _fail(str(exc))
        return _ok(name=name, **self.manager.health(name))

    # --- 进程 -----------------------------------------------------------
    def launch_policy(self, name: str, confirm: bool = False) -> dict[str, Any]:
        """Start one registered policy server as a child process.

        Purpose:
            Bring up the inference server for a whitelisted checkpoint so that
            set_active_policy can later route its actions to the robot.
        Arguments:
            name: registry entry name (see list_policies).
            confirm: must be true; starting a server loads a checkpoint and allocates
                GPU memory.
        Returns:
            Dict with state (starting / running / external), pid, argv, endpoint.
            Call policy_health until ok before activating it.
        Limitations:
            - Launching does not wait for readiness: the checkpoint may take tens of
              seconds to load.
            - Only the argv built from the registry whitelist is executed; there is no
              way to pass an arbitrary command, path or extra shell syntax.
            - A server started outside this node is reported as external and is never
              stopped here.
        Use this when:
            - The task needs a learned policy and list_policies shows it stopped.
        """
        if not confirm:
            return _fail(
                "launch_policy requires confirm=true: it spawns a policy server and loads a "
                "checkpoint onto the GPU"
            )
        try:
            result = self.manager.launch(name)
        except KeyError as exc:
            return _fail(str(exc))
        except Exception as exc:  # noqa: BLE001 - 启动失败也是一种结果
            return _fail(f"{type(exc).__name__}: {exc}")
        spec = self.manager.registry.get(name)
        result["name"] = name
        result["endpoint"] = f"ws://{spec.host}:{spec.port}"
        return _ok(**result)

    def stop_policy(self, name: str) -> dict[str, Any]:
        """Stop a policy server that this node started.

        Purpose:
            Free the GPU and the port when a policy is no longer needed, or before
            launching a different checkpoint on the same port.
        Arguments:
            name: registry entry name.
        Returns:
            Dict with state (stopped / not_running / error), pid, restored (whether the
            agent got the channel back first).
        Limitations:
            - If this policy is the active source, control is handed back to the agent
              joint source before the process is stopped, so the robot holds its last
              interpolated target instead of losing its writer mid-motion.
            - Servers started outside this node are reported as not_running and are
              left untouched.
        Use this when:
            - Switching to a different checkpoint, or finishing a policy-driven task.
        """
        if name not in {"", None} and name not in self.manager.registry.policies:
            return _fail(f"unknown policy {name!r}; available: {list(self.manager.registry.names())}")
        restored = False
        if self.active is not None and name in {self.active, ""}:
            restore = self.set_active_policy("", confirm=True)
            restored = bool(restore.get("ok", False))
        try:
            result = self.manager.stop(name)
        except KeyError as exc:
            return _fail(str(exc))
        except Exception as exc:  # noqa: BLE001
            return _fail(f"{type(exc).__name__}: {exc}")
        if name:
            self.prompts.forget(name)
        return _ok(name=name, restored=restored, **result)

    # --- 选路 -----------------------------------------------------------
    def set_active_policy(self, name: str = "", confirm: bool = False) -> dict[str, Any]:
        """Choose which source feeds the robot: a policy, or the agent's own tools.

        Purpose:
            Hand the joint channel to one running policy server, or take it back. The
            robot keeps a single writer: the arbiter swaps the source behind the same
            channel, it does not add a second publisher.
        Arguments:
            name: registry entry name to activate, or "" / "agent" to hand the channel
                back to the agent motion tools.
            confirm: must be true when activating; it takes over the channel that the
                motion tools use.
        Returns:
            Dict with state (active / agent / unchanged), source, prompt, endpoint.
        Limitations:
            - The policy must already be running and healthy and must have an action
              feed wired in this deployment; otherwise the call is refused.
            - While a policy is active, the agent motion tools (move_joints_linear,
              move_pose_linear, move_pose_global, set_gripper) are refused.
            - Switching does not arm, enable or stop anything in the controller; use
              arm/stop for that. The motion stream continues at 30 Hz with the new
              writer.
        Use this when:
            - Starting a learned-policy segment of a task, or aborting it and resuming
              manual operation.
        """
        if not name or str(name).strip().lower() in RESTORE:
            return self._restore()
        name = str(name)
        if not confirm:
            return _fail(
                "set_active_policy requires confirm=true: it hands the robot's joint channel "
                "to a policy and disables the agent motion tools until you take it back"
            )
        try:
            spec = self.manager.registry.get(name)
        except KeyError as exc:
            return _fail(str(exc))
        feed = self.feeds.get(name)
        if feed is None:
            return _fail(
                f"policy {name!r} has no action feed in this deployment; only "
                f"{sorted(self.feeds)} can be activated"
            )
        health = self.manager.health(name)
        if not health.get("ok"):
            return _fail(
                f"policy {name!r} is not answering on {health.get('endpoint')}; "
                "call launch_policy and poll policy_health before activating"
            )
        with self._lock:
            if self.active == name:
                return _ok(state="unchanged", active=self.active, prompt=self.prompts.get(name))
            self._close_source()
            schema = self.runtime.joint_source.schema
            source = PolicyActionSource(
                schema,
                feed,
                policy_name=name,
                prompts=self.prompts,
                control_period=schema.control_period,
            )
            if not self.runtime.sink.accepts(schema):
                return _fail("the controller sink does not accept the 16-joint policy schema")
            self.runtime.session.set_mode("joints")
            self.runtime.arbiter.set_source(ControlMode.TELEOP, source, reason=f"policy:{name}")
            self.runtime.arbiter.request(ControlMode.TELEOP, f"policy:{name}")
            self.runtime.active_policy = name
            self.active = name
            self._source = source
        return _ok(
            state="active",
            active=name,
            source="policy",
            prompt=self.prompts.get(name),
            endpoint=f"ws://{spec.host}:{spec.port}",
            capabilities=dict(source.stats()),
        )

    # --- 指令 -----------------------------------------------------------
    def set_policy_prompt(self, prompt: str, name: str = "") -> dict[str, Any]:
        """Set the subtask instruction sent to a policy server.

        Purpose:
            Give the policy the language command it was trained with (for example
            "pick up the red block"). openpi carries the prompt inside every inference
            observation, so it can change between subtasks without relaunching.
        Arguments:
            prompt: instruction text; empty string clears it. Keep it short, in the
                phrasing the checkpoint was trained on.
            name: registry entry name; "" means the currently active policy.
        Returns:
            Dict with name, prompt, applied (true when the running source already sees
            it) and when it takes effect.
        Limitations:
            - A changed prompt is picked up on the next chunk request, not in the middle
              of a chunk already being executed: expect up to one chunk of latency.
            - This tool only stores and forwards text; it cannot verify that the
              checkpoint understands the phrasing.
            - Prompts differ per checkpoint; setting one for a stopped policy just
              stores it for when that policy is activated.
        Use this when:
            - Beginning a new subtask within a longer task, or correcting a mis-specified
              instruction.
        """
        target = name or self.active or ""
        if not target:
            return _fail("no active policy: pass name=... (see list_policies)")
        if target not in self.manager.registry.policies:
            return _fail(f"unknown policy {target!r}; available: {list(self.manager.registry.names())}")
        try:
            cleaned = self.prompts.set(target, prompt)
        except (TypeError, ValueError) as exc:
            return _fail(str(exc))
        return _ok(
            name=target,
            prompt=cleaned,
            active=self.active == target,
            effective="next chunk request",
        )

    # --- 内部 -----------------------------------------------------------
    def _restore(self) -> dict[str, Any]:
        with self._lock:
            if self.active is None:
                return _ok(state="agent", active=None, source="agent")
            self._close_source()
            previous = self.active
            self.active = None
            self.runtime.active_policy = None
            self.runtime.session.set_mode("joints")
            self.runtime.arbiter.set_source(
                ControlMode.TELEOP, self.runtime.joint_source, reason="policy:release"
            )
            self.runtime.arbiter.request(ControlMode.TELEOP, "policy:release")
        return _ok(state="agent", active=None, source="agent", released=previous)

    def _close_source(self) -> None:
        if self._source is not None:
            try:
                self._source.close()
            except Exception:  # noqa: BLE001 - 释放失败不影响切换
                pass
            self._source = None

    def shutdown(self) -> None:
        """Node teardown: give the channel back, then stop managed processes."""
        try:
            self._restore()
        finally:
            self.manager.stop_all()
