"""Agent-facing tool functions (framework-independent, JSON in/out).

Every function returns a JSON-serialisable ``dict`` and **never raises**:
rejections come back as ``{"ok": false, "reason": "..."}`` so the model can
correct itself instead of seeing a stack trace.

Docstrings in this module are English on purpose: the registered MCP tool
descriptions are derived from them and are sent to the model. Chinese notes are
kept as ``#`` comments only.
"""

from __future__ import annotations

from typing import Any, Mapping, Sequence

from .errors import CommandRejected
from .runtime import AgentRuntime
from .schema import ARMS, GRIPPER_NAMES, JOINT_NAMES
from .state import GRIPPER_TRAVEL_M, gripper_report
from .types import JointTarget, PoseTarget

SAFETY_NOTE = (
    "This server does not clamp or enforce safety limits. It only interpolates sparse "
    "commands into a 30 Hz stream; hard limits and e-stop live in lite_move_controller "
    "(limit_guard and the four gates) and in the physical e-stop."
)

INTERFACE_HELP = {
    "joint_linear": (
        "Joint passthrough (move_joints_linear): linear interpolation in joint space, "
        "streamed to the controller joint input. Use for most joint-space motions."
    ),
    "pose_linear": (
        "Pose passthrough (move_pose_linear): linear position + slerp orientation, "
        "streamed to the controller pose input. Only for small moves."
    ),
    "pose_global": (
        "Global pose (move_pose_global): MoveIt plans a joint path (IK + planner), the "
        "server re-times it with a cubic profile and streams joint targets. Use for large moves."
    ),
}

STATE_NOTE = (
    "State tools return the most recently received sample without blocking for a fresh one. "
    "Always check age_s; a large age means the topic or TF stopped updating. "
    "End-effector velocities are finite-difference estimates from consecutive TF samples, "
    "not hardware measurements."
)


def _ok(**payload: Any) -> dict[str, Any]:
    out = {"ok": True}
    out.update(payload)
    return out


def _fail(reason: str, **payload: Any) -> dict[str, Any]:
    out = {"ok": False, "reason": reason}
    out.update(payload)
    return out


def _guard_mode(runtime: AgentRuntime, mode: str) -> str | None:
    if mode not in runtime.available_modes:
        return (
            f"This deployment has no {mode} channel wired (available: {list(runtime.available_modes)}); "
            "check task_target/joint_target wiring."
        )
    return None


def _guard_policy(runtime: AgentRuntime, action: str) -> str | None:
    active = getattr(runtime, "active_policy", None)
    if not active:
        return None
    return (
        f"{action} is refused while policy {active!r} drives the joint channel: a policy "
        "already owns the 30 Hz stream. Call set_active_policy('') to hand control back "
        "to the agent tools, or stop_policy to end the policy segment."
    )


def _current_joint_vector(runtime: AgentRuntime) -> list[float] | None:
    """当前 16 维关节向量（按 JOINT_NAMES 顺序）；取不到返回 None。"""
    provider = _state_provider(runtime)
    if provider is None:
        return None
    snapshot = provider.joint_state()
    if snapshot is None:
        return None
    by_name = snapshot.by_name()
    out: list[float] = []
    for name in JOINT_NAMES:
        entry = by_name.get(name)
        value = None if entry is None else entry.get("position")
        if value is None:
            return None
        out.append(float(value))
    return out


def _camera_status(runtime: AgentRuntime) -> dict[str, Any]:
    """相机摘要：数据来自单帧服务的 ``DescribeCameras``（结果在 client 内缓存约 2 s）。

    * 接上了：``{cameras: {...}, service_available: true}``；
    * **没接上**：``{cameras: {}, service_available: false, detail: 原因}`` ——
      调用方要能区分"部署没相机" / "接口包缺失" / "被开关关掉"，不能只看到空 dict；
    * 服务不可达：``service_available: false`` + 传输层报的原因。
    """
    from .camera_tools import camera_status

    return camera_status(
        getattr(runtime, "frames", None),
        unavailable=str(getattr(runtime, "frames_unavailable_reason", "") or ""),
    )


def _state_provider(runtime: AgentRuntime) -> Any | None:
    return getattr(runtime, "state_provider", None)


# ---------------------------------------------------------------------------
# Capabilities and arming
# ---------------------------------------------------------------------------
def capabilities(runtime: AgentRuntime) -> dict[str, Any]:
    """Report what this motion server can do before any motion is attempted.

    Purpose:
        Discover available command interfaces (joint passthrough, pose passthrough,
        MoveIt-planned global pose), state tools, dimensions, frame ids, speed limits
        and the safety model.
    Returns:
        Dict with rate_hz, available_modes, interfaces (human-readable), pose_frame,
        arms, pose_dim, joint_dim, joint/gripper names, limits, armed, tools.
    Limitations:
        - The advertised interfaces reflect startup configuration; a planner that dies
          later still appears here until the node is restarted.
        - It does not prove the controller is enabled or that feedback is fresh.
    Use this when:
        - Starting a session, or before choosing between move_pose_linear and
          move_pose_global.
        - A command was rejected and you need to know what is actually available.
    """
    session = runtime.session
    cameras = _camera_status(runtime)
    from .camera_tools import frames_available

    has_camera_tool = frames_available(getattr(runtime, "frames", None))
    return _ok(
        rate_hz=runtime.rate_hz,
        available_modes=list(runtime.available_modes),
        pose_frame=session.pose_frame,
        arms=list(ARMS),
        pose_dim=runtime.pose_source.schema.ndim,
        joint_dim=runtime.joint_source.schema.ndim,
        joint_names=list(JOINT_NAMES),
        gripper_names=list(GRIPPER_NAMES),
        limits=session.status()["limits"],
        planning=session.planner_availability().to_dict(),
        cameras=cameras,
        armed=session.armed,
        safety=SAFETY_NOTE,
        state=STATE_NOTE,
        interfaces=[INTERFACE_HELP[name] for name in session.available_interfaces],
        tools=[
            "capabilities",
            *(["get_camera_image"] if has_camera_tool else []),
            *(
                ["get_depth_image", "get_point_at_pixel"]
                if getattr(runtime, "depth", None) is not None
                else []
            ),
            "arm",
            "disarm",
            "stop",
            "hold",
            "get_status",
            "get_joint_state",
            "get_ee_state",
            "get_gripper_state",
            "move_joints_linear",
            "move_pose_linear",
            "move_pose_global",
            "set_gripper",
            "open_gripper",
            "close_gripper",
        ],
    )


def arm(runtime: AgentRuntime, confirm: bool = False) -> dict[str, Any]:
    """Enable motion commands. Requires confirm=true from the operator.

    Purpose:
        Flip the server's motion switch so command tools are accepted. This is an
        application-level gate, not the controller's enable.
    Returns:
        {"ok": true, "status": {...}} or {"ok": false, "reason": ...}.
    Limitations:
        - It does not enable lite_move_controller; the controller must already be
          enabled (`ros2 service call /lite_move_controller/enable`), otherwise
          targets are streamed but nothing moves.
        - It refuses when joint-state or end-effector feedback is missing, because
          trajectories need a start point.
    Use this when:
        - Starting a session after the operator confirmed the workspace is clear.
    """
    try:
        return _ok(status=runtime.session.arm(confirm=confirm))
    except CommandRejected as exc:
        return _fail(str(exc))


def disarm(runtime: AgentRuntime) -> dict[str, Any]:
    """Disable motion commands while keeping the current plan state.

    Purpose:
        Stop accepting new command tools without clearing the session.
    Limitations:
        - The active trajectory stops being accepted, but the controller keeps its
          last target until its own timeout; call stop() if you want to be explicit.
    Use this when:
        - Handing control back to a human operator.
    """
    return _ok(status=runtime.session.disarm())


def stop(runtime: AgentRuntime) -> dict[str, Any]:
    """Stop streaming and clear the active plan.

    Purpose:
        Immediately stop sending targets and disarm. The controller then falls back
        to its own hold/dwell behaviour.
    Limitations:
        - This is not an emergency stop: it does not cut torque or call the
          controller's fault path. Physical e-stop remains the only hard stop.
        - A new session requires arm(confirm=true) again.
    Use this when:
        - The task ended, something looks wrong, or the operator asks to stop.
    Prefer hold() when you only want to pause: stop() cuts the 30 Hz stream, and an
    arm without brakes will then sag under gravity (measured on the S100: both
    shoulder_roll joints drift to about +/-1.5 rad within seconds).
    """
    return _ok(status=runtime.session.stop())


def hold(runtime: AgentRuntime) -> dict[str, Any]:
    """Freeze the current output and cancel any pending plan.

    Purpose:
        Stop advancing the trajectory while keeping the last streamed target so the
        controller holds position. Arming state is preserved.
    Limitations:
        - The frozen target is re-sent, so the robot actively holds that pose.
        - Any in-flight MoveIt request is cancelled and its late result discarded.
    Use this when:
        - You need to pause mid-move, or before issuing an unrelated command. This is
          the tool to use instead of stop() when the arm must keep its current pose.
    """
    try:
        return _ok(status=runtime.session.hold())
    except CommandRejected as exc:
        return _fail(str(exc))


# ---------------------------------------------------------------------------
# State queries (read-only)
# ---------------------------------------------------------------------------
def get_joint_state(
    runtime: AgentRuntime, joints: Sequence[str] | None = None
) -> dict[str, Any]:
    """Return the latest joint positions, velocities and efforts.

    Purpose:
        Give the agent proprioception: where each arm joint and gripper is, how fast
        it moves, and what torque/force it reports.
    Returns:
        {"ok": true, "age_s": float, "stamp_s": float|null, "joints": {name:
        {"position": float, "velocity": float|null, "effort": float|null}}, "units": {...}}.
        Units are rad / rad/s / N*m for revolute joints and m / m/s / N for grippers.
    Limitations:
        - Returns the last received sensor_msgs/JointState sample; it does not wait for
          a fresh one. Check age_s before acting on it.
        - velocity/effort may be null when the broadcaster publishes position only.
        - With only 14 arm joints published, gripper entries are absent.
    Use this when:
        - Before/after a motion, to verify where the robot actually is.
        - Diagnosing an unexpected pose or a stalled joint.
    Prefer get_ee_state when you think in Cartesian space, and get_gripper_state when
    you only care about the grippers.
    """
    provider = _state_provider(runtime)
    if provider is None:
        return _fail("No state provider is configured on this node; joint state is unavailable.")
    snapshot = provider.joint_state()
    if snapshot is None:
        return _fail("No joint state received yet; check the joint_states topic and QoS.")
    by_name = snapshot.by_name()
    if joints is not None:
        unknown = [name for name in joints if name not in by_name]
        if unknown:
            return _fail(f"Unknown joint names: {unknown}. Available: {list(by_name)}")
        by_name = {name: by_name[name] for name in joints}
    return _ok(
        age_s=snapshot.age_s,
        stamp_s=snapshot.stamp_s,
        joints=by_name,
        units={
            "revolute": {"position": "rad", "velocity": "rad/s", "effort": "N*m"},
            "prismatic_gripper": {"position": "m", "velocity": "m/s", "effort": "N"},
        },
    )


def get_ee_state(runtime: AgentRuntime, arm: str | None = None) -> dict[str, Any]:
    """Return end-effector pose (and estimated twist) in the planning frame.

    Purpose:
        Cartesian feedback per arm: position, unit quaternion, linear and angular
        velocity, so the agent can close the loop on tasks like "move 5 cm left".
    Returns:
        {"ok": true, "frame": str, "arms": {arm: {"position": [...], "orientation":
        [x,y,z,w], "linear_velocity": [...]|null, "angular_velocity": [...]|null,
        "velocity_estimated": true, "age_s": float|null}}}.
    Limitations:
        - Pose comes from TF (world_root -> gripper tip); if TF stops updating the entry
          is either missing or stale (check age_s).
        - Velocities are finite differences of consecutive TF samples: quantised and
          sensitive to jitter; treat them as coarse, not as a calibrated sensor.
        - Only arms currently present in TF are returned.
    Use this when:
        - Planning a small pose adjustment with move_pose_linear.
        - Verifying that a large move planned by move_pose_global actually arrived.
    Prefer get_joint_state for exact joint values, and get_status for motion/plan state.
    """
    provider = _state_provider(runtime)
    if provider is None:
        return _fail("No state provider is configured on this node; end-effector state is unavailable.")
    states = provider.ee_state()
    if not states:
        return _fail("No end-effector TF available yet; check the TF tree world_root -> gripper tip.")
    if arm is not None and arm not in ARMS:
        return _fail(f"arm must be one of {list(ARMS)}, got {arm!r}.")
    selected = [s for s in states if arm is None or s.arm == arm]
    if not selected:
        return _fail(f"No end-effector state for arm {arm!r} right now (TF missing).")
    frame = selected[0].frame
    return _ok(
        frame=frame,
        arms={
            s.arm: {
                "position": list(s.position),
                "orientation": list(s.orientation),
                "linear_velocity": None if s.linear_velocity is None else list(s.linear_velocity),
                "angular_velocity": None if s.angular_velocity is None else list(s.angular_velocity),
                "velocity_estimated": s.velocity_estimated,
                "age_s": s.age_s,
            }
            for s in selected
        },
    )


def get_gripper_state(runtime: AgentRuntime) -> dict[str, Any]:
    """Return gripper opening in metres and as a fraction of full travel.

    Purpose:
        Quick grasp verification without parsing the full joint vector.
    Returns:
        {"ok": true, "travel_m": 0.047, "grippers": {arm: {"opening_m": float|null,
        "opening_fraction": float|null}}}.
    Limitations:
        - Requires the gripper joints to be published; in 14-joint mode they are absent
          and the values are null.
        - The fraction assumes the URDF travel (0.047 m); recalibrate if hardware differs.
        - Opening is a position, not a grasp force. Use get_joint_state effort (if
          published) or the controller status for contact information.
    Use this when:
        - Before approaching an object (open) and after closing (verify closed).
    """
    provider = _state_provider(runtime)
    if provider is None:
        return _fail("No state provider is configured on this node; gripper state is unavailable.")
    snapshot = provider.joint_state()
    if snapshot is None:
        return _fail("No joint state received yet; gripper positions are unknown.")
    payload = _ok(travel_m=GRIPPER_TRAVEL_M, grippers=gripper_report(snapshot))
    # 指令侧的进度与守护结果（斜坡还在走？接触了？被中止？）
    payload["command"] = runtime.session.grippers.status()
    payload["gap_m"] = {
        arm: None if entry.get("opening_m") is None else 2.0 * entry["opening_m"]
        for arm, entry in payload["grippers"].items()
    }
    return payload


def get_status(runtime: AgentRuntime) -> dict[str, Any]:
    """Return the full motion-server status: arming, plan progress, planning, downstream.

    Purpose:
        Single call that explains "what is the server doing": armed/stopped, active
        interface, trajectory progress and remaining time, whether a MoveIt plan is
        in flight, the last planning error, and the controller's own MoveStatus.
    Returns:
        {"ok": true, "status": {"armed", "mode", "interfaces", "plan", "planning",
        "last_plan_error", "current_pose", "gripper_m", "counters", "downstream",
        "runtime", "last_tick"}}.
    Limitations:
        - Sampled from the last control tick; it can lag the hardware by one period.
        - `downstream` is only present when MoveStatus messages are being received.
    Use this when:
        - After issuing a command, to confirm it started and to watch progress.
        - After a rejection or a failed plan, to read last_plan_error.
    Prefer get_joint_state/get_ee_state for raw sensor values.
    """
    try:
        return _ok(status=runtime.status())
    except Exception as exc:
        return _fail(f"Status query failed: {type(exc).__name__}: {exc}")


# ---------------------------------------------------------------------------
# Motion commands
# ---------------------------------------------------------------------------
def move_joints_linear(
    runtime: AgentRuntime,
    positions: Sequence[float] | None = None,
    named: Mapping[str, float] | None = None,
    speed_scale: float = 1.0,
    duration_s: float | None = None,
    expires_s: float | None = None,
) -> dict[str, Any]:
    """Move to a joint target with linear (constant-velocity) interpolation. Interface 1.

    Purpose:
        The general-purpose joint motion: from the current measured joints to the
        target, streamed as a 30 Hz joint sequence into the controller's joint input.
    Arguments:
        positions: 16 values in canonical order (left arm 7, right arm 7, left gripper,
            right gripper); rad for joints, m for grippers.
        named: alternatively a partial mapping joint_name -> value; the dims you leave
            out are taken from the current measured joints (requires joint feedback).
        speed_scale: 0.05..1.0, slower only.
        duration_s: optional minimum duration; the server never goes faster than its limits.
        expires_s: optional; the target freezes if it expires before completion.
    Limitations:
        - No collision or joint-limit reasoning: the controller clamps/limits, and a
          rejected target shows up there, not here.
        - Large joint moves are fine, but there is no path planning; prefer
          move_pose_global when the motion must avoid obstacles in Cartesian space.
    Use this when:
        - The task is naturally described in joint values (pre-positioning, retract,
          returning to a known posture).
    """
    blocked = _guard_mode(runtime, "joints") or _guard_policy(runtime, "move_joints_linear")
    if blocked:
        return _fail(blocked)
    try:
        if named is not None:
            # 局部映射按**当前实测关节**补齐未指定的维度：
            # agent 说"把右腕 roll 转 0.06"时不该被迫写全 16 个数（真机冒烟踩到）。
            current = _current_joint_vector(runtime)
            if current is None:
                return _fail(
                    "named= 是局部更新，需要关节反馈才能补齐其余维度；"
                    "当前拿不到 /joint_states。请改用 positions=（完整 16 维）。"
                )
            merged = {name: float(value) for name, value in zip(JOINT_NAMES, current)}
            unknown = [name for name in named if name not in merged]
            if unknown:
                return _fail(f"Unknown joint names: {unknown}. Available: {list(JOINT_NAMES)}")
            merged.update({name: float(value) for name, value in named.items()})
            target = JointTarget(tuple(merged[name] for name in JOINT_NAMES))
        elif positions is not None:
            target = JointTarget(tuple(float(v) for v in positions))
        else:
            return _fail("Provide either positions (16 values) or named (joint_name -> value).")
        return _ok(
            status=runtime.session.move_joints_linear(
                target, speed_scale=speed_scale, duration_s=duration_s, expires_s=expires_s
            )
        )
    except CommandRejected as exc:
        return _fail(str(exc))


def move_pose_linear(
    runtime: AgentRuntime,
    arm: str,
    x: float,
    y: float,
    z: float,
    qx: float,
    qy: float,
    qz: float,
    qw: float,
    speed_scale: float = 1.0,
    duration_s: float | None = None,
    expires_s: float | None = None,
) -> dict[str, Any]:
    """Move one end-effector to a pose with linear position and slerp orientation. Interface 2.

    Purpose:
        Small Cartesian adjustments (a few centimetres / a few degrees) without
        planning: the target is streamed straight into the controller's pose input,
        where its own IK resolves it.
    Arguments:
        arm: "left" or "right"; the other arm holds its current pose.
        x, y, z: target position in metres, in the configured pose frame.
        qx, qy, qz, qw: unit quaternion (ROS order); must be normalised.
        speed_scale: 0.05..1.0; duration_s / expires_s as in move_joints_linear.
    Limitations:
        - Rejected when the target is farther than 0.15 m or 0.6 rad from the current
          end-effector pose: there is no path planning, so a large jump may be
          unreachable or swept through obstacles.
        - Orientation is interpolated but the path is a straight line in Cartesian space.
        - The controller performs IK; an unreachable pose shows up as its residual, and
          the robot may stop short.
    Use this when:
        - Fine positioning, servoing to an object, small retreats or approach offsets.
    Prefer move_pose_global for anything beyond a few centimetres or when obstacles matter.
    """
    blocked = _guard_mode(runtime, "pose") or _guard_policy(runtime, "move_pose_linear")
    if blocked:
        return _fail(blocked)
    try:
        target = PoseTarget(arm=arm, position=(x, y, z), orientation=(qx, qy, qz, qw))
        return _ok(
            status=runtime.session.move_pose_linear(
                target, speed_scale=speed_scale, duration_s=duration_s, expires_s=expires_s
            )
        )
    except CommandRejected as exc:
        return _fail(str(exc))


def move_pose_global(
    runtime: AgentRuntime,
    arm: str,
    x: float,
    y: float,
    z: float,
    qx: float,
    qy: float,
    qz: float,
    qw: float,
    speed_scale: float = 1.0,
    duration_s: float | None = None,
    expires_s: float | None = None,
) -> dict[str, Any]:
    """Plan and execute a large end-effector move through MoveIt. Interface 3.

    Purpose:
        Reach a far-away Cartesian pose: the request goes asynchronously to move_group
        (MoveGroup action, plan_only), the resulting joint path is re-timed with a
        cubic profile and streamed into the controller's joint input.
    Arguments:
        arm: "left" or "right"; the other arm keeps its measured joint values.
        x, y, z / qx, qy, qz, qw: target pose in the configured frame (metres, unit quat).
        speed_scale: 0.05..1.0; duration_s can only slow the re-timed path; expires_s
        freezes the target if it expires.
    Returns:
        {"ok": true, "status": {..., "planning": {"request_id", "arm", "elapsed_s"}}}
        - the call returns immediately; the plan is not finished yet.
    Limitations:
        - Asynchronous: check get_status() for `planning` and `last_plan_error`; a
          failure does NOT surface as an error return from this call.
        - Single-arm planning only (the SRDF has no dual-arm group).
        - Planning timeout/failure comes from move_group; while a plan is in flight the
          current trajectory is frozen (the robot holds, it does not keep moving).
        - Collision checking depends on the MoveIt scene, which this server does not
          populate; do not assume obstacles are known to the planner.
    Use this when:
        - The target is outside the small-move window of move_pose_linear, or a
          collision-aware path is needed.
    Prefer move_pose_linear for a few centimetres, and move_joints_linear when you
    already know the joint values.
    """
    blocked = _guard_policy(runtime, "move_pose_global")
    if blocked:
        return _fail(blocked)
    if "pose_global" not in runtime.session.available_interfaces:
        planner = runtime.session.planner_availability()
        return _fail(
            f"planner_unavailable: {planner.detail or planner.state}. "
            "Global pose planning needs a reachable move_group /move_action: enable "
            "planner_autostart, or launch lite_moveit2 move_group.launch.py. "
            "Use move_pose_linear for small moves in the meantime.",
            planner=planner.to_dict(),
        )
    try:
        target = PoseTarget(arm=arm, position=(x, y, z), orientation=(qx, qy, qz, qw))
        return _ok(
            status=runtime.session.move_pose_global(
                target, speed_scale=speed_scale, duration_s=duration_s, expires_s=expires_s
            )
        )
    except CommandRejected as exc:
        return _fail(str(exc))


def set_gripper(runtime: AgentRuntime, arm: str, opening_m: float) -> dict[str, Any]:
    """Move one gripper to a given opening, ramped and guarded. Units: metres, per finger.

    Purpose:
        Position the gripper at a requested opening without slamming it: the target is
        approached by a rate-limited ramp (velocity and acceleration capped) and the
        motion stops on contact or when the jaw stops following the command.
    Arguments:
        arm: "left" or "right".
        opening_m: metres per finger, 0 = fully closed, 0.047 = fully open (URDF travel).
    Returns:
        {"ok": true, "status": {...}} where status.grippers[arm] shows mode/phase,
        target, commanded and measured opening, effort, contact and any abort reason.
    Limitations:
        - This does not block until the motion finishes: it starts a ramp and returns.
          Poll get_gripper_state or get_status to see progress and the final phase.
        - Closing on an object is better served by close_gripper, which stops on contact
          and keeps only a small preload; this tool keeps pushing toward the given opening
          until the contact guard fires.
        - Needs fresh gripper position feedback; without it the ramp stays frozen (it will
          not move blind).
        - Hard limits stay in the controller (gripper_kp / gripper_torque_limit and
          limit_guard); this tool only makes the command smooth and self-stopping.
    Use this when:
        - You know the opening you want (pre-open before an approach, part-open for a
          known object width).
    """
    blocked = _guard_policy(runtime, "set_gripper")
    if blocked:
        return _fail(blocked)
    try:
        return _ok(status=runtime.session.set_gripper(arm, opening_m))
    except CommandRejected as exc:
        return _fail(str(exc))


def open_gripper(runtime: AgentRuntime, arm: str) -> dict[str, Any]:
    """Open one gripper fully with the same protected ramp as set_gripper.

    Purpose:
        Fully open a jaw without knowing the travel constant, at the safe speed.
    Arguments:
        arm: "left" or "right".
    Returns:
        {"ok": true, "status": {...}}; returns immediately, the ramp continues in the
        30 Hz stream.
    Limitations:
        - Does not wait for completion; poll get_gripper_state.
        - Stops early if the jaw is blocked while opening (object or mechanical limit) and
          reports the reason in status.grippers[arm].aborted.
    Use this when:
        - Releasing an object, or getting ready to approach a new one.
    """
    blocked = _guard_policy(runtime, "open_gripper")
    if blocked:
        return _fail(blocked)
    try:
        return _ok(status=runtime.session.open_gripper(arm))
    except CommandRejected as exc:
        return _fail(str(exc))


def close_gripper(runtime: AgentRuntime, arm: str, min_opening_m: float = 0.0) -> dict[str, Any]:
    """Close one gripper until contact, then hold a small preload (grasp).

    Purpose:
        Grasp without crushing: the jaw closes at the slow speed, and as soon as it stops
        following the command (the mechanical fact of contact) the motion stops and only a
        sub-millimetre preload is kept. A force reading only acts as the last backstop.
    Arguments:
        arm: "left" or "right".
        min_opening_m: stop no lower than this opening (metres per finger), default 0.
    Returns:
        {"ok": true, "status": {...}}; status.grippers[arm] reports contact_m (opening at
        which contact was detected), held (true when the grasped opening looks like an
        object rather than an empty jaw) and aborted when a guard fired.
    Limitations:
        - Returns immediately; the closing ramp runs in the 30 Hz stream. Poll
          get_gripper_state for contact_m / held / phase.
        - Contact detection relies on "the jaw stops moving while the command keeps
          advancing"; if gripper position feedback is missing the guard cannot work and
          the motion stays frozen.
        - It cannot measure grip force: the controller's torque limit
          (gripper_torque_limit, default 0.25 N*m) remains the hard cap.
    Use this when:
        - Picking an object, or checking whether something is between the jaws.
    Prefer set_gripper when you deliberately want a specific opening.
    """
    blocked = _guard_policy(runtime, "close_gripper")
    if blocked:
        return _fail(blocked)
    try:
        return _ok(status=runtime.session.close_gripper(arm, min_opening_m=min_opening_m))
    except CommandRejected as exc:
        return _fail(str(exc))
