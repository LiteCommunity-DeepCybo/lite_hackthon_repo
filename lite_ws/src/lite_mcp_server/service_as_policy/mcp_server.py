"""MCP application factory: registers every tool with an English description.

The docstrings below are the **model-visible tool descriptions** (FastMCP derives
them from the docstring), so they state purpose, limitations and when to use the
tool. Chinese notes stay in code comments only.
"""

from __future__ import annotations

from typing import Any, Mapping, Sequence

from . import camera_tools, depth_tools, tools
from .runtime import AgentRuntime


def build_server(runtime: AgentRuntime, policy_tools: Any = None):
    """Build the FastMCP app bound to ``runtime`` (no transport started here).

    ``policy_tools`` is the ② ``call_policy_tools.tools.PolicyTools`` bundle. When it
    is ``None`` the policy group is not registered at all: a deployment without a
    policy registry should not advertise tools that can only refuse.
    """
    from .mcp_compat import build_app

    app = build_app("lite-motion")

    # ------------------------------------------------------------------
    # Discovery / arming
    # ------------------------------------------------------------------
    @app.tool()
    def capabilities() -> dict[str, Any]:
        """Report available command/state interfaces, dimensions, frames and limits.

        Returns rate_hz, available_modes, interfaces (only what works right now),
        planning (planner backend state: ready/unavailable/starting plus the reason),
        pose_frame, arms, joint/gripper names, speed limits, armed flag, safety model
        and tool names.

        Limitations: availability is a live action-graph probe, so it can change between
        calls; it does not prove the controller is enabled, the goal is reachable, or
        feedback is fresh.

        Use before choosing between move_pose_linear and move_pose_global, or after a
        rejection to see what is actually available.
        """
        return tools.capabilities(runtime)

    @app.tool()
    def arm(confirm: bool = False) -> dict[str, Any]:
        """Enable motion commands; requires confirm=true from the operator.

        This is the server's own motion gate, not the controller enable. It refuses
        when joint-state or end-effector feedback is missing (no safe start point).

        Limitations: lite_move_controller must already be enabled separately, otherwise
        targets are streamed but the robot will not move.

        Use once per session, after the operator confirms the workspace is clear.
        """
        return tools.arm(runtime, confirm=confirm)

    @app.tool()
    def disarm() -> dict[str, Any]:
        """Stop accepting new motion commands while keeping session state.

        Limitations: the controller keeps its last target until its own timeout; call
        stop() if you want to be explicit.

        Use when handing control back to a human.
        """
        return tools.disarm(runtime)

    @app.tool()
    def stop() -> dict[str, Any]:
        """Stop streaming, cancel any pending plan and disarm.

        Limitations: not an emergency stop - it does not cut torque or trigger the
        controller fault path. Re-arming is required before further motion. It also cuts
        the 30 Hz stream, so an arm without brakes sags under gravity (measured on the
        S100: shoulder_roll drifts to about +/-1.5 rad within seconds) - use hold() to pause.

        Use when the task ends, the operator asks, or behaviour looks wrong.
        """
        return tools.stop(runtime)

    @app.tool()
    def hold() -> dict[str, Any]:
        """Freeze the current output (and cancel a pending plan) while staying armed.

        Limitations: the frozen target keeps being re-sent, so the robot actively holds
        that pose; a late MoveIt result is discarded. This is the correct way to pause:
        stop() would let the arm sag.

        Use to pause mid-move or before issuing an unrelated command.
        """
        return tools.hold(runtime)

    # ------------------------------------------------------------------
    # State queries
    # ------------------------------------------------------------------
    @app.tool()
    def get_joint_state(joints: Sequence[str] | None = None) -> dict[str, Any]:
        """Return the latest joint positions, velocities and efforts (SI units).

        Units: rad / rad/s / N*m for arm joints, m / m/s / N for grippers.

        Limitations: returns the last received sample without waiting (check age_s);
        velocity/effort may be null if the broadcaster publishes position only; gripper
        entries are absent in 14-joint mode.

        Use to verify where the robot actually is before/after a motion. Prefer
        get_ee_state for Cartesian work and get_gripper_state for grasp checks.
        """
        return tools.get_joint_state(runtime, joints=joints)

    @app.tool()
    def get_ee_state(arm: str | None = None) -> dict[str, Any]:
        """Return end-effector pose and estimated twist in the planning frame.

        Per arm: position [m], orientation quaternion [x,y,z,w], linear velocity [m/s],
        angular velocity [rad/s], velocity_estimated, age_s. arm=None returns all arms
        currently present in TF.

        Limitations: pose comes from TF and disappears/ages if TF stalls; velocities are
        finite-difference estimates from consecutive TF samples (quantised, jitter
        sensitive), not a calibrated sensor.

        Use for small Cartesian adjustments and for verifying a planned move arrived.
        Prefer get_joint_state for exact joint values, get_status for motion state.
        """
        return tools.get_ee_state(runtime, arm=arm)

    @app.tool()
    def get_gripper_state() -> dict[str, Any]:
        """Return gripper opening in metres and as a fraction of the 0.047 m travel.

        Limitations: requires gripper joints to be published (null in 14-joint mode);
        the fraction assumes the URDF travel; opening is a position, not a grasp force.

        Use before approaching an object (open) and after closing (verify closed).
        """
        return tools.get_gripper_state(runtime)

    @app.tool()
    def get_status() -> dict[str, Any]:
        """Return the full server status: arming, active interface, plan progress,
        in-flight planning, last planning error and the controller's MoveStatus.

        Limitations: sampled from the last control tick (can lag by one period);
        `downstream` exists only while MoveStatus is being received.

        Use after a command to confirm it started and to watch progress, or after a
        rejection/failed plan to read last_plan_error. Prefer the state tools for raw
        sensor values.
        """
        return tools.get_status(runtime)

    # ------------------------------------------------------------------
    # Motion commands
    # ------------------------------------------------------------------
    @app.tool()
    def move_joints_linear(
        positions: Sequence[float] | None = None,
        named: Mapping[str, float] | None = None,
        speed_scale: float = 1.0,
        duration_s: float | None = None,
        expires_s: float | None = None,
    ) -> dict[str, Any]:
        """Interface 1 - joint passthrough: linear interpolation to a joint target.

        Provide positions (16 values: left arm 7, right arm 7, left gripper, right
        gripper; rad/m) or named ({joint_name: value}). speed_scale 0.05..1.0 slows
        only; duration_s is a minimum; expires_s freezes the target if it expires.

        Limitations: no collision or limit reasoning (the controller clamps and limits);
        no Cartesian path planning.

        Use for most joint-space motions: pre-positioning, retract, returning to a
        known posture.
        """
        return tools.move_joints_linear(
            runtime,
            positions=positions,
            named=named,
            speed_scale=speed_scale,
            duration_s=duration_s,
            expires_s=expires_s,
        )

    @app.tool()
    def move_pose_linear(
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
        """Interface 2 - pose passthrough: linear position + slerp orientation to a pose.

        Streams the pose straight into the controller's pose input (its IK resolves it);
        the other arm holds. Quaternion must be normalised, metres in the configured frame.

        Limitations: rejected beyond 0.15 m / 0.6 rad from the current tip (no path
        planning); straight-line Cartesian motion; unreachable poses leave an IK residual
        and the robot stops short.

        Use for fine positioning, servoing to an object, small approach/retreat offsets.
        Prefer move_pose_global for larger or obstacle-sensitive moves.
        """
        return tools.move_pose_linear(
            runtime, arm, x, y, z, qx, qy, qz, qw,
            speed_scale=speed_scale, duration_s=duration_s, expires_s=expires_s,
        )

    @app.tool()
    def move_pose_global(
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
        """Interface 3 - global pose: MoveIt plans a joint path, the server re-times and streams it.

        Returns immediately with status.planning set; the plan arrives asynchronously.

        Limitations: returns ok=false immediately when the planner backend is not ready
        (see capabilities().planning); once accepted, planning is asynchronous, so a
        planner-side failure appears in get_status().last_plan_error with planner.error_kind
        = planning/timeout/bad_result; the goal is a 1 cm tolerance sphere, so the arm may
        stop 1-2 cm away from the requested point (verify with get_ee_state and iterate);
        a 1 cm move can take 10-20 s because duration follows the planned joint path, so do
        not use this for fine positioning - use move_pose_linear or move_joints_linear;
        MoveIt limits may be wider than the controller's URDF limits, in which case the
        controller clamps frames (watch get_status().counters) and the arm stops short;
        single-arm planning only (no dual-arm SRDF group); the current trajectory is frozen
        while planning; collision checking relies on the MoveIt scene, which this server
        does not populate.

        Use for large moves or when a collision-aware path is required. Prefer
        move_pose_linear for a few centimetres and move_joints_linear when joint values
        are already known.
        """
        return tools.move_pose_global(
            runtime, arm, x, y, z, qx, qy, qz, qw,
            speed_scale=speed_scale, duration_s=duration_s, expires_s=expires_s,
        )

    @app.tool()
    def set_gripper(arm: str, opening_m: float) -> dict[str, Any]:
        """Move one gripper to an opening in metres/0.047 full), ramped and self-stopping.

        Returns immediately; the target is approached by a rate-limited ramp and the
        motion stops on contact or when the jaw stops following (see status.grippers).

        Limitations: not blocking (poll get_gripper_state); needs fresh gripper position
        feedback or the ramp stays frozen; hard limits stay in the controller
        (gripper_kp / gripper_torque_limit / limit_guard).

        Use when you want a specific opening; use close_gripper to grasp an object.
        """
        return tools.set_gripper(runtime, arm=arm, opening_m=opening_m)

    @app.tool()
    def open_gripper(arm: str) -> dict[str, Any]:
        """Fully open one gripper at the protected speed (no travel constant needed).

        Limitations: returns immediately; stops early if blocked while opening and reports
        it in status.grippers[arm].aborted; needs fresh gripper feedback.

        Use to release an object or before approaching a new one.
        """
        return tools.open_gripper(runtime, arm=arm)

    @app.tool()
    def close_gripper(arm: str, min_opening_m: float = 0.0) -> dict[str, Any]:
        """Close one gripper until contact, then keep only a small preload (grasp).

        Contact is detected mechanically (jaw stops following the command), so it stops
        before crushing; force is only the last backstop.

        Limitations: returns immediately (poll get_gripper_state for contact_m/held/phase);
        needs fresh gripper position feedback; cannot measure grip force - the controller's
        gripper_torque_limit stays the hard cap.

        Use to pick an object or to check whether something is between the jaws.
        """
        return tools.close_gripper(runtime, arm=arm, min_opening_m=min_opening_m)

    # ------------------------------------------------------------------
    # Cameras: what the scene looks like (registered only when wired)
    # ------------------------------------------------------------------
    frames = getattr(runtime, "frames", None)
    if camera_tools.frames_available(frames):
        _register_camera_tools(app, frames)

    # ------------------------------------------------------------------
    # Depth: geometry from the head RealSense (registered when wired)
    # ------------------------------------------------------------------
    depth = getattr(runtime, "depth", None)
    if depth is not None:
        _register_depth_tools(app, depth)

    # ------------------------------------------------------------------
    # Policy group (②): who produces the actions
    # ------------------------------------------------------------------
    if policy_tools is not None:
        _register_policy_tools(app, policy_tools)

    return app


def _register_camera_tools(app: Any, frames: Any) -> None:
    """Register the camera tool(s) bound to a ``FrameClient`` (single-frame service)."""

    from .camera_tools import get_camera_image as _get_camera_image

    @app.tool()
    def get_camera_image(
        camera: str = "head",
        max_width: int = 1280,
        quality: int = 75,
        wait_s: float | None = None,
        rotate_deg: int = 0,
        save_path: str = "",
    ) -> list:  # 裸 list：返回内容块（v2 若标注 list[Any] 会额外包一层输出模型）
        """Grab the newest frame from the head or a wrist camera and show it to you.

        Returns a text block with metadata (age_s, capture latency_ms, original and
        returned size, bytes, optional saved_to) plus one inline JPEG image block per
        captured camera. camera is "head", "wrist_left"/"left", "wrist_right"/"right",
        or "all".

        Limitations: each camera is one on-demand service call and the vision service
        only caches the newest frame of the continuous camera stream (freshness bound
        ~0.5 s), so age_s tells you how old the picture is - with camera="all" the three
        images are a few hundred milliseconds apart, and a missing service or a stalled
        stream fails the call with a reason instead of returning an old frame; by
        default the native 720p frame is passed through unchanged (no resize), only
        re-encoded at the given quality - pass max_width=640 to save context, or
        max_width=0 with quality=95 to keep the most detail; save_path is confined to the
        configured camera directory; a camera the service reports unavailable comes back
        as an entry in errors, not as an image.

        Use before a grasp to see the object and after a move to confirm where the arm is.
        """
        payload = _get_camera_image(
            frames,
            camera=camera,
            max_width=max_width,
            quality=quality,
            wait_s=wait_s,
            rotate_deg=rotate_deg,
            save_path=save_path,
            save_root=getattr(frames, "save_dir", None),
        )
        return payload


def _register_depth_tools(app: Any, depth: Any) -> None:
    """Register the depth tool bound to a depth transport (RealSense-only path)."""

    config = getattr(depth, "config", None)
    inline_default = bool(config.save_preview) if config is not None else True

    @app.tool()
    def get_depth_image(
        include_points: bool = False,
        voxel_m: float = 0.0,
        timeout_s: float = 0.0,
        inline_preview: bool = True,
    ) -> list:  # 裸 list：返回 [文本, 预览图?] 内容块
        """Grab one depth frame (optionally one point cloud) from the head RealSense.

        Returns a text block with depth statistics (min/max/mean/median, valid ratio,
        saved PNG paths) plus a colourised preview image, and, when include_points is
        true, point count, bounding box, centroid and the saved PCD path.

        Limitations: valid only when the head camera is a RealSense D435i - otherwise this
        returns an error text explaining what to change; depth is a single triggered
        snapshot, not a stream; dark areas of the preview mean "no valid depth", not zero;
        PCD files live on the robot host.

        Use before a grasp to get distances, or when RGB alone is ambiguous.
        """
        _ = inline_default
        return depth_tools.get_depth_image(
            depth,
            include_points=include_points,
            voxel_m=voxel_m,
            timeout_s=timeout_s,
            inline_preview=inline_preview,
        )

    @app.tool()
    def get_point_at_pixel(
        u: int,
        v: int,
        window_px: int = 1,
        search_radius_px: int = 0,
        timeout_s: float = 0.0,
        inline_preview: bool = True,
    ) -> list:  # 裸 list：返回 [文本, 带十字标记的预览图?]
        """Measure where one RGB pixel is in 3D, using the head RealSense depth sensor.

        Give a pixel (column u, row v, 0-based, top-left origin) in the colour image and
        get its position in the camera optical frame in metres (x right, y down,
        z forward), together with the measured depth, how many pixels voted, the depth
        spread inside the window, and the pixel actually used.

        Limitations: only valid when the head camera is a RealSense D435i, otherwise an
        error text explains what to change; it is active IR stereo, so glass, mirrors,
        black or directly sunlit surfaces return no depth; readings below ~0.3 m are
        flagged suspect; one pixel is one measurement and a window across an object edge
        mixes two surfaces (watch spread_m); marker_path lives on the robot host.

        Use after get_camera_image located an object, when you need its 3D position or
        just the distance along the optical axis.
        """
        return depth_tools.get_point_at_pixel(
            depth,
            u=u,
            v=v,
            window_px=window_px,
            search_radius_px=search_radius_px,
            timeout_s=timeout_s,
            inline_preview=inline_preview,
        )


def _register_policy_tools(app: Any, policy_tools: Any) -> None:
    """Register the policy-management tools (delegating to call_policy_tools)."""

    @app.tool()
    def list_policies() -> dict[str, Any]:
        """List the policies this deployment may launch, with state and prompt.

        Shows the registry whitelist (name, checkpoint dir, endpoint, process state,
        current subtask prompt, which one is active).

        Limitations: only registered entries exist; arbitrary checkpoint paths cannot be
        launched. "external" means another process already holds the port and this node
        will not manage it.

        Use before launch_policy or set_active_policy.
        """
        return policy_tools.list_policies()

    @app.tool()
    def policy_health(name: str) -> dict[str, Any]:
        """Probe one policy server's HTTP health endpoint.

        Returns ok, endpoint, latency_s, managed (spawned by this node) and pid.

        Limitations: a 200 proves the HTTP server answers, not that the checkpoint loaded
        correctly or that its actions are sane; probing starts nothing.

        Use after launch_policy (poll until ok) and when a policy stream stalls.
        """
        return policy_tools.policy_health(name)

    @app.tool()
    def launch_policy(name: str, confirm: bool = False) -> dict[str, Any]:
        """Start a registered policy server as a child process; requires confirm=true.

        Returns state (starting/running/external), pid, argv and endpoint. Readiness is
        not waited for: poll policy_health.

        Limitations: only the argv built from the registry whitelist runs (no arbitrary
        command or path); loading a checkpoint takes time and GPU memory; servers started
        elsewhere are reported external and never stopped here.

        Use when the task needs a learned policy and list_policies shows it stopped.
        """
        return policy_tools.launch_policy(name, confirm=confirm)

    @app.tool()
    def stop_policy(name: str) -> dict[str, Any]:
        """Stop a policy server that this node started, freeing its GPU and port.

        Returns state (stopped/not_running/error), pid and whether control was restored
        to the agent first.

        Limitations: if the policy is active, the agent gets the channel back before the
        process dies (the robot holds its last interpolated target); external servers are
        left untouched.

        Use when switching checkpoints or finishing a policy-driven task.
        """
        return policy_tools.stop_policy(name)

    @app.tool()
    def set_active_policy(name: str = "", confirm: bool = False) -> dict[str, Any]:
        """Choose which source feeds the robot: a registered policy, or the agent.

        Pass a registry name to hand the joint channel to that policy (must be running,
        healthy and have a feed wired), or "" to take it back.

        Limitations: activating requires confirm=true; while a policy is active the agent
        motion tools are refused; switching does not arm or stop the controller, and the
        30 Hz stream keeps running with the new writer.

        Use to start a learned-policy segment, or to abort it and resume manual control.
        """
        return policy_tools.set_active_policy(name, confirm=confirm)

    @app.tool()
    def set_policy_prompt(prompt: str, name: str = "") -> dict[str, Any]:
        """Set the subtask instruction sent to a policy server ("" = active policy).

        The prompt rides inside every inference observation, so a new subtask does not
        need a relaunch.

        Limitations: applied on the next chunk request (up to one chunk of latency), so a
        prompt set mid-chunk waits; stored text is not validated against the checkpoint's
        training phrasing; a stopped policy just stores it for later.

        Use at the start of a new subtask, or to correct a mis-specified instruction.
        """
        return policy_tools.set_policy_prompt(prompt, name=name)


def main(argv: Sequence[str] | None = None) -> None:
    """Legacy entry point: equivalent to ``ros2 run lite_mcp_server motion_server``."""
    from .node import main as node_main

    node_main(list(argv) if argv is not None else None)


if __name__ == "__main__":
    main()
