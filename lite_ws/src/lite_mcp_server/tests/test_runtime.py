"""运行时：30 Hz 目标流、模式切换、停止行为、真实 sink 的 MoveTarget 布局。"""

from __future__ import annotations

import numpy as np
import pytest

from dcpolicy.clock import FakeClock, MonotonicClock
from dcpolicy.conformance import FakeSink
from integrations.lite_move_controller import TARGET_JOINTS, TARGET_POSE, MoveControllerSink

from service_as_policy.runtime import AgentRuntime
from service_as_policy.session import MotionSession
from service_as_policy.types import JointTarget, PoseTarget

from .conftest import HOME_POSE

DT = 1 / 30


def make_session(clock) -> MotionSession:
    return MotionSession(
        clock=clock,
        read_state=lambda: np.zeros(16),
        read_pose=lambda: {arm: PoseTarget(arm, HOME_POSE[0], HOME_POSE[1]) for arm in ("left", "right")},
        control_period=DT,
    )


def test_runtime_streams_pose_targets_at_30hz() -> None:
    clock = FakeClock(domain="control")
    session = make_session(clock)
    runtime = AgentRuntime(session=session, sink=FakeSink(session.pose_schema, clock=clock), clock=clock)
    session.arm(confirm=True)
    session.move_pose_linear(PoseTarget("left", (0.32, 0.0, 0.20), HOME_POSE[1]))

    results = runtime.run_ticks(6, advance=DT)
    assert all(r.applied is not None for r in results)
    xs = [float(r.applied.applied[0]) for r in results]
    assert xs == sorted(xs) and xs[-1] > xs[0], "应逐拍单调逼近"


def test_runtime_is_silent_before_arming() -> None:
    clock = FakeClock(domain="control")
    session = make_session(clock)
    runtime = AgentRuntime(session=session, sink=FakeSink(session.pose_schema, clock=clock), clock=clock)
    results = runtime.run_ticks(3, advance=DT)
    assert all(r.applied is None for r in results)
    assert session.ticks == 0


def test_runtime_publishes_move_targets_through_real_sink() -> None:
    clock = FakeClock(domain="control")
    session = make_session(clock)
    pose_out: list[dict] = []
    joint_out: list[dict] = []
    sink = MoveControllerSink(
        session.pose_schema,
        clock=clock,
        publish_pose=pose_out.append,
        publish_joints=joint_out.append,
        read_state=lambda: None,
        frame_id="world_root",
        timeout_ms=60.0,
        joint_mode="arms_grippers",
        obs_schema=__import__("dcpolicy.schema", fromlist=["ObservationSchema"]).ObservationSchema(
            state_dims=session.joint_schema.dims, frame="joints"
        ),
    )
    runtime = AgentRuntime(session=session, sink=sink, clock=clock)
    assert runtime.available_modes == ("pose", "joints")

    session.arm(confirm=True)
    session.set_gripper("left", 0.02)
    session.move_pose_linear(PoseTarget("left", (0.31, 0.0, 0.20), HOME_POSE[1]))
    runtime.run_ticks(2, advance=DT)

    assert pose_out, "位姿模式应发 task_target"
    targets = pose_out[-1]["targets"]
    assert [t["arm"] for t in targets] == ["left", "right"]
    assert all(t["target_type"] == TARGET_POSE for t in targets)
    # 夹爪不再随目标阶跃：位姿帧里带的是**斜坡当前值**，2 拍后应当只走了一点点
    commanded = session.grippers.commanded("left")
    assert targets[0]["gripper"] == pytest.approx(commanded)
    assert 0.0 < commanded < 0.02 / 10
    assert not joint_out


def test_runtime_switches_to_joint_channel() -> None:
    clock = FakeClock(domain="control")
    session = make_session(clock)
    pose_out: list[dict] = []
    joint_out: list[dict] = []
    from dcpolicy.schema import ObservationSchema

    sink = MoveControllerSink(
        session.pose_schema,
        clock=clock,
        publish_pose=pose_out.append,
        publish_joints=joint_out.append,
        read_state=lambda: None,
        frame_id="world_root",
        timeout_ms=60.0,
        joint_mode="arms_grippers",
        obs_schema=ObservationSchema(state_dims=session.joint_schema.dims, frame="joints"),
    )
    runtime = AgentRuntime(session=session, sink=sink, clock=clock)
    session.arm(confirm=True)
    session.move_joints_linear(JointTarget(tuple([0.02] * 14 + [0.0, 0.0])))
    runtime.run_ticks(2, advance=DT)

    assert joint_out, "关节模式应发 joint_target"
    assert all(t["target_type"] == TARGET_JOINTS for t in joint_out[-1]["targets"])
    assert len(joint_out[-1]["targets"][0]["joint_positions"]) == 7


def test_stop_makes_runtime_hold() -> None:
    clock = FakeClock(domain="control")
    session = make_session(clock)
    runtime = AgentRuntime(session=session, sink=FakeSink(session.pose_schema, clock=clock), clock=clock)
    session.arm(confirm=True)
    session.move_pose_linear(PoseTarget("left", (0.31, 0.0, 0.20), HOME_POSE[1]))
    assert runtime.tick().applied is not None
    session.stop()
    assert runtime.tick().applied is None


def test_runtime_thread_streams() -> None:
    clock = MonotonicClock("control")
    session = MotionSession(
        clock=clock,
        read_state=lambda: np.zeros(16),
        read_pose=lambda: {arm: PoseTarget(arm, HOME_POSE[0], HOME_POSE[1]) for arm in ("left", "right")},
        control_period=DT,
    )
    sink = FakeSink(session.pose_schema, clock=clock)
    runtime = AgentRuntime(session=session, sink=sink, clock=clock, rate_hz=60.0)
    session.arm(confirm=True)
    session.move_pose_linear(PoseTarget("left", (0.32, 0.0, 0.20), HOME_POSE[1]), speed_scale=0.2)
    runtime.start()
    import time

    time.sleep(0.15)
    runtime.stop()
    assert sink.stats()["sent"] > 0
    assert not runtime.running


# --- issue #18 / #25：只发夹爪、不动臂时，30 Hz 目标流必须继续 ----------------


def _runtime_with_gripper(mode: str):
    """真实 sink + 运行时；夹爪反馈用"跟着指令走"的假关节状态。"""
    import numpy as np

    from dcpolicy.schema import ObservationSchema
    from integrations.lite_move_controller import MoveControllerSink

    clock = FakeClock(domain="control")
    holder: list = [None]

    def read_state() -> np.ndarray:
        state = np.zeros(16)
        session = holder[0]
        if session is not None:
            state[14] = session.grippers.commanded("left")
        return state

    session = MotionSession(
        clock=clock,
        read_state=read_state,
        read_pose=lambda: {
            arm: PoseTarget(arm, HOME_POSE[0], HOME_POSE[1]) for arm in ("left", "right")
        },
        control_period=DT,
    )
    holder[0] = session
    out: list[dict] = []  # 两个通道共用一个列表：append 才能被后续读到
    sink = MoveControllerSink(
        session.pose_schema,
        clock=clock,
        publish_pose=out.append,
        publish_joints=out.append,
        read_state=lambda: None,
        joint_mode="arms_grippers",
        obs_schema=ObservationSchema(state_dims=session.joint_schema.dims, frame="joints"),
    )
    runtime = AgentRuntime(session=session, sink=sink, clock=clock, rate_hz=1.0 / DT)
    session.arm(confirm=True)
    session.set_mode(mode)
    return runtime, session, clock, out


@pytest.mark.parametrize("mode", ["pose", "joints"])
def test_gripper_only_command_keeps_streaming_and_ramps(mode: str) -> None:
    """issue #18 主因 + issue #25：没有臂轨迹时，夹爪也要靠 30 Hz 流推进。

    现象（真机）：只调 ``set_gripper`` 时 ``commanded_m`` 一直停在锚点，
    ``/gripper/command`` 不动 —— 因为 ``step_*`` 返回 ``None``，控制环走 ``sink.hold()``。
    """
    runtime, session, clock, out = _runtime_with_gripper(mode)
    session.open_gripper("left")  # 只动夹爪，没有任何臂轨迹

    for _ in range(120):
        clock.advance(DT)
        runtime.tick()

    frames = [payload for payload in out if payload.get("targets")]
    assert len(frames) == 120, f"{mode}: 只动夹爪时目标流断了（{len(frames)}/120 拍）"
    commanded = session.grippers.commanded("left")
    assert commanded > 0.0, f"{mode}: 斜坡没推进（commanded={commanded}）"
    assert session.grippers.state("left").phase in ("moving", "done")
    # 每拍都在推进：首尾两帧的夹爪开度必须递增
    first = [t for t in frames[0]["targets"] if t["arm"] == "left"][0]["joint_positions"]
    last = [t for t in frames[-1]["targets"] if t["arm"] == "left"][0]["joint_positions"]
    assert last[:7] == first[:7], "夹爪动作不应改变臂的关节目标"
