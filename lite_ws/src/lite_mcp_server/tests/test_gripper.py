"""夹爪安全开合（issue #4）：限速斜坡、接触/卡死判据、卸力、反馈缺失即冻结。

全部是纯逻辑：``GripperChannel`` 不依赖 ROS，反馈用手工构造的 GripperFeedback。
"""

from __future__ import annotations

import numpy as np
import pytest

from service_as_policy.gripper import (
    GripperChannel,
    GripperFeedback,
    GripperLimits,
)

DT = 1 / 30
TRAVEL = 0.047


#: 机械判据（斜坡/滞后/接触）用这组"快参数"，让用例短、聚焦判据本身。
#: 真机标定后的默认值另有一组用例（见文件末尾 "issue #26" 一节）。
FAST = dict(
    startup_grace_ticks=0,   # 判据类用例不测宽限期；宽限期另有专门用例
    max_speed_m_s=0.010,
    close_speed_m_s=0.005,
    contact_lag_m=0.0015,
    stall_ticks=4,
    effort_cap=0.15,
)


def make_channel(**kwargs) -> GripperChannel:
    return GripperChannel(GripperLimits(**kwargs), arms=("left", "right"))


def fast_channel(**kwargs) -> GripperChannel:
    params = dict(FAST)
    params.update(kwargs)
    return GripperChannel(GripperLimits(**params), arms=("left", "right"))


class Follower:
    """理想夹爪：实测值 = 指令值（用来验证斜坡本身，不触发接触判据）。"""

    def __init__(self, channel: GripperChannel, arm: str = "left") -> None:
        self.channel = channel
        self.arm = arm
        self.effort = None

    def tick(self, n: int = 1) -> None:
        for _ in range(n):
            value = self.channel.commanded(self.arm)
            self.channel.tick(
                0.0,
                {self.arm: GripperFeedback(position_m=value, effort=self.effort, age_s=0.0)},
                dt=DT,
            )


class Jammed:
    """卡死/接触：实测值不动，effort 可调。"""

    def __init__(self, channel: GripperChannel, position: float, effort=None, arm: str = "left"):
        self.channel = channel
        self.arm = arm
        self.position = position
        self.effort = effort

    def tick(self, n: int = 1) -> None:
        for _ in range(n):
            self.channel.tick(
                0.0,
                {self.arm: GripperFeedback(position_m=self.position, effort=self.effort, age_s=0.0)},
                dt=DT,
            )


# --- 斜坡 -------------------------------------------------------------------
def test_no_step_on_command() -> None:
    ch = make_channel()
    ch.command("left", 0.04)
    assert ch.commanded("left") == pytest.approx(0.0)  # 指令本身不跳变


def test_ramp_respects_speed_limit() -> None:
    ch = make_channel()
    ch.command("left", TRAVEL)
    follower = Follower(ch)
    previous = ch.commanded("left")
    for _ in range(50):
        follower.tick()
        now = ch.commanded("left")
        assert now - previous <= ch.limits.max_speed_m_s * DT + 1e-9
        previous = now


def test_ramp_respects_acceleration_limit() -> None:
    ch = make_channel()
    ch.command("left", TRAVEL)
    follower = Follower(ch)
    speeds = []
    previous = ch.commanded("left")
    for _ in range(30):
        follower.tick()
        now = ch.commanded("left")
        speeds.append((now - previous) / DT)
        previous = now
    deltas = [b - a for a, b in zip(speeds, speeds[1:])]
    assert max(deltas) <= ch.limits.max_accel_m_s2 * DT + 1e-6


def test_ramp_reaches_target_and_finishes() -> None:
    ch = make_channel()
    ch.command("left", 0.02)
    follower = Follower(ch)
    follower.tick(400)
    assert ch.commanded("left") == pytest.approx(0.02, abs=1e-6)
    assert ch.state("left").phase == "done"


def test_close_is_slower_than_open() -> None:
    """同样拍数下，闭合走过的距离约为张开的一半（close_speed 更慢是为接触判据留时间）。"""
    ch = make_channel()
    ch.command("left", TRAVEL)
    Follower(ch).tick(60)
    open_distance = ch.commanded("left")

    ch2 = make_channel()
    ch2.command("left", TRAVEL)
    Follower(ch2).tick(1000)  # 先开到顶
    ch2.command("left", 0.0)
    Follower(ch2).tick(60)
    close_distance = TRAVEL - ch2.commanded("left")

    assert close_distance < open_distance * 0.75
    assert close_distance <= ch2.limits.close_speed_m_s * 60 * DT + 1e-6


def test_target_out_of_travel_is_rejected() -> None:
    ch = make_channel()
    with pytest.raises(ValueError, match="travel range"):
        ch.command("left", TRAVEL + 0.01)
    with pytest.raises(ValueError):
        ch.command("left", -0.001)
    with pytest.raises(ValueError):
        ch.command("middle", 0.01)
    with pytest.raises(ValueError):
        ch.command("left", 0.01, mode="bogus")


# --- 守护 -------------------------------------------------------------------
def test_open_stops_when_jaw_is_blocked() -> None:
    """张开时卡住（有东西挡着/到机械限位）→ 卸力，目标退回实测。"""
    ch = fast_channel()
    ch.command("left", TRAVEL)
    jammed = Jammed(ch, position=0.005)
    jammed.tick(30)
    state = ch.state("left")
    assert state.phase == "aborted"
    assert "no-follow" in (state.aborted or "")
    assert state.commanded_m == pytest.approx(0.005)  # 卸力：指令 = 实测


def test_effort_aborts_only_in_the_closing_direction() -> None:
    """力矩阈值只约束**闭合方向**（issue #24 / #26）。

    张开时顶着"闭合限位的保持力矩"（真机约 0.19 N·m）是正常现象，不能据此判失败；
    闭合方向在 position 模式下超限仍然是失败（没按预期走到目标）。
    """
    # 张开方向：力矩超限 → 只记录，不中止
    ch = fast_channel()
    ch.command("left", TRAVEL)
    Jammed(ch, position=0.010, effort=0.30).tick(3)
    opening = ch.state("left")
    assert opening.phase != "aborted"
    assert "opening against resistance" in (opening.effort_note or "")

    # 闭合方向：position 模式力矩超限 → 中止 + 卸力
    closing = fast_channel()
    closing.command("left", TRAVEL)
    follower = Follower(closing)
    follower.tick(400)  # 先开到顶
    assert closing.commanded("left") == pytest.approx(TRAVEL, abs=1e-6)
    closing.command("left", 0.0)
    Jammed(closing, position=0.040, effort=0.30).tick(3)
    state = closing.state("left")
    assert state.phase == "aborted"
    assert "effort" in (state.aborted or "")
    assert state.commanded_m == pytest.approx(0.040)  # 卸力


def test_contact_mode_stops_on_contact_and_keeps_preload() -> None:
    ch = fast_channel()
    ch.close("left", min_opening_m=0.0)
    contact_at = 0.012
    jammed = Jammed(ch, position=contact_at)
    jammed.tick(30)
    state = ch.state("left")
    assert state.phase == "contact"
    assert state.contact_m == pytest.approx(contact_at)
    assert state.held is True  # 12 mm 开度像物体而不是空夹
    assert state.commanded_m == pytest.approx(contact_at + ch.limits.preload_m)


def test_contact_preload_is_released_when_effort_exceeds_cap() -> None:
    """预载把力矩顶过上限 → 撤预载，但**仍然是接触**（不是失败）。"""
    ch = fast_channel()
    ch.close("left")
    jammed = Jammed(ch, position=0.010)
    jammed.tick(30)
    assert ch.state("left").phase == "contact"
    jammed.effort = 0.9  # 预载后力矩超限
    jammed.tick(2)
    state = ch.state("left")
    assert state.phase == "contact"          # issue #27：不能变成 aborted
    assert state.held is True
    assert state.preload_released is True
    assert state.contact_m == pytest.approx(0.010)
    assert state.commanded_m == pytest.approx(0.010)  # 预载被撤掉


def test_empty_close_does_not_report_held() -> None:
    """空夹：两指互抵在很小开度，接触也不算"夹到东西"。"""
    ch = fast_channel()
    ch.close("left")
    jammed = Jammed(ch, position=0.003)
    jammed.tick(30)
    state = ch.state("left")
    assert state.phase == "contact"
    assert state.held is False


def test_stale_feedback_freezes_the_ramp() -> None:
    ch = make_channel()
    ch.command("left", TRAVEL)
    for _ in range(20):
        ch.tick(0.0, {"left": GripperFeedback(position_m=0.0, age_s=5.0)}, dt=DT)
    assert ch.commanded("left") == pytest.approx(0.0)
    assert ch.state("left").phase == "stale_feedback"


def test_missing_feedback_freezes_the_ramp() -> None:
    ch = make_channel()
    ch.command("left", TRAVEL)
    for _ in range(20):
        ch.tick(0.0, None, dt=DT)
    assert ch.commanded("left") == pytest.approx(0.0)
    assert ch.state("left").phase == "no_feedback"


# --- 归一化与状态 -----------------------------------------------------------
def test_normalized_maps_to_zero_one() -> None:
    ch = make_channel()
    ch.command("left", TRAVEL)
    Follower(ch).tick(500)
    assert ch.normalized()["left"] == pytest.approx(1.0)
    assert ch.normalized()["right"] == pytest.approx(0.0)


def test_stop_freezes_without_retracting() -> None:
    ch = make_channel()
    ch.command("left", TRAVEL)
    Follower(ch).tick(30)
    before = ch.commanded("left")
    ch.stop("left")
    Follower(ch).tick(30)
    assert ch.commanded("left") == pytest.approx(before)


def test_status_is_json_serialisable() -> None:
    import json

    ch = make_channel()
    ch.command("left", 0.02)
    Follower(ch).tick(5)
    payload = ch.status()
    json.dumps(payload)
    assert set(payload) == {"left", "right"}
    assert payload["left"]["target_m"] == pytest.approx(0.02)


# --- 会话集成 ---------------------------------------------------------------
def test_session_rejects_gripper_without_feedback_and_keeps_it_still() -> None:
    """没有关节反馈时不下发夹爪动作（不闭眼压）。"""
    from dcpolicy.clock import FakeClock

    from service_as_policy.session import MotionSession
    from service_as_policy.types import PoseTarget

    session = MotionSession(
        clock=FakeClock(domain="control"),
        read_state=lambda: None,
        read_pose=lambda: {a: PoseTarget(a, (0.3, 0.0, 0.2), (0.0, 0.0, 0.0, 1.0))
                           for a in ("left", "right")},
        control_period=DT,
    )
    session.arm(confirm=True)
    session.set_gripper("left", 0.03)
    for _ in range(10):
        session.step_joints(session.clock.now())  # 没有关节反馈 → 不推进
    assert session.grippers.commanded("left") == pytest.approx(0.0)


def _pose_only_session():
    from dcpolicy.clock import FakeClock

    from service_as_policy.session import MotionSession
    from service_as_policy.types import PoseTarget

    session = MotionSession(
        clock=FakeClock(domain="control"),
        read_state=lambda: None,
        read_pose=lambda: {a: PoseTarget(a, (0.3, 0.0, 0.2), (0.0, 0.0, 0.0, 1.0))
                           for a in ("left", "right")},
        control_period=DT,
    )
    session.arm(confirm=True)
    return session


def test_session_gripper_command_payload_is_normalized() -> None:
    session = _pose_only_session()
    payload = session.gripper_command()
    assert payload["travel_m"] == pytest.approx(TRAVEL)
    # 没有任何指令、也没有拿到反馈 → 载荷里不能出现这只手（0.0 会把夹爪关死）
    assert payload["positions"] == {}
    session.set_gripper("left", 0.03)
    payload = session.gripper_command()
    # 指令刚下、反馈还没到：斜坡尚未锚定，这一拍仍然不能发（否则就是阶跃）
    assert payload["positions"] == {}


def test_idle_gripper_is_never_pushed_to_zero() -> None:
    """没被指挥过的手不能出现在 /gripper/command 里（0.0 = 闭合）。"""
    session = _pose_only_session()
    session.grippers._arms["left"]._initialized = True
    session.grippers._arms["left"]._anchor_pending = False
    payload = session.gripper_command()
    assert set(payload["positions"]) == {"left"}
    assert 0.0 <= payload["positions"]["left"] <= 1.0


def test_downlink_is_the_topic_the_controller_actually_consumes() -> None:
    """夹爪下行必须发到 ``/gripper/command``（归一化 0..1）。

    运控只在这个话题上收夹爪：``gripper_node`` 订阅它、换算成米后再并进 16 轴帧；
    ``MoveTarget.gripper`` 则被 ``onTarget()`` 忽略（实测过的坑：改走契约字段
    后夹爪根本不动，见 issue #4 复审）。这里钉住配置，防止"回到契约字段"的
    重构再把夹爪改成一条没人消费的路径。
    """
    from pathlib import Path

    import yaml

    root = Path(__file__).resolve().parents[1]
    cfg = yaml.safe_load((root / "config/motion_server.yaml").read_text(encoding="utf-8"))
    assert cfg["motion_server"]["ros__parameters"]["gripper_command_topic"] == "/gripper/command"


# --- issue #27：contact 模式下力矩超限 = 接触证据 ----------------------------
ISSUE27_CAP = 0.220      # 现场配置
ISSUE27_CONTACT = 0.02974  # 停在方块上的实测开度（米/指）
ISSUE27_EFFORT = 0.255   # 阻抗把力矩顶到运控上限附近


def issue27_channel() -> GripperChannel:
    # 语义类用例直接关掉起步宽限，聚焦"力矩超限算不算接触"
    return GripperChannel(
        GripperLimits(effort_cap=ISSUE27_CAP, startup_grace_ticks=0), arms=("left", "right")
    )


def test_contact_mode_effort_saturation_reports_contact_not_failure() -> None:
    """复现 issue #27：夹住了却报 phase=aborted / held=false 的 bug。"""
    ch = issue27_channel()
    ch.close("left")
    # 空气段：正常闭合，力矩很小
    for i in range(5):
        ch.tick(0.0, {"left": GripperFeedback(
            position_m=max(ISSUE27_CONTACT, 0.047 - 0.0002 * (i + 1)), effort=0.05, age_s=0.0)},
            dt=DT)
    # 接触瞬间：位移停住，力矩被顶到上限之上
    for _ in range(6):
        ch.tick(0.0, {"left": GripperFeedback(
            position_m=ISSUE27_CONTACT, effort=ISSUE27_EFFORT, age_s=0.0)}, dt=DT)
    state = ch.state("left")
    assert state.phase == "contact", "contact 模式下力矩超限必须判成接触"
    assert state.held is True
    assert state.contact_m == pytest.approx(ISSUE27_CONTACT)
    assert state.contact_gap_m == pytest.approx(2 * ISSUE27_CONTACT)
    assert "effort" in (state.contact_cause or "")
    assert state.aborted is None
    # 预载被力矩顶掉，但那是正常运行状态
    assert state.preload_released is True
    assert state.commanded_m == pytest.approx(ISSUE27_CONTACT)


def test_position_mode_effort_saturation_still_aborts() -> None:
    """position 模式**闭合方向**力矩超限仍是失败；张开方向不算（issue #24 / #26）。"""
    ch = GripperChannel(GripperLimits(effort_cap=0.22, startup_grace_ticks=0), arms=("left", "right"))
    ch.command("left", 0.047)          # 先开到顶
    for _ in range(2000):
        ch.tick(0.0, {"left": GripperFeedback(position_m=ch.commanded("left"), effort=0.01, age_s=0.0)}, dt=DT)
    ch.command("left", 0.005)          # 再往闭合方向走
    jammed = Jammed(ch, position=0.010, effort=0.9)
    jammed.tick(3)
    state = ch.state("left")
    assert state.phase == "aborted"
    assert state.held is False
    assert "effort" in (state.aborted or "")
    assert state.commanded_m == pytest.approx(0.010)  # 卸力


def test_gripper_only_command_keeps_the_arm_stream_alive() -> None:
    """只动夹爪时臂的目标流也必须继续出帧（否则桥 60 ms 判超时 → SAFE_HOLD，夹爪整段不生效）。"""
    import numpy as np
    from dcpolicy.clock import FakeClock

    from service_as_policy.session import MotionSession
    from service_as_policy.types import PoseTarget

    session = MotionSession(
        clock=FakeClock(domain="control"),
        read_state=lambda: np.zeros(16),
        read_pose=lambda: {a: PoseTarget(a, (0.3, 0.0, 0.2), (0.0, 0.0, 0.0, 1.0))
                           for a in ("left", "right")},
        control_period=DT,
    )
    session.arm(confirm=True)
    session.set_gripper("left", 0.03)
    assert session.step_pose(0.0) is not None  # 没有臂轨迹，但仍在出帧


# --- issue #26：默认阈值按真机标定，且不被正常跟踪滞后误判 -------------------
def test_default_limits_are_the_calibrated_ones() -> None:
    """默认值是 2026-12-02 真机标定过的那组（issue #26）。

    钉住它，避免有人"顺手调回去"：标定前的 10 mm/s + 1.5 mm 会让正常起步就误判被挡。
    """
    limits = GripperLimits()
    assert limits.max_speed_m_s == 0.005
    assert limits.close_speed_m_s == 0.003
    assert limits.contact_lag_m == 0.004
    assert limits.stall_ticks == 8
    assert limits.effort_cap == 0.6      # effort 只是硬兜底（齿轮齿条传动含额外阻力）
    assert limits.held_min_m == 0.004    # 默认 4 mm；PR #13 真机评论的 4.68 mm 未复现，判为误报


class Lagging:
    """真实一点的夹爪：运动中有固定跟踪滞后，停住后会自己追上（阻抗会补上）。"""

    def __init__(self, channel: GripperChannel, *, lag: float, arm: str = "left", effort: float = 0.02):
        self.channel = channel
        self.lag = lag
        self.arm = arm
        self.effort = effort
        self.position = 0.0
        self._last_cmd: float | None = None

    def tick(self, n: int = 1) -> None:
        for _ in range(n):
            cmd = self.channel.commanded(self.arm)
            moving = self._last_cmd is None or abs(cmd - self._last_cmd) > 1e-9
            if moving:
                target = max(0.0, cmd - self.lag)  # 运动中落后一个固定量
            else:
                target = min(cmd, self.position + 0.0005)  # 停住后追上去
            self.position = target
            self._last_cmd = cmd
            self.channel.tick(
                0.0,
                {self.arm: GripperFeedback(position_m=self.position, effort=self.effort, age_s=0.0)},
                dt=DT,
            )


def _run_until_settled(channel: GripperChannel, lagger: Lagging, *, limit: int = 2000) -> str:
    for _ in range(limit):
        lagger.tick()
        phase = channel.state(lagger.arm).phase
        if phase in ("done", "aborted"):
            return phase
    return channel.state(lagger.arm).phase


def test_normal_tracking_lag_does_not_trip_the_default_criterion() -> None:
    """真机在 5 mm/s 下会有 ~1.5~2 mm 的跟踪滞后，默认判据不能把它当"被挡住"。"""
    ch = GripperChannel(GripperLimits(), arms=("left",))
    ch.command("left", TRAVEL)
    lagger = Lagging(ch, lag=0.002)  # 标定前 1.5 mm 的阈值会在这里误报
    phase = _run_until_settled(ch, lagger)
    state = ch.state("left")
    assert phase == "done", f"正常跟踪滞后被误判：{state.aborted}"
    assert state.commanded_m == pytest.approx(TRAVEL, abs=1e-6)


@pytest.mark.parametrize("effort", [0.19, 0.227])  # 0.227 甚至超过 effort_cap=0.22
def test_opening_against_closed_limit_holding_torque_is_not_a_failure(effort: float) -> None:
    """issue #26 的第 2 个原因：顶着闭合限位的保持力矩时，张开必须能走完。"""
    ch = GripperChannel(GripperLimits(), arms=("left",))
    ch.command("left", TRAVEL)  # 从 0（闭合）往全开走
    lagger = Lagging(ch, lag=0.002, effort=effort)
    phase = _run_until_settled(ch, lagger)
    state = ch.state("left")
    assert phase == "done", f"effort={effort} 把张开判死了：{state.aborted}"
    assert state.commanded_m == pytest.approx(TRAVEL, abs=1e-6)
    if effort > GripperLimits().effort_cap:
        # 超过阈值也只在张开方向"记录"，不判失败
        assert "opening against resistance" in (state.effort_note or "")
    else:
        assert state.effort_note is None


def test_blocked_opening_still_aborts_via_the_lag_criterion() -> None:
    """张开方向不靠力矩判失败，但"真被挡住"仍要由滞后判据抓到。"""
    ch = GripperChannel(GripperLimits(), arms=("left",))
    ch.command("left", TRAVEL)
    for _ in range(400):
        ch.tick(0.0, {"left": GripperFeedback(position_m=0.005, effort=0.02, age_s=0.0)}, dt=DT)
        if ch.state("left").phase != "moving":
            break
    state = ch.state("left")
    assert state.phase == "aborted"
    assert "no-follow" in (state.aborted or "")
    assert state.commanded_m == pytest.approx(0.005)  # 卸力


# --- issue #18：起步宽限（前 N 拍不判接触/力矩）-------------------------------
def test_startup_grace_keeps_the_first_ticks_from_aborting() -> None:
    """实机起步有 1~2 拍延迟、effort 也会尖起；宽限期内不能判失败（issue #18）。"""
    limits = GripperLimits()  # 默认 30 拍宽限
    assert limits.startup_grace_ticks == 30
    ch = GripperChannel(limits, arms=("left",))
    ch.command("left", TRAVEL)
    # 前 10 拍：滞后 6 mm（> 4 mm）、effort 0.24（> 0.22），换成没有宽限就是 abort
    for _ in range(10):
        ch.tick(0.0, {"left": GripperFeedback(position_m=0.0, effort=0.24, age_s=0.0)}, dt=DT)
    assert ch.state("left").phase == "moving", ch.state("left").aborted
    # 之后正常跟随 → 走完
    lagging = Lagging(ch, lag=0.002, effort=0.05)
    phase = _run_until_settled(ch, lagging)
    assert phase == "done", ch.state("left").aborted


def test_grace_expires_so_a_real_block_still_aborts() -> None:
    """宽限期过后仍然被挡住 → 必须中止（宽限不是"永不判")。"""
    ch = GripperChannel(GripperLimits(), arms=("left",))
    ch.command("left", TRAVEL)
    for _ in range(120):  # 30 拍宽限 + 足够攒滞后
        ch.tick(0.0, {"left": GripperFeedback(position_m=0.005, effort=0.02, age_s=0.0)}, dt=DT)
        if ch.state("left").phase == "aborted":
            break
    state = ch.state("left")
    assert state.phase == "aborted"
    assert "no-follow" in (state.aborted or "")


# --- 真机复测（2026-12-03，S100 @ 48e6aaa）的两个失败点 ----------------------
def _close_against_hard_stop(ch: GripperChannel, *, stop_m: float, effort: float, arm: str,
                             limit: int = 900) -> Any:
    """假爪子：跟着指令闭合，但会在 ``stop_m`` 处被机械挡住（真机空载终点/物体）。"""
    ch.close(arm)
    for _ in range(limit):
        position = max(stop_m, ch.commanded(arm))
        ch.tick(0.0, {arm: GripperFeedback(position_m=position, effort=effort, age_s=0.0)}, dt=DT)
        phase = ch.state(arm).phase
        if phase in ("contact", "done", "aborted"):
            return ch.state(arm)
    return ch.state(arm)


def test_empty_close_at_the_mechanical_endpoint_is_not_held() -> None:
    """空夹闭合到机械终点（真机实测 ~1.0 mm）不能报 held。

    2026-12-03 S100 复测：空载终点左 1.4 mm / 右 1.0 mm，4 mm 阈值下 held=false 正确。
    注：PR #13 真机评论记录的"右爪 4.68 mm 且 held=true"**未复现**——若 measured 真是 4.68 mm，
    在 4 mm 阈值下 held=true 属按定义的正确行为，故该记录判定为误报（可能爪内有物/记错字段）。
    """
    ch = GripperChannel(GripperLimits(startup_grace_ticks=0), arms=("right",))
    state = _close_against_hard_stop(ch, stop_m=0.00102, effort=0.231, arm="right")
    assert state.phase == "contact"
    assert state.held is False, "空载机械终点不能算夹到东西"


def test_object_close_is_still_held_with_the_calibrated_threshold() -> None:
    """同一阈值下，31 mm 方块（接触 ~29.7 mm/指）必须仍然是 held。"""
    ch = GripperChannel(GripperLimits(startup_grace_ticks=0), arms=("left",))
    state = _close_against_hard_stop(ch, stop_m=0.02974, effort=0.248, arm="left")
    assert state.phase == "contact"
    assert state.held is True
    assert state.contact_gap_m == pytest.approx(2 * 0.02974, abs=1e-6)


def test_stop_freezes_the_gripper_and_rearm_does_not_resume() -> None:
    """B4：stop 后斜坡必须冻结，re-arm 不能自己续跑旧指令。"""
    from dcpolicy.clock import FakeClock

    from service_as_policy.session import MotionSession
    from service_as_policy.types import PoseTarget

    clock = FakeClock(domain="control")
    fake = {"pos": 0.040}  # 假爪子：从 40 mm 开始，逐拍跟随指令（一阶）

    def read_state():
        state = np.zeros(16)
        state[14] = fake["pos"]
        return state

    session = MotionSession(
        clock=clock,
        read_state=read_state,
        read_pose=lambda: {a: PoseTarget(a, (0.3, 0.0, 0.2), (0.0, 0.0, 0.0, 1.0))
                           for a in ("left", "right")},
        control_period=DT,
    )
    session.arm(confirm=True)
    session.set_mode("joints")
    session.close_gripper("left")
    for _ in range(60):
        clock.advance(DT)
        session.step_joints(clock.now())
        fake["pos"] += (session.grippers.commanded("left") - fake["pos"]) * 0.5
    frozen = session.grippers.commanded("left")
    assert frozen < 0.040, "闭合斜坡应当已经开始往下走"

    session.stop()
    assert session.grippers.state("left").phase == "held"
    session.arm(confirm=True)
    for _ in range(60):  # re-arm 后不应继续走
        clock.advance(DT)
        session.step_joints(clock.now())
        fake["pos"] += (session.grippers.commanded("left") - fake["pos"]) * 0.5
    assert session.grippers.commanded("left") == pytest.approx(frozen)
