"""Lite 具体实现：契约顺序/单位、相机配置、限位告警、运控 sink。"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from dcpolicy.clock import FakeClock
from dcpolicy.conformance import SinkConformance, observation_schema_for
from dcpolicy.schema import ActionSchema, AxisKind, Dim
from dcpolicy.types import ActionPacket, Observation, SourceRef
from integrations.lite_camera import build_camera_specs, load_camera_selection, load_camera_spec
from integrations.lite_limits import JointBounds, LimitWatchHook, load_joint_bounds_urdf
from integrations.lite_move_controller import (
    ARM_JOINT_COUNT,
    TARGET_JOINTS,
    TARGET_POSE,
    MoveControllerSink,
    pose_schema,
)
from integrations.lite_schema import build_schemas, load_robot_profile

LITE_PROFILE = Path.home() / ".dsh-ros2" / "robots" / "lite.yaml"

OPENPI_JOINT_NAMES = (
    "left_shoulder_pitch",
    "left_shoulder_roll",
    "left_shoulder_yaw",
    "left_elbow_pitch",
    "left_wrist_yaw",
    "left_wrist_roll",
    "left_wrist_pitch",
    "right_shoulder_pitch",
    "right_shoulder_roll",
    "right_shoulder_yaw",
    "right_elbow_pitch",
    "right_wrist_yaw",
    "right_wrist_roll",
    "right_wrist_pitch",
    "left_gripper",
    "right_gripper",
)

JOINTS = tuple(f"j{i}" for i in range(ARM_JOINT_COUNT))


def joint_schema() -> ActionSchema:
    dims = []
    for arm in ("left", "right"):
        dims.extend(Dim(f"{arm}_{name}") for name in JOINTS)
    dims.extend(
        [
            Dim("left_gripper", AxisKind.GRIPPER, "m"),
            Dim("right_gripper", AxisKind.GRIPPER, "m"),
        ]
    )
    return ActionSchema(dims=tuple(dims), frame="joints", control_period=1 / 30)


def joint_packet(schema: ActionSchema, *, fill: float = 0.1, gripper: float = 0.02) -> ActionPacket:
    values = np.full(schema.ndim, fill)
    for i, dim in enumerate(schema.dims):
        if dim.kind is AxisKind.GRIPPER:
            values[i] = gripper
    return ActionPacket(values=values, schema=schema, t_predict=0.0, source=SourceRef("model", "test"))


def build_sink(published: list, **kwargs) -> tuple[MoveControllerSink, FakeClock]:
    clock = FakeClock(domain="control")
    schema = kwargs.pop("schema", joint_schema())
    obs_schema = kwargs.pop("obs_schema", None)
    sink = MoveControllerSink(
        schema,
        clock=clock,
        publish=published.append,
        read_state=lambda: np.zeros(obs_schema.ndim if obs_schema else schema.ndim),
        obs_schema=obs_schema,
        **kwargs,
    )
    return sink, clock


# --- 契约 -------------------------------------------------------------------
@pytest.mark.skipif(not LITE_PROFILE.is_file(), reason="本机没有 Prime Lite profile")
def test_schema_matches_training_order_and_si_units() -> None:
    build = build_schemas(load_robot_profile(LITE_PROFILE))
    assert build.action.names == OPENPI_JOINT_NAMES
    assert build.action.ndim == 16
    assert build.action.dim("left_elbow_pitch").unit == "rad"
    assert build.action.dim("left_gripper").unit == "m", "夹爪必须是米，不做归一化"
    assert build.action.control_period == pytest.approx(1 / 30)
    assert len(build.missing_limits) == 14


def test_missing_limits_are_reported_and_strict_mode_fails() -> None:
    profile = {
        "joints": [
            {"name": f"{side}_{suffix}", "type": "revolute"}
            for side in ("left", "right")
            for suffix in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow_pitch",
                           "wrist_yaw", "wrist_roll", "wrist_pitch")
        ]
    }
    build = build_schemas(profile)
    assert build.action.ndim == 14
    assert not build.complete
    with pytest.raises(Exception, match="限位"):
        build_schemas(profile, strict_limits=True)


# --- 运控 sink --------------------------------------------------------------
def test_joint_packet_becomes_two_arm_targets_in_metres() -> None:
    published: list = []
    sink, _ = build_sink(published)
    assert not sink.send(joint_packet(sink.schema)).rejected
    left, right = published[0]["targets"]
    assert left["target_type"] == TARGET_JOINTS
    assert len(left["joint_positions"]) == ARM_JOINT_COUNT
    assert left["gripper"] == pytest.approx(0.02), "夹爪原样下发（米）"


def test_normalized_gripper_is_rejected_at_construction() -> None:
    schema = ActionSchema(
        dims=tuple([Dim(f"left_{n}") for n in JOINTS] + [Dim("left_gripper", AxisKind.GRIPPER, "normalized")]),
    )
    with pytest.raises(ValueError, match="米"):
        MoveControllerSink(
            schema,
            clock=FakeClock(),
            publish=lambda payload: None,
            read_state=lambda: np.zeros(schema.ndim),
        )


def test_pose_and_joint_use_separate_channels() -> None:
    pose_out: list = []
    joint_out: list = []
    clock = FakeClock()
    joint = joint_schema()
    sink = MoveControllerSink(
        joint,
        clock=clock,
        publish_pose=pose_out.append,
        publish_joints=joint_out.append,
        read_state=lambda: np.zeros(joint.ndim),
    )
    sink.send(joint_packet(joint))
    assert len(joint_out) == 1 and not pose_out

    pose = pose_schema("left")
    sink.send(
        ActionPacket(
            values=np.array([0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 1.0]),
            schema=pose,
            t_predict=0.0,
            source=SourceRef("teleop", "vr"),
        )
    )
    assert len(pose_out) == 1 and pose_out[0]["targets"][0]["target_type"] == TARGET_POSE


def test_sequence_and_timeout_chain() -> None:
    published: list = []
    sink, _ = build_sink(published, timeout_ms=60.0)
    sink.send(joint_packet(sink.schema))
    sink.send(joint_packet(sink.schema))
    assert [p["targets"][0]["sequence"] for p in published] == [1, 2]
    assert published[0]["targets"][0]["timeout_ms"] == 60.0
    with pytest.raises(ValueError, match="200"):
        build_sink([], timeout_ms=300.0)


def test_non_unit_quaternion_is_not_published() -> None:
    published: list = []
    pose = pose_schema("left")
    sink, _ = build_sink(published, schema=pose, obs_schema=observation_schema_for(joint_schema()))
    applied = sink.send(
        ActionPacket(
            values=np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.5]),
            schema=pose,
            t_predict=0.0,
            source=SourceRef("teleop", "vr"),
        )
    )
    assert applied.rejected and published == []


def test_feedback_marks_hold_on_fault_or_preemption() -> None:
    from integrations.lite_move_controller import feedback_from_move_status

    status = {
        "state": 5,
        "state_name": "RUNNING",
        "bridge_authorized": True,
        "arms": ["left", "right"],
        "ik_residual_pos": [0.0, 0.002],
        "ik_residual_rot": [0.0, 0.01],
        "frames_rejected": 0,
        "limit_clamped": 3,
    }
    ok = feedback_from_move_status(status, 1.0)
    assert ok.state == "RUNNING" and not ok.should_hold
    assert ok.residuals["right"] == (0.002, 0.01)
    assert ok.counters["limit_clamped"] == 3
    assert feedback_from_move_status({**status, "state": 8, "state_name": "FAULT"}, 1.0).should_hold
    assert feedback_from_move_status({**status, "bridge_authorized": False}, 1.0).should_hold


# --- 相机 -------------------------------------------------------------------
def test_camera_spec_from_usb_cam_params(tmp_path: Path) -> None:
    params = tmp_path / "params.yaml"
    params.write_text(
        "/**:\n  ros__parameters:\n    image_width: 1280\n    image_height: 720\n"
        "    frame_id: camera\n    publish_raw: false\n",
        encoding="utf-8",
    )
    spec = load_camera_spec(params, name="head")
    assert (spec.width, spec.height) == (1280, 720)
    assert spec.encoding == "jpeg" and spec.frame_id == "camera"

    selection = tmp_path / "camera_selection.yaml"
    selection.write_text(
        "camera_selector:\n  ros__parameters:\n"
        "    head_namespace: /deepcybo/lite/camera/head\n"
        "    wrist_left_namespace: /deepcybo/lite/camera/wrist_left\n",
        encoding="utf-8",
    )
    roles = load_camera_selection(selection)
    assert roles["head"].endswith("/head")
    specs = build_camera_specs({"head": params, "wrist_left": params})
    assert [s.name for s in specs] == ["head", "wrist_left"]


# --- 限位告警（只告警）-----------------------------------------------------
def test_limit_hook_warns_but_never_mutates() -> None:
    bounds = {f"left_{n}": JointBounds(f"left_{n}", -1.0, 1.0) for n in JOINTS}
    hook = LimitWatchHook(bounds, tolerance=0.05)
    schema = ActionSchema(dims=tuple(Dim(f"left_{n}") for n in JOINTS))
    packet = ActionPacket(
        values=np.array([2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        schema=schema,
        t_predict=0.0,
        source=SourceRef("model", "t"),
    )
    warnings = hook.check_action(packet)
    assert warnings and "越界" in warnings[0]
    np.testing.assert_array_equal(packet.values[[0]], [2.0]), "钩子不得修改动作"

    obs = Observation(state=np.zeros(schema.ndim), schema=observation_schema_for(schema), t_capture=0.0)
    assert hook.check_observation(obs) == ()
    inside = ActionPacket(
        values=np.array([1.04, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        schema=schema,
        t_predict=0.0,
        source=SourceRef("model", "t"),
    )
    assert hook.check_action(inside) == (), "标定残差容差内不应告警"


def test_joint_bounds_from_urdf(tmp_path: Path) -> None:
    urdf = tmp_path / "lite.urdf"
    urdf.write_text(
        '<robot name="lite"><joint name="left_elbow_pitch" type="revolute">'
        '<limit lower="-2.0" upper="1.5" effort="7" velocity="3"/></joint>'
        '<joint name="left_gripper" type="prismatic">'
        '<limit lower="0" upper="0.047" effort="1" velocity="0.1"/></joint>'
        '<joint name="fixed_joint" type="fixed"/></robot>',
        encoding="utf-8",
    )
    bounds = load_joint_bounds_urdf(urdf)
    assert bounds["left_elbow_pitch"].upper == 1.5
    assert bounds["left_gripper"].span == pytest.approx(0.047)
    assert "fixed_joint" not in bounds


# --- 契约套件 ---------------------------------------------------------------
class TestMoveControllerSinkConformance(SinkConformance):
    def make_sink(self):
        clock = FakeClock()
        schema = ActionSchema(dims=tuple(Dim(f"left_{n}") for n in JOINTS))
        sink = MoveControllerSink(
            schema,
            clock=clock,
            publish=lambda payload: None,
            read_state=lambda: np.zeros(schema.ndim),
        )
        return sink, clock


# --- 下游入口契约（与 Lite_move_controller 逐条对齐）------------------------
def test_topic_and_service_constants_match_the_controller() -> None:
    from integrations import lite_move_controller as lmc

    # 这些字符串是下游唯一入口；改名必须在两边同时改，所以用测试钉死
    assert lmc.TOPIC_TASK_TARGET == "/lite_move_controller/task_target"
    assert lmc.TOPIC_JOINT_TARGET == "/lite_move_controller/joint_target"
    assert lmc.TOPIC_STATUS == "/lite_move_controller/status"
    assert lmc.TOPIC_EE_RESIDUAL == "/lite_move_controller/ee_residual"
    assert lmc.SERVICE_ENABLE == "/lite_move_controller/enable"
    assert lmc.SERVICE_DISABLE == "/lite_move_controller/disable"
    assert lmc.JOINT_MODES == ("arms", "arms_grippers")


def test_joint_mode_is_inferred_from_schema() -> None:
    published: list = []
    sink16, _ = build_sink(published)
    assert sink16.joint_mode == "arms_grippers"

    arms_only = ActionSchema(dims=tuple(Dim(f"{arm}_{n}") for arm in ("left", "right") for n in JOINTS))
    sink14 = MoveControllerSink(
        arms_only,
        clock=FakeClock(),
        publish=lambda payload: None,
        read_state=lambda: np.zeros(arms_only.ndim),
    )
    assert sink14.joint_mode == "arms"


def test_gripper_schema_with_arms_mode_is_rejected() -> None:
    """canonical 14 时夹爪会被运控层整段跳过：必须启动期报错，不能静默。"""
    schema = joint_schema()
    with pytest.raises(ValueError, match="arms_grippers"):
        MoveControllerSink(
            schema,
            clock=FakeClock(),
            publish=lambda payload: None,
            read_state=lambda: np.zeros(schema.ndim),
            joint_mode="arms",
        )


def test_arms_mode_has_no_gripper_field() -> None:
    published: list = []
    schema = ActionSchema(dims=tuple(Dim(f"{arm}_{n}") for arm in ("left", "right") for n in JOINTS))
    sink = MoveControllerSink(
        schema,
        clock=FakeClock(),
        publish=published.append,
        read_state=lambda: np.zeros(schema.ndim),
    )
    sink.send(joint_packet(schema))
    assert all(t["gripper"] is None for t in published[0]["targets"])


def test_frame_id_must_be_configured() -> None:
    schema = joint_schema()
    with pytest.raises(ValueError, match="frame_id"):
        MoveControllerSink(
            schema,
            clock=FakeClock(),
            publish=lambda payload: None,
            read_state=lambda: np.zeros(schema.ndim),
            frame_id="",
        )


def test_each_arm_gets_exactly_seven_joints() -> None:
    """运控层按 ``arm->joints.size()``（=7）校验长度，多一个都会被丢。"""
    published: list = []
    sink, _ = build_sink(published)
    sink.send(joint_packet(sink.schema))
    for target in published[0]["targets"]:
        assert len(target["joint_positions"]) == ARM_JOINT_COUNT == 7


# --- 位姿模式带夹爪（agent 服务需要：走到位 + 合爪）--------------------------
def test_pose_target_can_carry_gripper_via_meta() -> None:
    from dcpolicy.types import ActionPacket

    published: list = []
    pose = pose_schema("left")
    obs_schema = observation_schema_for(joint_schema())
    sink, _ = build_sink(published, schema=pose, obs_schema=obs_schema, joint_mode="arms_grippers")
    packet = ActionPacket(
        values=np.array([0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 1.0]),
        schema=pose,
        t_predict=0.0,
        source=SourceRef("agent", "mcp"),
        meta={"gripper": 0.02},
    )
    assert not sink.send(packet).rejected
    assert published[0]["targets"][0]["gripper"] == pytest.approx(0.02)


def test_pose_gripper_requires_arms_grippers_mode() -> None:
    from dcpolicy.types import ActionPacket

    published: list = []
    joint = ActionSchema(dims=tuple(Dim(f"{arm}_{n}") for arm in ("left", "right") for n in JOINTS))
    sink = MoveControllerSink(
        joint,
        clock=FakeClock(),
        publish=published.append,
        read_state=lambda: np.zeros(joint.ndim),
        joint_mode="arms",
    )
    packet = ActionPacket(
        values=np.zeros(joint.ndim),
        schema=joint,
        t_predict=0.0,
        source=SourceRef("model", "t"),
        meta={"gripper": 0.02},
    )
    applied = sink.send(packet)
    assert applied.rejected and "arms_grippers" in (applied.dropped or "")
