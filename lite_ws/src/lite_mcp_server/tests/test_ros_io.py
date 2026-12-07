"""ROS 侧纯逻辑：参数、缓存、载荷转换（不需要 rclpy）。"""

from __future__ import annotations

from types import SimpleNamespace

import numpy as np
import pytest

from service_as_policy.ros_io import (
    JOINT_NAMES,
    JointStateBuffer,
    RosConfig,
    StatusBuffer,
    move_target_array_to_payload,
    status_json,
)


class FakeNode:
    def __init__(self, overrides: dict | None = None) -> None:
        self.params: dict = {}
        self.overrides = overrides or {}

    def declare_parameter(self, name, default):
        self.params[name] = self.overrides.get(name, default)

    def get_parameter(self, name):
        return SimpleNamespace(value=self.params[name])


def joint_msg(names, positions):
    return SimpleNamespace(name=list(names), position=list(positions), header=SimpleNamespace(stamp=SimpleNamespace(nanosec=1)))


def test_joint_state_buffer_reads_16_and_14() -> None:
    buf = JointStateBuffer()
    assert buf.values() is None

    buf.on_message(joint_msg(JOINT_NAMES, list(range(16))))
    np.testing.assert_allclose(buf.values(), np.arange(16))

    arms = [n for n in JOINT_NAMES if not n.endswith("_gripper")]
    buf.on_message(joint_msg(arms, list(range(14))))
    np.testing.assert_allclose(buf.values(), np.arange(14))


def test_joint_state_buffer_ignores_unknown_names() -> None:
    buf = JointStateBuffer()
    buf.on_message(joint_msg(["foo", "bar"], [1.0, 2.0]))
    assert buf.values() is None


def test_status_buffer_snapshot() -> None:
    buf = StatusBuffer()
    assert buf.snapshot() is None
    buf.on_message(SimpleNamespace(state=5, state_name="RUNNING", bridge_authorized=True))
    assert buf.snapshot()["state_name"] == "RUNNING"


def test_payload_conversion() -> None:
    payload = {
        "targets": [
            {
                "arm": "left",
                "target_type": 0,
                "frame_id": "world_root",
                "joint_positions": [],
                "position": [0.1, 0.2, 0.3],
                "orientation": [0.0, 0.0, 0.0, 1.0],
                "gripper": 0.02,
                "timeout_ms": 60.0,
                "sequence": 7,
            }
        ]
    }
    out = move_target_array_to_payload(payload)
    assert out[0]["arm"] == "left" and out[0]["sequence"] == 7
    assert '"armed"' in status_json({"armed": True})


def test_ros_config_defaults() -> None:
    node = FakeNode()
    cfg = RosConfig.from_node(node)
    assert cfg.pose_frame == "world_root"
    assert cfg.joint_mode == "arms_grippers"
    assert cfg.rate_hz == 30.0
    assert cfg.plan_groups == {"left": "left_arm", "right": "right_arm"}
    assert cfg.tip_frames["left"] == "left_gripper_tip_middle_link"


def test_ros_config_rejects_arms_mode() -> None:
    node = FakeNode({"joint_mode": "arms"})
    with pytest.raises(ValueError, match="arms_grippers"):
        RosConfig.from_node(node)
