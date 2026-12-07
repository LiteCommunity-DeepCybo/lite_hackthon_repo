"""测试夹具：一条被 arm 的 session（假时钟 + 假位姿/关节反馈）。"""

from __future__ import annotations

import numpy as np
import pytest

from dcpolicy.clock import FakeClock

from service_as_policy.session import MotionSession
from service_as_policy.types import PoseTarget

ARM_NAMES = ("left", "right")
HOME_POSE = ((0.30, 0.00, 0.20), (0.0, 0.0, 0.0, 1.0))


def make_read_pose(position=HOME_POSE[0], orientation=HOME_POSE[1]):
    def read_pose():
        return {arm: PoseTarget(arm, position, orientation) for arm in ARM_NAMES}

    return read_pose


@pytest.fixture()
def session_env():
    clock = FakeClock(domain="control")
    state = np.zeros(16)
    session = MotionSession(
        clock=clock,
        read_state=lambda: state,
        read_pose=make_read_pose(),
        control_period=1 / 30,
    )
    session.arm(confirm=True)
    return session, clock, state
