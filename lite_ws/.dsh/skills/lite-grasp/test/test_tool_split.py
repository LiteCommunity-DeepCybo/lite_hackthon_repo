"""工具面拆分（2026-11-23）：运动原语默认标 deprecated，LITE_GRASP_HIDE_MOTION=1 时不注册。

用子进程跑：模块级按 env 计算可见工具，同一进程改 env 测不出来。
"""
import json
import os
import subprocess

HERE = os.path.dirname(os.path.abspath(__file__))
PROBE = os.path.join(HERE, "_split_probe.py")
MOTION = ("grasp_move_pose", "grasp_move_relative", "grasp_move_joint", "grasp_gripper")


def _probe(hide: bool):
    env = dict(os.environ)
    if hide:
        env["LITE_GRASP_HIDE_MOTION"] = "1"
    else:
        env.pop("LITE_GRASP_HIDE_MOTION", None)
    cmd = ("source /opt/ros/jazzy/setup.bash >/dev/null; "
           "source /root/lite_ws/install/setup.bash >/dev/null; "
           "export PYTHONPATH=/root/lite_grasp_agent:$PYTHONPATH; "
           f"/usr/bin/python3 {PROBE}")
    r = subprocess.run(["bash", "-c", cmd], capture_output=True, text=True, env=env, timeout=240)
    assert r.returncode == 0, (r.stdout[-600:], r.stderr[-900:])
    return json.loads(r.stdout.strip().splitlines()[-1])


def test_default_keeps_motion_but_marks_deprecated():
    d = _probe(hide=False)
    for n in MOTION:
        assert n in d["names"], f"{n} 默认应保留（兼容）"
        assert d["motion_descs"][n].startswith("[已迁移]"), f"{n} 描述应带迁移前缀"


def test_hide_env_removes_motion_primitives():
    d = _probe(hide=True)
    for n in MOTION:
        assert n not in d["names"], f"{n} 在 HIDE 模式下不应注册"


def test_skill_tools_survive_both_modes():
    keep = ("grasp_target", "grasp_execute", "grasp_place",
            "grasp_stack_up", "grasp_stack_down", "grasp_gripper")
    d1, d2 = _probe(False), _probe(True)
    for n in keep[:-1]:          # grasp_gripper 属于运动原语，会被隐藏
        assert n in d1["names"] and n in d2["names"], f"{n} 应始终存在"
    assert "grasp_gripper" in d1["names"] and "grasp_gripper" not in d2["names"]
