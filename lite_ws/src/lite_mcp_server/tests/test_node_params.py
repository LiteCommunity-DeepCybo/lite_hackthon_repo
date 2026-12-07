"""静态审计：节点里"读的参数"必须"声明过"，且夹爪默认值只有一份。

2026-12-02 真机（PR #13 评论）：``_gripper_limits()`` 读了 ``gripper_startup_grace_ticks``
但 ``declare_parameter`` 里没有它 → 节点启动即抛 ``ParameterNotDeclaredException``，
MCP 端口根本不监听；同时节点声明里的默认值还是旧的，而 ``config/motion_server.yaml``
是新标定值（``ros2 run`` 不加载 YAML）→ 标定值等于没生效。

这两类问题都是"同一件事写在两个地方"造成的，所以这里用 AST 把它们钉住：
1. 消费集合 ⊆ 声明集合（node.py 自己 + RosConfig.from_node）；
2. 夹爪默认值只有 ``GripperLimits`` 一处来源，YAML 必须与它一致。
"""

from __future__ import annotations

import ast
import dataclasses
import pathlib

import pytest

from service_as_policy.gripper import GripperLimits

ROOT = pathlib.Path(__file__).resolve().parents[1]
NODE = ROOT / "service_as_policy" / "node.py"
ROS_IO = ROOT / "service_as_policy" / "ros_io.py"
YAML = ROOT / "config" / "motion_server.yaml"


#: 名字带 ``gripper_`` 但不属于 ``GripperLimits`` 的参数：
#: ``gripper_command_topic`` 是下行话题名；``gripper_m_s`` 是**臂轨迹**里夹爪维度的限速
#: （属于 ``SpeedLimits``/``joint_duration``，与夹爪守护无关）。
NOT_LIMIT_PARAMS = {"gripper_command_topic", "gripper_m_s"}


def _calls(tree: ast.AST, attr: str) -> list[ast.Call]:
    out = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Call):
            func = node.func
            name = func.attr if isinstance(func, ast.Attribute) else getattr(func, "id", "")
            if name == attr:
                out.append(node)
    return out


def _declared() -> dict[str, ast.expr | None]:
    """所有 declare_parameter(name, default) → {name: default 表达式}。"""
    found: dict[str, ast.expr | None] = {}
    for path in (NODE, ROS_IO):
        tree = ast.parse(path.read_text())
        for call in _calls(tree, "declare_parameter"):
            if not call.args or not isinstance(call.args[0], ast.Constant):
                continue
            found[call.args[0].value] = call.args[1] if len(call.args) > 1 else None
    return found


def _consumed() -> dict[str, list[int]]:
    """所有 get_parameter("x") / g("x") → {name: [行号...]}。"""
    found: dict[str, list[int]] = {}
    for path in (NODE, ROS_IO):
        tree = ast.parse(path.read_text())
        for call in _calls(tree, "get_parameter") + _calls(tree, "g"):
            if not call.args or not isinstance(call.args[0], ast.Constant):
                continue
            found.setdefault(call.args[0].value, []).append(call.lineno)
    return found


def test_every_consumed_parameter_is_declared() -> None:
    declared = set(_declared())
    consumed = _consumed()
    missing = {name: lines for name, lines in consumed.items() if name not in declared}
    assert not missing, (
        "这些参数被读取但没有 declare_parameter（启动即 ParameterNotDeclaredException）：\n"
        + "\n".join(f"  {name} @ node.py:{lines}" for name, lines in sorted(missing.items()))
    )


def test_gripper_parameters_are_all_consumed_and_declared() -> None:
    """README/文档里列的夹爪参数必须真的被消费——避免"写了参数但没人读"。"""
    declared = _declared()
    for name in (
        "gripper_travel_m",
        "gripper_max_speed_m_s",
        "gripper_close_speed_m_s",
        "gripper_max_accel_m_s2",
        "gripper_contact_lag_m",
        "gripper_stall_ticks",
        "gripper_startup_grace_ticks",
        "gripper_effort_cap",
        "gripper_preload_m",
        "gripper_feedback_max_age_s",
    ):
        assert name in declared, f"{name} 没有 declare_parameter"
        assert name in _consumed(), f"{name} 声明了但没有任何地方读取"


def test_node_gripper_defaults_come_from_gripper_limits() -> None:
    """节点声明默认值必须直接引用 ``defaults.<field>``，不允许再写一份字面量。

    这是本次真机阻塞的根因：config 里改了标定值，节点声明里还是旧字面量，
    而 ``ros2 run`` 不加载 YAML，于是标准启动路径跑的还是旧值。
    """
    tree = ast.parse(NODE.read_text())
    literal_defaults: list[str] = []
    for call in _calls(tree, "declare_parameter"):
        if not call.args or not isinstance(call.args[0], ast.Constant):
            continue
        name = call.args[0].value
        if not name.startswith("gripper_") or name in NOT_LIMIT_PARAMS:
            continue
        default = call.args[1] if len(call.args) > 1 else None
        if not (isinstance(default, ast.Attribute) and isinstance(default.value, ast.Name)
                and default.value.id == "defaults"):
            literal_defaults.append(f"{name} @ node.py:{call.lineno}")
    assert not literal_defaults, (
        "夹爪参数默认值必须写成 defaults.<field>（来自 GripperLimits），"
        "不要再写字面量：\n" + "\n".join(f"  {item}" for item in literal_defaults)
    )


def test_node_default_field_names_match_gripper_limits() -> None:
    tree = ast.parse(NODE.read_text())
    fields = {f.name for f in dataclasses.fields(GripperLimits)}
    bad: list[str] = []
    for call in _calls(tree, "declare_parameter"):
        if not call.args or not isinstance(call.args[0], ast.Constant):
            continue
        name = call.args[0].value
        if not name.startswith("gripper_") or name in NOT_LIMIT_PARAMS:
            continue
        default = call.args[1] if len(call.args) > 1 else None
        field = default.attr if isinstance(default, ast.Attribute) else None
        if field not in fields:
            bad.append(f"{name} -> defaults.{field}")
    assert not bad, "这些声明引用了 GripperLimits 里不存在的字段：\n" + "\n".join(bad)


def test_yaml_gripper_values_match_the_single_source() -> None:
    """``config/motion_server.yaml`` 里的夹爪值必须与 ``GripperLimits`` 一致。

    YAML 是"用 launch 起时才生效的覆盖层"，它和 dataclass 不一致会让人以为改了就生效。
    """
    yaml = pytest.importorskip("yaml")
    data = yaml.safe_load(YAML.read_text(encoding="utf-8"))
    params = data["motion_server"]["ros__parameters"]
    limits = GripperLimits()
    mismatched = []
    for field in dataclasses.fields(GripperLimits):
        key = f"gripper_{field.name}"
        if key not in params:
            continue
        if params[key] != getattr(limits, field.name):
            mismatched.append(f"{key}: yaml={params[key]} limits={getattr(limits, field.name)}")
    assert not mismatched, "YAML 与 GripperLimits 不一致：\n" + "\n".join(mismatched)


def test_startup_grace_is_declared_with_the_calibrated_default() -> None:
    """本次阻塞的直接回归：grace 参数必须声明，且默认值 = 30。"""
    tree = ast.parse(NODE.read_text())
    declared = {
        call.args[0].value: call.args[1]
        for call in _calls(tree, "declare_parameter")
        if call.args and isinstance(call.args[0], ast.Constant) and len(call.args) > 1
    }
    node = declared.get("gripper_startup_grace_ticks")
    assert node is not None, "gripper_startup_grace_ticks 没有声明（节点会起不来）"
    assert isinstance(node, ast.Attribute) and node.attr == "startup_grace_ticks"
    assert GripperLimits().startup_grace_ticks == 30
