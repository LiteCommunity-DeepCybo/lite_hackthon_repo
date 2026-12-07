"""规划栈 launch 选择与命名空间隔离（无 ROS，纯逻辑）。

背景（S100 实测）：`move_group.launch.py` 只起 move_group，**不**发布 `/robot_description`；
而 demo 家族会 include `rsp.launch.py`，于是 `/robot_description` 的 publisher 数 1 → 2，
运控的重复发布者守卫会把这一情况判成 FAULT。
"""

from __future__ import annotations

import pytest

from service_as_policy import planner_launch


def test_default_is_move_group_only() -> None:
    argv = planner_launch.build_planner_argv()
    assert argv[:4] == ["ros2", "launch", "lite_moveit2", "move_group.launch.py"]
    assert planner_launch.check_launch_choice("move_group.launch.py") is None


@pytest.mark.parametrize("risky", ["demo_planning.launch.py", "demo.launch.py", "rsp.launch.py"])
def test_demo_launches_are_refused_without_namespace(risky: str) -> None:
    reason = planner_launch.check_launch_choice(risky)
    assert reason is not None
    assert "robot_state_publisher" in reason and "planner_namespace" in reason


@pytest.mark.parametrize("risky", ["demo_planning.launch.py", "demo.launch.py"])
def test_demo_launches_allowed_inside_a_namespace(risky: str) -> None:
    ns = "planner"
    action = planner_launch.action_name_for_namespace(ns)
    assert action == "/planner/move_action"
    assert planner_launch.check_launch_choice(risky, namespace=ns, action_name=action) is None


def test_namespace_requires_matching_action_name() -> None:
    reason = planner_launch.check_launch_choice(
        "move_group.launch.py", namespace="planner", action_name="/move_action"
    )
    assert reason is not None and "/planner/move_action" in reason


@pytest.mark.parametrize("raw,expected", [("planner", "planner"), ("/planner", "planner"),
                                          ("/planner/", "planner"), ("", ""), (None, ""), ("/", "")])
def test_normalise_namespace(raw, expected) -> None:
    assert planner_launch.normalise_namespace(raw) == expected


def test_argv_switches_to_isolated_launch_when_namespaced() -> None:
    argv = planner_launch.build_planner_argv(
        launch_file="demo_planning.launch.py",
        namespace="planner",
        extra_args=["use_rviz:=false"],
    )
    assert argv[:4] == ["ros2", "launch", "lite_mcp_server", "planner_isolated.launch.py"]
    assert "planner_namespace:=planner" in argv
    assert "planner_launch:=demo_planning.launch.py" in argv
    assert "planner_args:=use_rviz:=false" in argv


def test_argv_passes_extra_args_through_when_not_namespaced() -> None:
    argv = planner_launch.build_planner_argv(extra_args=["use_rviz:=false", ""])
    assert argv[-1] == "use_rviz:=false"
    assert "" not in argv


def test_node_imports_planner_launch_at_module_level() -> None:
    """回归：`_build_planner_supervisor` 里用到 planner_launch，必须是模块级导入。

    真机踩过：把它写成 `__init__` 里的局部导入后，supervisor 构造时 NameError，
    节点直接退出（planner_autostart 完全不可用）。
    """
    import ast
    import pathlib as _p

    src = _p.Path("service_as_policy/node.py").read_text()
    tree = ast.parse(src)
    top_imports = {
        alias.name
        for node in tree.body
        if isinstance(node, ast.ImportFrom) and node.module in (None, "", ".")
        for alias in node.names
    }
    assert "planner_launch" in top_imports, "node.py 必须在模块级导入 planner_launch"
