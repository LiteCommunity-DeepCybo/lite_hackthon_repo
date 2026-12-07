"""规划栈的 launch 选择与命名空间隔离。

## 为什么需要这个模块

`move_group.launch.py` 只起 ``move_group`` 一个节点，**不发布** ``/robot_description``
（S100 实测：只有 move_group 时该话题 publisher 数 = 0）。但 MoveIt 的 demo 家族
（``demo_planning.launch.py`` / ``demo.launch.py``）会额外 include ``rsp.launch.py``，
于是**第二个** ``robot_state_publisher`` 出现，``/robot_description`` 的 publisher 数变成 2
（实测：1 → 2，两个 endpoint 都叫 ``robot_state_publisher``）。

运控（``lite_move_controller``）有一道"重复发布者"守卫，会把这种情况判成 FAULT。所以：

1. **默认**只允许拉起只含 ``move_group`` 的 launch（默认 ``move_group.launch.py``）；
2. 确实需要 demo 家族时，用 **namespace 隔离**：节点落到 ``/planner`` 下，
   它的 ``/robot_description`` 就变成 ``/planner/robot_description``，不再与根命名空间冲突，
   同时动作服务变成 ``/planner/move_action``（本模块负责把 action 名同步过去）。
"""

from __future__ import annotations

from typing import Iterable

#: 已知会额外拉起 robot_state_publisher 的 launch（会让 /robot_description 出现第二个发布者）
LAUNCHES_WITH_RSP = (
    "demo_planning.launch.py",
    "demo.launch.py",
    "rsp.launch.py",
)

DEFAULT_LAUNCH_PACKAGE = "lite_moveit2"
DEFAULT_LAUNCH_FILE = "move_group.launch.py"
DEFAULT_ACTION = "/move_action"


def normalise_namespace(namespace: str | None) -> str:
    """``'planner'`` / ``'/planner'`` → ``'planner'``；空或 ``'/'`` → ``''``（不隔离）。"""
    ns = str(namespace or "").strip().strip("/")
    return ns


def namespace_hint(launch_file: str) -> str:
    """给报错用的建议命令。"""
    ns = "planner"
    return (
        f"把规划栈放进命名空间即可隔离，例如 "
        f"-p planner_namespace:={ns}（动作服务会变成 /{ns}/move_action，本节点会自动跟随）"
    )


def check_launch_choice(
    launch_file: str,
    *,
    namespace: str | None = None,
    action_name: str = DEFAULT_ACTION,
) -> str | None:
    """检查"这个 launch + 这个 namespace + 这个 action 名"组合是否会踩到重复发布者。

    返回 ``None`` = 可以拉起；返回字符串 = 拒绝理由（给 agent/操作员读）。
    """
    file_name = str(launch_file or "").strip()
    ns = normalise_namespace(namespace)
    if ns:
        # 隔离后 rsp 的 /robot_description 变成 /<ns>/robot_description，与根隔离
        expected = f"/{ns}{DEFAULT_ACTION}"
        if str(action_name).rstrip("/") != expected:
            return (
                f"planner_namespace={ns!r} 时动作服务在 {expected}，"
                f"但 move_action={action_name!r}；两者必须一致（否则规划请求发不出去）"
            )
        return None
    for risky in LAUNCHES_WITH_RSP:
        if file_name == risky:
            return (
                f"{file_name} 会额外拉起 robot_state_publisher，让 /robot_description 出现第二个"
                f"发布者，运控的重复发布者守卫会因此进 FAULT。{namespace_hint(file_name)}；"
                f"若确认要用它，请设置 planner_allow_duplicate_rsp:=true 显式接受风险"
            )
    return None


def build_planner_argv(
    *,
    launch_package: str = DEFAULT_LAUNCH_PACKAGE,
    launch_file: str = DEFAULT_LAUNCH_FILE,
    namespace: str | None = None,
    extra_args: Iterable[str] = (),
    host_package: str = "lite_mcp_server",
) -> list[str]:
    """构造 ``ros2 launch`` 参数列表。

    * 无 namespace：直接拉 ``<launch_package> <launch_file>``；
    * 有 namespace：改拉本包的 ``planner_isolated.launch.py``，由它把规划栈包进
      ``PushRosNamespace(<ns>)``，并在 launch 参数里透传原始 package/file/args。
    """
    args = [str(a) for a in extra_args if str(a)]
    ns = normalise_namespace(namespace)
    if not ns:
        return ["ros2", "launch", launch_package, launch_file, *args]
    return [
        "ros2", "launch", host_package, "planner_isolated.launch.py",
        f"planner_namespace:={ns}",
        f"planner_package:={launch_package}",
        f"planner_launch:={launch_file}",
        f"planner_args:={' '.join(args)}" if args else "planner_args:=",
    ]


def action_name_for_namespace(namespace: str | None, action_name: str = DEFAULT_ACTION) -> str:
    ns = normalise_namespace(namespace)
    return f"/{ns}{DEFAULT_ACTION}" if ns else action_name
