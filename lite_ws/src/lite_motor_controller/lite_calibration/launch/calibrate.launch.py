# Copyright (c) 2026
# Licensed under the Apache License, Version 2.0

"""标定用 bringup：硬件栈以**恒等/探针标定**启动，标定器在另一个终端跑。

===========================================================================
为什么标定必须"清掉旧标定"
===========================================================================

标定要测的是"电机原始读数 raw"。而驱动在加载了标定文件后，/joint_states
里发布的是

        q = direction × (raw − homing_offset_旧)

若带着旧标定去标定，求解时会把 homing_offset_旧 **再叠加一次**，
越标越偏。故本 launch 给臂关节传 calibration_file:=''（恒等映射）：

        q = direction × raw      ⇒      raw = direction × q

标定器据此从 /joint_states 还原 raw（见 calibration.raw_from_joint）。

⚠️ 夹爪是例外：它的关节值是"米制开度"（`interface_type=gripper_opening`），
   恒等端点 `0..1 rad` 会在约 57° 后把原始位置 clamp 掉、反推不出来。
   所以 `mode:=arms_grippers` 时本 launch 会生成一份**只含夹爪**的探针
   标定文件（±100 rad）、只把夹爪端点交给驱动；臂关节仍无条目 → 恒等。

===========================================================================
用法（两个终端）
===========================================================================

终端 1（**默认带夹爪**：mode:=arms_grippers → 16 关节 + 夹爪探针）：
    ros2 launch lite_calibration calibrate.launch.py

    没有夹爪的机器必须显式传 mode:=arms（14 关节；否则驱动会去使能
    不存在的 id 18/28，整块硬件 activate 失败）。

终端 2（需要 stdin，故不放在 launch 里）：
    ros2 run lite_calibration calibrate \\
        --output src/lite_calibration/config/calibration.yaml

⚠️ 本 launch 传 enable_on_activate:=false：驱动**不发使能帧**，电机保持
   自由，人可以用手扳动关节扫行程。若不传（默认 true），电机带电锁死，
   扫不动行程 —— 标定会永远停在"等待采样"。

📌 不使能**不等于**读不到姿态：电机是响应式上报，而驱动的 write() 每拍
   仍无条件发 MIT 运控帧 → 电机照常回类型 2 状态帧 → /joint_states 一直
   有数据。实测 14 关节 / 601 样本每关节 / 无 RX 超时。
   （驱动里"不使能则无反馈帧"的旧注释是错的，已订正。）
"""

import os
import tempfile

import yaml

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def _hint(context, *args, **kwargs):
    """打印在另一个终端要跑的命令（标定器需要 stdin）。"""
    output = LaunchConfiguration('output').perform(context)
    mode = LaunchConfiguration('mode').perform(context)
    grippers = (mode == 'arms_grippers')
    lines = [
        LogInfo(msg=''),
        LogInfo(msg='=' * 62),
    ]
    if grippers:
        lines.append(LogInfo(msg='  硬件栈已启动（**夹爪探针**标定，未使能电机）。'))
        lines.append(LogInfo(msg='  · 臂关节：恒等标定（同往常）'))
        lines.append(LogInfo(msg='  · 夹爪  ：挂了 ±100 rad 的探针端点，'))
        lines.append(LogInfo(msg='            这样驱动不会 clamp，原始位置可反推'))
    else:
        lines.append(LogInfo(msg='  硬件栈已启动（恒等标定，未使能电机）。'))
        lines.append(LogInfo(
            msg='  ⚠️ 你显式选了 mode:=arms（无夹爪，14 关节）。'))
        lines.append(LogInfo(
            msg='     若实机装了夹爪这是错的（驱动会找不到 id 18/28）；'))
        lines.append(LogInfo(
            msg='     且本次写盘会试图删掉旧文件里的夹爪条目 —— 写前防护默认拒绝。'))
    lines += [
        LogInfo(msg='  请在**另一个终端**运行标定器（它需要 stdin）：'),
        LogInfo(msg=''),
        LogInfo(msg=f'    ros2 run lite_calibration calibrate --output {output}'),
        LogInfo(msg=''),
    ]
    if grippers:
        lines += [
            LogInfo(msg='  夹爪相关（默认值一般不用传）：'),
            LogInfo(msg='    --gripper-min-sweep 0.005    采样下限（rad，原始）'),
            LogInfo(msg='    --gripper-open-span-deg 330  全开端相对闭合端的跨度（度）'),
            LogInfo(msg='    --gripper-reverse            若标完发现夹爪读数反了再加'),
            LogInfo(msg=''),
            LogInfo(msg='  ⚠️ 夹爪**只需扳到全闭端**（扳不动为止），不必扳开：'),
            LogInfo(msg='     closed = 采样最小值，open = closed + 330°（+330° 是假设值）。'),
            LogInfo(msg='     标完后在 RViz 里合上夹爪，看 left_gripper 是否接近 0；'),
            LogInfo(msg='     若反了，加 --gripper-reverse 重标。'),
            LogInfo(msg=''),
        ]
    lines += [
        LogInfo(msg='  加上 --zero 可在标定前把当前位置写为固件机械零点'),
        LogInfo(msg='  （持久化操作，会提示确认）。'),
        LogInfo(msg=''),
        LogInfo(msg='  ⚠️ 必须在**本 launch 跑着**的情况下运行 —— 标定器第一步'),
        LogInfo(msg='     就要读 /robot_description，它由本 launch 发布。'),
        LogInfo(msg='     （先停本 launch 会直接报「等待 /robot_description 超时」）'),
        LogInfo(msg='=' * 62),
        LogInfo(msg=''),
    ]
    return lines


def _write_gripper_probe(directory: str, mode: str) -> str:
    """为夹爪生成"探针标定文件"；返回要传给 bringup 的 calibration_file 路径。

    ===========================================================================
    为什么夹爪需要一个**异物**标定文件
    ===========================================================================
    普通关节标定必须从恒等标定开始（`calibration_file:=''`），否则新采的
    行程会与旧 homing_offset 叠加。但**夹爪不能走空文件**：

    驱动对夹爪发布的是**开度**而非原始位置：

        opening = clamp((signed_raw − closed) / (open − closed), 0, 1)

    恒等标定下驱动用 `closed=0 / open=1`（硬编码）。只要 |signed_raw| > 1
    就被 clamp，原始位置**再也反推不出来** → `closed_position/open_position`
    根本没法标。

    所以这里给夹爪挂一对**远宽于真实行程**的探针端点（±100 rad ≈ ±16 圈），
    让 clamp 永不生效，反解成立：

        signed_raw = probe_closed + (joint − lower)/(upper − lower) × (probe_open − probe_closed)

    ⚠️ 端点值来自 `calibration.GRIPPER_PROBE_*` —— **同一组常量**，
       标定器默认值也取它，所以两侧不可能配岔。

    ⚠️ 文件里**只写夹爪**：臂关节没有条目 → 驱动保持 homing_offset=0
       （恒等），臂的标定前提不被破坏。

    ⚠️ 探针窗宽 ±100 rad 远大于 2π，所以探针期间驱动的 raw 空间整圈偏移
       （latch_turn_offset）**不会生效**（判据是窗宽 < 2π）—— 这正是我们要的：
       整圈偏移若在标定期间插一脚，反解就不成立了。

    `mode != 'arms_grippers'` 时不需要探针（没有夹爪关节），返回空串
    → 走原来的恒等标定路径。
    """
    if mode != 'arms_grippers':
        return ''
    try:
        from lite_calibration.calibration import (
            GRIPPER_PROBE_CLOSED, GRIPPER_PROBE_OPEN)
    except ImportError as exc:  # pragma: no cover — 构建/环境问题
        raise RuntimeError(
            '无法 import lite_calibration.calibration 来取探针端点常量。'
            '请先 `colcon build --packages-select lite_calibration` 并 '
            '`source install/setup.bash`。原始错误: ' + str(exc)) from exc

    # 驱动是按**关节名**查表的（root[joint_name]），所以键必须是 URDF 里的关节名。
    probe = {}
    for name, can_id in (('left_gripper', 18), ('right_gripper', 28)):
        probe[name] = {
            'id': can_id,
            'direction': -1,
            'interface_type': 'gripper_opening',
            'closed_position': GRIPPER_PROBE_CLOSED,
            'open_position': GRIPPER_PROBE_OPEN,
        }
    os.makedirs(directory, exist_ok=True)
    path = os.path.join(directory, 'gripper_probe.yaml')
    with open(path, 'w', encoding='utf-8') as fh:
        yaml.safe_dump(probe, fh, sort_keys=False, allow_unicode=True)
    return path


def _bringup_with_probe(context, *args, **kwargs):
    """按 `mode` 决定 calibration_file：夹爪模式挂探针文件，否则恒等标定。

    为什么不能在 generate_launch_description 里直接写：`mode` 是
    LaunchConfiguration，只有到 launch 阶段才知道值（`perform(context)`）。
    """
    bringup = PathJoinSubstitution([
        FindPackageShare('lite_bringup'), 'launch', 'lite_bringup.launch.py',
    ])
    mode = LaunchConfiguration('mode').perform(context)
    probe = _write_gripper_probe(
        os.path.join(tempfile.gettempdir(), 'lite_calibration_probe'), mode)
    if probe:
        LogInfo(msg=f'[calibrate] 夹爪探针标定文件：{probe}')
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource([bringup]),
        launch_arguments={
            'mode': LaunchConfiguration('mode'),
            'can_interface_left': LaunchConfiguration('can_interface_left'),
            'can_interface_right': LaunchConfiguration('can_interface_right'),
            # ⚠️ 普通关节必须恒等标定（空串）；夹爪必须用探针端点 ——
            #    两者不可兼得时由上面的 _write_gripper_probe 决定：
            #    探针文件里**只有夹爪**，臂关节没条目 → 仍是恒等。
            'calibration_file': probe,
            # ⚠️ 标定的**硬性前提**：驱动不使能电机，否则扳不动关节。
            #    这是标定专用调试开关（不是运行模式），不可改。
            'enable_on_activate': 'false',
            # ⚠️ 标定**必须**有 joint_state_broadcaster：
            #    标定器从 /joint_states 读关节角，而该话题正是由
            #    joint_state_broadcaster 发布的。曾经这里只设
            #    start_controllers:=false 并注释"标定不需要控制器",
            #    结果 /joint_states 没有任何发布者，标定器永远显示
            #    "等待采样" —— 这正是踩过的坑。
            #    arm_controller（轨迹控制）确实不需要，且它会在
            #    使能后抢占命令接口，故仍然关闭。
            'start_controllers': 'false',    # 不要 arm_controller
            'start_joint_state_broadcaster': 'true',   # 必须有！
            'start_mode_mux': 'false',
            'collision_enabled': 'false',
            # RViz：看模型是否跟手（标定时唯一有效的目视反馈）
            'start_rviz': LaunchConfiguration('start_rviz'),
        }.items(),
    )]


def generate_launch_description() -> LaunchDescription:
    """启动只跑硬件、且禁用标定的 bringup。"""
    default_output = os.path.join(
        os.getcwd(), 'src', 'lite_calibration', 'config', 'calibration.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'can_interface_left', default_value='can0',
            description='左臂 SocketCAN 接口'),
        DeclareLaunchArgument(
            'can_interface_right', default_value='can1',
            description='右臂 SocketCAN 接口'),
        DeclareLaunchArgument(
            'mode', default_value='arms_grippers',
            description='关节集合：arms_grippers（16，含夹爪，**默认**）/ arms（14）。'
                        '⚠️ 必须与实机一致：默认带夹爪；**没有夹爪的机器必须显式传 '
                        'mode:=arms**，否则驱动会去使能不存在的 id 18/28、整块硬件 '
                        'activate 失败。arms_grippers 会自动生成并挂载探针标定文件'),
        DeclareLaunchArgument(
            'output', default_value=default_output,
            description='标定输出路径，需与 URDF 的 calibration_file 一致'),
        # ⚠️ RViz 默认**开**：标定时最有用的反馈就是"模型跟着你的手在动" ——
        #    一边扳关节一边看 RViz，才能确认哪个关节对应哪根轴、
        #    以及扫的行程是否真的到了两端。关掉它标定会变成盲操作。
        DeclareLaunchArgument(
            'start_rviz', default_value='true',
            description='是否启动 RViz（标定建议开着：看模型跟手、确认关节对应）'),
        # 标定必须从恒等标定开始，且电机不能使能（否则人扳不动关节）。
        # 这两个都是**安全前提**，不暴露成可改参数。
        OpaqueFunction(function=_bringup_with_probe),
        OpaqueFunction(function=_hint),
    ])
