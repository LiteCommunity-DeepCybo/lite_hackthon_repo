# Copyright (c) 2026
# Licensed under the Apache License, Version 2.0

"""电机归零（写固件机械零点）。

===========================================================================
为什么这里**必须**直连 CAN，而标定主体不碰 CAN
===========================================================================

标定的位置采集走 ROS（/joint_states），因为"读姿态"这件事 bringup 已经
做得很好，而且共享总线会打架。

但"写机械零点"（类型 6）**当前没有 ROS 服务**，只能直连 CAN 发一帧。
因此本模块是全包唯一碰 SocketCAN 的地方，且刻意做得很窄：只发类型 6。

===========================================================================
⚠️ 断电不丢：这是对电机固件的持久化写入
===========================================================================

类型 6 自带持久化（已断电法验证，**不需要**类型 22 保存帧）。
一旦写入，电机 mechPos 基准就被永久改写 —— 装在机构上时，所有角度读数
会整体偏移。故本模块：

  · 强制要求显式确认（confirm=True），不做"顺手归零"
  · 归零前后都回读 mechPos 并核对
  · 要求电机先失能（否则固件**静默忽略**写零，不报错、不应答）

===========================================================================
已验证的四步序列（来源：set_zero.cpp，实测通过）
===========================================================================

  1. 关主动上报（类型 24）—— 减少总线噪声，避免应答被上报洪流冲掉
  2. 停止/失能（类型 4）  —— ★ 必须，否则设零位被静默忽略
  3. 设零位（类型 6，data[0]=1）
  4. 回读 mechPos（类型 17 读 0x7019）验证

用 subprocess 调已编译的 set_zero 而不是自己重写一遍，是为了**只保留一份
实现**：那份代码的注释里记着好几个实测踩过的坑，重写等于把坑再踩一次。

===========================================================================
⚠️ 归零时必须让 bringup 让出总线
===========================================================================

实测（2026-09，can0/can1 各 7 台）：若 `ros2_control_node` 仍在跑，它会以
10 Hz 持续轮询电机，与 set_zero 抢同一条 SocketCAN。后果是写零帧确实发出
去了、回读却仍读到旧值 —— 看起来像"归零无效"，其实是总线争用。

因此本模块在归零前会尽力探测"是否有驱动在占用总线"，并给出明确警告。
最稳妥的用法是**先停 bringup，再归零**。
"""

import os
import shutil
import subprocess
from typing import List, Optional

from .calibration import CalibrationError

# set_zero 由 lite_driver 安装。
#
# ⚠️ 它装在 lib/lite_driver/ 下（ament 的 libexec 风格目录，专供
#    `ros2 run` 使用），**不在 PATH 上**。所以不能用 shutil.which() 找 ——
#    那样必然找不到。正确做法是经 `ros2 run` 调用，它知道各包的 libexec 路径。
#
# 📌 历史：这里原本指向 `robstride_hardware` —— 那是参考工程 lite_ros2 的
#    包名，**本工作区不存在**，于是 `--zero` / `check_zero` 恒报
#    `Package 'robstride_hardware' not found`。
#    本工作区的实现已补在 `lite_driver` 里（src/tools/set_zero.cpp）。
_PKG = 'lite_driver'
_EXE = 'set_zero'


def _ament_prefixes() -> List[str]:
    """从 AMENT_PREFIX_PATH 里找出含 set_zero 的 libexec 目录。

    source install/setup.bash 后该变量已就绪，无需再手工拼路径。
    """
    found: List[str] = []
    for prefix in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep):
        if not prefix:
            continue
        candidate = os.path.join(prefix, 'lib', _PKG, _EXE)
        if os.path.isfile(candidate) and os.access(candidate, os.X_OK):
            found.append(candidate)
    return found


def find_set_zero() -> List[str]:
    """返回调用 set_zero 的命令前缀（不含参数）。

    优先直接执行（少一层 ros2 包装、错误更直观）；找不到则退回
    `ros2 run`（依赖 ROS 环境已 source）。两者都不可用才报错。
    """
    direct = _ament_prefixes()
    if direct:
        return [direct[0]]
    if shutil.which('ros2'):
        return ['ros2', 'run', _PKG, _EXE]
    raise CalibrationError(
        f"找不到 {_PKG} 的 {_EXE}。请先在**同一个终端**执行 "
        '`source install/setup.bash`（或把该工作区的 setup.bash 加进 '
        '~/.bashrc），再重试。')


def driver_holding_bus(busy_threshold: float = 20.0) -> bool:
    """启发式判断是否有 ROS 驱动正在轮询电机。

    ros2_control_node 在 COMMS_ONLY 下会以约 10 Hz 读参数，与 set_zero 抢
    同一条 SocketCAN。原理上可以采样 /proc/net/can/rcvlist_all（或退化为
    ``ip -s link``）统计流量增量，但两者在不同内核/权限下表现不一，故这里
    用**最简单可靠**的办法 —— 检查进程是否存在。

    ⚠️ 为什么是 `-f` 而不是 `-x`（实测踩过的坑）：

        Linux 的 /proc/<pid>/comm 把进程名**截断到 15 字符**，
        `ros2_control_node`（17 字符）实际登记为 `ros2_control_no`。
        因此 `pgrep -x ros2_control_node` **永远匹配不到**，
        本函数会恒返回 False —— 警告形同虚设，操作员在驱动抢总线时
        得不到任何提示（表现为归零回读失败、误报"未归零"，很难归因）。

        `-f` 匹配完整命令行，能正确命中。代价是可能误匹配到"命令行里
        恰好含该串"的无关进程（如本仓库的 grep/编辑器），故再用
        `/proc/<pid>/comm` 复核一次，把误报压到最低。

    这只是给操作员的**警告**，不是硬闸：即使探测失败，set_zero 自带回读
    验证，最坏情况是报"未归零"而不会静默写坏零点。
    """
    try:
        out = subprocess.run(
            ['pgrep', '-f', 'ros2_control_node'],
            capture_output=True, text=True, timeout=5, check=False)
    except (OSError, subprocess.SubprocessError):
        return False

    for line in out.stdout.split():
        pid = line.strip()
        if not pid.isdigit():
            continue
        # 用 comm 复核，排除"命令行里恰好含该字符串"的无关进程。
        # comm 被截断到 15 字符，故按前缀匹配。
        try:
            with open(f'/proc/{pid}/comm', 'r', encoding='utf-8',
                      errors='replace') as fh:
                comm = fh.read().strip()
        except OSError:
            continue
        if comm.startswith('ros2_control'):
            return True
    return False


def zero_motors(
        interface: str,
        can_ids: List[int],
        *,
        confirm: bool,
        tolerance_deg: float = 2.0,
        timeout_s: float = 120.0,
) -> str:
    """把指定电机当前位置写为机械零点（**持久化**）。

    @param interface    SocketCAN 接口名，如 'can0'
    @param can_ids      要归零的 CAN ID 列表
    @param confirm      必须显式为 True 才执行；这是防误触的硬闸
    @param tolerance_deg 回读验证容差（度）
    @return set_zero 的完整输出（供日志/诊断）
    @raises CalibrationError 未确认、无电机、或归零失败
    """
    if not confirm:
        raise CalibrationError(
            '归零会**永久改写电机固件零点**，必须显式确认（confirm=True）')
    if not can_ids:
        raise CalibrationError('归零列表为空')

    binary = find_set_zero()
    cmd = binary + [interface] + [str(int(i)) for i in can_ids] + [
        '--yes', '--tolerance', str(tolerance_deg)]

    try:
        proc = subprocess.run(
            cmd, capture_output=True, text=True, timeout=timeout_s, check=False)
    except subprocess.TimeoutExpired as exc:
        raise CalibrationError(
            f'set_zero 超时（{timeout_s}s）：{interface} {can_ids}') from exc
    except OSError as exc:
        raise CalibrationError(f'set_zero 无法启动: {exc}') from exc

    output = (proc.stdout or '') + (proc.stderr or '')
    if proc.returncode != 0:
        raise CalibrationError(
            f'set_zero 失败（退出码 {proc.returncode}）：\n{output}')
    return output


def check_positions(interface: str, can_ids: List[int],
                    timeout_s: float = 60.0) -> str:
    """只读：显示各电机当前 mechPos，不做任何修改（--check）。"""
    if not can_ids:
        raise CalibrationError('检查列表为空')
    binary = find_set_zero()
    cmd = binary + [interface] + [str(int(i)) for i in can_ids] + ['--check']
    try:
        proc = subprocess.run(
            cmd, capture_output=True, text=True, timeout=timeout_s, check=False)
    except (subprocess.TimeoutExpired, OSError) as exc:
        raise CalibrationError(f'set_zero --check 失败: {exc}') from exc
    return (proc.stdout or '') + (proc.stderr or '')


def parse_zeroed_ids(output: str) -> Optional[List[int]]:
    """从 set_zero 输出里解析"哪些 ID 归零成功"，便于断言。

    输出末尾有汇总表，成功行以 ✅ 结尾。解析失败返回 None（不抛异常 ——
    这只是辅助信息，不应因为它格式变动就让标定失败）。
    """
    ok: List[int] = []
    in_summary = False
    for line in output.splitlines():
        if '汇总' in line:
            in_summary = True
            continue
        if not in_summary:
            continue
        parts = line.split()
        if len(parts) < 2:
            continue
        try:
            can_id = int(parts[0])
        except ValueError:
            continue
        if line.rstrip().endswith('✅'):
            ok.append(can_id)
    return ok or None
