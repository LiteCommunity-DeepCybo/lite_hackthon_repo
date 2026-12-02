# Copyright (c) 2026
# Licensed under the Apache License, Version 2.0

"""lite_calibration 的 ROS 节点：采集 → 求解 → 写盘。

流程（fail-closed，任何一步不满足即整体拒绝）：

  0. 从 /robot_description 解析关节（can_id / direction / lower / upper）
  1. 【可选】归零：调 set_zero 把当前位置写为电机固件零点（需显式确认）
  2. 订阅 /joint_states，操作员手动扫过每个关节的完整行程
  3. 由极值解 homing_offset / 夹爪 closed+open 端点；行程不足、或夹爪 raw
     跨度不在窗口（默认 330°±5°，且必须 <360°）者整体拒绝
  4. 原子写盘 + 回读校验，失败则回滚
  5. 写盘前检查：旧文件里有夹爪条目而本次结果没有 → 默认拒绝
     （`--allow-drop-gripper` 才放行），防止整份重写静默删掉夹爪端点

⚠️ 臂关节标定期间驱动必须跑**恒等标定**（calibration_file:=''）；夹爪标定
则改用探针标定文件（±100 rad）——两者都由 calibrate.launch.py 自动安排，
不要手工传 calibration_file。
"""

from __future__ import annotations

import argparse
import math
import os
import shutil
import unicodedata
from collections import deque
from pathlib import Path
import sys
import threading
import time
from typing import Dict

import yaml

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from .calibration import (
    build_calibration,
    CalibrationError,
    GRIPPER_PROBE_CLOSED,
    GRIPPER_PROBE_OPEN,
    GRIPPER_OPEN_SPAN_DEG,
    GripperSaturated,
    JointSamples,
    JointSpec,
    parse_robot_description,
    sample_value_from_joint,
    restore_file_atomic,
    validate_written_calibration,
    write_calibration_atomic,
    analyze_sweep_fit,
    check_gripper_entries_preserved,
    gripper_entry_names,
)
from . import zeroing
from .zeroing import zero_motors


# ===========================================================================
# 极值表的排版
# ===========================================================================
#
# ⚠️ 为什么不能用 `f'{s:<22}'` 直接对齐：
#    Python 的格式对齐按**字符数**算，而终端按**显示列**渲染，CJK/全角字符
#    占 2 列。于是 "关节"（2 字符 → 4 列）会被少补 2 个空格，
#    "夹爪(开度)"（6 字符 → 10 列）比 "旋转"（2 字符 → 4 列）宽 6 列。
#    实测后果：表头比臂关节行**宽 12 列**、夹爪行又比臂关节行**宽 2 列** ——
#    数字和表头完全对不上。下面所有表头与数据行都过同一个 _table_row()，
#    对齐由构造保证。
# 「端点外溢」的两个判定阈值（rad）。两侧**后果不同**，故阈值也不同：
#   · 外溢 > 0：真实限位在 URDF 之外 ⇒ 停在限位上时会顶限位、报 fault。
#     哪怕很小也值得指出，故阈值取浮点/手抖噪声量级（0.001 rad ≈ 0.057°）。
#   · 外溢 < 0：后果只是零点偏差 ≈ |外溢|。要大到影响控制精度才值得重标 ——
#     0.01 rad ≈ 0.57° 是合理的"该管了"线，避免把 0.17° 的噪声也报成"没扫满"。
_FIT_OVER_EPS = 1e-3
_FIT_SHORT_EPS = 1e-2

_TABLE_COLUMNS = (
    # (表头, 列宽(终端显示列), 对齐)
    ('关节', 22, '<'),
    ('类型', 12, '<'),
    ('当前', 11, '>'),
    ('最小', 11, '>'),
    ('最大', 11, '>'),
    ('行程', 10, '>'),
)


def _display_width(text: str) -> int:
    """文本在终端里占的列数：CJK/全角算 2 列，其余算 1 列。"""
    return sum(2 if unicodedata.east_asian_width(ch) in ('W', 'F') else 1
               for ch in text)


def _pad_cell(text: str, width: int, align: str) -> str:
    """按**终端列宽**补空格（不是按字符数）。"""
    gap = ' ' * max(0, width - _display_width(text))
    return text + gap if align == '<' else gap + text


def _table_row(cells) -> str:
    """渲染一行。表头与数据行走同一个函数，所以不可能再错位。"""
    return ' '.join(_pad_cell(t, w, a)
                    for t, (_, w, a) in zip(cells, _TABLE_COLUMNS))


def _table_width() -> int:
    return sum(w for _, w, _ in _TABLE_COLUMNS) + len(_TABLE_COLUMNS) - 1


def _gripper_drop_error(destination: Path, missing) -> str:
    """生成"本次标定会删掉旧夹爪条目"的拒绝信息（可直接照着操作）。"""
    return (
        f'标定被拒绝：本次结果不包含夹爪条目 {", ".join(missing)}，'
        f'但现有标定文件 {destination} 里有。\n'
        '  直接写入会**静默删除**它们，之后带夹爪启动时驱动退回恒等端点'
        '（症状：电机在转、RViz 里夹爪不跟手）。\n'
        '  若实机装了夹爪，请用夹爪模式一次标全（16 关节，自动挂 ±100 rad 探针）：\n'
        '      ros2 launch lite_calibration calibrate.launch.py '
        'mode:=arms_grippers\n'
        '  然后在另一终端运行标定器（它需要 stdin）：\n'
        '      ros2 run lite_calibration calibrate --output <与旧文件相同的路径>\n'
        '  若确实没有夹爪、并要删除这些条目，请显式加 --allow-drop-gripper。')


class CalibrationNode(Node):
    """订阅 /joint_states 与 /robot_description，跟踪每关节原始位置极值。"""

    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__('lite_calibration')
        self._args = args
        self._specs: Dict[str, JointSpec] = {}
        self._samples: Dict[str, JointSamples] = {}
        self._urdf_done = threading.Event()
        self._lock = threading.Lock()
        self._recording = False
        # 夹爪开度被 clamp（原始位置不可反推）的样本数。>0 说明探针标定
        # 文件没生效 —— 见 calibration.GripperSaturated 的说明。
        self._saturated = 0

        # /joint_states 的到达时刻（滚动窗口）与累计条数，仅用于面板上那条
        # 健康行。"行程不动"可能是**手没动**，也可能是**话题死了** ——
        # 这两者对操作员意味着完全不同的动作，必须能一眼分清。
        self._js_stamps: deque = deque(maxlen=64)
        self._js_total = 0

        # /robot_description 是 TRANSIENT_LOCAL：晚加入也能拿到最后一份，
        # 否则标定器启动晚于 robot_state_publisher 就永远收不到 URDF。
        urdf_qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )
        self._urdf_sub = self.create_subscription(
            String, '/robot_description', self._on_urdf, urdf_qos)
        # 关节话题名可配：本项目默认 /joint_states；
        # 若启用 joint_state 补全，实际话题可能是 /lite_js/joint_states。
        self._js_sub = self.create_subscription(
            JointState, args.joint_states_topic, self._on_joint_state, 10)

    # ----- URDF -----------------------------------------------------------

    def _on_urdf(self, msg: String) -> None:
        if self._urdf_done.is_set():
            return
        try:
            specs = parse_robot_description(msg.data)
        except CalibrationError as exc:
            self.get_logger().error(str(exc))
            return
        if self._args.joints:
            wanted = {j.strip() for j in self._args.joints.split(',') if j.strip()}
            unknown = wanted - set(specs)
            if unknown:
                self.get_logger().error(
                    f'--joints 指定了 URDF 里不存在的关节: {sorted(unknown)}')
                return
            specs = {k: v for k, v in specs.items() if k in wanted}
        with self._lock:
            self._specs = specs
            self._samples = {name: JointSamples() for name in specs}
        self._urdf_done.set()
        self.get_logger().info(
            f'已从 /robot_description 载入 {len(specs)} 个关节')

    # ----- /joint_states --------------------------------------------------

    def _on_joint_state(self, msg: JointState) -> None:
        # 时间戳**无条件**记录（哪怕还没开始采样），这样面板上的健康行
        # 从启动那一刻起就能反映话题到底有没有数据。
        self._js_stamps.append(time.monotonic())
        self._js_total += 1
        if not self._urdf_done.is_set() or not self._recording:
            return
        with self._lock:
            specs = self._specs
            samples = self._samples
            for i, name in enumerate(msg.name):
                spec = specs.get(name)
                if spec is None or i >= len(msg.position):
                    continue
                # 普通关节：raw = direction × q（恒等标定）
                # 夹爪    ：先从开度反推原始位置（见 calibration.py）
                try:
                    value = sample_value_from_joint(
                        spec, msg.position[i],
                        self._args.gripper_probe_closed,
                        self._args.gripper_probe_open)
                except GripperSaturated:
                    # 开度贴到端点 = 驱动 clamp 了 = 原始位置不可反推。
                    # 单帧不计入极值，但计数以便最后提示"探针文件没用上"。
                    self._saturated += 1
                    continue
                except CalibrationError:
                    continue   # 非有限值：跳过这一拍，不污染极值
                samples[name].update(value)

    # ----- 状态 -----------------------------------------------------------

    @property
    def specs(self) -> Dict[str, JointSpec]:
        """当前已解析的关节规格。"""
        with self._lock:
            return dict(self._specs)

    @property
    def samples(self) -> Dict[str, JointSamples]:
        """当前采样状态。"""
        with self._lock:
            return dict(self._samples)

    def wait_for_urdf(self, timeout_s: float = 30.0) -> bool:
        """等待 /robot_description 解析完成。"""
        return self._urdf_done.wait(timeout=timeout_s)

    # ----- 域隔离自检 -----------------------------------------------------

    def foreign_publishers(self, topic: str) -> list:
        """返回该话题上**除本机之外**的发布者描述（node_name + gid）。

        ⚠️ 为什么标定必须查这个：`calibrate` 从 /joint_states 读关节角、
        从 /robot_description 读关节定义。若同一 DDS 域里还有**另一台**
        Lite 在跑（实测发生过：对面机器的 robot_state_publisher 与一个
        `umi_visual_ik` 节点都在 domain 0 上），那么：

          · /robot_description 会有 2 个发布者 → 可能解析到**别人的** URDF
            （症状之一：RViz 报 `package://lite_urdf/meshes/...` 打不开，
             因为那是对面机器的模型）
          · /joint_states 会有 2 个发布者 → 采样会**混入别人的关节角**，
            标定结果静默出错 —— 这是最难查的一类故障。

        本机节点的 GID 以 `01.0f.0f.fb.` 形态出现（CycloneDDS 本地 participant），
        但不同 RMW/版本可能不同，所以判据不用 GID 前缀，而是
        "**同话题发布者数 > 1**" —— 本项目正常部署下每个话题只有 1 个发布者。
        """
        try:
            infos = self.get_publishers_info_by_topic(topic)
        except Exception:  # noqa: BLE001 — 图查询失败不应让标定崩掉
            return []
        return [
            (i.node_name, bytes(i.endpoint_gid).hex())
            for i in infos
        ]

    def check_topic_exclusivity(
            self, joint_states_topic: str, settle_s: float = 3.0) -> None:
        """多发布者时拒绝继续（fail-closed），除非显式放行。

        ⚠️ 必须**轮询**：刚收到 /robot_description 时 DDS 的图发现往往还没
        收敛，此刻 `get_publishers_info_by_topic` 可能只看到 1 个发布者，
        检查就形同虚设（实测踩过：检查放行后采样立刻混入了别的机器人）。
        """
        if self._args.allow_shared_topics:
            return
        deadline = time.monotonic() + max(0.0, settle_s)
        while True:
            offenders = []
            for topic in (joint_states_topic, '/robot_description'):
                pubs = self.foreign_publishers(topic)
                if len(pubs) > 1:
                    offenders.append((topic, pubs))
            if offenders:
                self._raise_shared_topics(offenders)
            if time.monotonic() >= deadline:
                return
            time.sleep(0.3)

    def _raise_shared_topics(self, offenders) -> None:
        lines = []
        for topic, pubs in offenders:
            lines.append(f'  {topic}: {len(pubs)} 个发布者')
            for name, gid in pubs:
                lines.append(f'      · {name}  (gid={gid[:16]}…)')
        raise CalibrationError(
            '检测到话题上有**多个发布者**，拒绝标定（数据会混入别的机器人）：\n'
            + '\n'.join(lines) + '\n'
            '  最常见原因：同一 DDS 域（ROS_DOMAIN_ID）里还有**另一台** '
            'Lite / 遥操 / MoveIt 在跑。\n'
            '  正确做法 —— 隔离域（**所有终端都要设成同一个值**）：\n'
            '      export ROS_DOMAIN_ID=7      # 0~101 里挑一个没被占用的\n'
            '  验证隔离是否生效：\n'
            '      ros2 node list             # 只应看到自己这台机器的节点\n'
            '  确认无误、就是要共用话题时，可显式放行：\n'
            '      --allow-shared-topics\n')

    def set_recording(self, enabled: bool) -> None:
        """开始/停止采样。"""
        self._recording = enabled

    def stream_health(self) -> str:
        """面板底部那条"数据还在来吗"。

        没有它，操作员分不清「行程不动」是**手没动**还是**话题断了** ——
        前者继续扳就行，后者得先回去看 bringup。
        """
        stamps = list(self._js_stamps)
        if not stamps:
            return ('[ 无数据 ] /joint_states 一条都没收到 —— bringup 起来了吗？'
                    '话题名对吗（--joint-states-topic）？')
        age = time.monotonic() - stamps[-1]
        span = stamps[-1] - stamps[0]
        rate = (len(stamps) - 1) / span if span > 1e-6 else 0.0
        if age < 0.5:
            state = '[  正常  ]'
        elif age < 2.0:
            state = '[  滞后  ]'
        else:
            state = '[ **断了** ]'
        return (f'{state} /joint_states 最后一条 {age:5.2f}s 前，'
                f'累计 {self._js_total} 条，≈{rate:4.0f} Hz')

    def sweep_fit_report(self) -> str:
        """采样跨度 vs URDF 跨度 —— 标定**居中误差**的唯一来源。

        `homing_offset` 是把采样区间居中到 URDF 限位上，所以两端最终落在哪里
        完全取决于两个跨度的差：

            端点外溢 = (采样跨度 − URDF跨度) / 2

        · 外溢 > 0 → 真实机械限位在 URDF 限位**之外**（URDF 偏保守）。
          标定后**停在机械限位上时关节角读数会越出限位** → 控制器把命令
          clamp 到限位 → 电机持续顶住（堵转）→ 电机报 fault_bits →
          安全等级 FAULT → 桥降级。驱动那条「上电初值就在 URDF 区间外」
          告警就是从这里来的。要消除，就按外溢量放宽该关节的 URDF 限位。
        · 外溢 < 0 → **没扫到两端**，居中会被拉偏，零点误差约 |外溢|，建议重标。
        · ≈ 0 → 这次 solve 没有系统性偏差，往别处查。

        ⚠️ 这个量此前从来没被算出来过：极值表只有 `行程` 一列，没有任何东西
           把它和 URDF 区间并排比 —— 于是上面那条链只能靠猜。
        """
        fits = analyze_sweep_fit(self._specs, self._samples)
        if not fits:
            return ''

        cols = (
            ('关节', 22, '<'),
            ('采样跨度', 10, '>'),
            ('URDF跨度', 10, '>'),
            ('差', 9, '>'),
            ('端点外溢', 10, '>'),
            ('判断', 14, '<'),
        )

        def row(cells):
            return ' '.join(_pad_cell(t, w, a) for t, (_, w, a) in zip(cells, cols))

        # 按 |外溢| 从大到小 —— 最该看的排最前。
        fits.sort(key=lambda f: abs(f.overhang), reverse=True)

        lines = [
            '',
            '采样跨度 vs URDF 跨度（标定居中偏差的来源）',
            row([h for h, _, _ in cols]),
            '-' * (sum(w for _, w, _ in cols) + len(cols) - 1),
        ]
        over, short = [], []
        for f in fits:
            oh = f.overhang
            if oh > _FIT_OVER_EPS:
                # ⚠️ 单元格里**不放 emoji**：⚠️ 占 3 列（含变体选择符），
                #    会把列宽撑破。警告放到下面的汇总里。
                verdict = 'URDF偏保守'
                over.append(f)
            elif oh < -_FIT_SHORT_EPS:
                verdict = '没扫满'
                short.append(f)
            else:
                verdict = '吻合'
            lines.append(row([
                f.name, f'{f.sampled_span:.4f}', f'{f.urdf_span:.4f}',
                f'{f.gap:+.4f}', f'{oh:+.4f}', verdict]))

        if over:
            worst = over[0]
            lines += [
                '',
                f'⚠️ {len(over)} 个关节的**真实机械限位在 URDF 限位之外**'
                f'（最大：{worst.name}，外溢 {worst.overhang:+.4f} rad '
                f'= {math.degrees(worst.overhang):.2f}°）。',
                '   标定后**停在机械限位上时关节角会越出 URDF 限位** —— 控制器会把'
                '命令 clamp 到限位，',
                '   电机持续顶住（堵转）→ 报 fault_bits → 安全等级 FAULT → 桥降级。'
                '这正是驱动打',
                '   「上电初值就在 URDF 区间外」的原因。',
                '   消除办法（二选一）：',
                '     · 把该关节的 URDF 限位按外溢量放宽：'
                'lower −= 外溢，upper += 外溢；',
                '     · 或接受这一点，但要知道停机会持续顶限位。',
            ]
        if short:
            worst = short[0]
            lines += [
                '',
                f'⚠️ {len(short)} 个关节**没扫满**（最严重：{worst.name}，'
                f'缺 {worst.overhang:+.4f} rad = {math.degrees(worst.overhang):.2f}°）。',
                '   居中被拉偏，零点误差约 |外溢| —— 建议把这些关节扳到'
                '「扳不动」为止再标一次。',
            ]
        return '\n'.join(lines)

    def summary(self) -> str:
        """给操作员看的实时极值表。"""
        with self._lock:
            if not self._specs:
                return '(尚未载入关节)'
            lines = [
                _table_row([h for h, _, _ in _TABLE_COLUMNS]),
                '-' * _table_width(),
            ]
            for name, spec in self._specs.items():
                s = self._samples[name]
                kind = '夹爪(开度)' if spec.is_gripper_opening else '旋转'
                # 当前值 = 最近一条 /joint_states 里该关节的原始位置
                # （和 min/max 同一坐标系，direction 已应用）。
                current = '—' if s.latest is None else f'{s.latest:+.4f}'
                if s.valid:
                    lines.append(_table_row([
                        name, kind, current, f'{s.minimum:+.4f}',
                        f'{s.maximum:+.4f}', f'{s.sweep:.4f}']))
                else:
                    # 还没收到 ≥2 个样本：极值无意义。
                    # ⚠️ "在报数但不动"是**另一个**状态 —— 那时 当前值 基本不变、
                    #    最小≈最大、行程≈0，会走上面的分支如实显示出来。
                    lines.append(_table_row([
                        name, kind, current, '—', '—', '等待采样']))
            if self._saturated > 0:
                lines.append(
                    f'\n⚠️ 有 {self._saturated} 个夹爪样本被驱动 clamp'
                    '（原始位置不可反推）—— 通常意味着 bringup **没有**使用'
                    '探针标定文件。\n'
                    '   请确认用的是 `ros2 launch lite_calibration '
                    'calibrate.launch.py mode:=arms_grippers`（它会自动挂载探针）。')
            lines.append('')
            lines.append(self.stream_health())
            return '\n'.join(lines)

    # ----- 写盘 -----------------------------------------------------------

    def _read_existing_calibration(self, destination: Path):
        """读取现有输出文件（用于"夹爪条目不许静默消失"的写前校验）。

        返回 dict 或 None。None = 文件不存在 / 无法解析 / 不是映射。
        解析失败时**不阻断**标定（旧文件可能被手工改坏、或是个空文件），
        但要打 WARN —— 此时无法证明夹爪条目会被保留。
        """
        if not destination.is_file():
            return None
        try:
            data = yaml.safe_load(destination.read_text(encoding='utf-8'))
        except (OSError, yaml.YAMLError) as exc:
            self.get_logger().warn(
                f'现有标定文件无法解析，跳过"夹爪条目保留"检查: {destination}'
                f'（{exc}）')
            return None
        if not isinstance(data, dict):
            self.get_logger().warn(
                f'现有标定文件不是 YAML 映射，跳过"夹爪条目保留"检查: {destination}')
            return None
        return data

    def write_calibration(self) -> None:
        """求解并原子写盘；失败则回滚到原文件。"""
        specs = self.specs
        samples = self.samples
        if not specs:
            raise CalibrationError('尚未载入任何关节，无法写出标定')

        destination = Path(self._args.output).expanduser().resolve()
        # ⚠️ 在 build **之前**读旧文件：build 之后、写盘之前才判断"夹爪条目
        #    会不会被这次整份重写删掉"——那时还没有任何字节落盘（零写入）。
        old_calibration = self._read_existing_calibration(destination)

        calibration = build_calibration(
            specs, samples, self._args.min_sweep,
            gripper_min_sweep=self._args.gripper_min_sweep,
            gripper_reverse=self._args.gripper_reverse,
            gripper_open_span_deg=self._args.gripper_open_span_deg)

        # ⚠️ 防"静默删除夹爪条目"：build_calibration 是**整份重写**，默认的
        #    `mode:=arms` 下本次结果根本不含夹爪。旧文件里若有夹爪端点，
        #    写下去就等于把它们删了 —— 下次带夹爪启动时驱动退回恒等端点
        #    （症状：电机在转、RViz 里夹爪不跟手），而这次标定看起来是成功的。
        if old_calibration is not None:
            old_grippers = gripper_entry_names(old_calibration)
            new_grippers = gripper_entry_names(calibration)
            preserved, missing = check_gripper_entries_preserved(
                old_grippers, new_grippers,
                allow_drop=self._args.allow_drop_gripper)
            if not preserved:
                raise CalibrationError(
                    _gripper_drop_error(destination, missing))
            if missing:
                self.get_logger().warn(
                    '按 --allow-drop-gripper 放行：本次写入将删除夹爪条目 '
                    + ', '.join(missing) + f'（旧文件 {destination}）')

        # ⚠️ 写盘**之前**打印：让操作员在"已经写出去"之前看到居中偏差。
        #    （build_calibration 已经通过门槛校验，到这里不会再失败。）
        report = self.sweep_fit_report()
        if report:
            print(report, flush=True)

        previous = destination.read_bytes() if destination.exists() else None
        write_calibration_atomic(self._args.output, calibration)
        if not validate_written_calibration(self._args.output, calibration):
            restore_file_atomic(self._args.output, previous)
            raise CalibrationError(
                f'写出的标定回读校验失败，已回滚: {destination}')
        self.get_logger().info(f'标定已验证并原子写入: {destination}')
        _publish_to_install_space(destination)


def _draw_frame(frame: str, is_tty: bool, prev_lines: int = 0) -> int:
    """画一帧极值表，返回本帧占用的终端行数。

    TTY：**相对**回退到上一帧起点再覆写（`\\033[{n}F` → `\\033[J` → 新帧）。

      ⚠️ 刻意**不用** `\\033[H` 绝对归位：那是相对"**屏幕顶部**"定位的。
         只要终端发生滚动（帧高于窗口、或帧上方还有别的输出），
         光标基准就漂了 —— 下一帧会画错位置，帧与帧互相叠加成乱码。
         `\\033[{n}F` 按"相对当前光标上移 n 行到行首"定位，不依赖屏幕几何。

      帧高于窗口时无法就地覆写（上移会被顶部截断），此时退化为原地重画。

    非 TTY（重定向到文件/管道）：不打任何 ANSI，只追加完整帧，便于存盘回看。
    """
    n_lines = frame.count('\n') + 1
    if is_tty:
        height = shutil.get_terminal_size(fallback=(80, 24)).lines
        move = f'\033[{prev_lines}F' if 0 < prev_lines < height else ''
        sys.stdout.write(move + '\033[J' + frame + '\n')
    else:
        sys.stdout.write(frame + '\n')
    sys.stdout.flush()
    return n_lines


def _publish_to_install_space(destination: Path) -> None:
    """把刚写好的标定**同时**送进 bringup 真正读取的 install 副本。

    ===========================================================================
    为什么需要这一步
    ===========================================================================
    `lite_bringup` 的默认 `calibration_file` 走
    `FindPackageShare('lite_calibration')` → 解析到 **install/** 里的副本；
    而标定器写的是 **src/**。两份拷贝一旦不同步，驱动照旧拿不到夹爪端点、
    退回恒等 raw 0.0..1.0，opening 在约 1 rad(≈57°) 就饱和 ——
    现象就是「电机在转、RViz 里夹爪不跟手」。

    以前靠"记得跑 colcon build"来同步，实测会漏。这里直接替操作员补上：
    install 副本**存在**（同名）就地刷新，于是**不需要 rebuild**，
    重启 bringup 即生效。src 仍是唯一事实来源，两份内容始终一致，
    之后任何一次 `colcon build` 覆盖过来也是同样的内容。

    只在同名文件已存在时刷新 —— 这样 `--output /tmp/foo.yaml` 这类
    临时输出不会污染 install 的 config 目录。

    `colcon build --symlink-install` 时 install 副本是 src 的**符号链接**，
    resolve() 相同 → 跳过（写它等于写自己）。
    """
    try:
        from ament_index_python.packages import get_package_share_directory
        installed = (Path(get_package_share_directory('lite_calibration'))
                     / 'config' / destination.name)
    except Exception:  # pragma: no cover — 环境没装 ament_index_python
        _warn_needs_rebuild(destination, None, '找不到 lite_calibration 的 install 路径')
        return

    try:
        same_file = installed.resolve() == destination.resolve()
    except OSError:
        same_file = False

    if same_file:
        print(f'\n✅ 该文件在 install 里就是源文件的符号链接，已直接生效（无需 rebuild）。\n',
              flush=True)
        return

    if not installed.is_file():
        _warn_needs_rebuild(
            destination, installed,
            'install 里没有同名副本，无法自动同步（临时输出？或包还没 build 过）')
        return

    try:
        # 原子替换：先写同目录临时文件再 rename，避免读端看到半截 YAML。
        tmp = installed.with_suffix(installed.suffix + '.tmp')
        tmp.write_bytes(destination.read_bytes())
        os.replace(tmp, installed)
    except OSError as exc:
        _warn_needs_rebuild(destination, installed, f'写入 install 副本失败: {exc}')
        return

    print(
        '\n' + '=' * 68 +
        '\n✅ 已同时刷新 install 副本，**无需 rebuild**：'
        f'\n   源   : {destination}'
        f'\n   install: {installed}'
        '\n   直接重启 bringup 即可生效（记得 source install/setup.bash）。'
        '\n' + '=' * 68 + '\n',
        flush=True)


def _warn_needs_rebuild(destination: Path, installed: Path | None, why: str) -> None:
    """自动同步没成功时的兜底：把两个路径和要执行的命令直接打给操作员。"""
    lines = ['', '⚠️' * 3, f'标定写入的是【源路径】: {destination}']
    if installed is not None:
        lines.append(f'但 bringup 读的是【install 副本】: {installed}')
    lines += [
        f'（{why}）',
        '不重建的话驱动仍加载旧副本 —— 夹爪会退回恒等端点、RViz 里不跟手。',
        '现在就执行（否则这次标定等于没做）:',
        '    colcon build --packages-select lite_calibration && source install/setup.bash',
        '⚠️' * 3,
        '',
    ]
    print('\n'.join(lines), flush=True)


def _parse_args(argv):
    parser = argparse.ArgumentParser(
        description='Lite 关节标定：采集行程 → 求解 homing_offset → 写 calibration.yaml')
    parser.add_argument(
        '--output', required=True,
        help='标定 YAML 的输出路径（通常与 URDF 的 calibration_file 一致）')
    parser.add_argument(
        '--joint-states-topic', default='/joint_states',
        help='关节状态话题（默认 /joint_states）')
    parser.add_argument(
        '--min-sweep', type=float, default=0.5,
        help='**旋转关节**的最小行程（rad），不足则整体拒绝（默认 0.5）')
    parser.add_argument(
        '--gripper-min-sweep', type=float, default=0.005,
        help='**夹爪**采样区间的最小原始行程（rad），默认 0.005。'
             '夹爪只测闭合端，该下限只保证“确实动过、采到了最小值”，'
             '不能套用 --min-sweep（0.5 会让它必然被拒）')
    parser.add_argument(
        '--gripper-reverse', action='store_true',
        help='夹爪极性反转：默认 closed=采样最小值、open=closed+span；'
             '加本开关后 closed=采样最大值、open=closed−span。'
             '若标完发现 RViz 里夹爪读数反了（张开显示为 0），加上它重标')
    parser.add_argument(
        '--gripper-open-span-deg', type=float,
        default=GRIPPER_OPEN_SPAN_DEG,
        help='夹爪**全开端相对闭合端的原始转角跨度**（度），默认 330。'
             '标定只测闭合端（采样最小值），全开端按 closed+span 推出；'
             '必须满足 0 < span < 360。⚠️ 这是电机 raw 转角，不是手指的米制开度')
    parser.add_argument(
        '--allow-drop-gripper', action='store_true',
        help='允许本次标定**删除**旧标定文件里的夹爪条目（默认拒绝）。'
             '只有确实没装夹爪、且明确要删掉旧端点时才用；'
             '否则请用 mode:=arms_grippers 重标')
    parser.add_argument(
        '--gripper-probe-closed', type=float, default=GRIPPER_PROBE_CLOSED,
        help='探针端点下界，必须与 calibrate.launch.py 挂载的一致（默认 -100）')
    parser.add_argument(
        '--gripper-probe-open', type=float, default=GRIPPER_PROBE_OPEN,
        help='探针端点上界，必须与 calibrate.launch.py 挂载的一致（默认 +100）')
    parser.add_argument(
        '--joints', default='',
        help='只标定这些关节（逗号分隔）；默认全部')
    parser.add_argument(
        '--refresh-hz', type=float, default=5.0,
        help='极值表面板刷新率（Hz，默认 5）。采样与控制无关 —— 极值始终按 '
             '/joint_states 的**全速率**累积，这个值只影响"多久画一次"。'
             '嫌吵可以调小，想更跟手可以调大（>10 会开始看不清数字）。')
    parser.add_argument(
        '--zero', action='store_true',
        help='标定前先把当前位置写为电机**固件机械零点**（持久化！）'
             '接口由 URDF 的 can_interface 自动决定，按总线分组执行')
    parser.add_argument(
        '--zero-interface', default='',
        help='[已废弃] 归零接口改由 URDF 的 can_interface 决定。'
             '保留该参数仅为兼容旧命令，传了会被忽略并告警。')
    parser.add_argument(
        '--zero-can-ids', default='',
        help='归零哪些 CAN ID（逗号分隔）；为空则用 URDF 里的全部')
    parser.add_argument(
        '--yes', action='store_true',
        help='跳过归零的交互确认（危险，仅脚本化时使用）')
    parser.add_argument(
        '--allow-shared-topics', action='store_true',
        help='允许 /joint_states 或 /robot_description 上有**多个发布者**。'
             '⚠️ 默认拒绝：多发布者通常意味着同一 DDS 域里有另一台机器'
             '（另一台 Lite）在跑 —— 采到的关节角会混入**别人的机器人**，'
             '标定结果静默出错。正确做法是隔离域：export ROS_DOMAIN_ID=<n>')
    return parser.parse_args(argv)


def _run_zeroing(node: CalibrationNode, args) -> None:
    """执行归零步骤（若启用）。

    ⚠️ 必须按 **CAN 接口分组**：can0（左臂）与 can1（右臂）是两条独立总线，
    把 14 个 ID 全发给其中一条，另一条上的 7 台会静默失败（读到"不在线"）。
    早期实现正是这个错误 —— 实测左臂 7 台正常、右臂 7 台全部读取失败。
    """
    specs = node.specs

    if args.zero_can_ids:
        wanted = {int(x) for x in args.zero_can_ids.split(',') if x.strip()}
        by_iface: dict = {}
        for s in specs.values():
            if s.can_id in wanted:
                if not s.can_interface:
                    raise CalibrationError(
                        f"关节 '{s.name}' 在 URDF 中没有 can_interface，"
                        '无法确定该用哪条总线归零')
                by_iface.setdefault(s.can_interface, []).append(s.can_id)
        missing = wanted - {s.can_id for s in specs.values()}
        if missing:
            raise CalibrationError(
                f'--zero-can-ids 指定了 URDF 里不存在的 CAN ID: {sorted(missing)}')
    else:
        by_iface = {}
        for s in specs.values():
            if not s.can_interface:
                raise CalibrationError(
                    f"关节 '{s.name}' 在 URDF 中没有 can_interface，"
                    '无法确定该用哪条总线归零')
            by_iface.setdefault(s.can_interface, []).append(s.can_id)

    if not by_iface:
        raise CalibrationError('归零列表为空')

    for iface in by_iface:
        by_iface[iface] = sorted(set(by_iface[iface]))

    # 提示走 print 而非 ROS logger：logger 是异步写 stderr 的，会把日志行
    # 插到交互提示中间（实测出现过 "输入 yes 回车: [INFO] ... 已从 ..."），
    # 让操作员看不清到底在问什么。这是授权一次**持久化固件写入**的确认，
    # 必须干净可读。
    print()
    print('!' * 66)
    print('  即将归零（写入电机固件机械零点，**持久化、断电不丢**）')
    for iface, ids in sorted(by_iface.items()):
        print(f'    {iface:<6}: {ids}')
    print()
    print('  归零后所有角度读数基准将改变。若电机装在机构上，')
    print('  请确认**当前物理姿态**就是你想要的机械零点。')
    print('!' * 66)

    if not args.yes:
        print()
        try:
            answer = input('确认无误请输入 yes 回车（其他任何输入取消）: ').strip()
        except (EOFError, KeyboardInterrupt):
            raise CalibrationError('用户取消归零')
        if answer != 'yes':
            raise CalibrationError('用户未确认，取消归零')
        print()
    else:
        print('\n(--yes：已跳过交互确认)\n')

    # 归零前提醒总线争用：ros2_control_node 仍在跑会以 10 Hz 抢总线，
    # 导致写零后的回读拿到旧值、误报"未归零"（实测踩过）。
    if zeroing.driver_holding_bus():
        print('⚠️  检测到 ros2_control_node 仍在运行。它会持续轮询电机、'
              '与本工具抢同一条 CAN 总线，\n'
              '    可能导致回读校验误报失败。建议先停掉 bringup 再归零。\n')

    for iface, ids in sorted(by_iface.items()):
        print(f'--- 归零 {iface}: {ids} ---')
        output = zero_motors(iface, ids, confirm=True)
        print(output)
        print(f'已归零 {len(ids)} 台电机（接口 {iface}）\n')


def main() -> None:
    """命令行入口。"""
    rclpy.init()
    args = _parse_args(remove_ros_args(sys.argv)[1:])
    node = CalibrationNode(args)

    spin_stop = threading.Event()

    def _spin_loop() -> None:
        while not spin_stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)

    spin_thread = threading.Thread(target=_spin_loop, daemon=True)
    spin_thread.start()

    rc = 0
    try:
        if not node.wait_for_urdf(timeout_s=30.0):
            # ⚠️ 这里必须把"为什么需要 URDF"讲清楚，否则几乎每个人都会踩：
            #    文档里同时写着"归零前先停掉 bringup"（为了避开总线争用），
            #    但本程序**第一步**就要 /robot_description —— 而它正是 bringup
            #    里的 robot_state_publisher 发的。先停 bringup 就必然走到这里。
            #    正确的做法是让 bringup 跑着（用 calibrate.launch.py，
            #    它是 comms_only、不使能），代价只是可能与轮询抢总线。
            raise CalibrationError(
                '等待 /robot_description 超时 —— 请确认 bringup 已启动，'
                '且 robot_state_publisher 在发布该话题。\n'
                '  ⚠️ 本程序**需要 bringup 跑着**才能拿到 /robot_description'
                '（用于解析 can_id / direction / can_interface）。\n'
                '  不要为了"避免总线争用"而先停 bringup —— 那样必然报这个错。\n'
                '  正确做法：先 `ros2 launch lite_calibration calibrate.launch.py`'
                '（恒等标定 + comms_only，不使能、可手动扳关节），\n'
                '  再在另一个终端运行本命令。若归零因总线争用失败，'
                '见 README「归零报告未归零」。')

        # ★ 域隔离自检：必须在采样**之前** —— 采样混入别人的关节角后
        #   无法事后分辨，只能整体作废。见 check_topic_exclusivity 的注释。
        node.check_topic_exclusivity(args.joint_states_topic)

        if args.zero:
            if args.zero_interface:
                node.get_logger().warn(
                    '--zero-interface 已废弃并被忽略：'
                    '归零接口现在由 URDF 的 can_interface 自动决定，'
                    '并按总线分组执行（避免把右臂 ID 发到左臂总线）')
            _run_zeroing(node, args)

        node.set_recording(True)
        print('\n已开始采样。臂关节请扫完整机械行程；'
              '**夹爪只需扳到全闭端**（全开端由 +330° 推出，不必扳开）。')
        # 门槛不再占用表格一列（列删了），但仍必须让操作员看得见 ——
        # 低于门槛会**整体拒绝**写出，不说清楚会白扫一遍。
        print(f'门槛：旋转 ≥ {args.min_sweep:g} rad，'
              f'夹爪 ≥ {args.gripper_min_sweep:g} rad'
              f'（夹爪只测闭合端，全开端 = 闭合 + {args.gripper_open_span_deg:g}°）'
              '（任一关节不够 → 整体拒绝写出）。')
        print('完成后按 Enter 结束并写出标定；Ctrl+C 放弃且不修改文件。\n')
        import select

        # ⚠️ 刷新率此前是硬编码的 `time.sleep(1.0)` —— 1 Hz 在手动扫行程时
        #    明显跟不上手（数据其实是**实时**的，只是每秒才画一次）。
        #    现在可调，默认 5 Hz。
        period = 1.0 / max(0.5, min(50.0, float(args.refresh_hz)))
        is_tty = sys.stdout.isatty()
        last_check = time.monotonic()
        prev_lines = 0
        while True:
            prev_lines = _draw_frame(node.summary(), is_tty, prev_lines)
            # 采样期间**持续**复查域隔离：中途冒出来的第二个发布者同样会
            # 污染数据，而那时已采的极值无法事后区分 —— 只能整体作废。
            # 每 ~2s 一次即可（原来按"帧数 %2"算，刷新率一变节奏就跟着变）。
            if time.monotonic() - last_check >= 2.0:
                node.check_topic_exclusivity(args.joint_states_topic, settle_s=0.0)
                last_check = time.monotonic()
            # 非阻塞检查 stdin：有输入即结束。用 period 当超时，
            # 既保证刷新节奏，又能立刻响应回车。
            readable, _, _ = select.select([sys.stdin], [], [], period)
            if readable:
                sys.stdin.readline()
                break
        node.set_recording(False)
        print(node.summary())
        node.write_calibration()
    except CalibrationError as exc:
        print(f'标定已中止，未接受新标定: {exc}', file=sys.stderr)
        rc = 2
    except (KeyboardInterrupt, EOFError):
        print('标定已中止，未接受新标定: 用户取消', file=sys.stderr)
        rc = 2
    finally:
        spin_stop.set()
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
