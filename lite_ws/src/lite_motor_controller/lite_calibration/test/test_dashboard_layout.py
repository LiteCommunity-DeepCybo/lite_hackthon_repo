# Copyright (c) 2026
# Licensed under the Apache License, Version 2.0

"""极值表排版测试 —— 钉住「表头和数字必须对齐」。

===========================================================================
根因回顾（实测反馈："下面数没有和上面字对齐"）
===========================================================================

Python 的 `str.format` 对齐按**字符数**算，而终端按**显示列**渲染，
CJK/全角字符占 2 列。于是：

· `f'{"关节":<22}'` —— "关节" 只有 2 个字符，补 20 个空格 → 显示宽 4+20 = 24
· `f'{"left_shoulder_pitch":<22}'` —— 19 个字符，补 3 个空格 → 显示宽 22

表头每经过一个 CJK 列就比数据行多宽一点，累积到最后一列偏差达 **12 列**。
另外 `夹爪(开度)`（6 字符 → 10 列）比 `旋转`（2 字符 → 4 列）宽 6 列，
所以夹爪行和臂关节行之间也会错开。

修法：所有单元格过同一个 `_pad_cell()`，按 `_display_width()`（终端列数）
补齐。本文件把这条性质钉死。
"""

from __future__ import annotations

import pytest

# node.py 依赖 rclpy，没 ROS 环境就跳过整个文件。
pytest.importorskip('rclpy', reason='需要 ROS 环境（node.py 依赖 rclpy）')

from lite_calibration.node import (  # noqa: E402
    _TABLE_COLUMNS,
    _display_width,
    _table_row,
    _table_width,
)

# 每行的单元格数必须与列定义一致 —— 少一个 `zip()` 会**静默截断**，
# 表看着"没错位"，实际上后面几列根本没被测试到。
_SAMPLE_ROWS = [
    ['left_shoulder_pitch', '旋转', '+0.0640', '-0.0395', '+0.0640', '0.1035'],
    ['left_shoulder_roll', '旋转', '+0.0069', '-0.3628', '+0.0069', '0.3697'],
    # 夹爪行的「类型」比「旋转」宽 6 列 —— 这正是原来错位的来源
    ['left_gripper', '夹爪(开度)', '-0.5005', '-6.3524', '-0.5005', '5.8519'],
    ['right_gripper', '夹爪(开度)', '+0.0790', '+0.0782', '+0.0790', '0.0008'],
    # 还没收到 ≥2 样本的"等待"行
    ['right_wrist_pitch', '旋转', '—', '—', '—', '等待采样'],
]


def test_display_width_counts_cjk_as_two_columns():
    """CJK/全角算 2 列，ASCII 算 1 列。"""
    assert _display_width('') == 0
    assert _display_width('abc') == 3
    assert _display_width('关节') == 4
    assert _display_width('夹爪(开度)') == 10          # 2+2+1+2+2+1
    assert _display_width('left_gripper') == 12
    assert _display_width('等待采样') == 8


def test_sample_rows_match_column_count():
    """样本行的单元格数必须与列定义一致（防 zip() 静默截断）。"""
    n = len(_TABLE_COLUMNS)
    for cells in _SAMPLE_ROWS:
        assert len(cells) == n, f'样本行 {cells[0]!r} 有 {len(cells)} 格，期望 {n}'


def test_every_row_has_identical_display_width():
    """表头、臂关节行、夹爪行、等待行 —— 显示宽度必须完全一致。"""
    header = _table_row([h for h, _, _ in _TABLE_COLUMNS])
    rows = [_table_row(c) for c in _SAMPLE_ROWS]
    widths = {_display_width(r) for r in [header, *rows]}
    assert len(widths) == 1, f'各行显示宽度不一致（错位）: {sorted(widths)}'
    assert widths.pop() == _table_width()


def test_no_row_exceeds_its_column_width():
    """任何单元格都不许超出列宽 —— 超了会把后面的列整体挤歪。"""
    samples = [[h for h, _, _ in _TABLE_COLUMNS], *_SAMPLE_ROWS]
    for cells in samples:
        for text, (_, width, _) in zip(cells, _TABLE_COLUMNS):
            assert _display_width(text) <= width, (
                f'单元格 {text!r} 显示宽 {_display_width(text)} > 列宽 {width}')


def test_separator_width_matches_table():
    assert _table_width() == (sum(w for _, w, _ in _TABLE_COLUMNS)
                              + len(_TABLE_COLUMNS) - 1)
