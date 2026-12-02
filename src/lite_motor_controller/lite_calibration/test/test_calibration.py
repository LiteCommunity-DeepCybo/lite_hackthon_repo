# Copyright (c) 2026
# Licensed under the Apache License, Version 2.0

"""lite_calibration 单元测试（不碰硬件、不碰 ROS 图）。

覆盖：
  · homing_offset 求解（含 direction=±1 两个方向）
  · 行程不足 / 无采样 → 整体拒绝（fail-closed）
  · 原子写盘 + 回读校验 + 回滚
  · URDF 解析（含缺 can_id 的 sim 关节被跳过）
  · 归零模块的安全闸（未确认必须拒绝）
  · 夹爪开度反解 + closed/open 端点求解（含 clamp 饱和检测）
"""

import math
from pathlib import Path

import pytest
import yaml

from lite_calibration.calibration import (
    analyze_sweep_fit,
    build_calibration,
    CalibrationError,
    check_gripper_entries_preserved,
    GRIPPER_PROBE_CLOSED,
    GRIPPER_PROBE_OPEN,
    GRIPPER_OPEN_SPAN_DEG,
    GripperSaturated,
    gripper_entry_names,
    gripper_raw_from_joint,
    JointSamples,
    JointSpec,
    parse_robot_description,
    raw_from_joint,
    restore_file_atomic,
    sample_value_from_joint,
    solve_gripper_endpoints,
    solve_homing_offset,
    validate_written_calibration,
    write_calibration_atomic,
)
from lite_calibration import zeroing


# ---------------------------------------------------------------------------
# homing_offset 求解
# ---------------------------------------------------------------------------

def test_positive_direction_offset():
    """direction=+1：两端各解一次取平均。"""
    spec = JointSpec('j', can_id=11, direction=1, lower=-1.0, upper=1.0)
    s = JointSamples()
    for v in (-1.2, 0.0, 0.8):
        s.update(v)
    # ½[(-1.2 − (−1.0)) + (0.8 − 1.0)] = ½[−0.2 − 0.2] = −0.2
    assert math.isclose(solve_homing_offset(spec, s), -0.2, abs_tol=1e-12)


def test_negative_direction_offset():
    """direction=−1：极值需先映射回关节侧，再两端平均。

    模型 raw = direction×q + offset，故 q = direction×(raw − offset)。
    direction=−1、行程对称 [-1,1] 时，采样 raw∈[−0.8,1.2] 对应 offset=+0.2：
        raw=−0.8 → q = −(−0.8−0.2) = 1.0   （上端）
        raw=+1.2 → q = −(1.2−0.2)  = −1.0  （下端）
    """
    spec = JointSpec('j', can_id=11, direction=-1, lower=-1.0, upper=1.0)
    s = JointSamples()
    for v in (-0.8, 0.0, 1.2):
        s.update(v)
    assert math.isclose(solve_homing_offset(spec, s), 0.2, abs_tol=1e-12)


def test_offset_averages_both_ends():
    """两端平均：上端少扫多少，offset 就偏缺口的一半。"""
    spec = JointSpec('j', can_id=11, direction=1, lower=-1.0, upper=1.0)
    full = JointSamples(); full.update(-1.2); full.update(0.8)
    short = JointSamples(); short.update(-1.2); short.update(0.0)
    assert math.isclose(solve_homing_offset(spec, full), -0.2, abs_tol=1e-12)
    # ½[(-1.2+1) + (0.0-1)] = ½[-0.2 -1.0] = -0.6
    assert math.isclose(solve_homing_offset(spec, short), -0.6, abs_tol=1e-12)


def test_lower_under_sweep_biases_by_half_gap():
    """下端少扫 0.2 ⇒ 零点偏 0.1（缺口一半），不是全量。"""
    spec = JointSpec('j', can_id=11, direction=1, lower=-1.0, upper=1.0)
    s = JointSamples(); s.update(-1.0); s.update(0.8)
    # ½[(−1.0+1)+(0.8−1)] = ½[0 −0.2] = −0.1（真值 −0.2 ⇒ 偏 +0.1）
    assert math.isclose(solve_homing_offset(spec, s), -0.1, abs_tol=1e-12)


def test_symmetric_span_mismatch_keeps_midpoint():
    """两端对称超程（span 2.4 vs URDF 2.0）只改端点映射，零点仍是区间中点。"""
    spec = JointSpec('j', can_id=11, direction=1, lower=-1.0, upper=1.0)
    s = JointSamples(); s.update(-1.2); s.update(1.2)
    assert math.isclose(solve_homing_offset(spec, s), 0.0, abs_tol=1e-12)


def test_average_negative_direction_asymmetric():
    """direction=−1 且两端不对称时，仍是两端 offset 的平均。"""
    spec = JointSpec('j', can_id=11, direction=-1, lower=-1.0, upper=1.0)
    s = JointSamples(); s.update(-0.2); s.update(1.2)   # 上端少扫 0.6
    # joint 侧：d*raw → 0.2 / −1.2；½·(−1)·[(−1.2+1) + (0.2−1)] = +0.5
    assert math.isclose(solve_homing_offset(spec, s), 0.5, abs_tol=1e-12)


def test_offset_makes_tpose_read_zero():
    """核心不变量：两端都真到限位时，URDF 零位对应的 raw 就是 offset。"""
    spec = JointSpec('j', can_id=11, direction=-1, lower=-2.0, upper=0.5)
    # 构造一组"该姿态真的是 URDF 零位"的采样：
    # 让 offset 已知为 o，则 q 的范围应恰为 [lower, upper]
    o = 1.5
    raw_lo = spec.direction * spec.lower + o   # q=lower 时的 raw
    raw_hi = spec.direction * spec.upper + o   # q=upper 时的 raw
    s = JointSamples()
    for v in (raw_lo, raw_hi, o):
        s.update(v)

    offset = solve_homing_offset(spec, s)
    assert math.isclose(offset, o, abs_tol=1e-12)
    # 定义的不变量：raw == offset 处关节角为 0
    assert math.isclose(spec.direction * (o - offset), 0.0, abs_tol=1e-12)


def test_missing_limits_rejected():
    """URDF 没给行程端点时必须明确失败，而不是悄悄用 inf 算个垃圾值。"""
    spec = JointSpec('j', can_id=11, direction=1,
                     lower=-math.inf, upper=math.inf)
    s = JointSamples()
    s.update(0.0)
    s.update(1.0)
    with pytest.raises(CalibrationError, match='lower_limit'):
        solve_homing_offset(spec, s)


def test_single_sample_rejected():
    """只有一个采样时极值无意义，必须拒绝。"""
    spec = JointSpec('j', can_id=11, direction=1, lower=-1.0, upper=1.0)
    s = JointSamples()
    s.update(0.5)
    with pytest.raises(CalibrationError, match='无有效采样'):
        solve_homing_offset(spec, s)


def test_non_finite_sample_rejected():
    """NaN/Inf 会污染极值，必须在入口拒绝。"""
    s = JointSamples()
    with pytest.raises(CalibrationError, match='非有限'):
        s.update(float('nan'))
    with pytest.raises(CalibrationError, match='非有限'):
        s.update(float('inf'))


# ---------------------------------------------------------------------------
# 整体构建：fail-closed
# ---------------------------------------------------------------------------

def _specs():
    return {
        'a': JointSpec('a', can_id=11, direction=1, lower=-1.0, upper=1.0),
        'b': JointSpec('b', can_id=12, direction=-1, lower=-1.0, upper=1.0),
    }


def test_short_sweep_rejected_without_output():
    """一个关节行程不足 → 整体拒绝（不能只跳过它）。"""
    specs = _specs()
    samples = {k: JointSamples() for k in specs}
    for v in (-1.0, 1.0):
        samples['a'].update(v)
    for v in (0.0, 0.05):        # 行程 0.05 < 0.5
        samples['b'].update(v)
    with pytest.raises(CalibrationError, match='标定被拒绝'):
        build_calibration(specs, samples, min_sweep=0.5)


def test_missing_samples_rejected():
    """完全没采样的关节 → 整体拒绝。"""
    specs = _specs()
    samples = {k: JointSamples() for k in specs}
    for v in (-1.0, 1.0):
        samples['a'].update(v)
    with pytest.raises(CalibrationError, match='b: 无有效采样'):
        build_calibration(specs, samples, min_sweep=0.5)


def test_build_calibration_schema():
    """输出结构必须含驱动解析所需的 id / direction / homing_offset。"""
    specs = _specs()
    samples = {k: JointSamples() for k in specs}
    for v in (-1.2, 1.2):
        samples['a'].update(v)
    for v in (-1.2, 1.2):
        samples['b'].update(v)
    out = build_calibration(specs, samples, min_sweep=0.5)
    assert set(out) == {'a', 'b'}
    for name, entry in out.items():
        assert set(entry) >= {'id', 'direction', 'homing_offset'}
        assert entry['id'] == specs[name].can_id
        assert entry['direction'] == specs[name].direction
        assert math.isfinite(entry['homing_offset'])


# ---------------------------------------------------------------------------
# 写盘：原子 + 回读 + 回滚
# ---------------------------------------------------------------------------

def test_atomic_write_and_validate(tmp_path):
    """正常写入后回读校验应通过。"""
    dest = tmp_path / 'calibration.yaml'
    calib = {'a': {'id': 11, 'direction': 1, 'homing_offset': 0.25}}
    write_calibration_atomic(str(dest), calib)
    assert validate_written_calibration(str(dest), calib)
    assert yaml.safe_load(dest.read_text())['a']['homing_offset'] == 0.25


def test_validate_detects_tampering(tmp_path):
    """回读校验必须能发现被改动的值。"""
    dest = tmp_path / 'calibration.yaml'
    calib = {'a': {'id': 11, 'direction': 1, 'homing_offset': 0.25}}
    write_calibration_atomic(str(dest), calib)
    dest.write_text(yaml.safe_dump(
        {'a': {'id': 11, 'direction': 1, 'homing_offset': 9.99}}))
    assert not validate_written_calibration(str(dest), calib)


def test_restore_removes_new_file(tmp_path):
    """原先不存在 → 回滚应删除文件。"""
    dest = tmp_path / 'new.yaml'
    write_calibration_atomic(str(dest), {'a': {'id': 1}})
    restore_file_atomic(str(dest), None)
    assert not dest.exists()


def test_restore_recovers_previous_bytes(tmp_path):
    """原先存在 → 回滚应恢复原内容。"""
    dest = tmp_path / 'c.yaml'
    original = b'a:\n  id: 11\n'
    dest.write_bytes(original)
    write_calibration_atomic(str(dest), {'b': {'id': 12}})
    restore_file_atomic(str(dest), original)
    assert dest.read_bytes() == original


def test_no_tmp_file_left_behind(tmp_path):
    """原子写不应留下 .tmp 残骸。"""
    dest = tmp_path / 'calibration.yaml'
    write_calibration_atomic(str(dest), {'a': {'id': 11}})
    assert not (tmp_path / 'calibration.yaml.tmp').exists()


# ---------------------------------------------------------------------------
# URDF 解析
# ---------------------------------------------------------------------------

_URDF = """<?xml version="1.0"?>
<robot name="lite">
  <ros2_control name="LiteLeftArm" type="system">
    <hardware><plugin>lite_driver/LiteDriverSystem</plugin></hardware>
    <joint name="j1">
      <param name="can_id">11</param>
      <param name="direction">-1</param>
      <param name="lower_limit">-3.14</param>
      <param name="upper_limit">0.78</param>
    </joint>
    <joint name="j2">
      <param name="can_id">12</param>
      <param name="lower_limit">-1.0</param>
      <param name="upper_limit">1.0</param>
    </joint>
  </ros2_control>
  <ros2_control name="LiteSystem" type="system">
    <joint name="sim_joint">
      <param name="some_other">x</param>
    </joint>
  </ros2_control>
</robot>
"""


_TWO_BUS_URDF = """<?xml version="1.0"?>
<robot name="lite">
  <ros2_control name="LiteLeftArm" type="system">
    <hardware>
      <plugin>lite_driver/LiteDriverSystem</plugin>
      <param name="can_interface">can0</param>
    </hardware>
    <joint name="l1">
      <param name="can_id">11</param>
      <param name="lower_limit">-1.0</param>
      <param name="upper_limit">1.0</param>
    </joint>
    <joint name="l2">
      <param name="can_id">12</param>
      <param name="lower_limit">-1.0</param>
      <param name="upper_limit">1.0</param>
    </joint>
  </ros2_control>
  <ros2_control name="LiteRightArm" type="system">
    <hardware>
      <plugin>lite_driver/LiteDriverSystem</plugin>
      <param name="can_interface">can1</param>
    </hardware>
    <joint name="r1">
      <param name="can_id">21</param>
      <param name="lower_limit">-1.0</param>
      <param name="upper_limit">1.0</param>
    </joint>
    <joint name="r2">
      <param name="can_id">22</param>
      <param name="lower_limit">-1.0</param>
      <param name="upper_limit">1.0</param>
    </joint>
  </ros2_control>
</robot>
"""


def test_parse_robot_description():
    """解析出带 can_id 的关节；direction 缺省为 +1。"""
    specs = parse_robot_description(_URDF)
    assert set(specs) == {'j1', 'j2'}
    assert specs['j1'].can_id == 11
    assert specs['j1'].direction == -1
    assert math.isclose(specs['j1'].lower, -3.14)
    assert math.isclose(specs['j1'].upper, 0.78)
    # j2 未写 direction → 默认 +1
    assert specs['j2'].direction == 1


def test_parse_captures_can_interface_per_hardware_block():
    """回归：can_interface 是**硬件段**参数，必须按 <ros2_control> 块捕获。

    两条总线（can0/can1）的关节必须各自带上自己的接口名，否则归零时
    会把全部 ID 发到同一条总线，另一条上的电机会静默失败。
    """
    specs = parse_robot_description(_TWO_BUS_URDF)
    assert specs['l1'].can_interface == 'can0'
    assert specs['l2'].can_interface == 'can0'
    assert specs['r1'].can_interface == 'can1'
    assert specs['r2'].can_interface == 'can1'


def test_parse_marks_missing_can_interface():
    """没有 can_interface 的块 → 空串，调用方据此报错而不是瞎猜。"""
    specs = parse_robot_description(_URDF)
    assert specs['j1'].can_interface == ''


def test_parse_skips_joints_without_can_id():
    """没有 can_id 的关节（sim/mock）必须跳过。"""
    specs = parse_robot_description(_URDF)
    assert 'sim_joint' not in specs


def test_parse_rejects_bad_direction():
    """direction 不是 ±1 时报错，而不是静默当成 +1。"""
    bad = _URDF.replace('<param name="direction">-1</param>',
                        '<param name="direction">7</param>')
    with pytest.raises(CalibrationError, match='direction'):
        parse_robot_description(bad)


def test_parse_rejects_empty():
    """找不到任何可标定关节时必须明确报错。"""
    with pytest.raises(CalibrationError, match='没找到'):
        parse_robot_description('<robot name="x"/>')


def test_parse_rejects_malformed_xml():
    """XML 语法错误应转成 CalibrationError 而不是裸 ParseError。"""
    with pytest.raises(CalibrationError, match='解析失败'):
        parse_robot_description('<robot><unclosed>')


# ---------------------------------------------------------------------------
# raw/joint 换算
# ---------------------------------------------------------------------------

def test_raw_from_joint_is_its_own_inverse():
    """direction 为 ±1，故正反换算应互为逆。"""
    for d in (1, -1):
        spec = JointSpec('j', can_id=1, direction=d, lower=-1.0, upper=1.0)
        for q in (-0.7, 0.0, 0.33):
            raw = raw_from_joint(spec, q)
            # q = direction × raw
            assert math.isclose(spec.direction * raw, q, abs_tol=1e-12)


# ---------------------------------------------------------------------------
# 归零：安全闸
# ---------------------------------------------------------------------------

def test_zero_requires_explicit_confirm():
    """未显式确认时必须拒绝 —— 这是防误触固件写入的硬闸。"""
    with pytest.raises(CalibrationError, match='永久改写'):
        zeroing.zero_motors('can0', [11], confirm=False)


def test_zero_rejects_empty_ids():
    """空列表没有意义，应拒绝。"""
    with pytest.raises(CalibrationError, match='为空'):
        zeroing.zero_motors('can0', [], confirm=True)


def test_parse_zeroed_ids_extracts_summary():
    """能从 set_zero 的汇总表里解析出成功归零的 ID。"""
    out = (
        '=== 汇总 ===\n'
        '  ID     归零前(rad)      归零后(rad)      结果\n'
        '  11     1.2345           0.0000           ✅\n'
        '  12     2.0000           1.5000           ❌\n'
    )
    assert zeroing.parse_zeroed_ids(out) == [11]


def test_parse_zeroed_ids_returns_none_when_absent():
    """输出里没有汇总表时返回 None（不应因此让标定失败）。"""
    assert zeroing.parse_zeroed_ids('随便什么输出') is None


def test_find_set_zero_uses_ament_prefix(tmp_path, monkeypatch):
    """回归：set_zero 装在 lib/<pkg>/ 下，**不在 PATH** 上。

    早期实现用 shutil.which('set_zero')，即使 source 过工作区也必然失败
    （实测报"找不到 set_zero 可执行文件"）。这里锁定正确来源：
    AMENT_PREFIX_PATH/lib/<zeroing._PKG>/set_zero。

    ⚠️ 用 `zeroing._PKG` 而不是写死包名：这个包名已经错过一次
       （原先是参考工程的 `robstride_hardware`，本工作区不存在，
       导致 `--zero` / `check_zero` 恒报 Package not found）。
       写死会再次漂移，所以这里以 `_PKG` 为唯一事实来源。
    """
    exe_dir = tmp_path / 'lib' / zeroing._PKG
    exe_dir.mkdir(parents=True)
    exe = exe_dir / 'set_zero'
    exe.write_text('#!/bin/sh\n')
    exe.chmod(0o755)

    monkeypatch.setenv('AMENT_PREFIX_PATH', str(tmp_path))
    # 即便 PATH 里什么都没有，也应能从 AMENT_PREFIX_PATH 找到
    monkeypatch.setenv('PATH', '')
    assert zeroing.find_set_zero() == [str(exe)]


def test_find_set_zero_falls_back_to_ros2_run(tmp_path, monkeypatch):
    """没有 libexec 目录时退回 `ros2 run`（只要 ros2 在）。"""
    fake_bin = tmp_path / 'bin'
    fake_bin.mkdir()
    ros2 = fake_bin / 'ros2'
    ros2.write_text('#!/bin/sh\n')
    ros2.chmod(0o755)

    monkeypatch.setenv('AMENT_PREFIX_PATH', str(tmp_path / 'nope'))
    monkeypatch.setenv('PATH', str(fake_bin))
    assert zeroing.find_set_zero() == ['ros2', 'run', zeroing._PKG, 'set_zero']


def test_find_set_zero_reports_actionable_error(tmp_path, monkeypatch):
    """两者都不可用时，错误信息要告诉用户怎么做。"""
    monkeypatch.setenv('AMENT_PREFIX_PATH', '')
    monkeypatch.setenv('PATH', '')
    with pytest.raises(CalibrationError, match='source install/setup.bash'):
        zeroing.find_set_zero()


# ---------------------------------------------------------------------------
# 夹爪：开度反解 + closed/open 端点
# ---------------------------------------------------------------------------
#
# 驱动对 interface_type=gripper_opening 的关节发布**开度**（米），
# 而不是原始位置。标定必须精确反解出 signed_raw，再用扫行程的极值
# 作为 closed_position / open_position。这里把驱动那侧的公式拿过来
# 正演一遍，再验证我们反解正确 —— 两边公式一致才算数。

def _gripper_spec(direction=1):
    """与 URDF 的 left_gripper 一致：prismatic [0, 0.047] 米，direction=1。"""
    return JointSpec('left_gripper', can_id=18, direction=direction,
                     lower=0.0, upper=0.047,
                     interface_type='gripper_opening')


def _driver_forward(spec, signed_raw, probe_closed, probe_open):
    """驱动侧正演：signed_raw → /joint_states 的开度（米）。

    对应 LiteDriverSystem::joint_position_from_raw 的夹爪分支。
    """
    span = spec.upper - spec.lower
    opening = (signed_raw - probe_closed) / (probe_open - probe_closed)
    opening = min(1.0, max(0.0, opening))          # clamp
    return spec.lower + opening * span


def test_gripper_roundtrip_under_wide_probe():
    """探针窗口够宽 → 反解应当与正演严格互逆。"""
    spec = _gripper_spec()
    for raw in (-0.4, -0.05, 0.0, 0.31, 1.7, -7.5):
        q = _driver_forward(spec, raw, GRIPPER_PROBE_CLOSED, GRIPPER_PROBE_OPEN)
        got = gripper_raw_from_joint(spec, q)
        assert got == pytest.approx(raw, abs=1e-9)


def test_gripper_saturation_is_detected():
    """恒等端点（closed=0/open=1）下原始位置越界会被 clamp → 必须报错。

    这正是"bringup 没挂探针文件"的典型症状，不能静默给个错的原始位置。
    """
    spec = _gripper_spec()
    # raw=5.0 在 identity(0..1) 下会被 clamp 到 1.0 → 反解不可信
    q = _driver_forward(spec, 5.0, 0.0, 1.0)
    with pytest.raises(GripperSaturated):
        gripper_raw_from_joint(spec, q, 0.0, 1.0)


def test_gripper_saturation_at_lower_end():
    """下端点 clamp 同样要被抓到。"""
    spec = _gripper_spec()
    q = _driver_forward(spec, -3.0, 0.0, 1.0)
    with pytest.raises(GripperSaturated):
        gripper_raw_from_joint(spec, q, 0.0, 1.0)


def test_gripper_invalid_limits_rejected():
    """缺端点 / upper<=lower → 明确报错，不做除法。"""
    spec = JointSpec('g', can_id=18, direction=1, lower=0.0, upper=0.0,
                     interface_type='gripper_opening')
    with pytest.raises(CalibrationError, match='upper_limit'):
        gripper_raw_from_joint(spec, 0.01)


def test_sample_value_dispatch():
    """普通关节走 raw_from_joint，夹爪走反解 —— 分派不能错。"""
    arm = JointSpec('j', can_id=11, direction=-1, lower=-1.0, upper=1.0)
    assert sample_value_from_joint(arm, 0.25) == raw_from_joint(arm, 0.25)

    g = _gripper_spec()
    q = _driver_forward(g, 0.7, GRIPPER_PROBE_CLOSED, GRIPPER_PROBE_OPEN)
    assert sample_value_from_joint(g, q) == pytest.approx(0.7, abs=1e-9)


def test_solve_gripper_endpoints_default_polarity():
    """默认：closed = 采样最小值；open = closed + 330°（不再取 max）。"""
    g = _gripper_spec()
    s = JointSamples()
    for v in (-0.25, 0.0, 0.9):
        s.update(v)
    ep = solve_gripper_endpoints(g, s)
    assert ep['closed_position'] == pytest.approx(-0.25)
    assert ep['open_position'] == pytest.approx(-0.25 + math.radians(330.0))


def test_solve_gripper_endpoints_reverse():
    """--gripper-reverse：closed = 采样最大值；open = closed − 330°。"""
    g = _gripper_spec()
    s = JointSamples()
    for v in (-0.25, 0.0, 0.9):
        s.update(v)
    ep = solve_gripper_endpoints(g, s, reverse=True)
    assert ep['closed_position'] == pytest.approx(0.9)
    assert ep['open_position'] == pytest.approx(0.9 - math.radians(330.0))


def test_solve_gripper_endpoints_max_does_not_matter():
    """只测闭合端：采样最大值（扳开多少）完全不参与解算。"""
    g = _gripper_spec()
    out = []
    for hi in (-0.2, 0.5, 3.0):
        s = JointSamples(); s.update(-0.25); s.update(hi)
        out.append(solve_gripper_endpoints(g, s))
    for ep in out:
        assert ep['closed_position'] == pytest.approx(-0.25)
        assert ep['open_position'] == pytest.approx(-0.25 + math.radians(330.0))


def test_solve_gripper_endpoints_span_configurable():
    """跨度可配置（默认 330°），非法值必须明确报错。"""
    g = _gripper_spec()
    s = JointSamples(); s.update(-0.25); s.update(0.5)
    ep = solve_gripper_endpoints(g, s, open_span_deg=200.0)
    assert ep['open_position'] - ep['closed_position'] == pytest.approx(
        math.radians(200.0))
    for bad in (0.0, -330.0, 360.0, 361.0, float('nan'), float('inf')):
        with pytest.raises(CalibrationError, match='跨度'):
            solve_gripper_endpoints(g, s, open_span_deg=bad)


def _samples(values):
    s = JointSamples()
    for v in values:
        s.update(v)
    return s


def test_build_calibration_gripper_schema():
    """夹爪条目必须是 closed/open 端点，且带 interface_type；不能有 homing_offset。"""
    g = _gripper_spec()
    closed = -0.3
    # 只采到闭合端附近即可；open 由 closed + 330° 推出
    out = build_calibration({'left_gripper': g},
                            {'left_gripper': _samples([closed, closed + 0.1])},
                            min_sweep=0.5, gripper_min_sweep=0.005)
    e = out['left_gripper']
    assert e['interface_type'] == 'gripper_opening'
    assert e['closed_position'] == pytest.approx(closed)
    assert e['open_position'] == pytest.approx(closed + math.radians(330.0))
    assert 'homing_offset' not in e
    assert e['id'] == 18


def test_build_calibration_arm_schema_unchanged():
    """普通关节条目仍只有 id/direction/homing_offset（不能回归）。"""
    arm = JointSpec('j', can_id=11, direction=1, lower=-1.0, upper=1.0)
    out = build_calibration({'j': arm}, {'j': _samples([-1.0, 1.0])},
                            min_sweep=0.5)
    assert set(out['j']) == {'id', 'direction', 'homing_offset'}


def test_gripper_uses_its_own_smaller_threshold():
    """★ 关键：夹爪采样行程 0.047 rad 必须**通过** gripper_min_sweep，
    而不是被 min_sweep=0.5 一票否决。

    这正是"mode:=arms_grippers 永远标不过去"的根因回归用例。
    """
    g = _gripper_spec()
    out = build_calibration(
        {'left_gripper': g},
        {'left_gripper': _samples([0.0, 0.047])},
        min_sweep=0.5, gripper_min_sweep=0.005)
    assert out['left_gripper']['closed_position'] == pytest.approx(0.0)
    assert out['left_gripper']['open_position'] == pytest.approx(
        math.radians(330.0))


def test_gripper_still_rejected_when_barely_moved():
    """但"几乎没动"仍要拒绝 —— 阈值小不等于没有阈值。"""
    g = _gripper_spec()
    with pytest.raises(CalibrationError, match='夹爪行程'):
        build_calibration({'left_gripper': g},
                          {'left_gripper': _samples([0.0, 0.0001])},
                          min_sweep=0.5, gripper_min_sweep=0.005)


def test_mixed_arms_and_grippers():
    """混合一次：臂按 0.5 校验、夹爪按 0.005，各自 schema 正确。"""
    arm = JointSpec('j', can_id=11, direction=1, lower=-1.0, upper=1.0)
    g = _gripper_spec()
    stroke = math.radians(330.0)
    out = build_calibration(
        {'j': arm, 'left_gripper': g},
        {'j': _samples([-1.0, 1.0]), 'left_gripper': _samples([0.0, stroke])},
        min_sweep=0.5, gripper_min_sweep=0.005)
    assert 'homing_offset' in out['j']
    assert out['left_gripper']['closed_position'] == pytest.approx(0.0)
    assert out['left_gripper']['open_position'] == pytest.approx(stroke)

    # 臂不动 → 整体拒绝（夹爪够也没用，fail-closed）
    with pytest.raises(CalibrationError, match='j: 行程'):
        build_calibration(
            {'j': arm, 'left_gripper': g},
            {'j': _samples([0.0, 0.1]), 'left_gripper': _samples([0.0, stroke])},
            min_sweep=0.5, gripper_min_sweep=0.005)


def test_gripper_endpoints_survive_write_and_validate(tmp_path):
    """端点是 float，写盘 + 回读校验必须认得（含新增的 interface_type 字符串）。"""
    g = _gripper_spec()
    closed = -0.3
    opened = closed + math.radians(330.0)
    out = build_calibration({'left_gripper': g},
                            {'left_gripper': _samples([closed, opened])},
                            min_sweep=0.5, gripper_min_sweep=0.005)
    path = tmp_path / 'cal.yaml'
    write_calibration_atomic(str(path), out)
    assert validate_written_calibration(str(path), out)
    loaded = yaml.safe_load(path.read_text(encoding='utf-8'))
    assert loaded['left_gripper']['closed_position'] == pytest.approx(closed)
    assert loaded['left_gripper']['open_position'] == pytest.approx(opened)


# ===========================================================================
# SweepFit：采样跨度 vs URDF 跨度 —— 标定居中偏差的唯一来源
# ===========================================================================
#
# 背景（实测）：三个关节报「上电初值就在 URDF 区间外」，越界量只有
# 0.0006 / 0.0037 / 0.0077 rad。`homing_offset` 是把**采样区间居中**到 URDF
# 限位上，所以两端最终落在哪里完全由两个跨度之差决定：
#
#     端点外溢 = (采样跨度 − URDF跨度) / 2
#
# 这个量此前从来没被算出来过，导致上面那条链只能靠猜。本组用例把它钉住。


def _fit(name, sampled_span, lower, upper, direction=-1):
    """构造一个只用于 analyze_sweep_fit 的 (spec, samples)。"""
    span = (upper - lower) if sampled_span is None else sampled_span
    spec = JointSpec(name, 11, direction, lower, upper)
    s = JointSamples()
    s.update(0.0)
    s.update(span)          # samples 只需 valid + sweep 正确
    return spec, s


def test_overhang_sign_means_urdf_is_conservative():
    """采样跨度 > URDF 跨度 ⇒ 真实机械上限在 URDF 之外（上限端偏差 = gap）。"""
    spec, sample = _fit('j', 2.0, -1.0, 1.0)          # URDF 跨度 2.0，采样 2.4
    s = JointSamples(); s.update(-1.2); s.update(1.2)
    fit = analyze_sweep_fit({'j': spec}, {'j': s})[0]
    assert fit.sampled_span == pytest.approx(2.4)
    assert fit.urdf_span == pytest.approx(2.0)
    assert fit.gap == pytest.approx(+0.4)             # 上限端偏差 = +0.4（下端锚定）
    assert fit.overhang == pytest.approx(+0.2)        # 旧 UI 口径 = gap/2（仅显示用）


def test_overhang_negative_means_under_swept():
    """采样跨度 < URDF 跨度 ⇒ 没扫满，居中被拉偏。"""
    spec, _ = _fit('j', None, -1.0, 1.0)
    s = JointSamples(); s.update(-0.8); s.update(0.8)   # 采样跨度 1.6
    fit = analyze_sweep_fit({'j': spec}, {'j': s})[0]
    assert fit.gap == pytest.approx(-0.4)               # 上限端偏差 = -0.4
    assert fit.overhang == pytest.approx(-0.2)          # 旧 UI 口径 = gap/2


def test_exact_match_gives_zero_overhang():
    spec, _ = _fit('j', None, -1.5, 1.5)
    s = JointSamples(); s.update(-1.5); s.update(1.5)
    fit = analyze_sweep_fit({'j': spec}, {'j': s})[0]
    assert fit.gap == pytest.approx(0.0)
    assert fit.overhang == pytest.approx(0.0)


def test_grippers_are_skipped():
    """夹爪的关节值是米制开度，跨度对比没有意义（口径是 raw 端点）。"""
    g = JointSpec('g', 18, -1, 0.0, 0.047, interface_type='gripper_opening')
    s = JointSamples(); s.update(0.0); s.update(0.047)
    arm = JointSpec('a', 11, -1, -1.0, 1.0)
    sa = JointSamples(); sa.update(-1.0); sa.update(1.0)
    fits = analyze_sweep_fit({'g': g, 'a': arm}, {'g': s, 'a': sa})
    assert [f.name for f in fits] == ['a']


def test_invalid_samples_and_degenerate_limits_are_skipped():
    """没采到样本、或 URDF 区间退化（宽度 0）的关节必须跳过，不能崩。"""
    ok = JointSpec('ok', 11, -1, -1.0, 1.0)
    s_ok = JointSamples(); s_ok.update(-1.0); s_ok.update(1.0)

    never = JointSpec('never', 12, -1, -1.0, 1.0)
    s_never = JointSamples()                      # 没样本 → valid=False

    degenerate = JointSpec('degenerate', 13, -1, 0.5, 0.5)   # 宽度 0
    s_deg = JointSamples(); s_deg.update(0.5); s_deg.update(0.5)

    fits = analyze_sweep_fit(
        {'ok': ok, 'never': never, 'degenerate': degenerate},
        {'ok': s_ok, 'never': s_never, 'degenerate': s_deg})
    assert [f.name for f in fits] == ['ok']


# ===========================================================================
# 夹爪：只测闭合端，全开端 = 闭合 + 330°（2026-11 需求）
# ===========================================================================
#
# 不再把夹爪扳到两端取极值，也不再校验“实测 raw 跨度 330°±5°”——跨度是
# 推导量，恒为 330°(<360°)。只要求闭合端（采样最小值）真的到机械限位。
#
# 防删除解决的是"整份重写"的副作用：默认 `mode:=arms` 的结果不含夹爪，
# 直接写会静默删掉旧文件里的夹爪端点；node 在写盘前用两个纯函数判断。

def _gripper_closed_samples(closed=-0.3, travel=0.05):
    """构造“只往闭合端扫了一小段”的采样（全开端不需要扫）。"""
    return _samples([closed, closed + travel])


def test_gripper_open_span_defaults_to_330():
    """默认推导跨度 = 330°，且必须 <360°（整圈折算唯一性）。"""
    assert GRIPPER_OPEN_SPAN_DEG == 330.0
    assert 0.0 < GRIPPER_OPEN_SPAN_DEG < 360.0


def test_gripper_open_derived_from_min_not_max():
    """open 只由采样最小值 + 330° 推出；采样最大值（扳开多少）无关。"""
    g = _gripper_spec()
    for travel in (0.01, 0.5, 2.0):
        out = build_calibration(
            {'left_gripper': g},
            {'left_gripper': _gripper_closed_samples(-0.3, travel)},
            min_sweep=0.5, gripper_min_sweep=0.005)
        assert out['left_gripper']['closed_position'] == pytest.approx(-0.3)
        assert out['left_gripper']['open_position'] == pytest.approx(
            -0.3 + math.radians(330.0))


def test_gripper_open_span_configurable():
    """跨度可配置：给 200° 时 open = closed + 200°。"""
    g = _gripper_spec()
    out = build_calibration(
        {'left_gripper': g},
        {'left_gripper': _gripper_closed_samples(-0.3)},
        min_sweep=0.5, gripper_min_sweep=0.005,
        gripper_open_span_deg=200.0)
    assert out['left_gripper']['open_position'] -         out['left_gripper']['closed_position'] == pytest.approx(
            math.radians(200.0))


def test_gripper_open_span_rejects_invalid():
    """跨度必须 0 < span < 360；非法值明确报错，而不是静默写出坏端点。"""
    g = _gripper_spec()
    samples = {'left_gripper': _gripper_closed_samples()}
    for bad in (0.0, -330.0, 360.0, 361.0, float('nan'), float('inf')):
        with pytest.raises(CalibrationError, match='gripper_open_span_deg'):
            build_calibration({'left_gripper': g}, samples,
                              min_sweep=0.5,
                              gripper_open_span_deg=bad)


def test_gripper_old_350deg_sample_is_no_longer_rejected():
    """旧机构 349.5° 采样不再触发“行程窗口拒绝”；推导跨度恒为 330°。"""
    g = _gripper_spec()
    out = build_calibration(
        {'left_gripper': g},
        {'left_gripper': _samples([0.0, math.radians(349.5)])},
        min_sweep=0.5, gripper_min_sweep=0.005)
    assert out['left_gripper']['closed_position'] == pytest.approx(0.0)
    assert out['left_gripper']['open_position'] == pytest.approx(
        math.radians(330.0))


def test_gripper_reverse_uses_max_as_closed():
    """--gripper-reverse：closed = 采样最大值，open = closed − 330°。"""
    g = _gripper_spec()
    samples = {'left_gripper': _samples([-0.2, 0.8])}
    out = build_calibration({'left_gripper': g}, samples, min_sweep=0.5,
                            gripper_reverse=True)
    assert out['left_gripper']['closed_position'] == pytest.approx(0.8)
    assert out['left_gripper']['open_position'] == pytest.approx(
        0.8 - math.radians(330.0))


# 防“整份重写”静默删除夹爪条目——
@pytest.mark.parametrize('calibration, expected', [
    ({}, set()),
    ({'a': {'id': 11, 'direction': 1, 'homing_offset': 0.1}}, set()),
    ({'left_gripper': {'id': 18, 'direction': -1,
                       'interface_type': 'gripper_opening',
                       'closed_position': -0.3, 'open_position': 5.4}},
     {'left_gripper'}),
    # 没写 interface_type，但两个端点齐全 → 驱动也会按夹爪处理
    ({'right_gripper': {'id': 28,
                        'closed_position': -0.2, 'open_position': 5.8}},
     {'right_gripper'}),
    # 端点不全且没有 interface_type → 不按夹爪处理
    ({'g': {'id': 18, 'closed_position': 0.0}}, set()),
    # interface_type 写的是普通关节，但端点齐全 → 端点优先（与驱动三来源一致）
    ({'g': {'id': 18, 'interface_type': 'joint_position',
            'closed_position': 0.0, 'open_position': 1.0}}, {'g'}),
    # 非 dict 条目必须跳过，不能崩
    ({'a': None, 'b': 'nope', 'c': {'id': 1}}, set()),
])
def test_gripper_entry_names(calibration, expected):
    assert gripper_entry_names(calibration) == expected


def test_gripper_entry_names_tolerates_non_mapping():
    """旧文件解析出非映射（None / list）时返回空集合，而不是抛异常。"""
    assert gripper_entry_names(None) == set()
    assert gripper_entry_names(['not', 'a', 'dict']) == set()


@pytest.mark.parametrize('old, new, allow, expected', [
    (set(), set(), False, (True, [])),
    ({'a'}, {'a'}, False, (True, [])),
    ({'a'}, set(), False, (False, ['a'])),
    ({'b', 'a'}, set(), False, (False, ['a', 'b'])),   # missing 必须排序稳定
    ({'a'}, set(), True, (True, ['a'])),               # allow_drop 放行但仍返回
    ({'a'}, {'b'}, False, (False, ['a'])),
    (['a'], ['a'], False, (True, [])),                 # 接受 list
])
def test_check_gripper_entries_preserved(old, new, allow, expected):
    ok, missing = check_gripper_entries_preserved(
        old, new, allow_drop=allow)
    assert (ok, missing) == expected


def test_invalid_open_span_writes_nothing(tmp_path):
    """非法跨度被拒时**零写入**：现有文件一个字节都不能动。"""
    dest = tmp_path / 'calibration.yaml'
    dest.write_text('left_gripper:\n  id: 18\n', encoding='utf-8')
    before = dest.read_bytes()
    g = _gripper_spec()
    with pytest.raises(CalibrationError, match='gripper_open_span_deg'):
        build_calibration({'left_gripper': g},
                          {'left_gripper': _gripper_closed_samples()},
                          min_sweep=0.5, gripper_open_span_deg=360.0)
    assert dest.read_bytes() == before


def test_drop_guard_rejects_before_write(tmp_path):
    """旧文件有夹爪、本次结果没有 → 默认拒绝；拒绝发生在写盘之前。"""
    dest = tmp_path / 'calibration.yaml'
    old = {
        'left_gripper': {'id': 18, 'direction': -1,
                         'interface_type': 'gripper_opening',
                         'closed_position': -0.3, 'open_position': 5.4},
        'j': {'id': 11, 'direction': 1, 'homing_offset': 0.1},
    }
    dest.write_text(yaml.safe_dump(old, sort_keys=False), encoding='utf-8')
    before = dest.read_bytes()

    arm = JointSpec('j', can_id=11, direction=1, lower=-1.0, upper=1.0)
    new = build_calibration({'j': arm}, {'j': _samples([-1.0, 1.0])},
                            min_sweep=0.5)

    ok, missing = check_gripper_entries_preserved(
        gripper_entry_names(old), gripper_entry_names(new))
    assert not ok and missing == ['left_gripper']
    assert dest.read_bytes() == before      # node 在写盘前抛错，文件未动

    # allow_drop 放行，但 missing 仍如实返回（node 用它打 WARN）
    ok2, missing2 = check_gripper_entries_preserved(
        gripper_entry_names(old), gripper_entry_names(new),
        allow_drop=True)
    assert ok2 and missing2 == ['left_gripper']


def test_drop_guard_accepts_when_gripper_kept():
    """本次结果仍含夹爪端点（同一关节名）→ 必须放行。"""
    old = {'left_gripper': {'id': 18, 'direction': -1,
                            'interface_type': 'gripper_opening',
                            'closed_position': -0.3, 'open_position': 5.4}}
    g = _gripper_spec()
    new = build_calibration(
        {'left_gripper': g},
        {'left_gripper': _gripper_closed_samples()},
        min_sweep=0.5)
    ok, missing = check_gripper_entries_preserved(
        gripper_entry_names(old), gripper_entry_names(new))
    assert ok and missing == []
