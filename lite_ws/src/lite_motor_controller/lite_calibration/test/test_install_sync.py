# Copyright (c) 2026
# Licensed under the Apache License, Version 2.0

"""标定结果的 install 副本同步测试。

===========================================================================
钉住的性质：**标定之后不需要 rebuild**
===========================================================================

`lite_bringup` 的默认 `calibration_file` 走 `FindPackageShare('lite_calibration')`
→ 解析到 **install/** 里的副本；而标定器写的是 **src/**。两份拷贝一旦不同步，
驱动照旧拿不到夹爪端点、退回恒等 raw 0.0..1.0，opening 在约 1 rad(≈57°) 就
饱和 —— 现象是「电机在转、RViz 里夹爪不跟手」。

实测踩过这个坑（标定成功但漏了 `colcon build --packages-select lite_calibration`），
所以 `_publish_to_install_space()` 负责把 install 副本一起刷新，让标定**立即生效**。
本文件把这条行为钉死。
"""

from __future__ import annotations

from pathlib import Path

import pytest

# node.py 依赖 rclpy（它是个 rclpy Node 的实现），没 ROS 环境就跳过整个文件。
pytest.importorskip('rclpy', reason='需要 ROS 环境（node.py 依赖 rclpy）')

from lite_calibration import node as node_mod  # noqa: E402


def _fake_install(tmp_path: Path, monkeypatch, *, create: str | None) -> Path:
    """造一个假的 install 布局，并把 get_package_share_directory 指向它。"""
    share = tmp_path / 'install' / 'lite_calibration' / 'share' / 'lite_calibration'
    cfg = share / 'config'
    cfg.mkdir(parents=True)
    if create is not None:
        (cfg / create).write_text('# STALE\n', encoding='utf-8')

    import ament_index_python.packages as aip
    monkeypatch.setattr(
        aip, 'get_package_share_directory', lambda _pkg: str(share))
    return cfg


def test_refreshes_existing_installed_copy(tmp_path, monkeypatch):
    """install 里有同名副本 → 就地刷新，于是无需 rebuild。"""
    src = tmp_path / 'src' / 'calibration.yaml'
    src.parent.mkdir()
    src.write_text(
        'left_gripper:\n'
        '  interface_type: gripper_opening\n'
        '  closed_position: -6.3194\n'
        '  open_position: -0.5285\n',
        encoding='utf-8')

    cfg = _fake_install(tmp_path, monkeypatch, create='calibration.yaml')
    installed = cfg / 'calibration.yaml'
    assert installed.read_text(encoding='utf-8') == '# STALE\n'

    node_mod._publish_to_install_space(src)

    assert installed.read_text(encoding='utf-8') == src.read_text(encoding='utf-8')
    assert not (cfg / 'calibration.yaml.tmp').exists(), \
        '临时文件必须已被 rename 掉（原子写入）'


def test_leaves_install_untouched_without_same_named_copy(tmp_path, monkeypatch):
    """`--output /tmp/foo.yaml` 这类临时输出不得污染 install 的 config 目录。"""
    src = tmp_path / 'foo.yaml'
    src.write_text('x: 1\n', encoding='utf-8')

    cfg = _fake_install(tmp_path, monkeypatch, create='calibration.yaml')
    before = sorted(p.name for p in cfg.iterdir())

    node_mod._publish_to_install_space(src)

    assert sorted(p.name for p in cfg.iterdir()) == before, '不应新建 foo.yaml'
    assert (cfg / 'calibration.yaml').read_text(encoding='utf-8') == '# STALE\n'


def test_symlinked_install_copy_is_left_alone(tmp_path, monkeypatch):
    """`colcon build --symlink-install` 时 install 副本就是 src 的符号链接。

    写它等于写自己（无害但多余），而且会破坏 symlink 语义 —— 必须跳过。
    """
    src = tmp_path / 'src' / 'calibration.yaml'
    src.parent.mkdir()
    src.write_text('a: 1\n', encoding='utf-8')

    cfg = _fake_install(tmp_path, monkeypatch, create=None)
    installed = cfg / 'calibration.yaml'
    installed.symlink_to(src)

    node_mod._publish_to_install_space(src)

    assert installed.is_symlink(), '符号链接必须保留'
    assert installed.read_text(encoding='utf-8') == 'a: 1\n'


def test_warn_fallback_does_not_raise(tmp_path, monkeypatch, capsys):
    """兜底告警只打印，不得抛异常（标定已经写盘成功了，不能因此失败）。"""
    src = tmp_path / 'bar.yaml'
    src.write_text('y: 2\n', encoding='utf-8')

    _fake_install(tmp_path, monkeypatch, create='calibration.yaml')
    node_mod._publish_to_install_space(src)  # 不应抛

    out = capsys.readouterr().out
    assert 'colcon build --packages-select lite_calibration' in out
