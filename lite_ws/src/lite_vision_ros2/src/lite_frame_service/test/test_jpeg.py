"""JPEG SOF 尺寸解析测试（无 ROS、无依赖）。"""

from __future__ import annotations

import struct

import pytest

from lite_frame_service.jpeg import image_size


def fake_jpeg(width: int, height: int, sof: int = 0xC0, prefix: bytes = b"") -> bytes:
    body = struct.pack(">H", 17) + b"\x08" + struct.pack(">HH", height, width) + b"\x03" + b"\x00" * 9
    return b"\xff\xd8" + prefix + bytes([0xFF, sof]) + body + b"\xff\xd9"


def test_sof0_dimensions() -> None:
    assert image_size(fake_jpeg(1280, 720)) == (1280, 720)


def test_sof2_progressive_dimensions() -> None:
    assert image_size(fake_jpeg(640, 480, sof=0xC2)) == (640, 480)


def test_leading_segments_are_skipped() -> None:
    # APP0(JFIF) 段：0xFFE0 + 长度 16 + 14 字节内容
    app0 = bytes([0xFF, 0xE0]) + struct.pack(">H", 16) + b"JFIF\x00\x01\x01\x00\x00\x01\x00\x01\x00\x00"
    assert image_size(b"\xff\xd8" + app0 + fake_jpeg(320, 240)[2:]) == (320, 240)


def test_dht_is_not_mistaken_for_sof() -> None:
    dht = bytes([0xFF, 0xC4]) + struct.pack(">H", 4) + b"\x00\x00"
    assert image_size(b"\xff\xd8" + dht + fake_jpeg(800, 600)[2:]) == (800, 600)


def test_degenerate_inputs_return_zero() -> None:
    assert image_size(b"") == (0, 0)
    assert image_size(b"nope") == (0, 0)
    assert image_size(b"\xff\xd8") == (0, 0)
    assert image_size(b"\x89PNG\r\n\x1a\n") == (0, 0)
    truncated = fake_jpeg(1280, 720)[:10]
    assert image_size(truncated) == (0, 0)


def test_broken_length_field_does_not_loop_forever() -> None:
    # 声明长度 0 的段：必须直接放弃解析，而不是原地打转
    assert image_size(b"\xff\xd8\xff\xe0\x00\x00" + b"\x00" * 32) == (0, 0)
