"""JPEG 尺寸解析（无 ROS、无 PIL 依赖）。

只读 SOF 段头，几十字节就够；坏了返回 ``(0, 0)`` —— 我们宁可报不出来，也不猜。
"""

from __future__ import annotations

# SOF0..SOF15，排除 DHT(C4) / JPG(C8) / DAC(CC)
_SOF_MARKERS = frozenset(
    {0xC0, 0xC1, 0xC2, 0xC3, 0xC5, 0xC6, 0xC7, 0xC9, 0xCA, 0xCB, 0xCD, 0xCE, 0xCF}
)


def image_size(data: bytes) -> tuple[int, int]:
    """JPEG 字节 → ``(width, height)``；解析不了返回 ``(0, 0)``。"""
    if not data or len(data) < 4 or data[0] != 0xFF or data[1] != 0xD8:
        return 0, 0
    index = 2
    size = len(data)
    while index + 3 < size:
        if data[index] != 0xFF:
            index += 1                              # 段间填充字节，跳过
            continue
        marker = data[index + 1]
        if marker == 0xFF:                          # 填充
            index += 1
            continue
        if marker in (0xD8, 0xD9) or 0xD0 <= marker <= 0xD7:
            index += 2                              # 无长度字段
            continue
        length = int.from_bytes(data[index + 2:index + 4], "big")
        if length < 2 or index + 2 + length > size:
            return 0, 0
        if marker in _SOF_MARKERS:
            if index + 9 > size:
                return 0, 0
            height = int.from_bytes(data[index + 5:index + 7], "big")
            width = int.from_bytes(data[index + 7:index + 9], "big")
            return width, height
        index += 2 + length
    return 0, 0
