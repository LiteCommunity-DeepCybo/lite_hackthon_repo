"""mcp SDK v1（``FastMCP``）与 v2（``MCPServer``）的兼容层。

mcp 2.x 把 ``mcp.server.fastmcp.FastMCP`` 改名为 ``mcp.server.mcpserver.MCPServer``，
图片类型也搬了位置。我们只用两边都有的三样东西：``.tool()`` 装饰器、
``.streamable_http_app()``、以及一个图片内容块。传输细节（host/port/auth）放在
``mcp_http``，这样 SDK 版本的 settings 对象不会渗进契约。
"""

from __future__ import annotations

import base64
from typing import Any


def build_app(name: str) -> Any:
    """按已安装的 SDK 代次返回 MCP 应用实例。"""
    try:  # v1
        from mcp.server.fastmcp import FastMCP  # type: ignore

        return FastMCP(name)
    except Exception:
        pass
    try:  # v2
        from mcp.server.mcpserver import MCPServer  # type: ignore

        return MCPServer(name)
    except Exception as exc:  # pragma: no cover - 纯环境问题
        raise RuntimeError(
            "No usable mcp server class found (tried mcp.server.fastmcp.FastMCP for v1 and "
            "mcp.server.mcpserver.MCPServer for v2). Install with: pip install 'mcp>=1.8'"
        ) from exc


def sdk_major() -> int:
    """尽力取 SDK 主版本（1 或 2）；取不到返回 0。"""
    try:
        from importlib.metadata import version

        return int(str(version("mcp")).split(".")[0])
    except Exception:
        return 0


def image_content(data: bytes, fmt: str = "jpeg") -> Any:
    """把原始图像字节包成 MCP 图片内容块（v1/v2 各一处实现）。"""
    try:  # v1
        from mcp.server.fastmcp import Image  # type: ignore

        return Image(data=data, format=fmt)
    except Exception:
        pass
    try:  # v2
        from mcp.server.mcpserver.utilities.types import Image  # type: ignore

        return Image(data=data, format=fmt)
    except Exception as exc:  # pragma: no cover - 纯环境问题
        raise RuntimeError(
            "No usable MCP Image helper found; inline images require mcp>=1.8"
        ) from exc


def image_data_uri(data: bytes, fmt: str = "jpeg") -> str:
    """``data:image/jpeg;base64,...``，给只能渲染文本的客户端。"""
    return f"data:image/{fmt};base64,{base64.b64encode(data).decode('ascii')}"
