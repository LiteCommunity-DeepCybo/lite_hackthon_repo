"""Compatibility shim: mcp v1 (``FastMCP``) vs v2 (``MCPServer``).

mcp 2.x renamed ``mcp.server.fastmcp.FastMCP`` to ``mcp.server.mcpserver.MCPServer``
and moved the package layout. Both expose the same surface we rely on:

* ``.tool()`` decorator,
* ``.streamable_http_app()`` -> ASGI app,
* ``.run(transport=...)`` for stdio/sse.

We keep the transport details (host/port/auth) in ``mcp_http`` so neither SDK
version's settings object is part of our contract.
"""

from __future__ import annotations

import base64
from typing import Any


def build_app(name: str) -> Any:
    """Return an MCP application instance from whichever SDK generation is installed."""
    # v1: FastMCP
    try:
        from mcp.server.fastmcp import FastMCP  # type: ignore

        return FastMCP(name)
    except Exception:
        pass
    # v2: MCPServer
    try:
        from mcp.server.mcpserver import MCPServer  # type: ignore

        return MCPServer(name)
    except Exception as exc:  # pragma: no cover - environment problem
        raise RuntimeError(
            "No usable mcp server class found (tried mcp.server.fastmcp.FastMCP for v1 "
            "and mcp.server.mcpserver.MCPServer for v2). Install with: pip install 'mcp>=1.8'"
        ) from exc


def sdk_major() -> int:
    """Best-effort SDK major version (1 or 2); 0 when unknown."""
    try:
        from importlib.metadata import version

        return int(str(version("mcp")).split(".")[0])
    except Exception:
        return 0


def image_content(data: bytes, fmt: str = "jpeg") -> Any:
    """Wrap raw image bytes as an MCP image content block (v1 or v2 SDK).

    Returning ``[text, image]`` from a tool is supported by both generations; the
    helper only hides where the ``Image`` class lives. ``fmt`` is the MIME suffix
    (``jpeg``/``png``), not the file extension.
    """
    # v1: FastMCP ships the helper at the package root.
    try:
        from mcp.server.fastmcp import Image  # type: ignore

        return Image(data=data, format=fmt)
    except Exception:
        pass
    # v2: moved under utilities.types.
    try:
        from mcp.server.mcpserver.utilities.types import Image  # type: ignore

        return Image(data=data, format=fmt)
    except Exception as exc:  # pragma: no cover - environment problem
        raise RuntimeError(
            "No usable MCP Image helper found; returning inline images requires "
            "mcp>=1.8 (pip install 'mcp>=1.8')"
        ) from exc


def image_data_uri(data: bytes, fmt: str = "jpeg") -> str:
    """``data:image/jpeg;base64,...`` — for clients that only render text."""
    return f"data:image/{fmt};base64,{base64.b64encode(data).decode('ascii')}"
