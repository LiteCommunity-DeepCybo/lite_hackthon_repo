"""联调用例：需要一个**真实运行中的**服务，默认跳过。

    PHYSBRAIN_LIVE=1 python -m pytest tests/test_live.py -q
    # 可选：指向别的地址/图片
    PHYSBRAIN_MCP_URL=http://10.0.0.5:8800/mcp PHYSBRAIN_MCP_TOKEN=group-a \
    PHYSBRAIN_TEST_IMAGE=/tmp/scene.jpg PHYSBRAIN_LIVE=1 python -m pytest tests/test_live.py

为什么单独一个文件：CI 与本地纯逻辑测试不该依赖模型服务和 GPU；把"要真机"的断言
显式隔离，跑不起来时是 **skip** 而不是 fail。
"""

from __future__ import annotations

import base64
import json
import os
import pathlib

import pytest

pytestmark = pytest.mark.live

LIVE = os.environ.get("PHYSBRAIN_LIVE", "") not in ("", "0", "false")
URL = os.environ.get("PHYSBRAIN_MCP_URL", "http://127.0.0.1:8800/mcp")
TOKEN = os.environ.get("PHYSBRAIN_MCP_TOKEN", "")
IMAGE = os.environ.get("PHYSBRAIN_TEST_IMAGE", "")

skip_reason = "联调用例需要真实服务（设 PHYSBRAIN_LIVE=1）"


def _text_of(result) -> str:
    for block in getattr(result, "content", []) or []:
        text = getattr(block, "text", None)
        if text:
            return text
    return ""


def _call(tool: str, args: dict) -> dict:
    """同步跑一次 MCP 调用（避免额外引入 pytest-asyncio）。"""
    import asyncio

    from mcp import ClientSession

    try:
        from mcp.client.streamable_http import streamable_http_client  # v2
        import httpx2
    except Exception:  # pragma: no cover - v1 环境
        from mcp.client.streamable_http import streamablehttp_client as _v1

        async def run_v1():
            headers = {"Authorization": f"Bearer {TOKEN}"} if TOKEN else {}
            async with _v1(URL, headers=headers) as streams:
                async with ClientSession(streams[0], streams[1]) as s:
                    await s.initialize()
                    return _text_of(await s.call_tool(tool, args))

        return json.loads(asyncio.run(run_v1()))

    async def run():
        headers = {"Authorization": f"Bearer {TOKEN}"} if TOKEN else {}
        client = httpx2.AsyncClient(headers=headers, timeout=300.0)
        async with streamable_http_client(URL, http_client=client) as streams:
            async with ClientSession(streams[0], streams[1]) as s:
                await s.initialize()
                return _text_of(await s.call_tool(tool, args))

    return json.loads(asyncio.run(run()))


@pytest.mark.skipif(not LIVE, reason=skip_reason)
def test_capabilities_reports_reachable_model():
    cap = _call("pb_capabilities", {})
    assert cap["ok"] is True
    assert cap["model"]["reachable"] is True, cap["model"].get("error")
    assert cap["tools"] == ["pb_capabilities", "pb_locate"]
    assert "action_chunks" in cap["not_offered"]


@pytest.mark.skipif(not LIVE or not IMAGE or not pathlib.Path(IMAGE).is_file(),
                    reason="需要 PHYSBRAIN_TEST_IMAGE 指向一张真实图片")
def test_locate_on_a_real_image_returns_pixels_inside_the_frame():
    b64 = base64.b64encode(pathlib.Path(IMAGE).read_bytes()).decode()
    res = _call("pb_locate", {"image_base64": b64, "target": "the headphones"})
    assert res["ok"] is True, res.get("reason")
    w, h = res["image"]["width"], res["image"]["height"]
    assert 0 <= res["point_pixels"]["x"] <= w
    assert 0 <= res["point_pixels"]["y"] <= h
    assert res["coordinate_space"] in ("normalized_0_1000", "pixels")
