#!/usr/bin/env python3
"""黑客松只读探针：连上 physbrain_mcp，列出工具、问能力、定位一个对象。

用法：
    python examples/physbrain_probe.py
    python examples/physbrain_probe.py --image /tmp/scene.jpg --target "the red headphones"
    python examples/physbrain_probe.py --url http://10.0.0.5:8800/mcp --token group-a \
        --image /tmp/scene.jpg --target "the black mug" --out /tmp/annotated.jpg

兼容 mcp 1.x 与 2.x。只调用只读工具（pb_capabilities / pb_locate），不会让任何东西动。
"""

from __future__ import annotations

import argparse
import base64
import json
import pathlib
import sys


def _client_factory():
    """mcp 2.x 用 streamable_http_client + httpx2；1.x 用 streamablehttp_client(headers=...)。"""
    try:
        from mcp.client.streamable_http import streamable_http_client  # mcp >= 2
        import httpx2

        def build(url: str, token: str | None):
            headers = {"Authorization": f"Bearer {token}"} if token else {}
            client = httpx2.AsyncClient(headers=headers, timeout=180.0)
            return streamable_http_client(url, http_client=client)

        return build, "2.x"
    except Exception:
        pass
    try:
        from mcp.client.streamable_http import streamablehttp_client  # mcp 1.x

        def build(url: str, token: str | None):
            headers = {"Authorization": f"Bearer {token}"} if token else {}
            return streamablehttp_client(url, headers=headers)

        return build, "1.x"
    except Exception as exc:  # pragma: no cover
        raise SystemExit(f"没有可用的 mcp 客户端（pip install 'mcp>=1.8'）：{exc}") from exc


def _text_of(result) -> str:
    for block in getattr(result, "content", []) or []:
        text = getattr(block, "text", None)
        if text:
            return text
    return ""


def _first_image(result) -> bytes | None:
    """取第一个图片块；v2 客户端给的是 base64 字符串，v1 可能是 bytes。"""
    for block in getattr(result, "content", []) or []:
        data = getattr(block, "data", None)
        if data:
            return data if isinstance(data, (bytes, bytearray)) else base64.b64decode(data)
    return None


async def run(args) -> int:
    from mcp import ClientSession

    build, sdk = _client_factory()
    print(f"→ 连接 {args.url}（mcp {sdk}）")
    async with build(args.url, args.token) as streams:
        async with ClientSession(streams[0], streams[1]) as session:
            await session.initialize()
            tools = [t.name for t in (await session.list_tools()).tools]
            print(f"→ 服务端提供 {len(tools)} 个工具：{', '.join(tools)}\n")

            cap = json.loads(_text_of(await session.call_tool("pb_capabilities", {})) or "{}")
            model = cap.get("model", {})
            print("== 能力 ==")
            print(f"  能力     : {cap.get('capability', {}).get('summary')}")
            print(f"  模型     : {model.get('name')}  @ {model.get('base_url')}  "
                  f"可达={model.get('reachable')}")
            lim = cap.get("limits", {})
            print(f"  并发     : {lim.get('max_concurrent')}  排队上限 {lim.get('queue_wait_s')}s  "
                  f"每次目标数 {lim.get('targets_per_call')}")
            print(f"  沙箱目录 : {cap.get('image_input', {}).get('image_allow_dir')}")
            for key, why in (cap.get("not_offered") or {}).items():
                print(f"  不提供   : {key} —— {why}")
            print()

            if not args.image or not args.target:
                print("（未给 --image/--target，跳过定位；两者都给它就会真的指一次）")
                return 0

            img = pathlib.Path(args.image)
            if not img.is_file():
                print(f"!--image 不存在：{img}", file=sys.stderr)
                return 2

            print(f"== 定位（{img.name} → {args.target!r}）==")
            b64 = base64.b64encode(img.read_bytes()).decode()
            out = await session.call_tool("pb_locate",
                                          {"image_base64": b64, "target": args.target})
            res = json.loads(_text_of(out) or "{}")
            print(f"  ok={res.get('ok')}  延迟 {res.get('latency_s')}s  "
                  f"模型原话 {res.get('raw')!r}")
            if res.get("ok"):
                print(f"  归一化 : {res.get('point_normalized')}  "
                      f"（{res.get('coordinate_space')}）")
                print(f"  像素   : {res.get('point_pixels')}  图 {res.get('image')}")
                blob = _first_image(out)
                if blob and args.out:
                    pathlib.Path(args.out).write_bytes(blob)
                    print(f"  标注图 : {args.out}")
                elif blob:
                    print(f"  标注图 : 已返回（{len(blob)/1024:.0f} KB），"
                          "加 --out <路径> 可存盘")
            else:
                print(f"  没定位到：{res.get('reason')}")
            return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="physbrain_mcp 只读探针")
    ap.add_argument("--url", default="http://127.0.0.1:8800/mcp")
    ap.add_argument("--token", default=None)
    ap.add_argument("--image", default=None, help="本地图片路径（base64 发送）")
    ap.add_argument("--target", default=None, help="要定位的对象，如 'the black mug'")
    ap.add_argument("--out", default=None, help="把返回的标注图存到这里")
    args = ap.parse_args()

    import asyncio

    try:
        return asyncio.run(run(args))
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
