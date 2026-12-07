#!/usr/bin/env python3
"""黑客松只读探针：连上 MCP server，打印状态并抓一张图。**不会让机器人动。**

用法：
    pip install "mcp>=1.8"
    python examples/hackathon_probe.py --url http://127.0.0.1:8765/mcp --token 你的token
    python examples/hackathon_probe.py --url http://10.0.0.5:8765/mcp --token xxx --camera all --out /tmp

兼容 mcp 1.x 与 2.x；只调用只读工具（capabilities / get_* / get_camera_image）。
"""

from __future__ import annotations

import argparse
import asyncio
import base64
import json
import pathlib
import sys


def _client_factory():
    """mcp 2.x 用 streamable_http_client + httpx2；1.x 用 streamablehttp_client(headers=...)。"""
    try:
        from mcp.client.streamable_http import streamable_http_client  # mcp >= 2
        import httpx2  # mcp 2.x 的 HTTP 依赖

        def build(url: str, token: str | None):
            headers = {"Authorization": f"Bearer {token}"} if token else {}
            client = httpx2.AsyncClient(headers=headers, timeout=15.0)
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


READ_ONLY = ("capabilities", "get_status", "get_joint_state", "get_ee_state", "get_gripper_state")


async def run(args) -> int:
    from mcp import ClientSession

    build, sdk = _client_factory()
    print(f"→ 连接 {args.url}（mcp {sdk}）")
    async with build(args.url, args.token) as streams:
        async with ClientSession(streams[0], streams[1]) as session:
            await session.initialize()
            tools = [t.name for t in (await session.list_tools()).tools]
            print(f"→ 服务端提供 {len(tools)} 个工具\n")

            caps = json.loads((await session.call_tool("capabilities", {})).content[0].text)
            print("=== capabilities")
            print(f"  速率: {caps.get('rate_hz')} Hz   模式: {caps.get('available_modes')}   frame: {caps.get('pose_frame')}")
            print(f"  已 arm: {caps.get('armed')}   接口: {caps.get('interfaces')}")
            cams = caps.get("cameras") or {}
            print(f"  相机: { {k: v.get('available') for k, v in cams.items()} or '本机未接视觉'}")

            status = json.loads((await session.call_tool("get_status", {})).content[0].text)
            st = status.get("status", {})
            print("\n=== get_status")
            print(f"  armed={st.get('armed')} stopped={st.get('stopped')} mode={st.get('mode')}")
            print(f"  轨迹进度: {(st.get('plan') or {}).get('progress')}   规划中: {bool(st.get('planning'))}")
            print(f"  最近规划错误: {st.get('last_plan_error')}")
            down = st.get("downstream") or {}
            print(f"  下游: {down.get('state') if down.get('available') else '未收到 MoveStatus'}")

            joints = json.loads((await session.call_tool("get_joint_state", {})).content[0].text)
            if joints.get("ok"):
                print(f"\n=== get_joint_state（age {joints.get('age_s')} s）")
                for name, vals in list(joints["joints"].items())[:16]:
                    pos = vals.get("position")
                    unit = "m" if "gripper" in name else "rad"
                    print(f"  {name:<22} {pos:+.4f} {unit}")
            else:
                print(f"\n=== get_joint_state 失败：{joints.get('reason')}")

            ee = json.loads((await session.call_tool("get_ee_state", {})).content[0].text)
            if ee.get("ok"):
                print(f"\n=== get_ee_state（frame {ee.get('frame')}）")
                for arm, val in ee["arms"].items():
                    pos = ", ".join(f"{v:+.3f}" for v in val["position"])
                    print(f"  {arm:<6} xyz=({pos})  age={val.get('age_s')} s")

            if not args.no_image:
                res = await session.call_tool(
                    "get_camera_image",
                    {"camera": args.camera, "max_width": args.max_width, "wait_s": 0.5},
                )
                meta = json.loads(res.content[0].text)
                if not meta.get("ok"):
                    print(f"\n=== get_camera_image 失败：{meta.get('reason')}")
                else:
                    out = pathlib.Path(args.out or ".")
                    out.mkdir(parents=True, exist_ok=True)
                    for block, info in zip(res.content[1:], meta["images"], strict=False):
                        path = out / f"{info['camera']}.jpg"
                        path.write_bytes(base64.b64decode(block.data))
                        print(f"\n=== 图像已保存 {path}（{info['width']}x{info['height']}，age {info['age_s']} s）")
    return 0


def main() -> int:
    p = argparse.ArgumentParser(description="只读探针：看状态、抓图，不动机器人")
    p.add_argument("--url", default="http://127.0.0.1:8765/mcp", help="MCP endpoint（默认本机 8765）")
    p.add_argument("--token", default=None, help="Bearer token（主办方提供）")
    p.add_argument("--camera", default="head", help="head | wrist_left | wrist_right | all")
    p.add_argument("--max-width", type=int, default=640, help="下采样宽度（0 = 原图）")
    p.add_argument("--out", default=None, help="图片保存目录（默认当前目录）")
    p.add_argument("--no-image", action="store_true", help="不抓图（只打状态）")
    args = p.parse_args()
    try:
        return asyncio.run(run(args))
    except KeyboardInterrupt:
        return 130
    except Exception as exc:  # 连接失败要给人话，不要堆栈
        print(f"连接或调用失败：{type(exc).__name__}: {exc}", file=sys.stderr)
        print("先确认：地址/端口对不对、token 有没有、是否和机器人同一网段。", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
