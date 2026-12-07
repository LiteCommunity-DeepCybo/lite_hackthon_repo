"""启动入口：``python -m physbrain_mcp``（或 ``physbrain-mcp`` 控制台脚本）。

顺序很重要：**先校验鉴权配置，再起服务**。非 loopback 却没 token 时直接退出，
而不是先跑起来再想办法——这是 lite_mcp_server 的口径，也避免赛场把模型裸奔在局域网。
"""

from __future__ import annotations

import argparse
import sys

import socket

from .config import load_config
from .mcp_http import HttpConfigError, build_asgi, validate
from .mcp_server import build_server
from .ollama_client import ModelClient


def port_in_use(host: str, port: int) -> bool:
    """预检端口。uvicorn 的 bind 错误发生在 run() 内部，只能从日志里发现——
    实测踩到过"打印了 serving on 然后进程退出"的误导，所以在启动前自己判一次。"""
    family = socket.AF_INET6 if ":" in host else socket.AF_INET
    with socket.socket(family, socket.SOCK_STREAM) as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind((host, port))
        except OSError:
            return True
    return False


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="PhysBrain MCP server (vision grounding over MCP)")
    ap.add_argument("-c", "--config", default=None, help="path to physbrain.yaml")
    ap.add_argument("--host", default=None, help="override listen host")
    ap.add_argument("--port", type=int, default=None, help="override listen port")
    ap.add_argument("--token", default=None, help="override bearer token(s), comma separated")
    ap.add_argument("--print-config", action="store_true", help="dump effective config and exit")
    args = ap.parse_args(argv)

    cfg = load_config(args.config)
    if args.host:
        cfg.server.host = args.host
    if args.port:
        cfg.server.port = args.port
    if args.token:
        cfg.server.tokens = tuple(t.strip() for t in args.token.split(",") if t.strip())

    if args.print_config:
        import json

        print(json.dumps({
            "server": {"host": cfg.server.host, "port": cfg.server.port,
                       "path": cfg.server.path, "tokens_configured": len(cfg.server.tokens)},
            "ollama": {"base_url": cfg.ollama.base_url, "keep_alive": cfg.ollama.keep_alive},
            "limits": {"max_concurrent": cfg.limits.max_concurrent,
                       "queue_wait_s": cfg.limits.queue_wait_s,
                       "max_image_mb": cfg.limits.max_image_mb},
            "tiers": {k: {"model": v.name, "num_ctx": v.num_ctx, "timeout_s": v.timeout_s}
                      for k, v in cfg.tiers.items()},
            "default_tier": cfg.default_tier,
            "image_allow_dir": cfg.image_allow_dir,
        }, indent=2, ensure_ascii=False))
        return 0

    try:
        validate(cfg.server.host, cfg.server.port, cfg.server.tokens)
    except HttpConfigError as exc:
        print(f"[physbrain_mcp] 拒绝启动：{exc}", file=sys.stderr)
        return 2

    if port_in_use(cfg.server.host, cfg.server.port):
        print(
            f"[physbrain_mcp] 拒绝启动：{cfg.server.host}:{cfg.server.port} 已被占用。\n"
            f"  换一个端口：--port 8815 或 PHYSBRAIN_PORT=8815\n"
            f"  查占用者 ：ss -lntp | grep :{cfg.server.port}",
            file=sys.stderr,
        )
        return 3

    client = ModelClient(cfg)
    app = build_server(client)
    asgi = build_asgi(app, cfg.server.tokens,
                     bind_host=cfg.server.host,
                     allowed_hosts=cfg.server.allowed_hosts)

    health = client.health()
    if health.get("ok"):
        print(f"[physbrain_mcp] model service {cfg.ollama.base_url} ok, "
              f"installed={health.get('installed')}", file=sys.stderr)
    else:
        print(f"[physbrain_mcp] WARNING model service not reachable at "
              f"{cfg.ollama.base_url}: {health.get('error')}", file=sys.stderr)

    import uvicorn

    print(f"[physbrain_mcp] bound {cfg.server.host}:{cfg.server.port}"
          f"{cfg.server.path}  (tokens={len(cfg.server.tokens)}, "
          f"tiers={list(cfg.tiers)}, default={cfg.default_tier})", file=sys.stderr)
    uvicorn.run(asgi, host=cfg.server.host, port=cfg.server.port, log_level="info")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
