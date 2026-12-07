"""MCP 的 HTTP 传输：Streamable HTTP + Bearer Token 白名单 + 一个免鉴权的 /healthz。

安全默认（与 lite_mcp_server 同一套口径）：

* 默认只绑 ``127.0.0.1``；**host 不是 loopback 就必须配 token，否则拒绝启动**，
  不给"在局域网上裸奔"留默认路径；
* token 走 ``Authorization: Bearer <token>``，常量时间比较，支持多个 token（按组发）；
* ``/healthz`` 不需要 token，但只回 ``{"ok": true, "service": ...}``，
  不泄露模型名/版本——探活够用，不该成为信息面。
"""

from __future__ import annotations

import hmac
from typing import Any, Sequence

LOOPBACK_HOSTS = {"127.0.0.1", "localhost", "::1"}
HEALTHZ_PATH = "/healthz"


class HttpConfigError(ValueError):
    """配置不合法（端口越界、非 loopback 却没有 token）。"""


def header_token(header_value: str | None) -> str | None:
    """从 ``Authorization`` 头里取 Bearer token。"""
    if not header_value:
        return None
    parts = header_value.strip().split(None, 1)
    if len(parts) != 2 or parts[0].lower() != "bearer":
        return None
    return parts[1].strip() or None


def token_ok(header_value: str | None, tokens: Sequence[str]) -> bool:
    """常量时间比较；``tokens`` 为空表示不校验（仅限 loopback 场景）。"""
    if not tokens:
        return True
    candidate = header_token(header_value)
    if not candidate:
        return False
    ok = False
    for expected in tokens:
        ok = hmac.compare_digest(candidate, expected) or ok
    return ok


def _headers_get(scope: dict, name: str) -> str | None:
    for key, value in scope.get("headers", []):
        if key.decode("latin-1").lower() == name:
            return value.decode("latin-1")
    return None


def validate(host: str, port: int, tokens: Sequence[str]) -> None:
    if not (0 < int(port) < 65536):
        raise HttpConfigError(f"port out of range: {port}")
    if host not in LOOPBACK_HOSTS and not tokens:
        raise HttpConfigError(
            f"host={host!r} is not loopback but no token is configured: refusing to expose the "
            "model service unauthenticated (set PHYSBRAIN_MCP_TOKEN or server.tokens)"
        )


class HealthzMiddleware:
    """最外层：``GET /healthz`` 直接 200，不进鉴权也不进 MCP。"""

    def __init__(self, app: Any) -> None:
        self.app = app

    async def __call__(self, scope, receive, send):
        if scope.get("type") == "http" and scope.get("path") == HEALTHZ_PATH:
            if scope.get("method") == "GET":
                body = b'{"ok":true,"service":"physbrain_mcp"}'
                await send({
                    "type": "http.response.start",
                    "status": 200,
                    "headers": [(b"content-type", b"application/json"),
                                (b"content-length", str(len(body)).encode())],
                })
                await send({"type": "http.response.body", "body": body})
                return
            await send({
                "type": "http.response.start",
                "status": 405,
                "headers": [(b"allow", b"GET"), (b"content-length", b"0")],
            })
            await send({"type": "http.response.body", "body": b""})
            return
        await self.app(scope, receive, send)


class BearerMiddleware:
    """纯 ASGI 中间件：HTTP 请求一律先校验 Bearer。"""

    def __init__(self, app: Any, tokens: Sequence[str]) -> None:
        self.app = app
        self.tokens = tuple(tokens)

    async def __call__(self, scope, receive, send):
        if scope.get("type") == "http" and not token_ok(
            _headers_get(scope, "authorization"), self.tokens
        ):
            body = b'{"error":"unauthorized"}'
            await send({
                "type": "http.response.start",
                "status": 401,
                "headers": [(b"content-type", b"application/json"),
                            (b"www-authenticate", b"Bearer"),
                            (b"content-length", str(len(body)).encode())],
            })
            await send({"type": "http.response.body", "body": body})
            return
        await self.app(scope, receive, send)


def local_host_patterns() -> list[str]:
    """本机的 Host 白名单：回环 + 所有非回环 IPv4 + 主机名，一律带 ``:*`` 端口通配。

    为什么需要它：MCP SDK 只在 ``host`` 是 loopback 时自动装 localhost 白名单，
    而我们常常把 uvicorn 绑到 ``0.0.0.0``（局域网服务），此时 SDK 不收窄、
    但对端的 ``Host: 192.168.x.x:port`` 又不在（不存在的）白名单里 —— 实测会被判
    421 Misdirected Request。所以这里按"本机自己的名字"显式放行。
    """
    patterns = ["127.0.0.1:*", "localhost:*", "[::1]:*"]
    try:
        import socket

        hostname = socket.gethostname()
        patterns.append(f"{hostname}:*")
        for info in socket.getaddrinfo(hostname, None, socket.AF_INET):
            patterns.append(f"{info[4][0]}:*")
    except Exception:
        pass
    # 兜底：枚举本机地址（gethostname 解析不一定完整）
    try:
        import subprocess

        out = subprocess.run(["hostname", "-I"], capture_output=True, text=True, timeout=3)
        for ip in out.stdout.split():
            if ":" not in ip:
                patterns.append(f"{ip}:*")
    except Exception:
        pass
    seen, ordered = set(), []
    for pat in patterns:
        if pat not in seen:
            seen.add(pat)
            ordered.append(pat)
    return ordered


def build_asgi(app: Any, tokens: Sequence[str], *,
               bind_host: str = "127.0.0.1",
               allowed_hosts: Sequence[str] = ()) -> Any:
    """把 MCP 应用包成 ASGI：healthz 在外，鉴权在内。

    ``allowed_hosts`` 为空时按 ``bind_host`` 决定：绑定在回环上交给 SDK 默认
    （仅 localhost）；绑定在局域网地址上则自动放行本机所有名字，否则对端会被 421 拒掉。
    """
    transport_security = None
    try:
        from mcp.server.transport_security import TransportSecuritySettings

        hosts = [h for h in allowed_hosts if h]
        if not hosts and bind_host not in LOOPBACK_HOSTS:
            hosts = local_host_patterns()
        if hosts:
            transport_security = TransportSecuritySettings(
                enable_dns_rebinding_protection=True,
                allowed_hosts=hosts,
                allowed_origins=[],
            )
    except Exception:
        transport_security = None

    asgi = None
    for attr in ("streamable_http_app", "sse_app"):
        factory = getattr(app, attr, None)
        if callable(factory):
            for kwargs in ({"transport_security": transport_security, "host": bind_host},
                           {"transport_security": transport_security},
                           {}):
                try:
                    asgi = factory(**kwargs)
                    break
                except TypeError:
                    continue
                except Exception:
                    continue
            if asgi is not None:
                break
    if asgi is None:
        raise RuntimeError(
            "The installed mcp SDK exposes no wrappable ASGI app "
            "(streamable_http_app/sse_app). Install mcp>=1.8."
        )
    wrapped = asgi if not tokens else BearerMiddleware(asgi, tokens)
    return HealthzMiddleware(wrapped)
