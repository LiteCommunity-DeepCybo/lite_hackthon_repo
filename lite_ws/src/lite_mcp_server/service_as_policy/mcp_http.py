"""MCP 的 HTTP 传输：Streamable HTTP + Bearer Token 白名单。

为什么不用 stdio：节点要**常驻**、由 ``ros2 launch`` 拉起，agent 通过 URL 连进来。
stdio 只能由客户端 spawn 子进程，且 stdout 就是协议通道（日志会污染）。

安全默认：

* 只绑 ``127.0.0.1``；若 ``host`` 不是 loopback，则必须配 token，否则拒绝启动；
* token 校验 ``Authorization: Bearer <token>``（白名单，常量时间比较）；
* token 来源：ROS 参数 ``mcp_auth_tokens``（数组）或环境变量 ``MCP_AUTH_TOKEN``
  （逗号分隔）。参数为空时自动读环境变量。

实现上不强依赖某个 mcp SDK 版本：优先取 ``app.streamable_http_app()`` 的 ASGI 应用，
用纯 ASGI 中间件做鉴权后交给 uvicorn；SDK 不支持时给出明确升级指引（不静默降级）。
"""

from __future__ import annotations

import hmac
import os
import threading
from dataclasses import dataclass, field
from typing import Any, Iterable, Sequence

LOOPBACK_HOSTS = {"127.0.0.1", "localhost", "::1"}


@dataclass(frozen=True)
class HttpConfig:
    host: str = "127.0.0.1"
    port: int = 8765
    path: str = "/mcp"
    tokens: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if not (0 < int(self.port) < 65536):
            raise ValueError(f"port 非法：{self.port}")
        if self.host not in LOOPBACK_HOSTS and not self.tokens:
            raise ValueError(
                f"host={self.host!r} 不是 loopback，但没有配置 token："
                "拒绝在网络上裸奔（请设 mcp_auth_tokens 或环境变量 MCP_AUTH_TOKEN）"
            )

    @property
    def loopback_only(self) -> bool:
        return self.host in LOOPBACK_HOSTS


def tokens_from_param_and_env(param_tokens: Iterable[str] | None) -> tuple[str, ...]:
    tokens = [str(t).strip() for t in (param_tokens or ()) if str(t).strip()]
    env = os.environ.get("MCP_AUTH_TOKEN", "")
    tokens.extend(part.strip() for part in env.split(",") if part.strip())
    # 去重且保持顺序
    seen: set[str] = set()
    out = []
    for token in tokens:
        if token not in seen:
            seen.add(token)
            out.append(token)
    return tuple(out)


def header_token(header_value: str | None) -> str | None:
    """从 ``Authorization`` 头里取 Bearer token。"""
    if not header_value:
        return None
    parts = header_value.strip().split(None, 1)
    if len(parts) != 2 or parts[0].lower() != "bearer":
        return None
    return parts[1].strip() or None


def token_ok(header_value: str | None, tokens: Sequence[str]) -> bool:
    """常量时间比较；``tokens`` 为空表示不校验（仅 loopback 场景）。"""
    if not tokens:
        return True
    candidate = header_token(header_value)
    if not candidate:
        return False
    ok = False
    for expected in tokens:
        ok = hmac.compare_digest(candidate, expected) or ok
    return ok


class BearerMiddleware:
    """纯 ASGI 中间件：不开 WS、非 HTTP（SSE 也是 HTTP）请求直接校验头。"""

    def __init__(self, app: Any, tokens: Sequence[str]) -> None:
        self.app = app
        self.tokens = tuple(tokens)

    async def __call__(self, scope, receive, send):
        if scope.get("type") == "http" and not token_ok(_headers_get(scope, "authorization"), self.tokens):
            body = b'{"error":"unauthorized"}'
            await send(
                {
                    "type": "http.response.start",
                    "status": 401,
                    "headers": [
                        (b"content-type", b"application/json"),
                        (b"www-authenticate", b"Bearer"),
                        (b"content-length", str(len(body)).encode()),
                    ],
                }
            )
            await send({"type": "http.response.body", "body": body})
            return
        await self.app(scope, receive, send)


def _headers_get(scope, name: str) -> str | None:
    for key, value in scope.get("headers", []):
        if key.decode("latin-1").lower() == name:
            return value.decode("latin-1")
    return None


@dataclass
class HttpServerHandle:
    server: Any = None
    thread: threading.Thread | None = None
    _stop: threading.Event = field(default_factory=threading.Event)

    def stop(self) -> None:
        self._stop.set()
        if self.server is not None:
            self.server.should_exit = True
        if self.thread is not None and self.thread.is_alive():
            self.thread.join(timeout=3.0)


def _asgi_app(app: Any) -> Any | None:
    for attr in ("streamable_http_app", "sse_app"):
        factory = getattr(app, attr, None)
        if callable(factory):
            try:
                return factory()
            except Exception:
                continue
    return None


def start_http_server(app: Any, config: HttpConfig) -> HttpServerHandle:
    """在独立线程里跑 MCP HTTP 服务（节点主线程继续 spin ROS）。"""
    asgi = _asgi_app(app)
    if asgi is None:
        raise RuntimeError(
            "The installed mcp SDK exposes no wrappable ASGI app (streamable_http_app/sse_app). "
            "Install mcp>=1.8 (v1 or v2 are both supported), or run the debug stdio transport "
            "with `-p mcp_transport:=stdio`."
        )
    try:
        import uvicorn
    except ImportError as exc:  # pragma: no cover - 部署依赖
        raise RuntimeError("HTTP 传输需要 uvicorn：pip install 'uvicorn[standard]'") from exc

    wrapped = asgi if not config.tokens else BearerMiddleware(asgi, config.tokens)
    server = uvicorn.Server(
        uvicorn.Config(wrapped, host=config.host, port=config.port, log_level="info")
    )
    handle = HttpServerHandle(server=server)
    handle.thread = threading.Thread(target=server.run, name="mcp-http", daemon=True)
    handle.thread.start()
    return handle
