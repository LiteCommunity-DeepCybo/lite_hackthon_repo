"""MCP HTTP 传输的鉴权与配置：纯函数 + 中间件行为（不需要 mcp/uvicorn）。"""

from __future__ import annotations

import asyncio

import pytest

from service_as_policy.mcp_http import (
    BearerMiddleware,
    HttpConfig,
    header_token,
    start_http_server,
    token_ok,
    tokens_from_param_and_env,
)


def test_tokens_merge_param_and_env(monkeypatch) -> None:
    monkeypatch.setenv("MCP_AUTH_TOKEN", " env-a , env-b ,, ")
    tokens = tokens_from_param_and_env([" p1 ", "", "env-a"])
    assert tokens == ("p1", "env-a", "env-b")


def test_header_token_parsing() -> None:
    assert header_token("Bearer abc") == "abc"
    assert header_token("bearer  abc ") == "abc"
    assert header_token("Basic abc") is None
    assert header_token(None) is None
    assert header_token("Bearer ") is None


def test_token_ok() -> None:
    assert token_ok(None, ())              # 未配置：不校验（仅 loopback 场景）
    assert token_ok("Bearer a", ("a", "b"))
    assert not token_ok(None, ("a",))
    assert not token_ok("Bearer c", ("a", "b"))


def test_remote_host_without_token_is_refused() -> None:
    with pytest.raises(ValueError, match="token"):
        HttpConfig(host="0.0.0.0", port=8765)
    config = HttpConfig(host="0.0.0.0", port=8765, tokens=("t",))
    assert not config.loopback_only


@pytest.mark.parametrize("port", [0, -1, 70000])
def test_bad_port_is_refused(port: int) -> None:
    with pytest.raises(ValueError, match="port"):
        HttpConfig(port=port)


class _SentinelApp:
    def __init__(self) -> None:
        self.called = 0

    async def __call__(self, scope, receive, send):
        self.called += 1
        await send({"type": "http.response.start", "status": 200, "headers": []})
        await send({"type": "http.response.body", "body": b"ok"})


def run_http(app, headers):
    sent: list[dict] = []

    async def receive():
        return {"type": "http.request"}

    async def send(message):
        sent.append(message)

    scope = {"type": "http", "headers": [(k.encode(), v.encode()) for k, v in headers]}
    asyncio.run(app(scope, receive, send))
    return sent


def test_middleware_rejects_missing_or_wrong_token() -> None:
    inner = _SentinelApp()
    app = BearerMiddleware(inner, ("secret",))
    headers = [{"type": "http.response.start", "status": 401, "headers": []}]
    assert run_http(app, headers=[])[0]["status"] == 401
    assert run_http(app, headers=[("authorization", "Bearer nope")])[0]["status"] == 401
    assert inner.called == 0


def test_middleware_allows_valid_token() -> None:
    inner = _SentinelApp()
    app = BearerMiddleware(inner, ("secret",))
    assert run_http(app, headers=[("authorization", "Bearer secret")])[0]["status"] == 200
    assert inner.called == 1


def test_start_http_server_needs_asgi_factory() -> None:
    class NoAsgi:
        pass

    with pytest.raises(RuntimeError, match="ASGI"):
        start_http_server(NoAsgi(), HttpConfig())


def test_start_http_server_prefers_streamable_http() -> None:
    class App:
        def __init__(self) -> None:
            self.used = None

        def streamable_http_app(self):
            self.used = "streamable"
            return _SentinelApp()

        def sse_app(self):  # pragma: no cover - 不应被调用
            self.used = "sse"
            return _SentinelApp()

    app = App()
    from service_as_policy import mcp_http

    assert mcp_http._asgi_app(app) is not None
    assert app.used == "streamable"
