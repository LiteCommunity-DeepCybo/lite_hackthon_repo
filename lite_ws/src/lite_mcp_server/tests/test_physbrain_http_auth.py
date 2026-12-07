"""鉴权与启动守卫：非 loopback 无 token 必须拒绝启动；401 语义必须对。"""

from __future__ import annotations

import pytest

from physbrain_mcp.mcp_http import (
    HttpConfigError,
    header_token,
    token_ok,
    validate,
)


def test_header_token_parses_bearer():
    assert header_token("Bearer abc123") == "abc123"
    assert header_token("bearer abc123") == "abc123"


@pytest.mark.parametrize("bad", [None, "", "abc123", "Basic xyz", "Bearer ", "Bearer"])
def test_header_token_rejects_non_bearer(bad):
    assert header_token(bad) is None


def test_token_ok_without_configured_tokens_allows_everything():
    assert token_ok(None, ()) is True


def test_token_ok_accepts_any_listed_token():
    tokens = ("group-a", "group-b")
    assert token_ok("Bearer group-b", tokens) is True
    assert token_ok("Bearer nope", tokens) is False
    assert token_ok(None, tokens) is False


def test_loopback_may_run_without_token():
    validate("127.0.0.1", 8800, ())          # 不抛
    validate("localhost", 8800, ())


def test_non_loopback_without_token_refuses_to_start():
    with pytest.raises(HttpConfigError) as exc:
        validate("0.0.0.0", 8800, ())
    assert "refusing" in str(exc.value).lower()


def test_non_loopback_with_token_is_allowed():
    validate("0.0.0.0", 8800, ("secret",))


def test_bad_port_rejected():
    with pytest.raises(HttpConfigError):
        validate("127.0.0.1", 0, ())


def test_bearer_middleware_returns_401_without_token():
    """不装 pytest-asyncio 也能测 ASGI：直接 asyncio.run 驱动中间件。"""
    import asyncio

    from physbrain_mcp.mcp_http import BearerMiddleware

    async def inner(scope, receive, send):  # 不该被调用到
        raise AssertionError("auth should have short-circuited")

    async def drive() -> list[dict]:
        sent: list[dict] = []

        async def send(msg):
            sent.append(msg)

        scope = {"type": "http", "path": "/mcp", "headers": [(b"host", b"x")]}
        await BearerMiddleware(inner, ("t",))(scope, None, send)
        return sent

    sent = asyncio.run(drive())
    assert sent[0]["status"] == 401
    assert b"www-authenticate" in dict(sent[0]["headers"])


def test_healthz_bypasses_auth():
    import asyncio

    from physbrain_mcp.mcp_http import BearerMiddleware, HealthzMiddleware

    async def inner(scope, receive, send):
        raise AssertionError("healthz must not reach the mcp app")

    async def drive() -> list[dict]:
        sent: list[dict] = []

        async def send(msg):
            sent.append(msg)

        scope = {"type": "http", "path": "/healthz", "method": "GET", "headers": []}
        await HealthzMiddleware(BearerMiddleware(inner, ("t",)))(scope, None, send)
        return sent

    sent = asyncio.run(drive())
    assert sent[0]["status"] == 200
