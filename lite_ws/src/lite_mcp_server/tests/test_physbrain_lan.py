"""局域网暴露的回归测试：Host 白名单不装好时，对端会被 421 拒掉。

实测背景：uvicorn 绑 0.0.0.0、但传给 MCP SDK 的 host 仍是默认的 127.0.0.1，
SDK 于是只装 localhost 白名单；客户端用 ``Host: 192.168.x.x:port`` 连进来被判非法：

    Invalid Host header: 192.168.110.10:8815  →  421 Misdirected Request

这条用例锁住修复：非回环绑定时必须显式传 transport_security。
"""

from __future__ import annotations

import pytest

from physbrain_mcp import mcp_http


class FakeApp:
    """记录 streamable_http_app 收到的参数。"""

    def __init__(self) -> None:
        self.calls: list[dict] = []

    def streamable_http_app(self, **kwargs):
        self.calls.append(kwargs)
        return "ASGI-FAKE"


def test_local_host_patterns_cover_loopback_hostname_and_ips():
    pats = mcp_http.local_host_patterns()
    assert "127.0.0.1:*" in pats
    assert "localhost:*" in pats
    assert all(p.endswith(":*") for p in pats), "所有模式都应带端口通配"
    assert len(pats) == len(set(pats)), "不应有重复"


def test_non_loopback_bind_gets_transport_security():
    app = FakeApp()
    mcp_http.build_asgi(app, ("t",), bind_host="0.0.0.0")
    kwargs = app.calls[0]
    assert kwargs["host"] == "0.0.0.0"
    sec = kwargs["transport_security"]
    assert sec is not None, "非回环绑定必须显式给白名单，否则队友连不上（421）"
    assert sec.enable_dns_rebinding_protection is True, "不能为了能用就把防护关掉"
    assert any(p.startswith("127.0.0.1") for p in sec.allowed_hosts)


def test_loopback_bind_defers_to_sdk_default():
    app = FakeApp()
    mcp_http.build_asgi(app, ("t",), bind_host="127.0.0.1")
    assert app.calls[0]["transport_security"] is None, "回环交给 SDK 的默认白名单"


def test_explicit_allowed_hosts_win():
    app = FakeApp()
    mcp_http.build_asgi(app, ("t",), bind_host="0.0.0.0",
                        allowed_hosts=("robot-a:*", "10.0.0.5:*"))
    sec = app.calls[0]["transport_security"]
    assert sec.allowed_hosts == ["robot-a:*", "10.0.0.5:*"]


def test_auth_wrapper_is_still_applied():
    """白名单改造不能把鉴权中间件弄丢。"""
    app = FakeApp()
    asgi = mcp_http.build_asgi(app, ("secret",), bind_host="0.0.0.0")
    assert isinstance(asgi, mcp_http.HealthzMiddleware)


@pytest.mark.parametrize("bad", [None, "", "abc", "Basic x"])
def test_bearer_still_required_over_lan(bad):
    assert mcp_http.token_ok(bad, ("secret",)) is False
