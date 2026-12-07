"""End-to-end check that the MCP HTTP transport starts and enforces the bearer token.

Skipped unless the mcp SDK (v1 or v2) and uvicorn are installed.
"""

from __future__ import annotations

import json
import socket
import time
import urllib.error
import urllib.request

import numpy as np
import pytest

from dcpolicy.clock import FakeClock
from dcpolicy.conformance import FakeSink

from service_as_policy.mcp_http import HttpConfig, start_http_server
from service_as_policy.runtime import AgentRuntime
from service_as_policy.session import MotionSession
from service_as_policy.types import PoseTarget

from .conftest import HOME_POSE

pytest.importorskip("mcp", reason="mcp SDK not installed")
pytest.importorskip("uvicorn", reason="uvicorn not installed")


def _free_port() -> int:
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])


def _wait_for_port(port: int, timeout: float = 5.0) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=0.2):
                return True
        except OSError:
            time.sleep(0.05)
    return False


def _post(port: int, token: str | None) -> int:
    body = json.dumps(
        {"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {}}
    ).encode()
    headers = {
        "Content-Type": "application/json",
        "Accept": "application/json, text/event-stream",
    }
    if token:
        headers["Authorization"] = f"Bearer {token}"
    request = urllib.request.Request(
        f"http://127.0.0.1:{port}/mcp", data=body, headers=headers, method="POST"
    )
    try:
        with urllib.request.urlopen(request, timeout=5) as response:
            return int(response.status)
    except urllib.error.HTTPError as exc:
        return int(exc.code)


@pytest.fixture()
def runtime() -> AgentRuntime:
    clock = FakeClock(domain="control")
    session = MotionSession(
        clock=clock,
        read_state=lambda: np.zeros(16),
        read_pose=lambda: {a: PoseTarget(a, HOME_POSE[0], HOME_POSE[1]) for a in ("left", "right")},
    )
    return AgentRuntime(session=session, sink=FakeSink(session.pose_schema, clock=clock), clock=clock)


def test_http_transport_rejects_missing_token_and_accepts_valid_one(runtime) -> None:
    from service_as_policy.mcp_server import build_server

    port = _free_port()
    app = build_server(runtime)
    handle = start_http_server(app, HttpConfig(host="127.0.0.1", port=port, tokens=("secret",)))
    try:
        assert _wait_for_port(port), "HTTP server did not start"
        assert _post(port, None) == 401, "missing token must be rejected"
        assert _post(port, "wrong") == 401, "wrong token must be rejected"
        authorized = _post(port, "secret")
        assert authorized != 401, f"valid token was rejected (status={authorized})"
    finally:
        handle.stop()
