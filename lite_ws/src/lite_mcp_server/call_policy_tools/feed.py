"""Action feed: the bridge between a policy server and ``PolicyActionSource``.

Split in two so either half can be replaced:

* ``obs_builder(prompt) -> dict``  builds the openpi observation (state, images,
  prompt) from live robot state; it belongs to the deployment, because it depends on
  which cameras and joint topics exist.
* ``infer(obs) -> array``  performs one request/response with the server (websocket
  msgpack in the real deployment, a lambda in tests) and returns ``(H, 16)`` rows in
  SI units, training joint order.

``OpenPIFeed`` wires the two and adds the one behaviour every transport wants: a
stale or failed inference returns ``None`` instead of raising into the 30 Hz loop.
"""

from __future__ import annotations

from typing import Any, Callable, Mapping

import numpy as np

ObsBuilder = Callable[..., Mapping[str, Any] | None]
Infer = Callable[[Mapping[str, Any]], Any]


class OpenPIFeed:
    """``feed(prompt=...)`` -> action chunk (rows x 16) or ``None``."""

    def __init__(
        self,
        infer: Infer,
        obs_builder: ObsBuilder,
        *,
        policy_name: str = "policy",
        expected_dims: int = 16,
    ) -> None:
        self._infer = infer
        self._obs_builder = obs_builder
        self._name = policy_name
        self._dims = int(expected_dims)
        self.requests = 0
        self.failures = 0
        self.last_error: str | None = None

    @property
    def policy_name(self) -> str:
        return self._name

    def __call__(self, prompt: str = "") -> np.ndarray | None:
        try:
            obs = self._obs_builder(prompt=prompt)
        except TypeError:
            obs = self._obs_builder()
        except Exception as exc:  # noqa: BLE001 - 观测不全会让策略乱动，宁可不发
            self._fail(exc)
            return None
        if obs is None:  # 观测还没凑齐（相机首帧未到 / 关节超龄）
            return None
        try:
            chunk = self._infer(obs)
        except Exception as exc:  # noqa: BLE001 - 推理失败不该打死控制环
            self._fail(exc)
            return None
        self.requests += 1
        if chunk is None:
            return None
        arr = np.asarray(chunk, dtype=np.float64)
        if arr.ndim == 1:
            arr = arr.reshape(1, -1)
        if arr.ndim != 2 or arr.shape[1] != self._dims:
            self._fail(
                ValueError(f"chunk shape {arr.shape} does not match {self._dims} joints")
            )
            return None
        return arr

    def close(self) -> None:
        closer = getattr(self._infer, "close", None)
        if callable(closer):
            try:
                closer()
            except Exception:  # noqa: BLE001
                pass

    def stats(self) -> dict[str, Any]:
        return {"policy": self._name, "requests": self.requests, "failures": self.failures,
                "last_error": self.last_error}

    def _fail(self, exc: BaseException) -> None:
        self.failures += 1
        self.last_error = f"{type(exc).__name__}: {exc}"


# 部署侧在此登记"给定 runtime，怎么为某个策略造 feed"；空表示该策略只能拉起、
# 不能接管关节通道（工具会明确拒绝并提示缺哪一块）。
FEED_BUILDERS: dict[str, Callable[[Any], Callable[..., Any]]] = {}


def register_feed(name: str, builder: Callable[[Any], Callable[..., Any]]) -> None:
    FEED_BUILDERS[str(name)] = builder


def build_feeds(names: Any, runtime: Any) -> dict[str, Callable[..., Any]]:
    feeds: dict[str, Callable[..., Any]] = {}
    for name in names:
        builder = FEED_BUILDERS.get(str(name))
        if builder is None:
            continue
        try:
            feeds[str(name)] = builder(runtime)
        except Exception:  # noqa: BLE001 - 缺相机等装配问题只禁用该策略
            continue
    return feeds
