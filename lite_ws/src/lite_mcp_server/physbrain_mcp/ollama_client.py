"""Ollama HTTP 客户端：并发闸门 + 队列等待 + 模型档位切换。

为什么客户端要管并发：这片服务最终只挂在一张 8 GB 显卡上，8B 权重 + 视觉塔
就到 5.9 GB，**同时跑两个推理会直接爆显存**。所以并发上限是 1，超出的请求在
队列里等；等不到就返回 ``ok:false + retry_after_s``，而不是让调用方超时重试。

为什么客户端要知道"切档"：Ollama 换模型要整块重载（8B 冷启约 5 秒）。
把 ``model_switch`` 回给调用方，agent 就能把同档的调用攒在一起，少付这笔钱。
"""

from __future__ import annotations

import base64
import json
import threading
import time
import urllib.error
import urllib.request
from dataclasses import dataclass

from .config import Config, ModelTier


class BusyError(RuntimeError):
    """排队超时：服务端在满负荷（并发闸门）。"""

    def __init__(self, message: str, retry_after_s: float = 3.0) -> None:
        super().__init__(message)
        self.retry_after_s = retry_after_s


class ModelServiceError(RuntimeError):
    """连不上 / HTTP 错误 / 返回不合法。消息要能直接给 agent 读。"""


@dataclass
class GenResult:
    text: str
    model: str
    tier: str
    latency_s: float
    queue_wait_s: float
    model_switch: bool
    eval_count: int
    prompt_eval_count: int

    @property
    def tokens_per_s(self) -> float:
        return 0.0


class ModelClient:
    def __init__(self, cfg: Config) -> None:
        self.cfg = cfg
        self._gate = threading.BoundedSemaphore(max(1, int(cfg.limits.max_concurrent)))
        self._lock = threading.Lock()
        self._last_model: str | None = None

    # ------------------------------------------------------------------ utils
    def _url(self, path: str) -> str:
        return f"{self.cfg.ollama.base_url}{path}"

    def _post_json(self, path: str, payload: dict, timeout_s: float) -> dict:
        body = json.dumps(payload).encode()
        req = urllib.request.Request(
            self._url(path), data=body, headers={"Content-Type": "application/json"}
        )
        try:
            with urllib.request.urlopen(req, timeout=timeout_s) as resp:
                return json.loads(resp.read().decode())
        except urllib.error.HTTPError as exc:
            detail = ""
            try:
                detail = exc.read().decode()[:400]
            except Exception:
                pass
            if exc.code == 404:
                raise ModelServiceError(
                    f"model {payload.get('model')!r} is not present on the model service "
                    f"({self.cfg.ollama.base_url}); create it with `ollama create <name> -f Modelfile` "
                    f"or fix models.*.name in the config. detail: {detail}"
                ) from exc
            raise ModelServiceError(
                f"model service returned HTTP {exc.code} for {path}: {detail or exc.reason}"
            ) from exc
        except urllib.error.URLError as exc:
            raise ModelServiceError(
                f"cannot reach the model service at {self.cfg.ollama.base_url} "
                f"({exc.reason}); check PHYSBRAIN_OLLAMA_URL and that the service is running"
            ) from exc
        except TimeoutError as exc:
            raise ModelServiceError(
                f"model service timed out after {timeout_s:.0f}s; the model may still be loading "
                "(first call after a switch is slow) - retry once"
            ) from exc
        except json.JSONDecodeError as exc:
            raise ModelServiceError(f"model service returned non-JSON: {exc}") from exc

    # ----------------------------------------------------------------- public
    def health(self) -> dict:
        """轻量探活：版本 + 已安装模型名。失败不抛，返回 ok:false。"""
        out: dict = {"ok": False, "base_url": self.cfg.ollama.base_url}
        try:
            with urllib.request.urlopen(self._url("/api/version"), timeout=5) as resp:
                out["version"] = json.loads(resp.read().decode()).get("version")
            with urllib.request.urlopen(self._url("/api/tags"), timeout=5) as resp:
                tags = json.loads(resp.read().decode()).get("models") or []
                out["installed"] = sorted(m.get("name", "") for m in tags)
            out["ok"] = True
        except Exception as exc:
            out["error"] = f"{type(exc).__name__}: {exc}"
        return out

    def generate(
        self,
        tier: str | None,
        prompt: str,
        *,
        image_jpeg: bytes | None = None,
        num_predict: int = 256,
        temperature: float = 0.0,
    ) -> GenResult:
        spec: ModelTier = self.cfg.tier_or_default(tier)

        wait_start = time.time()
        acquired = self._gate.acquire(timeout=self.cfg.limits.queue_wait_s)
        waited = time.time() - wait_start
        if not acquired:
            raise BusyError(
                f"server busy: {self.cfg.limits.max_concurrent} concurrent slot(s) occupied for "
                f"more than {self.cfg.limits.queue_wait_s:.0f}s on a single GPU; "
                "retry shortly or batch your questions into one call",
                retry_after_s=max(2.0, self.cfg.limits.queue_wait_s / 4),
            )

        try:
            with self._lock:
                switched = self._last_model is not None and self._last_model != spec.name
                first = self._last_model is None
                self._last_model = spec.name
            payload = {
                "model": spec.name,
                "prompt": prompt,
                "stream": False,
                "keep_alive": self.cfg.ollama.keep_alive,
                "options": {
                    "temperature": float(temperature),
                    "num_predict": int(num_predict),
                    "num_ctx": int(spec.num_ctx),
                },
            }
            if image_jpeg:
                payload["images"] = [base64.b64encode(image_jpeg).decode("ascii")]

            t0 = time.time()
            data = self._post_json("/api/generate", payload, spec.timeout_s)
            latency = time.time() - t0
            return GenResult(
                text=str(data.get("response", "")).strip(),
                model=spec.name,
                tier=spec.tier,
                latency_s=latency,
                queue_wait_s=waited,
                model_switch=switched or first,
                eval_count=int(data.get("eval_count") or 0),
                prompt_eval_count=int(data.get("prompt_eval_count") or 0),
            )
        finally:
            self._gate.release()
