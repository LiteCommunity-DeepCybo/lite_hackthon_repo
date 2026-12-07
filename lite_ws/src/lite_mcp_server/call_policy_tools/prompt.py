"""Task-prompt channel towards the policy server.

openpi expects the instruction in the observation dict (``obs["prompt"]``), so the
prompt is *request state*, not launch state: the agent may change it at any time and
the next chunk request picks it up. Kept in one small thread-safe object so the MCP
thread and the 30 Hz tick thread never race on a bare string.
"""

from __future__ import annotations

import threading
from typing import Any, Mapping

MAX_PROMPT_CHARS = 512


class PromptBook:
    """Per-policy subtask prompts, with a process-wide default."""

    def __init__(self, defaults: Mapping[str, str] | None = None) -> None:
        self._lock = threading.Lock()
        self._prompts: dict[str, str] = {}
        for name, text in (defaults or {}).items():
            self._prompts[str(name)] = _clean(text)

    def set(self, name: str, text: str) -> str:
        cleaned = _clean(text)
        if len(cleaned) > MAX_PROMPT_CHARS:
            raise ValueError(f"prompt too long ({len(cleaned)} > {MAX_PROMPT_CHARS} chars)")
        with self._lock:
            self._prompts[str(name)] = cleaned
        return cleaned

    def get(self, name: str) -> str:
        with self._lock:
            return self._prompts.get(str(name), "")

    def forget(self, name: str) -> None:
        with self._lock:
            self._prompts.pop(str(name), None)

    def snapshot(self) -> dict[str, str]:
        with self._lock:
            return dict(self._prompts)

    def __len__(self) -> int:
        with self._lock:
            return len(self._prompts)


def _clean(text: Any) -> str:
    if text is None:
        return ""
    if not isinstance(text, str):
        raise TypeError(f"prompt must be a string, got {type(text).__name__}")
    return " ".join(text.split())
