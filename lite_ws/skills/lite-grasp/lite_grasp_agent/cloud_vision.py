#!/usr/bin/env python3
"""云端在环识别：**语义判断在云端，板端只做几何**。

分工（用户明确要求）
--------------------
* 板端：出冻结帧（头相机 / 腕相机）、把云端给的像素结论变成点云和世界坐标、
  规划与执行。不做"这是不是目标"的判断。
* 云端：看**同一张冻结帧**，回答"目标在哪"（像素框 / 像素点）。

为什么用文件信箱而不是只走 HTTP
------------------------------
没有可用的 VLM 端点时，信箱让"云端"可以是任意进程（含人或外部模型），
板端行为完全一致：出图 -> 阻塞等待 -> 拿到答案 -> 只做几何。
配了 `LITE_VISION_PROVIDER=https` 之后 `ask()` 会优先直连 API，信箱留作回放/调试。

协议
----
    <CLOUD_DIR>/outbox/<tag>.jpg       冻结帧（板端后续几何只用这一张）
    <CLOUD_DIR>/outbox/<tag>.req.json  {"id","tag","kind","image","spec","meta","ts"}
    <CLOUD_DIR>/inbox/<tag>.ans.json   云端回复

云端回复格式
------------
    kind="head"   {"bbox":[x0,y0,x1,y1], "label":"灰色泡沫", "confidence":0.9}
                  可选 "polygon":[[x,y],...]  （给了就用多边形掩码，比框更紧）
    kind="wrist"  {"uv":[u,v], "label":"..."}   目标在**冻结腕图**里的中心像素
                  也接受 {"bbox":[...]}，此时取框中心

坐标系：像素坐标一律是**该冻结帧的实际分辨率**（板端会用同一张图，不会错位）。
"""
from __future__ import annotations

import json
import os
import time
import uuid
from pathlib import Path

from . import paths as _paths

CLOUD_DIR = Path(os.environ.get("LITE_CLOUD_DIR", str(_paths.out_dir() / "cloud")))
DEFAULT_TIMEOUT = float(os.environ.get("LITE_CLOUD_TIMEOUT", "900"))


def outbox() -> Path:
    p = CLOUD_DIR / "outbox"
    p.mkdir(parents=True, exist_ok=True)
    return p


def inbox() -> Path:
    p = CLOUD_DIR / "inbox"
    p.mkdir(parents=True, exist_ok=True)
    return p


def _write_json(path: Path, obj: dict):
    """原子写：云端可能正在轮询，绝不能让它读到半个文件。"""
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(obj, ensure_ascii=False, indent=2, default=str))
    tmp.replace(path)


def offer(tag: str, image_path, kind: str, spec: dict | None = None,
          meta: dict | None = None) -> dict:
    """把冻结帧 + 问题放到 outbox，返回请求体。"""
    # 图也拷一份到 outbox：云端只看这一个目录就够（不必知道板端存图路径）
    try:
        src = Path(image_path)
        dst = outbox() / f"{tag}.jpg"
        if src.exists() and src.resolve() != dst.resolve():
            import shutil
            shutil.copyfile(src, dst)
    except Exception:  # noqa: BLE001
        pass
    req = {
        "id": uuid.uuid4().hex[:10],
        "tag": tag,
        "kind": kind,
        "image": str(image_path),
        "spec": spec or {},
        "meta": meta or {},
        "ts": time.time(),
    }
    _write_json(outbox() / f"{tag}.req.json", req)
    return req


def wait(tag: str, timeout: float | None = None, poll: float = 0.4) -> dict:
    """阻塞等云端回复。超时返回 ok=False（调用方必须中止，不要瞎猜）。"""
    timeout = DEFAULT_TIMEOUT if timeout is None else float(timeout)
    ans_path = inbox() / f"{tag}.ans.json"
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if ans_path.exists():
            try:
                ans = json.loads(ans_path.read_text())
            except Exception:  # noqa: BLE001  正在写
                time.sleep(poll)
                continue
            if ans.get("tag") not in (None, tag):
                time.sleep(poll)
                continue
            ans["ok"] = ans.get("ok", True)
            ans["_waited_s"] = round(timeout - (end - time.monotonic()), 1)
            return ans
        time.sleep(poll)
    return {"ok": False, "tag": tag, "reason": f"云端 {timeout:.0f}s 未回复（{ans_path.name} 不存在）"}


def ask(tag: str, image_path, kind: str, spec: dict | None = None,
        meta: dict | None = None, timeout: float | None = None) -> dict:
    """出题 + 等答案。旧答案先清掉，防止上一轮的结果被误用。"""
    old = inbox() / f"{tag}.ans.json"
    if old.exists():
        old.unlink()
    req = offer(tag, image_path, kind, spec=spec, meta=meta)
    ans = wait(tag, timeout=timeout)
    ans["_req"] = req
    return ans


def answer(tag: str, payload: dict) -> Path:
    """写回复（云端用；板端做回放/自测时也用）。"""
    payload = dict(payload)
    payload.setdefault("tag", tag)
    payload.setdefault("ts", time.time())
    p = inbox() / f"{tag}.ans.json"
    _write_json(p, payload)
    return p


# --------------------------------------------------------------- 归一化 / 校验
def bbox_of(ans: dict, kind: str) -> list | None:
    """校验并取出像素结论：head -> [x0,y0,x1,y1]；wrist -> (u,v)。"""
    if not ans.get("ok", True):
        return None
    if kind == "head":
        bb = ans.get("bbox")
        if not bb or len(bb) != 4:
            return None
        x0, y0, x1, y1 = [float(v) for v in bb]
        if x1 <= x0 or y1 <= y0:
            return None
        return [x0, y0, x1, y1]
    if kind == "wrist":
        uv = ans.get("uv")
        if uv and len(uv) == 2:
            return (float(uv[0]), float(uv[1]))
        bb = ans.get("bbox")
        if bb and len(bb) == 4:
            x0, y0, x1, y1 = [float(v) for v in bb]
            return ((x0 + x1) / 2.0, (y0 + y1) / 2.0)
        return None
    return None


def pending(limit: int = 8) -> list:
    """还没被回复的请求（排查"云端没答"时用）。"""
    ans_dir = inbox()
    out = []
    for req in sorted(outbox().glob("*.req.json"), key=lambda p: -p.stat().st_mtime):
        if len(out) >= limit:
            break
        tag = req.name[: -len(".req.json")]
        if not (ans_dir / f"{tag}.ans.json").exists():
            try:
                out.append(json.loads(req.read_text()))
            except Exception:  # noqa: BLE001
                pass
    return out


def status() -> dict:
    return {"cloud_dir": str(CLOUD_DIR), "pending": pending(),
            "outbox_n": len(list(outbox().glob("*.jpg"))),
            "inbox_n": len(list(inbox().glob("*.ans.json")))}
