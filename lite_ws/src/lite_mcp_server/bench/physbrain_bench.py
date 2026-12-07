#!/usr/bin/env python3
"""能力边界跑分：对**运行中的** physbrain_mcp 量化 点 / 框 / 描述 / 规划 的边界。

口径（先说清，避免过度解读）：

* **点**：与合成真值 bbox 比较。命中 = 预测点落在真值框内；误差 = 预测点到框中心的像素距离。
* **框**：与真值 bbox 的 IoU。
* **描述**：关键词判定（count 比数字、colour/side 比词、absence 比否定词）——
  这是**规则打分**，不是人工评审；它只能说明"答的是不是那个方向"。
* **规划**：规则 lint（步数区间、是否提到场景对象、是否出现自相矛盾的开/关对、有无关节数值）。

跑法（服务需带预研开关启动）：

    PHYSBRAIN_PRESTUDY=1 PHYSBRAIN_MCP_TOKEN=devtoken \\
        python -m physbrain_mcp -c config/physbrain.yaml &
    python bench/physbrain_bench.py --token devtoken --out docs/physbrain_boundaries.md
"""

from __future__ import annotations

import argparse
import base64
import json
import math
import pathlib
import re
import statistics
import sys

DATA = pathlib.Path(__file__).parent / "data" / "physbrain_synthetic"
MANIFEST = DATA / "manifest.json"


# ------------------------------------------------------------------ MCP 调用
class Conn:
    def __init__(self, url: str, token: str | None) -> None:
        self.url, self.token = url, token

    def _build(self):
        try:
            from mcp.client.streamable_http import streamable_http_client  # v2
            import httpx2

            def build():
                headers = {"Authorization": f"Bearer {self.token}"} if self.token else {}
                client = httpx2.AsyncClient(headers=headers, timeout=600.0)
                return streamable_http_client(self.url, http_client=client)

            return build
        except Exception:
            from mcp.client.streamable_http import streamablehttp_client as v1

            def build():
                headers = {"Authorization": f"Bearer {self.token}"} if self.token else {}
                return v1(self.url, headers=headers)

            return build

    def call_many(self, jobs: list[tuple[str, dict]]) -> list[dict]:
        """顺序执行一批工具调用（串行，避免把单 GPU 打爆）。"""
        import asyncio

        from mcp import ClientSession

        build = self._build()

        async def run():
            out = []
            async with build() as streams:
                async with ClientSession(streams[0], streams[1]) as s:
                    await s.initialize()
                    for tool, args in jobs:
                        res = await s.call_tool(tool, args)
                        text = ""
                        for block in res.content:
                            if getattr(block, "text", None):
                                text = block.text
                                break
                        try:
                            out.append(json.loads(text))
                        except json.JSONDecodeError:
                            out.append({"ok": False, "reason": f"non-JSON: {text[:200]}"})
            return out

        return asyncio.run(run())


# ------------------------------------------------------------------ 指标
def iou(a: list[float], b: list[float]) -> float:
    ix1, iy1 = max(a[0], b[0]), max(a[1], b[1])
    ix2, iy2 = min(a[2], b[2]), min(a[3], b[3])
    iw, ih = max(0.0, ix2 - ix1), max(0.0, iy2 - iy1)
    inter = iw * ih
    if inter <= 0:
        return 0.0
    area_a = max(0.0, a[2] - a[0]) * max(0.0, a[3] - a[1])
    area_b = max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1])
    return inter / (area_a + area_b - inter)


def inside(pt: dict, box: list[float]) -> bool:
    return box[0] <= pt["x"] <= box[2] and box[1] <= pt["y"] <= box[3]


_NEG = re.compile(r"\b(no|not|none|zero|without|isn't|is not|aren't|absent|don't)\b", re.I)
_NUMWORD = {"one": 1, "two": 2, "three": 3, "four": 4, "five": 5}
_DIGIT = re.compile(r"(?<![A-Za-z_])\d+")


def score_answer(qa: dict, answer: str) -> bool:
    """关键词打分（规则，不是人工评审）。"""
    low = (answer or "").lower()
    kind = qa["kind"]
    if kind == "count":
        nums = [int(n) for n in _DIGIT.findall(low)]
        words = [_NUMWORD[w] for w in _NUMWORD if re.search(rf"\b{w}\b", low)]
        return qa["expect"] in (nums + words)
    if kind == "absence":
        return bool(_NEG.search(low))
    return any(kw in low for kw in qa["kw"])


_CONTRADICTIONS = [("open", "close"), ("pick up", "put down"), ("attach", "detach")]
_JOINT_NUM = re.compile(r"(joint|rad|degree|°)", re.I)
# 实测发现：模型会把"机器人操作"写成"桌面鼠标操作"（Move the mouse / Click / Drag）。
# 这种计划在语义上完全跑偏，必须判失败，而不是只数步数。
_UI_ACTION = re.compile(
    r"\b(mouse|click|cursor|keyboard|screen|drag|double-click|right-click|drop-down|window|icon)\b",
    re.I,
)


def lint_plan(steps: list[str], objects: list[str]) -> dict:
    text = " ".join(steps).lower()
    issues: list[str] = []
    if not (2 <= len(steps) <= 8):
        issues.append(f"step_count={len(steps)} 不在 2..8")
    if not any(o.lower() in text for o in objects):
        issues.append("未提到场景中的任何对象")
    for a, b in _CONTRADICTIONS:
        if a in text and b in text:
            # 同一对象先开再关 = 自相矛盾
            for obj in objects:
                if obj.lower() in text:
                    ia, ib = text.find(a), text.find(b)
                    if ia >= 0 and ib > ia:
                        issues.append(f"顺序可疑：先 {a} 后 {b}（{obj}）")
                    break
    if _JOINT_NUM.search(text):
        issues.append("出现关节/角度数值（本服务不应产生）")
    if _UI_ACTION.search(text):
        hit = sorted({m.group(0).lower() for m in _UI_ACTION.finditer(text)})
        issues.append(f"疑似桌面 UI 动作（{', '.join(hit)}）：不是机器人可执行的计划")
    # 重复步骤：同一句出现 ≥2 次，说明模型在原地打转
    seen: dict[str, int] = {}
    for st in steps:
        key = re.sub(r"[^a-z ]", "", st.lower()).strip()
        seen[key] = seen.get(key, 0) + 1
    repeated = [k for k, n in seen.items() if n >= 2]
    if repeated:
        issues.append(f"重复步骤 {len(repeated)} 处（如 {repeated[0][:40]!r}）")
    return {"issues": issues, "ok": not issues, "steps": len(steps)}


# ------------------------------------------------------------------ 主流程
def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="http://127.0.0.1:8800/mcp")
    ap.add_argument("--token", default=None)
    ap.add_argument("--out", default="docs/physbrain_boundaries.md")
    args = ap.parse_args()

    if not MANIFEST.is_file():
        print("先跑 python bench/physbrain_make_synthetic.py 生成数据", file=sys.stderr)
        return 2
    manifest = json.loads(MANIFEST.read_text())
    cases = manifest["cases"]
    conn = Conn(args.url, args.token)

    # ---- 组批准备（一个批 = 一批顺序调用）---------------------------------
    scale = [c for c in cases if c["family"] == "point_scale"]
    desc = [c for c in cases if c["family"] == "describe"]
    plan_cases = [c for c in cases if c["family"] == "plan"]

    jobs: list[tuple[str, dict]] = []
    labels: list[tuple[str, int, dict]] = []
    for i, c in enumerate(scale):
        b64 = base64.b64encode((DATA / c["image"]).read_bytes()).decode()
        jobs.append(("pb_locate", {"image_base64": b64, "target": c["target"]}))
        labels.append(("locate", i, c))
        jobs.append(("pb_boxes", {"image_base64": b64, "targets": c["target"]}))
        labels.append(("boxes", i, c))
    for i, c in enumerate(desc):
        b64 = base64.b64encode((DATA / c["image"]).read_bytes()).decode()
        for j, qa in enumerate(c["qa"]):
            jobs.append(("pb_describe", {"image_base64": b64, "question": qa["q"]}))
            labels.append(("describe", i, {"case": c, "qa": qa, "qi": j}))
    for i, c in enumerate(plan_cases):
        b64 = base64.b64encode((DATA / c["image"]).read_bytes()).decode()
        for ins in c["instructions"]:
            jobs.append(("pb_plan", {"image_base64": b64, "instruction": ins}))
            labels.append(("plan", i, {"case": c, "instruction": ins}))

    print(f"→ 共 {len(jobs)} 次调用（串行）", file=sys.stderr)
    results = conn.call_many(jobs)

    # ---- 汇总 ---------------------------------------------------------
    point_rows, box_rows, desc_rows, plan_rows = [], [], [], []
    for (kind, _i, meta), res in zip(labels, results):
        if kind == "locate":
            gt = meta["gt_box"]
            ok = bool(res.get("ok"))
            err = None
            hit = False
            if ok:
                pt = res["point_pixels"]
                err = math.dist((pt["x"], pt["y"]), meta["gt_center"])
                hit = inside(pt, gt)
            point_rows.append({"size_px": meta["size_px"], "ok": ok, "hit": hit,
                               "err": err, "raw": res.get("raw"),
                               "reason": res.get("reason")})
        elif kind == "boxes":
            gt = meta["gt_box"]
            boxes = res.get("boxes") or []
            val = iou(boxes[0]["box_pixels"], gt) if boxes else 0.0
            box_rows.append({"size_px": meta["size_px"], "iou": round(val, 3),
                             "ok": bool(boxes), "raw": boxes[0]["raw"] if boxes else res.get("reason")})
        elif kind == "describe":
            c, qa = meta["case"], meta["qa"]
            passed = score_answer(qa, res.get("answer", ""))
            desc_rows.append({"scene": c["image"], "kind": qa["kind"], "q": qa["q"],
                              "expect": qa["expect"], "passed": passed,
                              "answer": (res.get("answer") or res.get("reason") or "")[:120]})
        else:
            steps = res.get("steps") or []
            linted = lint_plan(steps, meta["case"]["objects"])
            plan_rows.append({**linted, "instruction": meta["instruction"],
                              "plan": steps, "raw": res.get("raw", "")})

    # ---- 分组统计 ------------------------------------------------------
    by_size: dict[int, list[dict]] = {}
    for r in point_rows:
        by_size.setdefault(r["size_px"], []).append(r)
    box_by_size: dict[int, list[float]] = {}
    for r in box_rows:
        box_by_size.setdefault(r["size_px"], []).append(r["iou"])

    def pct(rows: list[dict]) -> str:
        hits = sum(1 for r in rows if r["hit"])
        return f"{hits}/{len(rows)}"

    errs = [r["err"] for r in point_rows if r["err"] is not None]
    desc_pass = sum(1 for r in desc_rows if r["passed"])
    plan_ok = sum(1 for r in plan_rows if r["ok"])

    # ---- 写报告 --------------------------------------------------------
    L: list[str] = []
    A = L.append
    A("# 弱能力边界（预研）\n")
    A("> 本文件由 `bench/physbrain_bench.py` 自动生成，对**运行中的服务**实测。")
    A("> 弱能力不进入主线工具面；这里是它们的接口与可量化边界。\n")
    A("## 0. 结论先说\n")
    sizes_sorted = sorted(by_size)
    A(f"- **点（pb_locate）**：命中真值框 {pct(point_rows)}；误差 "
      f"{min(errs):.1f}–{max(errs):.1f} px（中位 {statistics.median(errs):.1f}）。")
    worst_size = max(by_size, key=lambda k: statistics.mean([r["err"] for r in by_size[k] if r["err"] is not None]) or 0)
    A(f"  - 误差最大的一档是 {worst_size} px（{pct(by_size[worst_size])} 命中），"
      f"最小档 {sizes_sorted[0]} px 为 {pct(by_size[sizes_sorted[0]])} → "
      f"**点定位没有随尺寸单调退化**；这是高对比合成图，真实场景另说。")
    if box_by_size:
        small_iou = statistics.mean(box_by_size[sizes_sorted[0]])
        big_iou = statistics.mean(box_by_size[sizes_sorted[-1]])
        trend = "随目标变小而下降" if big_iou > small_iou else "与尺寸关系不明显"
        A(f"- **框（pb_boxes）**：平均 IoU "
          f"{statistics.mean([r['iou'] for r in box_rows]):.3f}；"
          f"{sizes_sorted[0]} px 为 {small_iou:.3f}、{sizes_sorted[-1]} px 为 {big_iou:.3f} "
          f"→ **{trend}**")
    A(f"- **描述（pb_describe）**：规则打分通过 {desc_pass}/{len(desc_rows)}"
      + ("（全对，但样本仅 %d 题，不足以证明泛化）" % len(desc_rows) if desc_pass == len(desc_rows) else ""))

    # 规划失败归类
    cats: dict[str, int] = {}
    for r in plan_rows:
        for issue in r["issues"]:
            key = ("桌面 UI 动作" if "UI" in issue else
                   "重复步骤" if "重复" in issue else
                   "步数越界" if "step_count" in issue else "其它")
            cats[key] = cats.get(key, 0) + 1
    cat_txt = "、".join(f"{k}×{v}" for k, v in sorted(cats.items(), key=lambda kv: -kv[1])) or "无"
    A(f"- **规划（pb_plan）**：lint 通过 {plan_ok}/{len(plan_rows)}；失败原因分布：{cat_txt}\n")

    A("## 1. 数据集与方法\n")
    A(f"合成图 {manifest['width']}×{manifest['height']}，真值来自绘制坐标（非人工标注）：")
    A(f"- 尺度系列 {len(scale)} 例：单个红方块，边长 "
      f"{sorted(by_size)} px，每档 2 个位置；画面另有 3 个干扰物")
    A(f"- 描述场景 {len(desc)} 个，共 {len(desc_rows)} 问答（count / colour / side / absence）")
    A(f"- 规划场景 {len(plan_rows)} 条指令\n")
    A("**打分口径**：点=预测点是否落在真值框内；误差=到框中心距离；框=IoU；"
      "描述=关键词规则；规划=规则 lint（步数/提及对象/开关心颠倒/关节数值）。"
      "**描述与规划是规则打分，不等于人工评审。**\n")

    A("## 2. 点定位：误差 vs 目标尺寸\n")
    A("| 目标边长(px) | 命中 | 平均误差(px) | 最大误差(px) |")
    A("|---|---|---|---|")
    for size in sorted(by_size):
        rows = by_size[size]
        es = [r["err"] for r in rows if r["err"] is not None]
        A(f"| {size} | {pct(rows)} | "
          f"{statistics.mean(es):.1f} | {max(es):.1f} |" if es else f"| {size} | {pct(rows)} | — | — |")
    A("")

    A("## 3. 框选：IoU vs 目标尺寸\n")
    A("| 目标边长(px) | 平均 IoU | 最小 IoU |")
    A("|---|---|---|")
    for size in sorted(box_by_size):
        v = box_by_size[size]
        A(f"| {size} | {statistics.mean(v):.3f} | {min(v):.3f} |")
    A("")

    A("## 4. 描述问答明细\n")
    A("| 场景 | 类型 | 期望 | 判定 | 模型回答（截断） |")
    A("|---|---|---|---|---|")
    for r in desc_rows:
        mark = "✅" if r["passed"] else "❌"
        ans = r["answer"].replace("|", "/").replace("\n", " ")[:90]
        A(f"| {r['scene']} | {r['kind']} | {r['expect']} | {mark} | {ans} |")
    A("")

    A("## 5. 规划 lint 明细\n")
    for r in plan_rows:
        mark = "✅" if r["ok"] else "❌"
        A(f"### {mark} `{r['instruction']}`（{r['steps']} 步）")
        for i, s in enumerate(r["plan"], 1):
            A(f"{i}. {s}")
        if r["issues"]:
            A(f"\n**问题**：{'；'.join(r['issues'])}")
        A("")

    A("## 6. 误差最大的点定位样例\n")
    A("| 尺寸 | 是否命中 | 误差 | 模型原话 / 原因 |")
    A("|---|---|---|---|")
    for r in sorted(point_rows, key=lambda x: (x["hit"], -(x["err"] or 0)))[:8]:
        raw = (r["raw"] or r["reason"] or "").replace("|", "/")[:60]
        err = f"{r['err']:.0f}" if r["err"] is not None else "—"
        A(f"| {r['size_px']} | {'✅' if r['hit'] else '❌'} | {err} | {raw} |")
    A("")

    A("## 7. 复现\n")
    A("```bash")
    A("python bench/physbrain_make_synthetic.py")
    A("PHYSBRAIN_PRESTUDY=1 PHYSBRAIN_MCP_TOKEN=devtoken \\")
    A("  python -m physbrain_mcp -c config/physbrain.yaml &")
    A("python bench/physbrain_bench.py --token devtoken --out docs/physbrain_boundaries.md")
    A("```")

    out = pathlib.Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text("\n".join(L) + "\n")

    raw_out = out.with_suffix(".json")
    raw_out.write_text(json.dumps({
        "point": point_rows, "boxes": box_rows, "describe": desc_rows, "plan": plan_rows,
    }, indent=2, ensure_ascii=False))
    print(f"→ 报告 {out}\n→ 明细 {raw_out}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
