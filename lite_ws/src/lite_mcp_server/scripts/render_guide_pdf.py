#!/usr/bin/env python3
"""把 docs/hackathon_guide*.md 渲染成 PDF（Markdown → HTML → Chrome headless）。

用法：
    python scripts/render_guide_pdf.py              # 生成中英文两份
    python scripts/render_guide_pdf.py --lang zh    # 只生成中文

两点说明：
1. 架构图在 Markdown 里是 ASCII，方便在没有图形环境的地方直接读；PDF 里改成同内容的矢量图，
   避免等宽字体下中文与框线对不齐。
2. mermaid 代码块在 PDF 中不渲染（没有 JS 运行时），统一替换成一句说明；正文的 ASCII 图仍保留。
"""

from __future__ import annotations

import argparse
import html
import pathlib
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[1]
DOCS = ROOT / "docs"
OUT = DOCS / "pdf"

SOURCES = {
    "zh": ("hackathon_guide.md", "prime-lite-mcp-guide.zh.pdf", "Prime Lite MCP 使用指南（黑客松版）"),
    "en": ("hackathon_guide.en.md", "prime-lite-mcp-guide.en.pdf", "Using the Prime Lite MCP Server"),
}

#: 五层架构图的内容（与正文 §1.2 的 ASCII 图一致）
LAYERS = {
    "zh": [
        ("① 交互应用层", ["各队自行开发的前端：任务描述、状态展示、按钮", "（主办方不提供参考实现）"]),
        ("② 编排调用层", ["数据算力编排（ckpt 管理 / 在线数据）", "本体技能编排：有限状态机 / Agent"]),
        ("③ 策略生成层", ["训练与数据工具：OpenPI · LeRobot · GR00T · PhysBrain VLA",
                          "裁决器（谁在产生指令）· 遥操：ArucoUMI / VR / 同构",
                          "MCP 插值器（≈0.01 Hz 指令 → 30 Hz 动作流）← 本仓库落地",
                          "数据录制：RoboDriver"]),
        ("④ 运动控制层", ["关节透传 · 末端柔顺（阻抗）+ IK（MoveIt → Pinocchio）",
                          "底盘运控 · 插值升频 100 Hz"]),
        ("⑤ 硬件抽象层", ["MIT：zero_torque / hold / tracking      三路相机（头 + 左右腕）",
                          "CSP：monitor / hold / tracking        仿真接口：RoboTwin2.0、SAPIEN"]),
    ],
    "en": [
        ("1. Interaction layer", ["Front end built by each team: task description, status, controls",
                                  "(no reference implementation is provided)"]),
        ("2. Orchestration layer", ["Data and compute orchestration (checkpoints / online data)",
                                    "Behaviour orchestration: state machines / Agent"]),
        ("3. Policy layer", ["Training and data tooling: OpenPI / LeRobot / GR00T / PhysBrain VLA",
                             "Arbiter (who produces commands) and teleoperation: ArucoUMI / VR / isomorphic",
                             "MCP interpolator (0.01 Hz commands to 30 Hz stream): this repository",
                             "Data recording: RoboDriver"]),
        ("4. Motion control layer", ["Joint passthrough, compliance (impedance) and IK (MoveIt to Pinocchio)",
                                     "Base control, 100 Hz upsampling"]),
        ("5. Hardware abstraction layer", ["MIT: zero_torque / hold / tracking     three cameras (head, wrists)",
                                           "CSP: monitor / hold / tracking        simulation: RoboTwin2.0, SAPIEN"]),
    ],
}

MERMAID_NOTE = {
    "zh": "<blockquote class=\"note\">此处在 Markdown 版本中是一张 mermaid 图，PDF 中不渲染；请参考本节上方的架构图。</blockquote>",
    "en": "<blockquote class=\"note\">The mermaid diagram renders in the Markdown version and is omitted here; refer to the architecture figure above.</blockquote>",
}

MARK_YOU = {"zh": "你在这里", "en": "you are here"}
MARK_MCP = {"zh": "MCP tools（20 个工具）", "en": "MCP tools (20)"}

CSS = """
@page { size: A4; margin: 18mm 16mm 16mm 16mm; }
html { -webkit-print-color-adjust: exact; print-color-adjust: exact; }
body {
  font-family: "Noto Sans CJK SC", "Noto Sans", "DejaVu Sans", sans-serif;
  font-size: 10.5pt; line-height: 1.68; color: #1b1b1b; margin: 0;
}
h1 { font-size: 20pt; margin: 0 0 4pt 0; line-height: 1.3; }
h2 { font-size: 15pt; margin: 18pt 0 8pt; padding-bottom: 4pt; border-bottom: 1px solid #d9dce1; page-break-after: avoid; }
h3 { font-size: 12pt; margin: 13pt 0 6pt; page-break-after: avoid; }
h4 { font-size: 11pt; margin: 11pt 0 4pt; page-break-after: avoid; }
p, li { orphans: 3; widows: 3; }
ul, ol { margin: 6pt 0; padding-left: 19pt; }
li { margin: 2pt 0; }
code {
  font-family: "DejaVu Sans Mono", "Noto Sans Mono CJK SC", monospace;
  font-size: 9pt; background: #f2f3f5; padding: 0.5px 3px; border-radius: 3px;
}
pre {
  font-family: "DejaVu Sans Mono", "Noto Sans Mono CJK SC", monospace;
  background: #f7f8fa; border: 1px solid #e2e5ea; border-radius: 4px;
  padding: 8pt 10pt; margin: 8pt 0; white-space: pre; overflow: hidden;
  page-break-inside: avoid;
}
pre.c0 { font-size: 8.6pt; line-height: 1.5; }
pre.c1 { font-size: 7.8pt; line-height: 1.45; }
pre.c2 { font-size: 7.0pt; line-height: 1.4; }
pre.c3 { font-size: 6.2pt; line-height: 1.35; }
pre code { background: none; padding: 0; font-size: inherit; }
table { border-collapse: collapse; width: 100%; margin: 8pt 0; font-size: 9.2pt; page-break-inside: avoid; }
th, td { border: 1px solid #d9dce1; padding: 4pt 6pt; text-align: left; vertical-align: top; }
th { background: #f1f3f6; font-weight: 600; }
blockquote { margin: 8pt 0; padding: 6pt 10pt; border-left: 3px solid #b9c0ca; background: #f8f9fb; }
blockquote.note { color: #4a5361; font-size: 9.5pt; }
a { color: #1a5fb4; text-decoration: none; }
hr { border: 0; border-top: 1px solid #e2e5ea; margin: 13pt 0; }
figure { margin: 10pt 0; page-break-inside: avoid; }
figcaption { color: #5b6472; font-size: 9pt; margin-top: 4pt; text-align: center; }
"""


def layered_svg(lang: str) -> str:
    """五层架构图（矢量）。每层高度按文本行数计算，避免英文长句溢出。"""
    layers = LAYERS[lang]
    width = 780
    left = 14
    gutter = 138          # 右侧标注栏
    gap = 16
    title_h = 30
    line_h = 19 if lang == "zh" else 18
    pad = 16
    heights = [title_h + line_h * len(lines) + pad for _, lines in layers]
    total = sum(heights) + gap * (len(layers) - 1) + 20
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {total}" width="100%" '
        'font-family="Noto Sans CJK SC, Noto Sans, DejaVu Sans, sans-serif">',
        '<defs><marker id="arrow" markerWidth="8" markerHeight="8" refX="6" refY="3" orient="auto">'
        '<path d="M0,0 L6,3 L0,6 z" fill="#5a6473"/></marker></defs>',
    ]
    fills = ["#f3f6fb", "#eef3fb", "#f6f2fb", "#fbf6ee", "#f1f7f1"]
    strokes = ["#8aa0bd", "#8aa0bd", "#9a8fbd", "#c2a878", "#7fa383"]
    box_w = width - left - gutter
    y = 10
    tops: list[int] = []
    for index, (title, lines) in enumerate(layers):
        tops.append(y)
        h = heights[index]
        parts.append(
            f'<rect x="{left}" y="{y}" width="{box_w}" height="{h}" rx="8" '
            f'fill="{fills[index]}" stroke="{strokes[index]}" stroke-width="1.4"/>'
        )
        parts.append(
            f'<text x="{left + 16}" y="{y + 24}" font-size="15" font-weight="700" fill="#1b2a3d">'
            f"{html.escape(title)}</text>"
        )
        for row, line in enumerate(lines):
            parts.append(
                f'<text x="{left + 16}" y="{y + 46 + row * line_h}" font-size="11.5" fill="#2b3542">'
                f"{html.escape(line)}</text>"
            )
        y += h + gap

    # 层间箭头
    cx = left + box_w / 2
    for index in range(len(layers) - 1):
        y0 = tops[index] + heights[index]
        parts.append(
            f'<line x1="{cx}" y1="{y0 + 2}" x2="{cx}" y2="{y0 + gap - 4}" stroke="#5a6473" '
            'stroke-width="1.3" marker-end="url(#arrow)"/>'
        )

    # 右侧标注：MCP tools 进入第 3 层
    label_x = left + box_w + 10
    label_y = tops[1] + 30
    parts.append(
        f'<text x="{label_x}" y="{label_y}" font-size="10.5" font-weight="700" fill="#1a5fb4">'
        f"{html.escape(MARK_MCP[lang])}</text>"
    )
    parts.append(
        f'<text x="{label_x}" y="{label_y + 15}" font-size="10" fill="#8a4b00">'
        f"{html.escape(MARK_YOU[lang])}</text>"
    )
    parts.append(
        f'<path d="M{label_x - 3},{label_y + 24} L{label_x - 3},{tops[2] + 22}" fill="none" '
        'stroke="#1a5fb4" stroke-width="1.2" stroke-dasharray="4 3" marker-end="url(#arrow)"/>'
    )
    parts.append("</svg>")
    return "".join(parts)


def figure(lang: str, source_lines: list[str]) -> str:
    """把 §1.2 的 ASCII 架构图换成矢量图，其余 ASCII 图保持原样。"""
    joined = "\n".join(source_lines)
    if ("交互应用层" in joined) or ("Interaction layer" in joined):
        caption = "图 1　Prime Lite 分层结构" if lang == "zh" else "Figure 1. Prime Lite layered structure"
        return f'<figure>{layered_svg(lang)}<figcaption>{caption}</figcaption></figure>'
    return ""


def plain_code(lines: list[str]) -> str:
    longest = max((len(line) for line in lines), default=0)
    cls = "c0" if longest <= 82 else "c1" if longest <= 94 else "c2" if longest <= 110 else "c3"
    body = html.escape("\n".join(lines))
    return f'<pre class="{cls}"><code>{body}</code></pre>'


def render_markdown(md_text: str, lang: str) -> str:
    import markdown

    out: list[str] = []
    for chunk in re.split(r"(```[^\n]*\n.*?```)", md_text, flags=re.S):
        if not chunk.startswith("```"):
            out.append(markdown.markdown(chunk, extensions=["tables", "sane_lists"], output_format="html5"))
            continue
        header, _, body = chunk[3:].partition("\n")
        lines = body.split("\n")
        if lines and lines[-1].startswith("```"):
            lines = lines[:-1]
        while lines and lines[-1] == "":
            lines.pop()
        if header.strip() == "mermaid":
            out.append(MERMAID_NOTE[lang])
            continue
        replaced = figure(lang, lines)
        out.append(replaced if replaced else plain_code(lines))
    return "\n".join(out)


def md_to_html(md_text: str, *, lang: str, title: str) -> str:
    body = render_markdown(md_text, lang)
    return (
        '<!doctype html><html lang="{lang}"><head><meta charset="utf-8"><title>{title}</title>'
        "<style>{css}</style></head><body><main>{body}</main></body></html>"
    ).format(lang=lang, title=html.escape(title), css=CSS, body=body)


def find_chrome() -> str:
    for name in ("google-chrome", "google-chrome-stable", "chromium", "chromium-browser"):
        path = shutil.which(name)
        if path:
            return path
    raise SystemExit("找不到 Chrome/Chromium；请安装 google-chrome，或改用 pandoc + LaTeX")


def render(lang: str) -> pathlib.Path:
    src_name, out_name, title = SOURCES[lang]
    src = DOCS / src_name
    if not src.is_file():
        raise SystemExit(f"缺少源文件：{src}")
    html_text = md_to_html(src.read_text(encoding="utf-8"), lang=lang, title=title)

    OUT.mkdir(parents=True, exist_ok=True)
    target = OUT / out_name
    with tempfile.TemporaryDirectory() as tmp:
        tmp_html = pathlib.Path(tmp) / "guide.html"
        tmp_html.write_text(html_text, encoding="utf-8")
        subprocess.run(
            [
                find_chrome(),
                "--headless=new",
                "--disable-gpu",
                "--no-sandbox",
                "--no-pdf-header-footer",
                "--virtual-time-budget=15000",
                f"--print-to-pdf={target}",
                tmp_html.as_uri(),
            ],
            check=True,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
    print(f"{lang}: {target.relative_to(ROOT)}（{target.stat().st_size // 1024} KB）")
    return target


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="渲染指南 PDF")
    parser.add_argument("--lang", choices=sorted(SOURCES), action="append", help="只渲染指定语言，可重复")
    args = parser.parse_args(argv)
    for lang in args.lang or sorted(SOURCES):
        render(lang)
    return 0


if __name__ == "__main__":
    sys.exit(main())
