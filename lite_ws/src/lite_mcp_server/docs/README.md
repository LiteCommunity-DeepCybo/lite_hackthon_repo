# docs

| 文档 | 内容 |
|---|---|
| [`hackathon_guide.md`](hackathon_guide.md) | **黑客松入门指南（中文，定稿版）**：MCP 与 Agent 的关系、系统结构、连接方式、24 个工具速查、可直接套用的示例、安全与多机隔离、选题建议 |
| [`hackathon_guide.en.md`](hackathon_guide.en.md) | 上述指南的英文版 |
| `pdf/prime-lite-mcp-guide.{zh,en}.pdf`（**不入库**） | 印刷/交付用的 PDF：本地渲染后**以邮件附件分发**，仓库不存二进制 |
| [`mcp_usage.md`](mcp_usage.md) | **MCP 参考手册**：连接鉴权、24 个工具的参数/返回/局限/倾向、实现落点、排障表 |
| [`DESIGN.md`](DESIGN.md) | 设计取舍：仲裁、异步规划、失败语义 |
| [`branching.md`](branching.md) | 分支与合并规则（`main` 受保护） |

先看 `hackathon_guide.md` 上手，抠细节查 `mcp_usage.md`。设计思路、模块分层与和其它功能包的关系放在根 [`README.md`](../README.md)。

## 重新生成 PDF

```bash
python scripts/render_guide_pdf.py            # 中英文一起
python scripts/render_guide_pdf.py --lang zh  # 只生成中文
```

依赖：Python 的 `markdown` 包，以及本机的 Google Chrome / Chromium（用 `--print-to-pdf`，无需 LaTeX）。
产物落在 `docs/pdf/`，该目录已在 `.gitignore` 里：**PDF 不入库，按线下（邮件附件）分发**。
脚本会把 Markdown 中的 ASCII 架构图换成同内容的矢量图，并把 mermaid 块替换成一句说明，避免 PDF 里出现残缺的图形。
