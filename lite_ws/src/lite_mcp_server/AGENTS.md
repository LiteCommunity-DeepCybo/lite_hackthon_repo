# 给自动化 agent 的硬规则（Must / Never）

本仓库 `main` 受分支保护。任何自动化会话（含 coding agent）都必须遵守：

## Never（一律不做）

1. **不得**用 admin 权限合并 PR：`gh pr merge --admin`、`PUT /pulls/{n}/merge` 的 admin 路径。
2. **不得**修改或临时删除分支保护（`/branches/main/protection` 的任何 `PATCH`/`DELETE`）；
   包括"只放宽一项"（`required_approving_review_count`、`require_last_push_approval`）。
3. **不得**直接 `git push` 到 `main`、不得 `--force` 推任何受保护分支。
4. **不得**把不相关改动塞进同一个 PR（一次合并只表达一件事；夹爪代码曾因此混进 CI PR）。
5. **不得**在未获人类明确同意时启动/停止真机、发布控制指令。

## Must（一律做）

1. 从最新 `main` 切分支，前缀落在 `feat/ fix/ docs/ refactor/ test/ ci/ chore/`；
2. 每个 PR 描述写清 **改了什么 / 为什么 / 如何验证**（`branch-naming` 检查会看验证段）；
3. 等待 `pytest` 与 `branch-naming` 通过，并且**由他人批准**后合并；
4. 改了已注册的 MCP 工具，同步更新 `docs/mcp_usage.md`（`tests/test_docs.py` 会强制）；
5. 工具 docstring 保持英文 ASCII，写清 用途 / 局限 / 使用倾向（`tests/test_tool_descriptions.py` 会强制）。

## 如果被保护规则挡住

**停下来告诉人类**，不要设法绕过。被挡住通常意味着：缺少批准、检查未过、分支落后于 `main`。
