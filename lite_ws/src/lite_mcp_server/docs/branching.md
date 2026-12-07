# 分支与合并规则（main 受保护）

`main` 是**只读通过 PR 更新**的分支：不允许任何人的直接 push（管理员也一样），
所有改动走"功能分支 → PR → 评审 → 合并"。

## 流程

```bash
git switch -c feat/camera-roi        # 前缀见下
# …改代码…
git push -u origin feat/camera-roi   # 推到自己的分支
gh pr create --fill                  # 或用网页；描述里必须写"如何验证"
```

PR 合并前必须全部满足：

| 条件 | 说明 |
|---|---|
| 1 个 approving review | 作者不能自己批准；有新提交时旧批准自动失效 |
| `pytest` 检查通过 | `.github/workflows/tests.yml`，公开部分先行；完整套件需要 `ABSTRACT_POLICY_TOKEN` |
| `branch-naming` 检查通过 | `.github/workflows/pr-policy.yml`：分支前缀 + PR 描述含验证方式 |
| 会话已解决 | 每条 review 评论都要 resolve |
| 分支是最新的 | 落后 main 时先 rebase/merge 再合 |
| 线性历史 | 只允许 squash / rebase 合并，不允许 merge commit |
| 无 force push / 无删除 | `main` 不可强推、不可删除 |

## 分支前缀

`feat/` `feature/` `fix/` `hotfix/` `docs/` `refactor/` `test/` `tests/` `ci/` `chore/`

## CI 的一个前提：跨仓库读私有依赖

`dcpolicy`（`lite_abstract_policy_source`）是私有仓库，Actions 自带的 `GITHUB_TOKEN`
作用域只有当前仓库，跨仓库读不到。所以 `.github/workflows/tests.yml` 的安装步骤按下面顺序取凭据：

1. **`ABSTRACT_POLICY_DEPLOY_KEY`（首选）** —— 只读 deploy key 的私钥。
   公钥以 "read only" 形式加在 `lite_abstract_policy_source` 的 Deploy keys 上；
   无过期、可单仓库吊销、不绑人。
2. **`ABSTRACT_POLICY_TOKEN`** —— fine-grained PAT 兜底：仓库只选
   `lite_abstract_policy_source`，权限只给 `Contents: Read-only`，建议 90 天有效期。
3. 两者都没有 → job **仍然通过**，但只跑与抽象层无关的守卫
   （`--noconftest tests/test_docs.py tests/test_tool_descriptions.py` + `compileall`），
   并在日志里打 warning。门禁在，覆盖变浅。

> ⚠️ 本组织当前 `deploy_keys_enabled_for_repositories=false`，deploy key 会被 422 拒绝。
> 需要组织所有者开启（组织 Settings → Repository policies → Deploy keys），
> 或临时用 PAT 兜底。开启后无需改 workflow，配 secret 即生效。

## 依赖钉版本

CI 装的是**标签**而不是 `@main`（当前 `PIN: v0.1.0`，定义在 `tests.yml` 的 `env` 里）：

* 好处：抽象层的破坏性改动不会随机把下游 PR 变红；
* 升级：抽象层打新 tag（`git tag -a v0.1.1 && git push origin v0.1.1`）→ 在本仓库把 `PIN` 改成新版本 → 提 PR → 让 CI 跑一遍，绿了再合。

## 禁止用 admin 权限绕过（硬规则）

**自动化 / agent 会话一律不得使用 admin 权限绕过 PR 或 CI**，包括但不限于：

- `gh pr merge --admin`、`PUT /pulls/{n}/merge` 的 admin 路径；
- 临时删除 / 放宽 `branches/main/protection`（含只改 `required_approving_review_count`、
  `require_last_push_approval` 这类"只松一项"的做法）；
- 直接 `git push origin main`、`git push --force` 到 `main`。

**唯一例外**：仓库 owner 在事故处置中**明确要求**时，由**人类操作员**执行，且必须：
1. 在 PR/issue 里写明授权来源与原因；
2. 改动完成**立即**用 `bash scripts/protect_main.sh` 恢复，并核对返回的规则；
3. 在事故记录里留下时间戳。

> 为什么写死这一条：2026-11-24 曾有改动（含未评审的夹爪实现）被这样带进 `main`，
> 事后用 #12 回滚。保护规则只能约束"非管理员"和"误操作"，挡不住持有 admin 的同一身份，
> 所以这条只能靠**约定 + 换用非 admin 凭据**来保证。

### 事后恢复（仅人类操作员）

```bash
bash scripts/protect_main.sh                  # 重新套用并回显规则
gh api repos/TeamLite-DeepCybo/lite_mcp_server/branches/main/protection \
  --jq '{approvals:.required_pull_request_reviews.required_approving_review_count,
         last_push:.required_pull_request_reviews.require_last_push_approval,
         admins:.enforce_admins.enabled,
         checks:.required_status_checks.contexts}'
```
