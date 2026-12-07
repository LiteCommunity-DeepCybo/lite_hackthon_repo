# 分支与合并规则（main 受保护）

`main` 只能通过 PR 更新：不允许任何人直接 push（管理员也一样）。

## 流程

```bash
git switch -c feat/rtc-hook
# …改 dcpolicy / integrations / testkit…
git push -u origin feat/rtc-hook
gh pr create --fill     # 描述里必须写"如何验证"
```

合并前必须全部满足：

| 条件 | 说明 |
|---|---|
| 1 个 approving review | 作者不能自批；新提交会让旧批准失效（需另一位协作者批准，单人无法合并） |
| 必需检查通过 | `test (py3.10)`、`test (py3.11)`、`test (py3.12)`、`deployment gate`、`branch-naming` |
| 会话已解决 | review 评论逐条 resolve |
| 分支最新 | 落后 main 先 rebase |
| 线性历史 | 只允许 squash / rebase 合并 |
| 禁 force push / 禁删除 | `main` 不可强推、不可删除 |

> 检查来自 `.github/workflows/ci.yml`（`test` 矩阵 + `deployment gate`）与
> `pr-policy.yml`（`branch-naming`）。`ci-summary` 只是聚合视图（等价于 test+gate），
> **不在**必需列表里——是否必需以 `scripts/protect_main.sh` 的 `CHECKS` 为准。

## 分支前缀

`feat/` `feature/` `fix/` `hotfix/` `docs/` `refactor/` `test/` `tests/` `ci/` `chore/`

## 契约改动要额外注意

改 `dcpolicy/` 里的 ABC、`schema`、`conformance/` 属于**破坏性变更**：
下游三个实现仓库（MCP、Aruco、VR、RoboDriver）都会跟着红。PR 描述里必须写影响面与迁移步骤，
并按 `testkit/CONTRACT_MATRIX.md` 更新对应契约用例。

## 维护者应急

保护对管理员同样生效（`enforce_admins=true`）。需要绕过时临时关规则、操作、再恢复：

```bash
gh api -X DELETE repos/TeamLite-DeepCybo/lite_abstract_policy_source/branches/main/protection
# …紧急操作…
bash scripts/protect_main.sh
```
