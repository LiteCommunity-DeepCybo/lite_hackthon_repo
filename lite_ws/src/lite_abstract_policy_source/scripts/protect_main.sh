#!/usr/bin/env bash
# 给 main 套用/更新分支保护（幂等，可反复执行）。
#
#   bash scripts/protect_main.sh
#   APPROVALS=2 bash scripts/protect_main.sh
#   CHECKS="deployment gate" bash scripts/protect_main.sh
set -euo pipefail

REPO="${REPO:-TeamLite-DeepCybo/lite_abstract_policy_source}"
BRANCH="${BRANCH:-main}"
APPROVALS="${APPROVALS:-1}"
# 矩阵 job 的检查名带 python 版本；gate 依赖整条 test 矩阵，保留全部更严格
CHECKS="${CHECKS:-test (py3.10),test (py3.11),test (py3.12),deployment gate,branch-naming}"

# 逗号分隔 → JSON 字符串数组；用 python 生成，避免引号/空格在 shell 里出错
contexts=$(python3 -c 'import json,sys; print(json.dumps([c.strip() for c in sys.argv[1].split(",") if c.strip()]))' "${CHECKS}")
echo "→ ${REPO}@${BRANCH}: approvals=${APPROVALS} checks=${contexts}"

gh api -X PUT "repos/${REPO}/branches/${BRANCH}/protection" \
  -H "Accept: application/vnd.github+json" --input - >/dev/null <<JSON
{
  "required_status_checks": {
    "strict": true,
    "contexts": ${contexts}
  },
  "enforce_admins": true,
  "required_pull_request_reviews": {
    "dismiss_stale_reviews": true,
    "require_code_owner_reviews": false,
    "required_approving_review_count": ${APPROVALS},
    "require_last_push_approval": true
  },
  "restrictions": null,
  "required_linear_history": true,
  "allow_force_pushes": false,
  "allow_deletions": false,
  "required_conversation_resolution": true,
  "lock_branch": false,
  "allow_fork_syncing": false
}
JSON

gh api "repos/${REPO}/branches/${BRANCH}/protection" \
  --jq '{checks: .required_status_checks.contexts, strict: .required_status_checks.strict,
         admins_enforced: .enforce_admins.enabled,
         approvals: .required_pull_request_reviews.required_approving_review_count,
         dismiss_stale: .required_pull_request_reviews.dismiss_stale_reviews,
         last_push_approval: .required_pull_request_reviews.require_last_push_approval,
         linear: .required_linear_history.enabled,
         force_push: .allow_force_pushes.enabled,
         deletions: .allow_deletions.enabled,
         conversations: .required_conversation_resolution.enabled}'
