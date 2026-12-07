#!/usr/bin/env bash
# 给 main 套用/更新分支保护（幂等，可反复执行）。
#
#   bash scripts/protect_main.sh                 # 默认 1 个批准 + 两个必须通过的检查
#   APPROVALS=2 bash scripts/protect_main.sh     # 提高门槛
#   CHECKS=pytest bash scripts/protect_main.sh   # 只要求一个检查
set -euo pipefail

REPO="${REPO:-TeamLite-DeepCybo/lite_mcp_server}"
BRANCH="${BRANCH:-main}"
APPROVALS="${APPROVALS:-1}"
CHECKS="${CHECKS:-pytest,branch-naming}"

contexts=$(printf '%s' "${CHECKS}" | awk -F, '{for(i=1;i<=NF;i++){printf "%s\"%s\"", (i>1?",":""), $i}}')
echo "→ ${REPO}@${BRANCH}: approvals=${APPROVALS} checks=[${CHECKS}]"

gh api -X PUT "repos/${REPO}/branches/${BRANCH}/protection" \
  -H "Accept: application/vnd.github+json" --input - >/dev/null <<JSON
{
  "required_status_checks": {
    "strict": true,
    "contexts": [${contexts}]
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
