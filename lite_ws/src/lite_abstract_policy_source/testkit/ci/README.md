# CI 接入

两条路，按你们仓库现状选一条：

## A. 复用 workflow（推荐）

```yaml
# .github/workflows/ci.yml
jobs:
  contract:
    uses: TeamLite-DeepCybo/policy_base_class/.github/workflows/contract.yml@main
    with:
      implementation-package: "lite_policy"
      contract-path: "tests"
      registry-check: "tests/test_registry_coverage.py"
      coverage-min: 85
```

## B. 把步骤拷进现有 workflow

```yaml
- name: Contract suite
  run: |
    pip install "git+https://github.com/TeamLite-DeepCybo/policy_base_class@main"
    pip install -e . pytest pytest-cov
    pytest -m contract -q --maxfail=1
- name: Registry coverage
  run: pytest tests/test_registry_coverage.py -q
```

## 三条规定

1. **`-m contract` 必须是硬门**：它只跑抽象层断言，真机/GPU 用例一律不出现在这里。
2. **注册表覆盖是第二道门**：注册了实现却没有契约测试，直接红（见 `registry_coverage_template.py`）。
3. **硬件用例单独一个 job**：`self-hosted` + `-m hardware`，必须有安全前置（使能、限速、急停可用），
   失败不阻塞日常 PR，但阻塞发版。

## 失败怎么定位

| 现象 | 八成原因 |
|---|---|
| `schema 指纹不一致` | 动作顺序/单位变了（例如夹爪从 m 改成归一化） |
| `t_target 必须为空` | 生产侧自己盖了执行时刻，跨进程会出错 |
| `reset(EPISODE) 后重放结果不一致` | 复位没清干净（历史缓冲、队列、随机数状态） |
| `stop 之后 send 仍被接受` | 出口没有终态语义 |
| `运行期 schema 与 adapt() 不一致` | step 的 `transform_schema` 与实际行为不一致 |
