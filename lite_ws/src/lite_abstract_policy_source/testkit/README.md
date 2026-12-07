# 契约测试模板（testkit）

给**测试负责同学**用：把"抽象层保证什么"翻译成"具体实现必须过哪些断言"。
抽象接口在 `dcpolicy/`（ABC 层），可执行的通用断言在 `dcpolicy/conformance/`，
本目录提供**可复制的模板 + CI 骨架**，你们据此为每个实现补测试。

## 一、责任人分工

| 角色 | 产出 |
|---|---|
| 抽象层维护者（架构） | `dcpolicy/*` 的 ABC、`dcpolicy/conformance/*` 的通用断言 |
| 开发同学 | 具体实现（策略 / 遥操 / 出口 / 管线），以及"实现特有"的测试 |
| **测试同学** | 按本目录模板为每个实现建契约测试文件、维护注册表覆盖、看 CI 门禁 |

## 二、五步流程

1. **读契约**：`CONTRACT_MATRIX.md` 列了每条断言背后的保证与失败含义。
2. **生成骨架**：
   ```bash
   python3 testkit/scripts/new_conformance_test.py --kind policy --name act --out tests/
   ```
   `--kind` 可选 `policy / source / sink / pipeline / deployment / registry`。
3. **接上实现**：替换模板里的 `MyImpl*` 类；保留 `<Name>Contract` 这个 conformance 子类。
4. **本地验证**：`pytest -m contract`（必须全绿；不许 mock 被测对象本身）。
5. **提交 CI**：接法见 `ci/README.md`，契约子集是硬门。

## 三、四类模板 + 一层部署 + 一条元测试

| 模板 | 适用 | 通用断言来自 |
|---|---|---|
| `templates/policy_template.py` | 任何 `Policy` 实现（本地模型 / 远端模型） | `PolicyConformance` |
| `templates/source_template.py` | 任何 `ActionSource`（含遥操源、回放源） | `SourceConformance` |
| `templates/sink_template.py` | 任何 `CommandSink`（运控、总线、仿真） | `SinkConformance` |
| `templates/pipeline_template.py` | 你们的 pipeline / step 组合 | `PipelineConformance` |
| `templates/deployment_template.py` | 串联后的控制环（接管、急停、记录） | 无（部署级语义） |
| `templates/registry_coverage_template.py` | 保证"注册了就有测试" | 元测试 |

## 四、标记约定

| 标记 | 含义 | CI 门禁 |
|---|---|---|
| `@pytest.mark.contract` | 抽象层断言，**必须**无硬件、无 GPU、快（<1s/条） | 每个 PR 硬门 |
| `@pytest.mark.hardware` | 需要真机/相机/CAN | 单独 self-hosted job，不阻塞 PR、阻塞发版 |
| `@pytest.mark.slow` | 性能/长跑用例 | 定时或发版前 |

继承 `XConformance` 的测试类会自动带上 `contract` 标记（套件里已声明），不必手写。

## 五、四条反模式（评审会直接打回）

1. **mock 被测对象本身**：只能 mock 它的依赖（网络、设备、时钟），否则测的是 mock。
2. **在 `-m contract` 里连硬件**：契约用例必须能在任意一台 CI 机器上跑。
3. **放宽套件断言**：觉得通用断言不适用时，先讨论是不是抽象层要改；私自 override 会失去保护。
4. **复制套件内容**：继承 `XConformance` 就好，复制会让升级抽象层时漏改。

## 六、目录

```
testkit/
├── CONTRACT_MATRIX.md      # 断言 → 保证 → 失败含义（与套件用例双向对应，有测试守着）
├── README.md
├── templates/              # 6 份模板（自带可运行的 MyImpl 实现，生成出来就是绿的）
├── scripts/
│   └── new_conformance_test.py
└── ci/README.md            # 复用 workflow 的接法
```

可复用流水线本体在仓库根：`.github/workflows/contract.yml`（`workflow_call`）。
