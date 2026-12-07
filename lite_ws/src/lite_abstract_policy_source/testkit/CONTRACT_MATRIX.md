# 契约矩阵

每条断言都属于三个层次之一：**通用断言**（抽象层已经写好，继承即得）、
**实现断言**（测试同学按模板补）、**部署断言**（串联后的行为）。

## 1. `ActionSource`（模型源 / 遥操源 / 回放源）

| ID | 断言（通用） | 保证 | 失败通常意味着 |
|---|---|---|---|
| S1 | `test_declares_action_schema` | 源声明了非空契约 | 忘了实现 `schema` 或返回空 |
| S2 | `test_poll_returns_packet_or_none` | 一拍至多一个动作 | 返回了块/列表/裸数组 |
| S3 | `test_packet_matches_declared_schema` | 产出与该源声明的 schema 一致 | 内部换了顺序/单位却没更新声明 |
| S4 | `test_timestamps_are_not_from_the_future` | `t_predict` 不来自未来、`t_target` 为空 | 时钟域接错 / 生产侧自己盖执行时刻 |
| S5 | `test_reset_is_idempotent` | 复位可重复调用 | 复位里有一次性初始化 |
| S6 | `test_capabilities_are_consistent` | 能力声明自洽 | `chunked=True` 但周期非正等 |

实现断言（模板里带 TODO）：块式源"一块用完才重算"、超龄丢弃、`prime` 幂等、
`on_feedback` 转发、断连返回 `None`、采样率与请求率不一致时的行为。

### 1b. 位姿类遥操源的共享实现

`PoseTeleopSource`（`dcpolicy.source`）把"双臂末端位姿 → ActionPacket"的共性收进抽象层：
缺臂 / `tracked=False` / 过龄（`ArmTipPose.age_s` 由 provider 在同一时钟域算好）一律返回
`None`，**绝不拿旧位姿顶替**；`require_both_arms=False` 才允许单臂丢跟踪、另一臂用最近有效值。
ArucoUMI 与 VR 遥操只需要各自实现一个 `PoseProvider`（TF2 查询），语义由这里统一。

## 2. `Policy`（推理侧）

| ID | 断言（通用） | 保证 | 失败通常意味着 |
|---|---|---|---|
| P1 | `test_declares_name_and_config` | 有注册名与配置类 | 注册不全，数据集/清单无法溯源 |
| P2 | `test_capabilities_are_consistent` | `chunk_size`/`n_action_steps` 自洽 | 执行长度大于预测长度 |
| P3 | `test_predict_shape_matches_capabilities` | 输出 `(H, A)` 且 H=声明 | 返回的 horizon 与声明不符 |
| P4 | `test_predict_schema_matches_declared` | 块 schema 与 `action_schema` 一致 | 模型坐标与声明不同源（例如漏了语义标记） |
| P5 | `test_reset_episode_restores_determinism` | `reset(EPISODE)` 后可复现 | 历史缓冲/随机状态没清 |
| P6 | `test_reset_is_idempotent` | 复位可重复 | — |
| P7 | `test_predict_does_not_mutate_observation` | 不改输入 | 就地归一化/改 dtype |
| P8 | `test_validate_chunk_rejects_wrong_length` | 长度不符会报错 | 静默接受会导致执行错位 |

实现断言：固定 seed 可复现、数值范围/有限性、语言条件透传、GPU/半精度、
`reset(QUEUE)` 与 `reset(EPISODE)` 的差别、推理时延预算。

## 3. `CommandSink`（执行出口）

| ID | 断言（通用） | 保证 | 失败通常意味着 |
|---|---|---|---|
| K1 | `test_declares_schema` | 声明了执行契约 | — |
| K2 | `test_send_returns_applied_with_matching_shape` | 返回生效值且形状一致 | 返回了请求值或 None |
| K3 | `test_hold_does_not_move_state` | 保持不动 | hold 期间还在下发 |
| K4 | `test_stop_is_idempotent_and_rejects_afterwards` | 停止是终态 | 停止后仍接受命令（安全事故） |
| K5 | `test_read_observation_shape` | 观测形状与契约一致 | 取错话题（例如 14 关节 vs 16 关节） |

实现断言：`AppliedAction` 与总线实际值一致、总线断开的拒绝路径、
`poll_feedback` 在无通道时返回 `None`、`should_hold` 的映射。

## 4. `Step` / `Pipeline`（动作表示转换）

| ID | 断言（通用） | 保证 | 失败通常意味着 |
|---|---|---|---|
| N1 | `test_adapt_is_pure` | 只推演 schema，纯函数 | step 里读了运行期状态 |
| N2 | `test_runtime_schema_matches_adapt` | 运行期 schema = 推演 schema | `transform_schema` 与实际行为不一致 |
| N3 | `test_timing_and_provenance_are_preserved` | 不改时间戳/来源 | step 里重建了 packet |
| N4 | `test_input_packet_is_not_mutated` | 不就地改输入 | `values *= scale` 之类的原地运算 |
| N5 | `test_reset_is_idempotent` | 复位可重复 | delta 累积器没清 |
| N6 | `test_config_roundtrip` | 配置可还原 | step 未注册或字段不可序列化 |

实现断言：构造期就拒绝错误的维度/语义、delta/relative 的数值正确性、每拍耗时。

## 5. 部署级（控制环）

| ID | 断言（模板） | 保证 |
|---|---|---|
| D1 | `test_one_tick_produces_one_action` | 一拍一个动作 |
| D2 | `test_recorded_applied_comes_from_the_sink_not_the_policy` | 记录的是生效值 |
| D3 | `test_downstream_fault_stops_dispatch_within_one_tick` | 下游说停，当拍就停 |
| D4 | `test_takeover_does_not_jump` | 接管无跳变（`prime` 生效） |
| D5 | `test_guard_warns_but_never_blocks` | 告警不阻断（安全不在这一层） |

## 6. 注册表覆盖

| ID | 断言（模板） | 保证 |
|---|---|---|
| R1 | `test_every_registered_policy_has_a_contract_test` | 注册即被测 |
| R2 | `test_declared_contract_files_exist` | 登记的文件真的存在 |
| R3 | `test_registry_targets_are_importable` | 名字能解析到类 |
