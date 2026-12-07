# Prime Lite 策略层抽象（v0.2）

> 这是一份 **ABC 层**设计：只定义抽象功能接口，以及所有实现必然共用的一般机制。
> 具体实现（运控、相机、openpi、ROS2 出口、参考策略、假设备）全部在 `integrations/`
> 与 `dcpolicy/conformance`，核心包 `dcpolicy` 不 import 它们（有测试守着）。

## 0. 一句话

`ActionPacket`（纯语义值对象）+ `ActionSource.poll()`（一拍一个动作）把"模型输出"
与"遥操输出"统一成一个接口；其余全是可替换的实现。

## 1. 参考 LeRobot 的取舍

读的是 `huggingface/lerobot` main（`d3793b7`）。它的统一**不在基类里**：两条流水线在
`robot_action_processor` 靠 `dict[str, Any]` + 侧信道顺序汇合，统一是运行时鸭子类型。

| 保留 | 放弃 | 理由 |
|---|---|---|
| schema 静态推演（`transform_features`） | 用 `dict` 当唯一动作类型 | 顺序/单位/语义要随值走 |
| 注册表 + 命名约定 | 训练与部署塞进一个 `nn.Module` | 推理侧要能在无 torch/GPU 的 CI 里测 |
| "声明即契约"（capabilities） | 队列靠魔法属性名 | `ResetScope{QUEUE,EPISODE,SESSION}` |
| 可序列化管线 + override | 记录中间态动作 | 只记生效值（`AppliedAction`） |
| 生效值返回的思想 | 隐式时间契约 | 三个时间戳 + 明确的超龄点 |

## 2. 分层与依赖方向

```
        ┌──────────────────────────────────────────────┐
        │ runtime   ControlLoop / SourceArbiter        │  唯一的一拍
        └───────┬───────────────────────┬──────────────┘
                │                       │
      ┌─────────▼────────┐     ┌────────▼─────────┐
      │ source (ABC)     │     │ sink (ABC)       │
      │ ModelSource      │     │ CommandSink      │
      │ TeleopSource     │     │                  │
      └───┬────────┬─────┘     └────────┬─────────┘
          │        │                    │
   ┌──────▼──┐  ┌──▼───────┐   ┌────────▼────────┐
   │ policy  │  │ pipeline │   │ schema / types  │   内层，谁都不反向依赖
   │ (ABC)   │  │ (ABC)    │   │ hooks / clock   │
   └─────────┘  └──────────┘   └─────────────────┘

integrations/   具体实现（依赖核心，核心不依赖它）
dcpolicy/conformance/  契约套件 + 测试替身（随包发布，供其他仓库复用）
```

`tests/test_architecture.py` 用 AST 检查三件事：核心不 import `integrations`/`examples`/`tests`；
核心不依赖 `conformance.support`；`import dcpolicy` 不会连带拉起 `yaml`/`websockets` 等。

**为什么 `PoseTeleopSource` 也在核心**：ArucoUMI 与 VR 遥操的差别只在"位姿从哪来"，
而"缺臂/丢跟踪/过龄就不下发"的语义是同一件事；共享它，两个仓库都只写一个 `PoseProvider`。

**为什么 `ModelSource` / `TeleopSource` 留在核心**：它们不是某个厂商的实现，而是"所有推理源都会
遇到的块队列/超龄"与"所有遥操都会遇到的接管对齐/反馈"的一般抽象；具体策略、具体设备通过
注入（`Policy`、`TeleopAdapter`/`TeleopDevice`）接进来。

## 3. 四个契约

```python
class ActionSource(ABC):                       # 模型 / 遥操 / 脚本 / 回放
    schema: ActionSchema
    capabilities: SourceCapabilities
    def reset(self, scope: ResetScope) -> None
    def poll(self, obs: Observation | None, now: float) -> ActionPacket | None
    def prime(self, obs) -> None               # 切入对齐（可选）
    def on_applied(self, applied) -> None      # 逐帧上行（力反馈/记账）
    def on_feedback(self, feedback) -> None    # 低频上行（下游状态/残差）

class Policy(ABC):                             # 只描述算法：obs → (H, A)
    name: ClassVar[str]; config_class: ClassVar[type[PolicyConfig]]
    action_schema: ActionSchema
    capabilities: PolicyCapabilities           # chunk_size / n_action_steps / requires_*
    def reset(self, scope: ResetScope) -> None
    def predict(self, obs: ObservationBatch) -> ActionChunk

class CommandSink(ABC):                        # 唯一执行出口
    schema: ActionSchema
    def accepts(self, schema) -> bool          # 下游可能支持多种动作空间
    def send(self, packet) -> AppliedAction
    def hold(self) -> None;  def stop(self) -> None;  def read(self) -> Observation | None
    def poll_feedback(self) -> SinkFeedback | None

class Step(ABC):                               # 变换（核心只带 identity/delta/relative）
    def transform_schema(self, schema) -> ActionSchema
    def __call__(self, packet, obs) -> ActionPacket
```

`poll` 一拍至多一个动作：块是模型的内部表示，队列/插值/超龄归 `ModelSource`，
所以"模型"与"主从臂"对调度层是同构的。

## 4. 值对象：纯语义，不含限幅

```python
Dim(name="left_elbow_pitch", kind=POSITION, unit="rad")
ActionSchema(dims=..., space=JOINT, semantics=ABSOLUTE, frame="joints", control_period=1/30)
```

* **单位一律 SI**：臂 `rad`、位姿 `m` + 单位四元数、夹爪 **米**（Lite 行程 0~0.047）。
  不做 `[0,1]` 归一化；谁需要归一化谁在 `integrations/normalization.py` 里做。
* **不含 `lower/upper`**：限幅是下层职责（见 §6）。schema 只描述"是什么"。
* **顺序即语义**：`dims` 次序就是向量次序；fingerprint 进 checkpoint，顺序变了等于换契约。
  Prime Lite 的顺序 = 训练侧 `openpi/.../deepcybo_lite_policy.py::JOINT_NAMES`
  （左臂 7 → 右臂 7 → 左爪 → 右爪），有测试逐字比对。
* `same_wire`（名字/单位/空间/frame）与 `compatible`（再加语义）分开：
  20 ms 的策略可以按 30 Hz 调度，节奏是调度方的决定。

## 5. 时间：三个时间戳、两处拒绝

| 字段 | 谁写 | 语义 |
|---|---|---|
| `t_capture` | sink/控制侧 | 观测采集时刻 |
| `t_predict` | 生产侧 | 动作被算出/采到的时刻 |
| `t_target` | 调度侧 | 应当被执行的时刻；wire 上恒为 `None` |

默认节拍 **30 Hz**（`control_period = 1/30`）。超龄阈值按**帧数**表达，便于和下游超时链对齐：

* `ModelSource(max_backlog_frames=5)`：队首滞留超过 5 帧（≈167 ms）→ 整块作废重算；
* `ControlLoop(max_stale_frames=6)`：非块动作超过 6 帧（200 ms）→ 丢弃并保持。

下游 `tier_target 60 < tier_bridge 120 < command_timeout 250`、`target_timeout_ms=200`，
所以策略层必须在 200 ms 内自己先停，别让运控进 DWELL/FAULT。

## 6. 安全与限幅：核心不管，只留接口

评审结论（已落进代码）：

1. **限幅属细节，在下层完成**，不是策略生成层的核心关切 → 核心 schema 不含任何限值。
2. **只告警、不夹取**；安全机制在串联最后单独设计 → `dcpolicy/hooks.py` 只给
   `SafetyHook` 协议（`check_observation` / `check_action`，只返回告警文本），默认
   `NullSafetyHook` 零开销。`ControlLoop` 把告警记进 `TickResult.warnings`，
   **绝不因此拒动或改值**（有测试：告警同时动作照发）。
3. **上行越界只标注可疑**，不丢帧 → 不再在 `ModelSource` 里拒绝；由
   `integrations/lite_limits.py` 的 `LimitWatchHook`（URDF 限位 + 标定残差容差）
   产出告警，数据集/监控据此打标。
4. 权威在下游：`limit_guard`、四道闸、`max_joint_step_rad`、IK 的 `LIMIT_CLAMPED`；
   策略层的 `AppliedAction.clamped` 在正常生产里应当恒为空。

## 7. 仲裁

`SourceArbiter`（`POLICY / TELEOP / HOLD`）：单写者；策略→遥操先 `prime`（偏置对齐，
手一碰不跳）；遥操→策略先丢残留队列再保持 `hold_ticks` 拍；策略连续给不出动作 → 落 HOLD。
下游说停就停：`SinkFeedback.should_hold`（FAULT/ERROR/SUSPENDED/未授权）在 `pick()`
之前处理，当拍就不下发。

## 8. 跨进程

* 核心协议（`dcpolicy/wire`）：`Hello`（协议版本 + 完整 schema）、`Observation`、`ChunkEnvelope`。
  跨进程只传"块 + 观测"，不传绝对时刻；收块后 `adopt_chunk(recv_now)` 重打本地时钟。
* openpi（`integrations/openpi.py`）：websocket + msgpack，连上先发 metadata，之后
  `obs dict -> {"actions": (H, A), "server_timing"}`；nested / flat 两种键风格；
  `ActionChunkBroker` 由 `ModelSource` 取代；归一化仍在服务端（客户端 `post=None`）。

## 9. 具体实现（`integrations/`，不属于抽象层）

| 模块 | 职责 |
|---|---|
| `lite_schema.py` | profile → 16 维契约（SI、训练侧顺序、缺限位上报） |
| `lite_camera.py` | 从 `lite_vision_ros2` 的 usb_cam params 生成 `CameraSpec`（分辨率/frame_id/编码 jpeg） |
| `lite_limits.py` | URDF 限位 + 标定残差 → `LimitWatchHook`（只告警） |
| `lite_move_controller.py` | `MoveTargetArray` 下行（关节/位姿两条 topic、米、四元数校验、`timeout_ms`、`sequence`）+ `MoveStatus` 上行；入口契约见 `docs/lite_move_controller_contract.md` |
| `openpi.py` | 观测字典/动作块映射 + `OpenPIPolicy` |
| `ros2_sink.py` | 通用 ROS2 出口模板（注入式） |
| `normalization.py` | 客户端侧 normalize/unnormalize step（默认不需要） |

相机配置沿用你们已有做法：`camera_selector` 分配角色，每个相机一份 usb_cam params
（`image_width/image_height/frame_id`），只发压缩图（`publish_raw: false`）。所以分辨率从
params 读，不需要在线订阅 `camera_info`；内参目前还是全 0 占位，等真正标定后再接。

## 10. 契约测试与 CI 门禁

`dcpolicy/conformance/` 随包发布：`SourceConformance`（schema 声明、poll 只返回 packet/None、
时间戳不来自未来、`t_target` 必须为空、reset 幂等）、`PolicyConformance`（形状/声明一致、
reset 后确定性、不改输入）、`SinkConformance`（生效值形状、hold 不动、stop 幂等且其后拒绝）。
新增实现继承对应套件即获得全部断言；注册表元测试遍历 `available_policies()`。

`DeploymentManifest`：action/observation schema 指纹 + 归一化统计量哈希 + 协议版本，
启动 `validate_deployment()` 不匹配即拒绝加载。

**测试模板包**（`testkit/`，转交给测试负责人）：`CONTRACT_MATRIX.md` 用 S/P/K/N/D/R 编号
列出每条断言背后的保证与失败含义；`templates/` 六份模板自带可运行实现（渲染即绿）；
`new_conformance_test.py` 生成骨架；`.github/workflows/contract.yml` 是可复用流水线
（契约子集硬门 + 注册表覆盖门 + 覆盖率门 + 可选真机 job）。模板与矩阵由
`tests/test_testkit.py` 自检，文档过期会红。

## 11. 目录与命令

```
dcpolicy/          ABC 层（schema/types/hooks/clock/policy/source/sink/pipeline/runtime/wire/manifest）
dcpolicy/conformance/  契约套件 + 测试替身（FakeSink / LoopbackPolicy / FakeTeleopDevice）
integrations/      具体实现（见 §9）
tests/             199 个用例（含 58 个契约用例与 10 个接口/分层守卫）
testkit/           测试模板包（矩阵 / 6 份模板 / 脚手架 / 可复用 CI）
examples/          run_fake_loop.py（策略→接管全链路）、remote_split.py（跨进程）
```

```bash
python3 -m pytest                      # 150 passed，无硬件、无 GPU
python3 examples/run_fake_loop.py      # 无跳变接管（2.0 → 2.0）
python3 examples/remote_split.py       # 握手 + 块 → 队列 → 下发
```

## 12. 待定项

> **P0（已决议、待 MC 层落地）**：运控层末端位姿的标准输入将改为 **TF2**；
> VR / ArUcoUMI 现在做的"`ActionPacket(CARTESIAN)` → `MoveTarget(TARGET_POSE)` →
> `task_target`"最后一步会**下移到 MC 层并简化**。抽象层契约不变，改的是 sink 侧
> （新增 TF2 目标帧广播）与两个源的发布方式。**在 MC 层改完之前不要动这两个源**；
> 帧命名、时间戳语义、断流判定、单写者、兼容期五件事见仓库 README 的 TODO 一节。


1. `/lite_js/joint_states`（16 维含夹爪）由谁发布？运控配置注释说夹爪那两位"无人发布"，
   而训练用的 state 是 16 维——观测来源必须先定，否则夹爪状态可能是常量。
2. 相机内参标定（`camera_info.yaml` 现在全 0）：影响视觉伺服与 VR 位姿落点，但不阻塞当前契约。
3. `use_external_ik` 的生产默认值（决定位姿发 `task_target` 还是经 `lite_ik_node` 转
   `joint_target`）。
4. HIL/DAgger：第三 source（遥操干预）+ 双记录 + `HIL` 模式。
5. RTC：`RTCHook.reanchor(chunk, inference_delay, left_over)` 已留位；
   openpi 的 `server_timing.prev_total_ms` 可填 `inference_delay`。
