# lite_abstract_policy_source — Prime Lite 策略层抽象

> 仓库名 `lite_abstract_policy_source`，Python 包名 `dcpolicy`（`import dcpolicy`）。

模型输出与遥操输出共用一套契约、一套控制环、一套契约测试。

```
schema ──▶ policy(ABC) ──▶ source ──▶ [arbiter] ──▶ pipeline ──▶ sink(ABC) ──▶ 机器人
                                        ▲
                          遥操 source ──┘
```

**这是一个 ABC 层**：`dcpolicy/` 只有抽象接口与它们必然共享的机制；任何绑定到硬件或
训练栈的代码都在 `integrations/`（核心包不 import 它，`tests/test_architecture.py` 守着）。
设计取舍与决策记录见 [`DESIGN.md`](DESIGN.md)。

## 30 秒上手

```bash
python3 -m pytest                    # 171 个用例，无硬件、无 GPU
python3 -m pytest -m contract        # 只跑契约子集（实现方 CI 的硬门）
python3 examples/run_fake_loop.py    # 策略自主 → 遥操接管（无跳变）
python3 examples/remote_split.py     # 控制进程 / 策略进程拆开，只传 JSON
```

## 五个约定

| 约定 | 含义 |
|---|---|
| **一个接口** | 模型、主从臂、VR、回放都实现 `ActionSource.poll(obs, now) -> ActionPacket \| None`：一拍至多一个动作。 |
| **一个值对象** | `ActionPacket` = 规范顺序向量 + schema + 时间戳 + 来源。顺序/单位/语义随值走。 |
| **SI 单位** | 臂 `rad`、位姿 `m` + 单位四元数、夹爪 **米**。不做 `[0,1]` 归一化。 |
| **只记生效值** | `CommandSink.send()` 返回 `AppliedAction`；数据集写生效值与请求值两份。 |
| **安全不在这一层** | schema 不含限值；`SafetyHook` 只告警（不夹取、不拒动）；限幅权威在下层与运控。 |

## 加一个策略 / 遥操 / 出口（在自己的仓库里做）

```python
class MyPolicy(Policy):
    name = "my-policy"
    config_class = MyConfig
    action_schema = SCHEMA                # 由 profile 生成，别手抄
    capabilities = PolicyCapabilities(chunk_size=16, n_action_steps=8)
    def reset(self, scope=ResetScope.EPISODE): ...
    def predict(self, obs: ObservationBatch) -> ActionChunk: ...
```

然后加一行 conformance 子类，形状/声明/reset 确定性/输入不被修改这些断言就都有了：

```python
class TestMyPolicyConformance(PolicyConformance):
    def make_policy(self): return MyPolicy(MyConfig())
```

遥操实现 `TeleopDevice`（`read/send_feedback/is_connected/close`）+ 一个 adapter
（主从臂 `DirectJointAdapter`，VR `PoseDeltaAdapter`）；出口实现 `CommandSink`。
参考实现：`integrations/lite_move_controller.py`（真实运控契约）、`integrations/ros2_sink.py`。

## 现有具体实现（`integrations/`）

| 模块 | 职责 |
|---|---|
| `lite_schema.py` | profile → 16 维契约（SI、训练侧 `JOINT_NAMES` 顺序） |
| `lite_camera.py` | `lite_vision_ros2` 的 usb_cam params → `CameraSpec` |
| `lite_limits.py` | URDF 限位 + 标定残差 → 告警钩子（只告警） |
| `lite_move_controller.py` | `MoveTargetArray` 下行（关节/位姿双通道）+ `MoveStatus` 上行 |
| `openpi.py` | openpi websocket/msgpack 报文 + `OpenPIPolicy` |
| `ros2_sink.py` / `normalization.py` | 通用 ROS2 出口 / 客户端侧归一化（可选） |

## 已落地的策略源（六个，全部基于本抽象；LeRobot 置末）

每个策略源都实现同一件事：把某个上游的"决定"变成 `ActionPacket`，再由
`ControlLoop → CommandSink` 下发。抽象层之外的代码量因此被压到很小——
位姿源只写一个 `PoseProvider`，模型源只写一个非阻塞 `take_chunk()`。

> 顺序即优先级：**LeRobot 放最后**——仓库大、依赖重（gRPC/pickle + 完整策略栈），
> 接入与验证成本都最高。

### 总表

| 策略源 | 仓库 / 分支 · 提交 | 类 | 继承链 | 上游输入 | 下行出口 | 测试 |
|---|---|---|---|---|---|---|
| ArUco UMI（末端位姿） | `lite_aruco_umi_ros2` · `refactor/abc-policy-source` `f40ce8e` | `ArucoUmiPoseSource` | `PoseTeleopSource → ActionSource` | TF2 `world_root → gripper_<arm>` | `task_target`（`TARGET_POSE`） | **29**（21 契约 + 8 TF） |
| VR 遥操（末端位姿） | `lite_ros2_teleop_VR` · `refactor/abc-policy-source` `dc6717c` | `VrFollowPoseSource` | `PoseTeleopSource → ActionSource` | TF2 `vr_preview/world_root → vr_preview/follow/<side>_hand` | `task_target`（`TARGET_POSE`） | **13** |
| PI05（逐关节） | `RoboDriver`（基于 `delivery/deps-logging-mp-0.2`）· `refactor/abc-policy-source` `9094ae7` | `Pi05JointSource` | `ModelSource → ActionSource` | HTTP `(N,128)` chunk（后台预取） | `joint_target`（`TARGET_JOINTS`） | **23** |
| 同构遥操（逐关节） | `lite_homogeneous_teleop_source`（独立新仓库）· `main` `e9bc924` | `HomogeneousTeleopSource` | `ActionSource` | `/master/lite/joint_states` | `joint_target`（`TARGET_JOINTS`） | **21** |
| 视觉遥操（逐关节） | `DeepCybo-PhysAI/DeepCyboLiteTeleop` · `refactor/abc-policy-source` `b1680f7` | `VideoTeleopSource` | `ActionSource` | 两条遥操通道：`task_target`（手臂 `TARGET_JOINTS`）+ `/gripper/command`（夹爪归一化） | `joint_target` / 适配器 `MotionCommand` | **25** |
| LeRobot（逐关节，**置末**） | `lerobot` · `refactor/abc-policy-source` `b221137` | `LeRobotActionSource` | `ModelSource → ActionSource` | `RobotClient.action_queue`（客户端聚合后） | `joint_target`（`TARGET_JOINTS`） | **19** |

### 共用下发形状

```
ArUco UMI:  TF2 world_root → gripper_<arm>       ─┐
VR:         vr_preview/follow/<side>_hand        ─┼→ ActionSource → ControlLoop → MoveControllerSink
PI05:       HTTP (N,128) chunk（后台预取）       ─┤    (ActionPacket)          ├→ task_target（位姿 14 维）
LeRobot:    RobotClient.action_queue（聚合后）  ─┤                            └→ joint_target（关节 16 维 SI）
同构遥操:   /master/lite/joint_states           ─┤
视觉遥操:   task_target(臂) + /gripper/command  ─┘
```

基类为此专门加了 `dcpolicy/source/pose.py`（`ArmTipPose` / `PoseProvider` / `pose_schema` /
`PoseTeleopSource`），Aruco 与 VR 的"缺臂 / 丢跟踪 / 过龄 → 这一拍不下发"因此只有一份实现；
模型侧则复用 `ModelSource` 的块队列与超龄作废。

### 逐个现状

**ArUco UMI**（`docs/ABC_REFACTOR.md`）

- 读 TF2 位姿；跟踪失败/缺臂/过龄一律 `None`，绝不拿旧位姿顶替；
- **TF 树根已修正**：原为 `world`，运控/IK 按 `root_link == world_root` 校验会静默丢弃目标；
  现默认 `world_root`，旧标定文件里记的 `world` 自动重标并告警，`publish_legacy_alias`
  可发 `world_root → world` 单位变换做过渡（`f40ce8e`）；
- 遗留：`timeout_ms=60` 对"位姿 → IK"路径偏小（IK 节点会扣求解耗时）；位姿目标不带夹爪，
  `joint_mode:=arms_grippers` 下会被命令到 0；`world_root` 与标定板 world 的数值同一性
  需上机用一次 `tf2_echo`/实测末端确认。

**VR 遥操**（`ABC_REFACTOR.md`）

- 取 `vr_teleop` 每控制周期发布的**跟随目标**（`desired_pose`，IK 之前），不复制其运动学；
- 预览树父帧 `vr_preview/world_root` 只是命名隔离，下发时重标为 `world_root`；
- 与遗留：`vr_preview/tf` 仅在 `engine.enabled` 时发布（不 enable 就没有目标，属安全侧）；
  同样存在 `timeout_ms` 与夹爪两个待改项；必须与 `vr_teleop` 的 MIT 通路二选一
  （`mode:=preview`）。

**PI05**（`RoboDriver docs/ABC_REFACTOR.md`）

- `HttpChunkWorker` 后台线程 + asyncio 预取，控制环只 `take()` 不等网络；
  `ModelSource` 负责块队列、超龄作废、`execute_steps`；
- 契约 16 维 = `LITE_JOINT_NAMES`（左臂 7 → 右臂 7 → 左爪 → 右爪），臂 `rad`、夹爪 `m`；
- 遗留：观测侧 `build_request`（相机 + 16 维 state）未纳入抽象；`units_patch`
  （夹爪 0..1 → 0.047 m）是临时补丁，由 `Pi05JointSource(norm2si=True)` 沿用；
  与 `ros_replay()` → `remote_policy_controller` 二选一。

**视觉遥操**（`ABC_REFACTOR.md`，`DeepCybo-PhysAI/DeepCyboLiteTeleop`）

- 遥操侧把手臂与夹爪分两条话题发（`task_target` 的 `TARGET_JOINTS` + `/gripper/command`
  的归一化开度），本源把它们合成**一个** 16 维 SI `ActionPacket`，于是与其它源在
  同一仲裁器/同一契约下工作；
- 两条硬约定：**右肘符号不再翻**（遥操驱动已转成 ROS 约定）、**两套关节顺序**只按名字
  映射（ABC `[L7,R7,gL,gR]` vs bringup canonical `[L7,gL,R7,gR]`）；
- 14 维（`mode:=arms`，O6 手）时忽略夹爪流；夹爪过龄默认 `hold_last`（与适配器一致）；
- 遗留：**没有替换** `lite_teleop_adapter`（安全门/限幅/对齐仍归它，二者单写者）；
  观测侧未纳入抽象。

**同构遥操**（独立仓库 README）

- 主臂关节状态 1:1 映射（重排 / 折角 / 夹爪夹取都是纯函数，无 ROS 依赖）；
- 与旧 `master_slave_bridge` 的差异：出口从 `MITCommand`（自带 K/D、无插值）改为运控
  关节目标；主臂断流不再重发旧值，而是返回 `None` 让控制环保持；
- 遗留：力反馈（`slave_master_force_feedback`）与夹爪镜像尚未接入；观测侧未纳入抽象。

**LeRobot**（`ABC_REFACTOR.md`）

- 只替换最后一步：服务器、gRPC、`PolicyServer` 都不动；`QueueChunkTaker` 从
  `action_queue` 弹块并保持 `latest_action` / `action_queue_size` / `must_go` 语义
  （否则客户端不再请求新块），`chunk_size_threshold` 与 `aggregate_fn` 继续生效；
- 单位只写要求、不做换算（见下）；
- 遗留：观测侧仍走 `control_loop_observation()`；`aggregate_fn` 的 `timestep` 未进
  `ActionPacket.meta`；RTC/HIL 未接。

### 横切注意

* **单写者**：每个源都要与各仓库原有的下发通路二选一（VR `mode:=preview`；
  PI05 与 `ros_replay()`；LeRobot 关掉 `control_loop_action()` 线程；同构遥操停掉旧桥接；
  ArUco 本身不下发，冲突面最小）。
* **单位只写要求、不做换算**：五个源的契约统一 SI（臂 `rad`、夹爪 `m`）。需要换算的
  场景（LeRobot 归一化开度、PI05 `norm2si`）由**上游/服务器侧**处理，适配层只在
  docstring 写明要求——避免"模型输出的 0.5"与"下发的 0.5 m"混为一谈。
* **观测侧尚未纳入抽象**：五个源的观测采集都还在各自仓库；它取决于"16 维（含夹爪）
  `joint_states` 由谁发布"这条未决项。
* **位姿源的共同待办**：`timeout_ms`（位姿→IK 路径建议 120–150 ms）与夹爪（`meta['gripper']`
  或显式 `arms` 模式），两处改一次即可同时覆盖 ArUco 与 VR。

## TODO（优先级最高 · P0）

> **运控层（MC）末端位姿标准输入改为 TF2。**
> 与运控同学讨论后的决议：MC 层将把"末端位姿"的标准输入设计成 **TF2**；
> 目前由策略源侧完成的最后一步转换（`ActionPacket(CARTESIAN)` → `MoveTarget(TARGET_POSE)`
> → `/lite_move_controller/task_target`）**下移到 MC 层内部并简化**。
>
> 因此：**VR 与 ArUcoUMI 两个位姿源的下行改造要等 MC 层改完之后再做**，现在不动。

**决议对当前实现的影响**

| 现在的做法（位姿源） | MC 改造后（目标形态） |
|---|---|
| 源产出 `ActionPacket`（CARTESIAN/ABSOLUTE，14 维） | **不变**（抽象层契约不动，测试不动） |
| `MoveControllerSink` 组装 `MoveTargetArray`（`TARGET_POSE` + position/quaternion + `frame_id`/`timeout_ms`/`sequence`）发 `task_target` | MC 直接消费 **TF2**；sink 改为"广播/更新 TF2 目标帧"，`MoveTarget` 这条路只在 MC 内做 |
| `frame_id` 由 `MoveTarget.frame_id` 携带 | 帧名本身即语义：需要先与 MC 约定目标帧命名规则 |
| 超时由 `MoveTarget.timeout_ms`（60 ms）表达 | TF2 没有 `timeout_ms`：断流判定要落在 MC 侧或目标帧的时间戳上 |
| 单写者由"谁发 `task_target`"保证 | 单写者变成"谁广播这个 TF 帧"（频率/父子帧必须唯一） |

**改造时必须先敲定的 5 件事**（写给做 MC 层和做源的人）

1. **帧命名**：目标帧叫什么、父子关系是什么。现有可复用素材：ArUco 已经是
   `world_root → head → cube_<arm> → gripper_<arm>`；VR 已经是
   `vr_preview/world_root → vr_preview/follow/<side>_hand`。MC 侧需要一个统一的目标帧
   （例如 `world_root → <side>_command`），源只负责更新它。
2. **时间戳语义**：MC 吃 latest 还是按 `header.stamp` 判龄？跨进程时两者时钟域不同，
   建议沿用本仓库的规矩——**生产侧不传绝对时刻，消费侧用接收时间判龄**。
3. **断流/超时**：TF 没有 `timeout_ms`，MC 需要自己的断流判定（例如目标帧 X ms 未更新
   就保持/降级），并把判定结果放进 `MoveStatus`/`SinkFeedback` 供上层看到。
4. **单写者**：同一目标帧只能有一个广播者；VR 与 ArUco 不能同时广播同一侧目标。
   `SourceArbiter` 仍然负责"谁在产动作"，但"谁在广播帧"必须在部署层唯一。
5. **兼容期**：MC 改造期间是否需要同时接受 TF2 与 `MoveTarget(TARGET_POSE)`；
   需要的话，`MoveControllerSink` 保留旧通道、新增 `TfTargetSink`，两者共用同一
   `ActionPacket`，用配置切换。

**等 MC 层改完后，本仓库要做的（按顺序）**

- [ ] 新增 `integrations/tf_target_sink.py`：`ActionPacket(CARTESIAN)` → TF2 目标帧广播
      （含帧命名、单写者校验、`AppliedAction` 回报"实际写入的目标"）；
- [ ] `MoveControllerSink` 的位姿通道标注为 legacy（保留一个发布周期用于回滚）；
- [ ] VR 分支：`vr_policy_source` 的 `publish_pose` 从 `MoveTargetArray` 换成 TF2 广播，
      帧名从 `vr_preview/follow/<side>_hand` 直接映射（源侧不再需要重标 `world_root`）；
- [ ] ArUco 分支：`policy_source` 同理；它已经是 TF2 树（`world_root → gripper_<arm>`），
      改造后很可能只需要"把跟踪结果写到 MC 约定的目标帧"；
- [ ] 两个源补一条契约测试：同一 `FakeProvider` 下 TF2 目标帧与 `ActionPacket` 数值一致；
- [ ] 文档：更新本 README 的总表（下行出口列）与两个分支的 `ABC_REFACTOR.md`。

**在此之前不要做的事**：不要给位姿源加"临时 TF2 桥"绕过 MC 层，也不要把 `timeout_ms`
改成别的值来打补丁——两项都会和 MC 的新实现打架。

## 项目结构

```
dcpolicy/            ABC：schema types hooks clock policy source sink pipeline runtime wire manifest
dcpolicy/conformance/ 契约套件 + 测试替身（随包发布，其他仓库可直接复用）
integrations/        具体实现（依赖核心，核心不依赖它）
tests/               199 个用例（含 58 个契约用例 + 10 个分层/接口守卫）
testkit/             给测试同学的模板：契约矩阵 + 6 份可运行模板 + 脚手架 + CI 骨架
examples/            无硬件演示：全链路、跨进程拆分
```

## 下游出口（唯一的下发对象）

策略层只往 `Lite_move_controller` 发两类目标，入口 topic 不同：

| 入口 | 模式 | 谁消费 |
|---|---|---|
| `/lite_move_controller/task_target` | 末端位姿（`TARGET_POSE`） | 默认由 `lite_ik_node` 独占，解完 IK 再发 `joint_target` |
| `/lite_move_controller/joint_target` | 关节位置（`TARGET_JOINTS`，每臂 7 个） | 运控层始终订阅 |

约束细节（`frame_id`、单位四元数、`timeout_ms` 与三档超时链、夹爪米制与
`joint_mode`、enable 流程、`MoveStatus` 权威字段）见
[`docs/lite_move_controller_contract.md`](docs/lite_move_controller_contract.md)；
实现是 `integrations/lite_move_controller.py`，topic/service 字符串与字段约束由测试钉死。

## 给测试同学的模板

`testkit/` 是可直接转交的测试模板包：

```bash
python3 testkit/scripts/new_conformance_test.py --kind policy --name act --out tests/
pytest -m contract
```

* `CONTRACT_MATRIX.md`：每条断言（S/P/K/N/D/R 编号）的保证与失败含义；
* `templates/`：policy / source / sink / pipeline / deployment / registry 六份模板，**自带可运行实现，生成出来就是绿的**；
* `.github/workflows/contract.yml`：可复用流水线（`workflow_call`），实现仓库一行 `uses:` 接入；
* 模板与矩阵都有自检（`tests/test_testkit.py`），文档过期会让 CI 红。

## CI

`.github/workflows/ci.yml`：Python 3.10/3.11/3.12 跑契约子集 + 全量 + 两个 demo + manifest 门禁。
三个必须红的门：schema 指纹变了却没升 `policy_version`；注册了策略但没有 conformance 子类；
checkpoint 缺 `deployment.json` 或校验不过。
