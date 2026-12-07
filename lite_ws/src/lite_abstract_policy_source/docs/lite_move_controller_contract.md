# 下游出口契约：`Lite_move_controller`

策略生成层（本仓库）唯一的下发对象。本文件是 `integrations/lite_move_controller.py`
的依据；下游改接口时这里必须同步改，`tests/test_lite_integrations.py` 用测试钉死了
topic/service 字符串与消息字段约束。

## 1. 两个入口 topic，对应两种控制模式

| 入口 | 消息 | 谁消费 | 用在哪 |
|---|---|---|---|
| `/lite_move_controller/task_target` | `move_msgs/MoveTargetArray` | `enable_ik_node:=true`（**默认**）时由 `lite_ik_node` 独占；`false` 时运控层自己解 IK | **末端（位姿）控制模式**：`target_type = TARGET_POSE` |
| `/lite_move_controller/joint_target` | 同上 | 运控层**始终**订阅 | **关节控制模式**：`target_type = TARGET_JOINTS`；外部 IK 的解也从这里进来 |

生产默认（`enable_ik_node:=true`）链路：

```
位姿源(VR/策略) ───► task_target ──► lite_ik_node ──► joint_target ──► 运控 ──► lite_bridge
关节源(策略 16 维) ────────────────────────────────► joint_target ──┘
```

所以本仓库的 sink 有两个发布口：`publish_pose` → `task_target`，`publish_joints` →
`joint_target`。少接一条会返回 `no_channel: pose|joints`，不会静默丢帧。

## 2. 消息格式（`MoveTargetArray` / `MoveTarget`）

一帧给全两条臂（单臂时另一条保持上一帧目标）。`targets[].arm ∈ {left, right}`，
未知臂名 → **该臂**被丢弃（不是整帧）。

| 字段 | 必需 | 约束（违反则**该臂/该帧被丢弃**） |
|---|---|---|
| `header.stamp` | 否 | 留 0 = 用接收时刻判断新鲜度（推荐）。给了 stamp 会做 future-stamp 校验，两机时钟差超容差会被拒 |
| `target_type` | 是 | `0=TARGET_POSE`（**默认值，必须显式写**）、`1=TARGET_JOINTS` |
| `arm` | 是 | `left` / `right`；同帧不得重复 |
| `frame_id` | 是 | 必须等于运控层配置的 `frame_id`（默认 `world_root`），否则丢弃 |
| `joint_positions` | 关节模式 | 长度 **= 7**（只有臂关节；IK 链不含夹爪），顺序 = `joints_left/right`，全部有限 |
| `position` + `orientation` | 位姿模式 | 位置 m；四元数 `x,y,z,w`，模偏离 1 超过 1e-3 → 丢弃（不静默归一化） |
| `gripper` | 否 | **米**；仅 `joint_mode:=arms_grippers` 生效，`arms`（14）整段跳过 |
| `timeout_ms` | 否 | 0 = 用配置；实际取 `min(本字段, target_timeout_ms=200)` |
| `sequence` | 否 | 单调递增，仅用于丢帧诊断 |
| `params_valid` / `stiffness_cart` / `damping_cart` / `admittance` | 否 | **当前未实现逐帧覆盖**，传了会告警并忽略 |
| `wrench_feedforward` | 否 | 本机无 F/T，非零会被忽略并告警 |

## 3. 模式切换语义

* 逐臂独立：同一帧里左臂可以给位姿、右臂可以给关节。
* 同一 `TRACKING` 内允许 `joint → pose` / `pose → joint` 显式切换，**不经过 HOLD**
  （HOLD 是零力拖动，会漂移）。
* 关节模式主要用途是预摆位/回位：先关节到位，再切回位姿继续跟随。
* 控制律（`regular/admittance/impedance`）是**启动期参数**，运行期不可切换。

## 4. 启用流程（不 enable 就不会动）

`auto_enable` 默认 `false`：节点起在 `STANDBY`，必须先

```bash
ros2 service call /lite_move_controller/enable std_srvs/srv/Trigger "{}"
```

才进 `RUNNING`。激活有 `ramp_duration_sec=0.5` 的斜坡（首帧 Kp=Kd=0、位置=实测），
所以"先开始发流、再 enable"不会造成跳变。回退：`/disable`；故障：先 `/clear_fault` 再 enable。

## 5. 上行（权威状态）

* `/lite_move_controller/status`（`MoveStatus`，默认 20 Hz）：状态机、`bridge_authorized`、
  `bridge_active_source`、`ik_status`（OK/RESIDUAL/LIMIT_CLAMPED/FAILED）、`saturated_joints`、
  `ik_residual_*`、`q_desired`/`q_measured`、`limit_clamped`/`frames_rejected`/`target_timeouts`。
* `/lite_move_controller/ee_residual`（`EeResidual`）：迭代逼近用，`target += residual`。
* 服务：`/enable`、`/disable`、`/clear_fault`、`/get_status`；可达性预查 `/query_ik`。

本仓库把这些折算成 `SinkFeedback`：`should_hold = 未授权 or state ∈ {FAULT, ERROR, SUSPENDED}`；
控制环在 `pick()` **之前**处理它，所以下游报故障的那一拍就不会再下发。

## 6. 超时链（三档必须递增）

```
tier_target_timeout_ms 60  <  tier_bridge_timeout_ms 120  <  command_timeout_ms 250
target_timeout_ms = 200（单帧有效期上限）
```

策略层：`MoveControllerSink(timeout_ms=60)`；`ModelSource(max_backlog_frames=5)` ≈167 ms、
`ControlLoop(max_stale_frames=6)` = 200 ms（30 Hz）。先自己停，别让运控进 `DWELL`、也别让桥判死。

## 7. 关节顺序的两个坑

| 顺序 | 出现处 | 是否影响本仓库 |
|---|---|---|
| `[L7, R7, left_gripper, right_gripper]` | 训练侧 `openpi/.../deepcybo_lite_policy.py::JOINT_NAMES`、数据集 16 维 state/action | **是**：动作契约的维度顺序 |
| `[L7, left_gripper, R7, right_gripper]` | `lite_bringup` canonical（`joint_mode:=arms_grippers`，16 关节） | 否：只影响桥的命令组装与 `MoveStatus.joint_names`；`MoveTarget.joint_positions` 永远每臂 7 个 |

`MoveTarget.gripper` 是独立标量，所以两者不冲突；但**观测**不能混：`/joint_states` 只有 14 个
臂关节，训练用的 16 维要取含夹爪那一路（`/lite_js/joint_states`），否则维度错位。
