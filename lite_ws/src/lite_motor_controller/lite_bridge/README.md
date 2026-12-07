# lite_bridge —— 桥层（多源仲裁 + 语义归一化 + 模式/协议编排 + 安全降级）

> 这是整机里**唯一的决策点**。上游有多个数据源（遥操作 / MoveIt / 大模型 / 回放）
> 都想控制同一台双臂机器人，本节点回答"**现在听谁的**"，把选定源的命令归一化成
> 统一语义，再按当前协议送到对应的控制器命令话题；工艺上它还**吸收了原
> `mode_manager`**（模式/协议唯一入口）与**原 `lite_bridge_orchestrator`**
> （整机聚合与 CSP 直控转发），并订阅 `/safety_status` 做安全降级。
>
> **它不负责执行**：不碰 CAN、不编协议帧、不做力矩/增益钳位、不做 IK 与规划。
> 它只发 `JointCommand` 话题、只调 `controller_manager` 的 `switch_controller`
> 与驱动的 `/<arm>/set_enabled`。它与 `lite_driver` / `lite_controller`
> **无编译期依赖**，只通过 `robstride_msgs` 定义的话题与服务说话。
>
> 路径约定：本文中 `<工作空间根>` = 你 clone 后含 `src/ build/ install/` 的那一层
> 目录；下同。所有命令都在这一层执行，工作区内一律用相对路径。

**文档导航**

| 你想知道 | 看哪里 |
|---|---|
| 这个包是什么、有哪些文件、参数怎么摆 | [§1 简要说明与文件配置](#1-简要说明与文件配置) |
| 命令/状态怎么进出这个包 | [§2 信息流动](#2-信息流动) |
| 仲裁算法、归一化、模式表、安全降级 | [§3 原理说明](#3-原理说明) |
| 从零到跑起来的完整命令 | [§4 启动命令](#4-启动命令) |
| 改过什么、还剩哪些已知问题、有哪些测试 | [§5 更新说明](#5-更新说明) |
| 它在整机分层里的位置 | [`../架构总览.md`](../架构总览.md)、[`../README.md`](../README.md) |
| 早期设计推理（部分结论已被源码推翻） | [`docs/桥层设计.md`](docs/桥层设计.md) |

---

# 1. 简要说明与文件配置

## 1.1 这是什么

接上多个数据源之后必然出现的问题，本节点一次性收敛掉：

| 问题 | 不收敛的后果 | 本节点的做法 |
|---|---|---|
| 目标打架 | 两个源同时写同一关节 → 电机在两套意图间抖振（最危险） | `SourceArbiter` 保证任一时刻至多一个 `ACTIVE` |
| 无法追责 | "刚才是谁让它动的？"答不上来 | `source` 字段 + `~/source_status` 话题 + `rejected_commands` 计数 |
| 源崩溃后失控 | 电机保持最后一个非零目标 | 活跃源超时 → `SAFE_HOLD`，`timeout_action` 决定是否整机降到安全档 |
| 语义不齐 | 各源给位置 / 速度 / 力矩 / 增益，驱动理解不了 | `CommandNormalizer` → 统一 `JointTargetSet`，用 `has_*` 标出哪些字段有效 |
| 模式入口散乱 | 三处入口互相谎报、切换不可审计 | `~/set_mode` 是**唯一**模式入口（协议 + 运行模式），同步返回实际状态 |
| 跨总线不一致 | 双臂是两个互不可见的硬件组件，逐臂切会留下半切换 | 本节点用 `controller_manager` 一次切完并汇总结果 |
| 故障不降级 | 电机带故障继续跟随命令 | 订阅 `/safety_status`，非 `OK` 时冻结数据源并降到本协议组安全档 |

它**不**做：CAN 收发、帧编解码、力矩/增益钳位、看门狗、轨迹插值、逆解、
碰撞检测（这些分别在 `lite_driver` / `lite_controller` / 数据源）。
本节点**只做决策，不做执行**。

> 📌 **本包还有一个独立可执行：`joint_state_completer_node`**（2026-11 从独立包并入）
>
> 显示链路的关节补全器，与 `bridge_node` **互不依赖**，只是共用同一个包：
> 它把 `/joint_states`（只有电机上的关节）补成 URDF 要求的全部活动关节，
> 发到 `/lite_js/joint_states` 供 `robot_state_publisher` 发 TF。
>
> - 仅在 `start_rviz:=true` **且** `mode != arms_grippers` 时由 launch 拉起
>   （`arms_grippers` 下 rsp 自己解析 `<mimic>`，不需要它）
> - 替代系统包 `joint_state_publisher`（rclpy）：CPU 3.6~4.0% → 0.75~0.87%，
>   内存 67 MB → 19 MB，线程 44 → 13
> - 为什么并入本包：只有一个可执行、没有对外头文件，独立成包只多一层目录
> - 被替换的原件（`joint_state_publisher` 2.4.3 的 Python 源码 + 当时 launch 的
>   快照）留在 `reference/`，仅供追溯，不参与构建
>
> 参数（由 `lite_bringup.launch.py` 注入，一般不用手改）：
>
> | 参数 | 默认 | 说明 |
> |---|---|---|
> | `source_topic` | `/joint_states` | 源话题（**绝对名**，不受 namespace 影响） |
> | `output_topic` | `joint_states` | 输出话题（**相对名**，配 namespace `lite_js`） |
> | `rate` | `30.0` | 发布频率 Hz（rsp 的 `/tf` 仍节流到 15 Hz） |
> | `joints` | `[]` | 完整输出清单（有序）；空 = 跟随源顺序 + 被动关节追加 |
> | `passive` | `[]` | `被动名:主动名[:multiplier[:offset]]`（对应 URDF `<mimic>`） |
> | `default_position` | `0.0` | 源里缺失且非被动关节的填充值 |
> | `use_source_stamp` | `false` | true = 转发源消息时间戳 |
> | `sample_rate` | `30.0` | 反序列化采样率（0 = 每条都解码） |

## 1.2 关键产物与对外契约

| 产物 | 类型 | 说明 |
|---|---|---|
| `bridge_node` | ROS 2 节点可执行文件 | 节点名固定 `lite_bridge`，`MultiThreadedExecutor` 4 线程 |
| `motor_monitor` | Python 诊断面板 | `scripts/motor_monitor.py`，安装时 `RENAME` 去掉 `.py` |
| `~/motion_command` | 话题 | **数据源的唯一写入契约**：一条 `MotionCommand` |
| `~/set_mode` | 服务 | **唯一模式入口**（协议 + 模式），**同步** |
| `~/set_source` | 服务 | 数据源人工干预：`AUTO` / `LOCK` / `HANDOVER` / `PREEMPT` |
| `~/get_status` | 服务 | 全景回读（模式 / 控制器 / 仲裁 / 安全 / 转发） |
| `~/standby` · `~/clear_fault` | 服务 | 一键降安全档 + 撤销所有源；清除 `FAULT`（**唯一出口**） |
| `lite_bridge::SourceArbiter` 等 | 纯 C++ 头文件 | 安全关键逻辑，**零 ROS 依赖**，可脱离 ROS 穷举单测 |

## 1.3 目录与文件配置

```
lite_bridge/
├── CMakeLists.txt                 # ament 构建；4 个测试用裸 add_test（不依赖 ROS）
├── package.xml                    # 依赖 rclcpp / std_msgs / std_srvs / robstride_msgs / controller_manager_msgs
├── include/lite_bridge/
│   ├── source_arbiter.hpp         # 纯逻辑：多源仲裁（优先级/独占/超时/干预），无 ROS
│   ├── command_normalizer.hpp     # 纯逻辑：语义归一化 + I4/I5 落点，无 ROS
│   ├── mode_table.hpp             # 纯逻辑：模式编号/组/迁移守卫/重启参数，无 ROS
│   ├── safety_labels.hpp          # 纯逻辑：SafetyStatus 的 level/flags → 可读文字，无 ROS
│   └── bridge_node.hpp            # ROS 节点类声明（含全部成员与参数）
├── src/
│   ├── bridge_node.cpp            # 节点实现：接线 + 服务 + 校验 + 转发（1739 行）
│   └── bridge_node_main.cpp       # 入口：MultiThreadedExecutor(4) + Reentrant 回调组
├── scripts/
│   └── motor_monitor.py           # TUI：目标 vs 实际 + 力矩占额定 %（饱和判定）
├── config/
│   └── bridge.yaml                # 配置模板（**只被 bridge.launch.py 加载**，见下）
├── launch/
│   └── bridge.launch.py           # 单独启动桥（**不含驱动/控制器**）
├── docs/
│   └── 桥层设计.md                # 早期设计推理；顶部有"接口已变"修订说明，**结论以源码为准**
└── test/
    ├── test_source_arbiter.cpp     # 仲裁：优先级/独占/超时/干预/FAULT/I1/确定性
    ├── test_command_normalizer.cpp # 归一化：长度/模式匹配/NaN/完整性 I5
    ├── test_mode_table.cpp         # 模式表：编号/组/迁移矩阵穷举
    └── test_safety_labels.cpp      # 故障位解码：逐位/组合/未知位/位值与 msg 一致
```

### 文件之间的装配关系

```
bridge.launch.py ──parameters=[config/bridge.yaml]──▶ bridge_node
lite_bringup.launch.py ──parameters=[{内联字典}]────▶ bridge_node   ← 不读 bridge.yaml
                                                              │
                                                              ├─ client ─▶ /controller_manager/switch_controller
                                                              ├─ client ─▶ /controller_manager/list_controllers
                                                              ├─ client ─▶ /<arm>/set_enabled   (每臂一个)
                                                              └─ pub/sub ─▶ 话题（见 §2.2）
```

> ⚠️ **两条启动路径读的参数来源不同**（这是最容易踩的坑）：
> - `ros2 launch lite_bridge bridge.launch.py` → 默认加载
>   `share/lite_bridge/config/bridge.yaml`（`config_file` 参数可换）。于是
>   `source_names` = `[teleop, moveit, llm, replay]`、`initial_control_mode` = `csp`；
>   而 `arm_joints` 在 yaml 里**没有** → 整机直控转发**不启用**；`csp_command_topic`
>   也没配 → 用节点默认 `/csp_controller/command`；`use_grippers` 未配 → `false`
>   （会把 `*_gripper` 从命令关节表里裁掉）。
> - `ros2 launch lite_bringup lite_bringup.launch.py` → **不传 `config_file`**，
>   在 launch 里内联注入参数。此时 `source_names` 默认**空**
>   （= 不认任何源），`initial_control_mode` 默认 `auto`（跟随 `controller:=`）。
>   `src/README.md` §5.2 那句"launch 不加载该文件"**只对 lite_bringup 成立**。

### `config/bridge.yaml` 逐项

| 键 | 类型 | yaml 里的值 | 节点默认值 | 改了会怎样 |
|---|---|---|---|---|
| `canonical_joints` | `string[]` | 14 个臂关节示例 | `[]`（**空则节点抛异常拒绝启动**） | 决定下发给控制器的关节顺序；必须与控制器 `joints` 逐个一致 |
| `arm_names` | `string[]` | `["LiteLeftArm","LiteRightArm"]` | 同左 | 派生 `/<arm>/set_enabled` 客户端话题名（小写化）；空则 CSP 组**无法使能/失能**电机 |
| `tick_rate_hz` | `double` | `100.0` | `100.0` | 仲裁 tick 与 `source_status` 发布频率 |
| `default_timeout_ms` | `double` | `500.0` | `500.0` | 仅作 `source_timeouts_ms[i] <= 0` 时的兜底 |
| `timeout_action` | `string` | `"hold"` | `"hold"` | 必须是 `hold` 或 `disable`，否则启动报错；`disable` 才会触发整机降安全档 |
| `initial_control_mode` | `string` | `"csp"` | `"csp"` | 非 `mit` 一律按 `csp` 处理；运行期**不可改** |
| `safety_degrade_enabled` | `bool` | `true` | `true` | `false` 时 `onSafetyStatus` 直接 return，完全不降级 |
| `source_names` | `string[]` | `[teleop, moveit, llm, replay]` | `[]` | 数据源白名单；空 = 不认任何源 |
| `source_priorities` | `int64[]` | `[10,20,30,5]` | `[]` | 数值大者优先；钳到 0~255 |
| `source_exclusive` | `bool[]` | `[false,false,true,false]` | `[]` | `true` = 可抢占现任者（需优先级更高） |
| `source_timeouts_ms` | `int64[]` | `[200,500,1000,500]` | `[]` | `<=0` 时退回 `default_timeout_ms` |

> ⚠️ 四个 `source_*` 数组**长度必须相等**，否则 `loadConfiguration` 返回错误、
> 节点抛 `runtime_error` **启动失败**（不静默回退）。yaml 里注释提到的
> `COMMS_ONLY` 是**从未实现的旧驱动四态机**的档位；现行代码里没有这个名字
> （见 §3.6）。

### 节点参数全表（`declareParameters`）

| 参数 | 类型 | 默认 | 由谁配置 | 说明 |
|---|---|---|---|---|
| `canonical_joints` | `string[]` | `[]` | yaml / bringup | **必填**；bringup 从 `arm_joints` 派生 |
| `arm_names` | `string[]` | `["LiteLeftArm","LiteRightArm"]` | yaml / bringup | 整机聚合目标 |
| `tick_rate_hz` | `double` | `100.0` | yaml | 仲裁 tick 周期 = `1/max(1.0, hz)` |
| `default_timeout_ms` | `double` | `500.0` | yaml | 源超时兜底 |
| `timeout_action` | `string` | `"hold"` | yaml | `hold` / `disable` |
| `initial_control_mode` | `string` | `"csp"` | yaml / bringup | 启动期协议；非 `mit` 全按 `csp` |
| `controller_manager` | `string` | `"/controller_manager"` | bringup | `switch_controller` / `list_controllers` 的服务前缀 |
| `zero_torque_controller` 等 6 个 | `string` | 与模式同名 | bringup | 模式 ⇔ 控制器名（1:1），必须与 `controllers_*.yaml` 一致 |
| `mode_tick_hz` | `double` | `5.0` | bringup | 刷新控制器加载状态的频率（钳到 `>=0.1`） |
| `switch_timeout_ms` | `int64` | `10000` | bringup | 等 `switch_controller` 应答 |
| `enable_timeout_ms` | `int64` | `15000` | bringup | 等驱动 `/<arm>/set_enabled`（同步使能序列，两臂约 2.1 s） |
| `arm_joints` | `string` | `""` | bringup | `"臂名:j1,j2;臂名2:j3,j4"`；空 = 整机直控转发不启用 |
| `safety_degrade_enabled` | `bool` | `true` | yaml / bringup(`auto_degrade`) | 见上 |
| `source_names` / `source_priorities` / `source_exclusive` / `source_timeouts_ms` | `string[]` / `int64[]` / `bool[]` / `int64[]` | 全 `[]` | yaml / bringup | 四者长度必须一致 |
| `mit_command_topic` | `string` | `"/tracking_controller/command"` | **仅 bringup** | MIT 命令下发话题；空则启动报错 |
| `csp_command_topic` | `string` | `"/csp_controller/command"` | **仅 bringup** | CSP 命令下发话题；空则启动报错 |
| `use_grippers` | `bool` | `false` | **仅 bringup** | `false` 时把 `canonical_joints` 里以 `_gripper` 结尾的项裁掉 |
| `default_stiffness` | `double` | `20.0` | **仅 bringup** | 源未给增益时的 Kp 兜底；**不能为 0** |
| `default_damping` | `double` | `1.0` | **仅 bringup** | 源未给增益时的 Kd 兜底 |

> 📌 "由谁配置"列是 grep 核实结果：`config/bridge.yaml` **只写了**前 5 个 +
> `initial_control_mode` + `safety_degrade_enabled` + 四个 `source_*`；
> `mit_command_topic` / `csp_command_topic` / `use_grippers` / `default_*` /
> `arm_joints` / `mode_*` / `switch_timeout_ms` / `enable_timeout_ms` / 六个控制器名
> **只在 `lite_bringup.launch.py` 里注入**。直接用 `bridge.launch.py` 时它们取节点默认值。

## 1.4 路径与依赖约定

- 依赖方向**单向**：`robstride_msgs` 谁都能依赖，但本包**不依赖**
  `lite_controller` / `lite_driver`。这保证桥可被单独替换、单独测试。
- 上游数据源（`lite_moveit` / 遥操作 / 大模型适配器）是**独立节点**，
  只依赖 `robstride_msgs`，发布 `MotionCommand` 即可接入 —— **加数据源不改本包代码**。
- 关节列表是**单一来源**：`lite_bringup` 从 `arm_joints` 派生出
  `canonical_joints` 与控制器 `joints`，桥在启动时按 `use_grippers` 再裁剪一次。
  两份列表漂移的后果是"某些关节不响应"或"从第 8 个起全部错位"。
- 核心逻辑（`source_arbiter.hpp` / `command_normalizer.hpp` / `mode_table.hpp` /
  `safety_labels.hpp`）**零 ROS 依赖**，所有时间都是调用方传入的毫秒时间戳（单调钟），
  因此可以脱离 ROS 直接编译运行（见 §5.3）。

## 1.5 环境与构建

- ROS 2 **Jazzy**；`rclcpp` / `std_msgs` / `std_srvs` / `robstride_msgs` /
  `controller_manager_msgs`。
- Python 3（仅 `motor_monitor`，依赖 `rclpy` + `robstride_msgs` + 标准库 `xml.etree`）。
- `CMakeLists.txt` 会把 `PYTHON_EXECUTABLE` **强制**成 `/usr/bin/python3`
  （避免构建环境里混入 conda 造成 ament 用错解释器）。

```bash
cd <工作空间根>
source /opt/ros/jazzy/setup.bash
colcon build --packages-select lite_bridge
source install/setup.bash
```

> ⚠️ `motor_monitor.py` 安装时被 `RENAME motor_monitor`（去掉 `.py`）——
> `ros2 run` 按精确文件名查找 `lib/lite_bridge/` 下的可执行文件，带扩展名会报
> `No executable found`。改动安装规则时别删这个 `RENAME`。

---

# 2. 信息流动

## 2.1 分层总图

```
┌────────────────────────────────────────────────────────────────────────┐
│ 数据源层（独立进程，只依赖 robstride_msgs）                              │
│   MoveIt │ 遥操作 │ VR │ 大模型 │ 轨迹回放                              │
│   唯一契约：发布 MotionCommand，用 source 字段声明自己是谁                │
└──────────────────────────────┬─────────────────────────────────────────┘
                               │  /lite_bridge/motion_command
                               ▼
┌────────────────────────────────────────────────────────────────────────┐
│ 桥层  lite_bridge  —— 唯一决策点（独立节点，绝不碰 CAN）                  │
│   ① SourceArbiter      现在听谁的（优先级 × 独占 × 超时 × 人工干预）      │
│   ② CommandNormalizer  各源语义 → 统一 JointTargetSet（含 I4/I5）        │
│   ③ ModeTable          协议 + 运行模式（吸收原 mode_manager）            │
│   ④ 整机聚合/转发      跨总线 switch_controller + /<arm>/set_enabled     │
│   ⑤ 安全降级           订阅 /safety_status，非 OK 自动降级               │
└──────────────────────────────┬─────────────────────────────────────────┘
                               │  JointCommand（两条通路结构相同，话题名不同）
                               ▼
┌────────────────────────────────────────────────────────────────────────┐
│ 控制器层  lite_controller（ros2_control 插件，组内互斥）                  │
│   MIT 组  0/1/2   │   CSP 组  5/6/7                                     │
└──────────────────────────────┬─────────────────────────────────────────┘
                               │  command interfaces（同进程、指针直写）
                               ▼
                         lite_driver → SocketCAN → 电机
```

## 2.2 接口总表

> `~` = 节点私有命名空间；节点名固定 `lite_bridge`，故 `~/x` = `/lite_bridge/x`。

### 订阅

| 话题 | 类型 | 方向 | QoS / 触发 | 谁在用 |
|---|---|---|---|---|
| `/lite_bridge/motion_command` | `robstride_msgs/MotionCommand` | 收 | `QoS(10).reliable()`，事件驱动 | **所有数据源**（唯一命令入口） |
| `/safety_status` | `robstride_msgs/SafetyStatus` | 收 | `QoS(1).transient_local().reliable()`（**latched**），变化时发布 | `lite_driver`（每条 CAN 一个实例） |
| `/lite_bridge/csp_command` | `robstride_msgs/CspCommand` | 收 | `QoS(10).reliable()` | ⚠️ **没人发**；仅当 `arm_joints` 非空才创建订阅 |

### 发布

| 话题 | 类型 | 方向 | QoS / 触发 | 谁在用 |
|---|---|---|---|---|
| `<mit_command_topic>`（bringup 默认 `/tracking_controller/command`） | `robstride_msgs/JointCommand` | 发 | `QoS(10).reliable()`，源命令触发 | `tracking_controller`（仅 `mode2` 时 active） |
| `<csp_command_topic>`（bringup `controller:=csp` 时 `/csp_tracking_controller/command`；节点默认 `/csp_controller/command`） | `robstride_msgs/JointCommand` | 发 | `QoS(10).reliable()`，源命令触发 | `csp_tracking_controller`（仅 `mode7` 时 active） |
| `/lite_bridge/source_status` | `robstride_msgs/SourceStatus` | 发 | `QoS(1).transient_local().reliable()`（**latched**），**每个 tick 无条件发布** | 操作员 / 诊断 / 可视化 |
| `/<arm>/csp_command`（每臂一条，臂名小写） | `robstride_msgs/CspCommand` | 发 | `QoS(10).reliable()` | ⚠️ **工作区内无任何订阅者**（死路，见 §3.7） |

### 服务（本节点提供）

| 服务 | 类型 | 语义 | 响应要点 |
|---|---|---|---|
| `/lite_bridge/set_mode` | `robstride_msgs/SetMode` | **唯一模式入口**，同步 | `ok` / `message` / `actual_protocol(_name)` / `actual_mode(_name,_desc)` / `mode_group` / `controller_active` / `active_controller` / 6 个 `*_loaded` / `restart_required` / `required_launch_args` |
| `/lite_bridge/set_source` | `robstride_msgs/SetSource` | 数据源干预，同步重算仲裁 | `ok` / `message` / `active_source` / `manual_override` / `override_mode(_name)` / `override_remaining_ms` / `arbitration_state(_name)` / `source_online` / `available_sources` / `source_states` / `source_state_names` |
| `/lite_bridge/set_active_source` | `robstride_msgs/SetActiveSource` | ⚠️ **兼容别名**，等价 `LOCK` / `AUTO`，**没有 HANDOVER** | `ok` / `message` / `active_source` |
| `/lite_bridge/get_status` | `robstride_msgs/GetBridgeStatus` | 全景回读，同步 | 模式段 + 仲裁段 + 转发段 + 安全段 + `joint_names` |
| `/lite_bridge/standby` | `std_srvs/Trigger` | 解除干预 + 撤销所有源 + 降到本协议组安全档 | `success` / `message` |
| `/lite_bridge/clear_fault` | `std_srvs/Trigger` | 清 `FAULT`（**唯一出口**） | `success` / `message` |

### 服务（本节点调用）

| 服务 | 类型 | 触发 |
|---|---|---|
| `/controller_manager/switch_controller` | `controller_manager_msgs/SwitchController` | `set_mode` / `standby` / 超时降级 / 安全降级：`STRICT` + `activate_asap=true`，`wait_for(switch_timeout_ms)` |
| `/controller_manager/list_controllers` | `controller_manager_msgs/ListControllers` | `mode_tick_hz`（5 Hz）周期刷新 + `set_mode` 幂等分支 |
| `/<arm>/set_enabled` | `std_srvs/SetBool` | CSP 组进 `mode5` 先失能、进 `mode6/7` 切成功后使能；每臂一个客户端，`wait_for(enable_timeout_ms)` |

### 定时器与执行器

| 项 | 值 | 来源 |
|---|---|---|
| 仲裁 tick | `1/max(1.0, tick_rate_hz)`，默认 **100 Hz** | `bridge_node.cpp` 构造函数 |
| 模式同步 tick | `1/max(0.1, mode_tick_hz)`，默认 **5 Hz** | 同上 |
| 执行器 | `MultiThreadedExecutor(4)` + 同名 `Reentrant` 回调组 | `bridge_node_main.cpp` |
| 回调组 | 所有订阅 / 服务 / 定时器共用 `cb_group_`（自动挂执行器，第二参数保持默认 `true`） | `bridge_node.cpp` |

> ⚠️ **为什么必须多线程 + Reentrant**：`set_mode` / `set_source` / 降级回调会
> **同步 `wait_for`** 驱动的应答，而"应答送达"需要执行器另有一条线程去 spin
> client 的响应回调。单线程 + `MutuallyExclusive` 下等待线程就是唯一线程 →
> 必然走满超时（历史症状：两臂 × 15 s 的确定性延迟）。同理，回调组创建时
> 第二个参数若写成 `false`，本组内所有实体都不会被 spin，表现为
> "服务在列表里但永不回应"。

## 2.3 下行：一条命令怎么走到电机

```
① 数据源发布 MotionCommand { source, mode, joint_names[], position[], velocity[],
                             effort[], kp[], kd[], timeout_ms }
     → /lite_bridge/motion_command
                                   ↓
② onMotionCommand：
     reportCommand(source, now)   记账（未知源 → 计数并 return）
     allowsCommand(source)        I2 授权校验（比较上次 tick 选出的 active）
     normalize(raw)               I4/I5：长度 / 模式-字段匹配 / 有限性 / **全覆盖**
     协议一致性                   msg.mode 必须等于桥的 control_mode_，否则整帧拒绝
                                   ↓
③ dispatchToDriver：
     五个数组无条件填满全长；position 全量；
     velocity/effort 仅 MIT 填；stiffness/damping **两种协议都填**；
     未触及关节用 last_target_ 兜底，连历史都没有 → 整帧不发 + ERROR
     → mit_pub_ 或 csp_pub_
                                   ↓
④ tracking/csp_tracking 控制器 update()（100 Hz）：
     校验 joint_names 与自己的 joints 完全一致 → 写 command interfaces
                                   ↓
⑤ lite_driver::write()：
     MIT → 类型 1 运控帧 τ = Kp·Δp + Kd·Δv + τ_ff
     CSP → 写 loc_ref(0x7016)，电机内部位置环闭环
                                   ↓
⑥ SocketCAN → can0 / can1 → 电机
```

**要点**：

1. **源只能"请求"，不能"决定"协议**。`msg.mode` 与 `control_mode_` 不符时**整帧被拒**
   （并提示先调模式入口），协议切换永远是显式、可审计的动作。
2. **只有 `mode2` / `mode7`（TRACKING）会跟随上层指令**；`mode0/1/5/6` 会忽略或写死值。
   用 `get_status` 的 `mode_name` 确认。
3. **命令必须覆盖全部 canonical 关节**（不变量 I5）。只给一部分 = 整帧拒绝，
   错误串会列出缺失关节与原因；拒绝原因经 `~/source_status` 的
   `last_reject_reason`、`~/get_status` 与 `set_source` 的响应都能看到。

## 2.4 上行：状态怎么回给上层

| 信息 | 从哪来 | 到哪去 | 频率 / 时机 |
|---|---|---|---|
| 关节实测 | `lite_driver` → `joint_state_broadcaster` | `/joint_states` | 100 Hz，全量 |
| 安全等级 + 故障位 | `lite_driver` | `/safety_status` | 变化时，latched |
| 仲裁状态 / 逐源状态 / 拒绝原因 | 本节点 `SourceArbiter` | `/lite_bridge/source_status` | **每 tick（100 Hz）无条件发布**，latched QoS |
| 模式 / 控制器 / 协议 / 安全 / 转发 | 本节点 + `controller_manager` 回读 | `~/get_status` | 调用时 |
| 模式切换结果 | `controller_manager` STRICT 结果 | `~/set_mode` 响应 | 调用时（同步，最长 `switch_timeout_ms` + `enable_timeout_ms`） |

> ⚠️ `/lite_bridge/source_status` 虽然 QoS 是 latched，但**每个 tick 都重发**，
> 不是"变化时才发"。迟加入的订阅者至少能拿到最后一拍。

## 2.5 本包"不知道"什么

- 不知道电机的 CAN ID、量程、型号、协议帧格式 —— 那是 `lite_driver` 的。
- 不知道控制器内部怎么写 command interface、怎么钳位 —— 那是 `lite_controller` 的。
- 不知道数据源的内部语义（IK、规划、决策）—— 它只要求一条 `MotionCommand`。
- 不知道故障是哪个关节 —— `SafetyStatus.flags` 是**总线级**位掩码，
  `RX_TIMEOUT` 一条总线上 8 台电机共用一个位。逐关节点名由驱动在故障当拍完成，
  桥只在日志里指路（见 §3.6）。

---

# 3. 原理说明

## 3.1 多源仲裁：`SourceArbiter`

纯 C++、零 ROS。所有时间都是调用方传入的毫秒时间戳。

**关键类型**：

| 类型 | 取值 |
|---|---|
| `SourceState`（单源） | `IDLE(0)` / `ACTIVE(1)` / `SUSPENDED(2)` / `TIMEOUT(3)` |
| `MuxState`（整体） | `IDLE(0)` / `ACTIVE(1)` / `PREEMPTING(2)` / `SAFE_HOLD(3)` / `FAULT(4)` |
| `OverrideMode` | `None(0)` / `Lock(1)` / `Handover(2)` |
| `SourceSpec` | `name` / `priority(0~255，大者优先)` / `exclusive` / `timeout_ms`（默认 500） |

> ⚠️ `PREEMPTING` 在枚举与 `muxStateName()` 里存在，但**源码里没有任何路径会设置它** ——
> `source_status.state_name` 永远不会是 `PREEMPTING`。

**`tick(now_ms)` 的判定顺序**（源码 `SourceArbiter::tick`）：

```
0) state_ == FAULT                → 不授权任何源，直接返回 FAULT
1) 刷新各源超时状态               ACTIVE 且 timedOut → TIMEOUT
2) Preempt 到期检查               有干预 && until_ms >= 0 && now >= until → clearOverride()
3) 有干预（Lock / Handover / 窗口内 Preempt）:
     目标源新鲜            → chosen = 它（**不受优先级/独占影响**）
     Lock 且不新鲜          → SAFE_HOLD（不自动让给别人）
     Handover 且不新鲜      → clearOverride()，落到 4) 自动仲裁
4) 自动仲裁:
     a. 现任者保持：active 仍新鲜 && !force_rearbitrate → cur
     b. 抢占扫描：新鲜 && exclusive && 优先级 > cur（或 cur<0）→ 取其中最高者
     c. 否则无现任：在所有新鲜源里选优先级最高者
        ⚠️ 平分时按**注册下标顺序**（先注册者胜）—— 保证确定性、不抖动
5) applyChosen(chosen):
     选中者置 ACTIVE；其余 timedOut → TIMEOUT，否有历史 → SUSPENDED，否则 IDLE
     （I1：至多一个 ACTIVE）
     无选中者 → 曾有活跃源则 SAFE_HOLD，否则 IDLE
```

**超时边界**：`timedOut` 用 `msSince > timeout_ms`（**严格大于**）。
测试钉住：`timeout_ms=500` 时第 500 ms 仍新鲜，第 501 ms 才超时。

**"解除干预不优待现任者"**：`clearOverride()` 会置 `force_rearbitrate_`。
否则会出现"操作员锁低优先级 `teleop` → 解锁 → `teleop` 凭着现任身份继续霸占
控制权，高优先级 `moveit` 抢不回来" —— 这违背"解除 = 回到自动仲裁"的语义。

**记账与授权分离**：`reportCommand()` 只记时间戳与"源名是否注册"（不做授权判断）；
授权由 `allowsCommand()` 在 `tick()` 之后判断。**未授权源的命令被丢弃并计数**
（`noteRejected()` / `rejected_total_`），绝不静默转发（I2）。
`setFault(reason)` 把状态钉到 `FAULT`、把原 `ACTIVE` 降为 `SUSPENDED`、
`active_index_ = -1` 并计数；`clearFault()` 把 `FAULT` 放回 `IDLE`（需显式调用）。

> ⚠️ **空闲源的第一帧会被丢**：`onMotionCommand` 先 `reportCommand` 再
> `allowsCommand`，而后者读的是**上一次 `tick()`** 选出的 active。首帧到达时
> active 还是 -1 → 丢弃，且该分支只打 `DEBUG`。真实源持续发布所以无感；
> 手工 `ros2 topic pub --once` 调试时会误判成"桥不工作"。

## 3.2 语义归一化：`CommandNormalizer`

纯 C++、零 ROS。构造时固化 `canonical_joints` 与 `name → index` 映射。

**`JointTargetSet`**：`position / velocity / effort / kp / kd` 五条定长数组 +
四个 `has_*` 标志 + `touched[]`（按 canonical 下标标记"这条命令涉及了哪些关节"）。

> ⚠️ **为什么用 `has_*` 而不是"用 0 表示未提供"**：CSP 下未提供的速度若被当成 0，
> 切到 MIT 后会变成"命令速度为 0"（相当于主动刹车），而不是"不管速度"。
> 真机上就是"关节莫名发涩" vs "正常"的差别。

**`normalize()` 五步**：

| 步 | 做什么 | 失败处理 |
|---|---|---|
| 前置 | `joint_names` 为空 | 报错"命令未指定任何关节" |
| ① | **长度一致性**：五个字段只要"存在"（长度 > 0）就必须等于 `joint_names.size()` | 整帧拒绝，点名是哪个字段 |
| ② | **模式-字段匹配**：CSP 必须有 `position`（`effort`/`kp`/`kd` 非零 → 告警并忽略）；MIT 至少要有 `position` 或 `effort` | 不满足则拒绝 |
| ③ | **逐关节映射**：按名查 canonical 下标（查不到计入 `unknown`，只警告）；position/velocity/effort/kp/kd 逐个做 `std::isfinite` 检查；CSP 不写 effort/gain | 任一非有限值 → 整帧拒绝 |
| ④ | **完整性（I5）**：按 `touched` 去重计数，`covered < canonical.size()` → **整帧拒绝**并列出缺失关节 | 拒绝 |
| 收尾 | `matched == 0` → 报"没有任何关节能匹配到本机 URDF" | 拒绝 |

**I5 为什么是硬约束**：`JointCommand.position` 是定长数组，下游对**每个**关节都写
`loc_ref`。"没列出的关节"在下游不是"不动"，而是**目标 0**：
CSP 下 0 是绝对目标 ⇒ 命令电机奔向零点；MIT 下若配了 Kp>0 ⇒ 朝零位使劲。
实测踩过：只命令 `left_wrist_yaw`，未列出的 `left_elbow_pitch` 真的从
`+0.1167` 走到 `+0.0002`。**想只动几个关节就把其余关节填成当前实测值
（从 `/joint_states` 读）**，而不是省略。

> 📌 计数用 `touched`（按 canonical 下标去重）而不是 `matched`：
> 源把同一关节列两次**凑数量不能绕过**校验。若"重复列 + 其余列满"则是合法的，
> 后写覆盖先写。

**出口双保险（`dispatchToDriver`）**：

- 五个数组**无条件填满全长**（曾经只在 MIT 分支填后四个，导致 CSP 模式发出
  `velocity` 长度 0 → 控制器整帧拒绝 → "桥在发但电机不动"）。
- `velocity` / `effort` 只在 `control_mode_ == MIT` 时从源命令取值。
- `stiffness` / `damping` **两种协议都从源命令取** —— 接收方 `tracking_controller`
  无论哪种模式都会用增益合成力矩；若只在 MIT 下应用，CSP 模式下源给的增益会被
  静默忽略、退回 `default_stiffness_`（表现为"源让关节软一点但机械臂还是硬的"）。
- 未触及关节：先用 `last_target_` 的同一关节值兜底；连历史值都没有（首条命令）
  → **整帧不发**并打 `ERROR`（防御性，正常路径被 ④ 拦在入口了）。

**增益兜底不能为 0**：`tracking_controller` 在 Kp=Kd=0 时输出 τ=0，关节是松的，
看起来就像"命令没生效"。所以 `default_stiffness` / `default_damping` 默认 20.0 / 1.0。

### 五条安全不变量与落点

| # | 不变量 | 落点 | 违反的后果 |
|---|---|---|---|
| **I1** | 任一时刻**至多一个**源能影响电机 | `SourceArbiter::applyChosen()` | 两个源写同一关节 → 电机抖振 |
| **I2** | 未授权源的命令被丢弃**并计数**，绝不静默转发 | `allowsCommand()` + `noteRejected()` | "机器人动了但没人知道是谁在指挥" |
| **I3** | 活跃源超时 → 安全降级，**绝不**停在最后目标 | `tick()` → `SAFE_HOLD` + `onTick()` 的 `timeout_action` 分支 | 源崩溃后机器人保持最后一个非零目标 |
| **I4** | 未知源 / 长度错位 / NaN **一律拒绝** | `reportCommand()`（未知源）+ `normalize()` ①②③ | 错位把 A 关节目标写到 B 关节，且每个数值看起来都合理 |
| **I5** | 命令**必须覆盖全部** canonical 关节 | `normalize()` 第 ④ 步 + `dispatchToDriver()` 双保险 | "没列出的关节"在下游是**目标 0** → 奔向零点 |

> 📌 I1–I4 的定义还写在 `source_arbiter.hpp` 顶部注释里；该文件与
> `bridge_node.hpp` 顶部只列了三条（I1–I3），I4/I5 分别落在归一化器与出口。
> 以本节为准。

## 3.3 模式表与迁移守卫：`ModeTable`

纯 C++、零 ROS，由原 `lite_controller/mode_manager` 的同类逻辑迁移而来。

### 两根轴（别混淆）

| | **轴 1：协议 `Protocol`** | **轴 2：运行模式 `Mode`** |
|---|---|---|
| 取值 | `Mit=0` / `Csp=1` | MIT 组 `0/1/2`；CSP 组 `5/6/7` |
| 谁决定 | 启动参数 `controller:=` + `control_mode:=` | `~/set_mode` 服务 |
| 运行期能否改 | **不能**（请求被拒并返回 `required_launch_args`） | 能，**组内任意切换** |
| 物理含义 | 驱动 `run_mode` / 帧格式 | **哪个控制器在写 command interface** |

两根轴**已耦合**：CSP 组只能配 CSP 协议，MIT 组只能配 MIT 协议。
`modeBelongsTo(protocol, mode)` 校验"请求内部是否自相矛盾"；
`modeGroup()` / `protocolGroup()` / `groupProtocol()` 提供互转。

### 模式表

| mode | 名称 | 组 | 控制器（1:1） | 含义（`modeDesc`） | 启动后落点 |
|---|---|---|---|---|---|
| `0` | `ZERO_TORQUE` | MIT | `zero_torque_controller` | 零力矩（带电但不出力，有阻尼感） | MIT 组 |
| `1` | `HOLD` | MIT | `hold_controller` | **纯阻尼安全层**（Kp=0、拒绝外部指令、缓慢下沉；见下注） | |
| `2` | `TRACKING` | MIT | `tracking_controller` | 跟踪命令 | |
| `5` | `CSP_MONITOR` | CSP | `csp_monitor_controller` | 只读监视（**不使能**，电机自由，仅读位置） | CSP 组 |
| `6` | `CSP_HOLD` | CSP | `csp_hold_controller` | 保持位置（使能并把当前位置写 `loc_ref`） | |
| `7` | `CSP_TRACKING` | CSP | `csp_tracking_controller` | 跟踪命令（使能并跟随上层位置指令） | |
| `3` / `4` | —— | —— | —— | **空洞**：`isValidMode` 返回 false，`set_mode` 回"未知模式值"并列出合法值 | |
| `8` | `CSP_RESERVED` | —— | —— | **刻意预留**：`set_mode` 专门文案拒绝（"预留档，尚无实现"） | |

> ⚠️ **MIT 安全档 = HOLD（纯阻尼），2026-11 变更**：`safeModeOf(Mit)` 从
> `ZeroTorque(0)` 改为 `Hold(1)`。降级/standby/源超时都落到这里。
> 理由：`ZeroTorque` 是 Kp=Kd=τ=0 → 自由落体；`Hold` 已是纯阻尼
> （τ = −Kd·v）→ 按 Kd 限速缓慢下沉，更安全。
> **代价**：阻尼抵抗外力，现场人工搬动机械臂前要先切 `ZERO_TORQUE`。
> 开机默认仍是 `ZeroTorque`（launch 激活的是 `zero_torque_controller`）。

### 模式迁移矩阵（`canTransition(from, to)`）

| from \ to | 0 ZERO | 1 HOLD | 2 TRACK | 5 CSPMON | 6 CSPHOLD | 7 CSPTRK |
|---|---|---|---|---|---|---|
| **0 ZERO_TORQUE** | ✅ | ✅ | ✅ | ❌ | ❌ | ❌ |
| **1 HOLD** | ✅ | ✅ | ✅ | ❌ | ❌ | ❌ |
| **2 TRACKING** | ✅ | ✅ | ✅ | ❌ | ❌ | ❌ |
| **5 CSP_MONITOR** | ❌ | ❌ | ❌ | ✅ | ✅ | ✅ |
| **6 CSP_HOLD** | ❌ | ❌ | ❌ | ✅ | ✅ | ✅ |
| **7 CSP_TRACKING** | ❌ | ❌ | ❌ | ✅ | ✅ | ✅ |

规则总结：

- **组内自由切换**：MIT 组 `0/1/2` 任意互切，CSP 组 `5/6/7` 任意互切（无需先经 HOLD）。
- **跨组一律拒绝**（包括"切到安全档"：`0 → 5` 也拒绝），即使 `force=true`。
- `force` 目前无实际作用（组内已无守卫可跳），仅为 `SetMode.srv` 接口兼容保留。

### 跨协议被拒时的重启参数（`requiredLaunchArgs`）

| 目标协议 | `required_launch_args` |
|---|---|
| `Csp` | `control_mode:=csp` |
| `Mit` | `control_mode:=mit` |

> 只给 `control_mode` 就够 —— `lite_bringup` 的 `controller:=` 留空会自动跟随
> （`csp → csp 组`，其它 `→ modes 组`）。显式传 `controller:=` 仍然兼容，
> 但不是必需。

`modeAcceptsCommands(m)` 只对 `TRACKING` / `CSP_TRACKING` 返回 true；
`get_status` 用它提示上层"当前模式发命令没用"。

`safeModeOf(group)`：CSP → `CspMonitor(5)`，MIT → **`Hold(1)`（纯阻尼）**。`standby` 与
超时/安全降级都用它。

## 3.4 五个服务的精确语义

### `~/set_mode`（`SetMode`，同步）

请求：`protocol`（`0=MIT` / `1=CSP` / `255=KEEP`）、`mode`、`force`。

判定顺序（源码 `handleSetMode`）：

1. `modeFromNumber(req->mode)` 失败 → `ok=false`；`mode==8` 用"预留档"文案，
   其余用"未知模式值"文案并列出合法值。
2. 先判**自相矛盾**：`modeBelongsTo(want, target)` 为假（如 `protocol=mit` 配
   `mode=5`）→ 拒绝，**不**置 `restart_required`（那是格式错误，别让人去重启）。
3. 再判**跨协议**：`want != cur_proto` → `ok=false`、`restart_required=true`、
   填入 `required_launch_args`。
4. `applyMode(target, req->force)`：跨协议双保险再拒 → 组内合法性（现行恒通过） →
   同模式直接返回 `ok=true` 并刷新控制器缓存 → **CSP 进 `mode5` 先失能** →
   `requestMode()` 发 STRICT `switch_controller`，**同步等待**结果。

`requestMode()` 细节：

- 只 `deactivate` **实际已加载**的旧控制器（记账过期会让 STRICT 整次中止）。
- `strictness = STRICT`，`activate_asap = true`。
- 成功后**同时更新** `current_mode_` 与 `active_controller_`（否则 `set_mode` 响应会
  显示 `controller_active=false`，像"没切成功"）。
- **CSP 进 `mode6/7` 在切换成功之后才使能**：若先使能而新控制器还没写第一拍
  `loc_ref`，驱动会拿上一控制器的残留目标去命令电机 → 猛冲。
- 切换成功但使能失败 = **部分成功**：`message` 追加使能结果，日志 WARN，
  但 `res->ok` 仍为 true（与"switch ok 就报 ok"的旧谎报不同，它如实写了使能失败）。

### `~/set_source`（`SetSource`，同步）

请求：`mode`（`0=AUTO` / `1=LOCK` / `2=HANDOVER` / `3=PREEMPT`）、`source`、`hold_ms`。

| 模式 | 落点 | 受干预源失效时 | 校验 |
|---|---|---|---|
| `AUTO` | `clearOverride()`，回自动仲裁 | —— | `source` 被忽略 |
| `LOCK` | `OverrideMode::Lock` | **`SAFE_HOLD`**（不让给别人） | `source` 必填且必须已注册 |
| `HANDOVER` | `OverrideMode::Handover` | **放弃干预，回自动仲裁** | 同上 |
| `PREEMPT` | `OverrideMode::Lock` + `until = now + hold_ms` | 窗口内同 LOCK；`now >= until` 自动解除回 AUTO | `hold_ms > 0`、`source` 必填且已注册 |

执行后**必定重算一次 `tick(now)`**，所以响应里的 `active_source` 是**切换后**的实际值：

- `source_online=false` + HANDOVER → 会立刻回退到自动仲裁（`active_source` 可能是别人）；
- `source_online=false` + LOCK → 会立刻进 `SAFE_HOLD`。

响应还回读 `manual_override` / `override_mode(_name)` / `override_remaining_ms`
（`-1` = 不限时；PREEMPT 时是剩余毫秒）/ `arbitration_state(_name)` /
`available_sources` / 逐源状态。`PREEMPT` 期间 `override_mode_name` 报的是 `LOCK`,
不是 `PREEMPT`。

> ⚠️ **`LOCK` 与 `HANDOVER` 只差一个分支，后果差一个安全事故**：
> 想"让 teleop 接管一下"时若用 `LOCK`，操作员一松手 teleop 超时 → 桥进
> `SAFE_HOLD` → 机械臂软掉下坠。用 `HANDOVER` 才会自动还给 `moveit`。
>
> 干预**优先于**优先级/独占：受干预的源只要新鲜就一直持有控制权。

### `~/set_active_source`（`SetActiveSource`，兼容别名）

- 空 source → `clearOverride()`（= `AUTO`）。
- 非空 source → `setManualOverride()`，内部等价 `setOverride(name, Lock, -1)`。
- source 不在白名单 → `ok=false`。
- **没有 HANDOVER**；新代码请用 `set_source`。

### `~/standby`（`Trigger`）

`setManualOverride("")` → `tick()` → `applyMode(safeModeOf(当前协议组), force=false)`。
不跨协议（换协议必须停机重启）。响应 `success` 是模式切换结果，`message` 含
安全档名与描述；即使 `applyMode` 失败也会补一句"数据源已解除锁定/撤销"。

### `~/clear_fault`（`Trigger`）

- 当前不在 `FAULT` → `success=true` + "无需清除"。
- 在 `FAULT` → 记下原因 → `clearFault()`（状态回 `IDLE`）→ 立即 `tick()` →
  `last_degraded_mode_ = 255`（清除降级记忆，保证下次超时能重新降级）。
- **刻意不自动恢复**：故障排除后若源仍在发命令，自动恢复会让电机立刻跟随；
  恢复必须是操作员的显式动作。响应里带回原原因与当前 state/active。

> ⚠️ `clear_fault` 是 `FAULT` 的**唯一出口**：安全降级走 `setFault()` 把仲裁钉在
> `FAULT`，`tick()` 不授权任何源。没有它，一次安全事件就会让桥**永久瘫痪、只能重启**。
> 注意 `set_active_source` / `set_source` 在 `FAULT` 下**不能**恢复（`tick()` 仍返回
> `FAULT`）—— 这是现行 README 曾经写错的地方。

### `~/get_status`（`GetBridgeStatus`，同步）

返回结构化字段（上层可程序化判断，不必正则解析日志）：

| 段 | 字段 |
|---|---|
| 协议与模式 | `protocol(_name)` / `mode(_name,_desc)` / `mode_group` / `controller_active` / `active_controller` / 6 个 `*_loaded` |
| 仲裁 | `active_source` / `manual_override` / `arbitration_state(_name)` / `rejected_commands` / `last_reject_reason` / 逐源 `source_names` / `source_priorities` / `source_states` / `source_state_names` / `ms_since_last` |
| 转发 | `mit_command_topic` / `csp_command_topic` / `csp_forwarding_enabled` / `csp_forwarding_entry`（固定 `/lite_bridge/csp_command`）/ `csp_forwarding_arms` |
| 安全 | `safety_level(_name)` / `safety_flags` / `safety_source` / `degrade_enabled` |
| 关节 | `joint_names`（= 裁剪后的 `canonical_joints`） |

`message` 是给人和日志的一行摘要，含"模式**不跟随上层指令**"提示与
`FAULT` 时的恢复指引。

> ⚠️ **安全段当前恒为 `0 / "OK" / 0 / ""`**：`last_safety_level_` /
> `last_safety_flags_` / `last_safety_source_` 三个成员在 `onSafetyStatus`
> **从未被赋值**（只更新了 `last_safety_level_by_source_`）。要判断安全状态请
> 直接看 `/safety_status` 话题。见 §5.2。

## 3.5 模式同步（吸收 `mode_manager`）

`tickModeSync()` 每 `mode_tick_hz`（5 Hz）调一次 `refreshLoadedControllers()`：

- 向 `/controller_manager/list_controllers` 发异步请求，回调里把全部控制器名
  收进 `loaded_controllers_`（含 unconfigured/inactive）；只在其中找**模式控制器**
  来确定 `active_controller_`（否则 `joint_state_broadcaster` 也会被误认成 active）。
- **启动阶段"观察到就采纳"**：spawner 是异步的，控制器可能在本节点起来之后才 active，
  所以不能假设初值。首次观察到某模式控制器 active → 采纳并打日志。
- 稳态下发现 `observed != current_mode_` → 告警"检测到外部改变了控制器状态"并采纳事实。
- 启动同步若直接落在 CSP 的 `mode6/7`（不是走 `mode5` 默认启动），
  **补发一次使能** —— CSP 下驱动 `on_activate` 不自动使能。
- `current_mode_` 的记账初值是按协议猜的**安全档**（不猜 TRACKING 这类会动的档）。

## 3.6 安全降级

**触发**：

| 触发 | 条件 | 落点 |
|---|---|---|
| 安全状态 | `onSafetyStatus` 收到 `level != OK`（且 `safety_degrade_enabled`） | `arbiter_->setFault(...)` + 整机降安全档 |
| 活跃源超时 | `onTick` 里 `res.state == SAFE_HOLD` 且 `timeout_action == "disable"` | 整机降安全档 |

`timeout_action == "hold"`（默认）时不降档，只打节流 WARN"电机维持最后目标"
（CSP 语义靠驱动保活/锁存；MIT 侧会软塌，见 §5.2）。

**降级目标 = 当前协议组的安全档**：CSP → `mode5 CSP_MONITOR`（先失能、真正 0 力矩）；
MIT → **`mode1 HOLD`（纯阻尼）**。`applyMode(safe, force=false)` 执行。
（2026-11 由 `mode0 ZERO_TORQUE` 改：松劲是自由落体，纯阻尼是限速下沉，降级时更安全。）
**跨协议降级不做**（需要停机重启）。

**降级的同时冻结数据源**：`setFault()` 撤销所有源授权。理由是故障排除后若源仍在
疯狂发命令，电机一恢复就会立刻跟随 —— 必须由操作员显式 `clear_fault` 恢复。

**去重（重要，因为都在 100 Hz 路径附近）**：

- `degrade_in_flight_`（`atomic<bool>`）：同一时刻只允许一次降级在飞（降级要发服务
  并等待，最长两臂 × `enable_timeout_ms`；不去重会把执行器线程池占满并刷屏）。
- `last_degraded_mode_`（`atomic<uint8_t>`，255 = 从未降级）：已经在安全档就不再
  重跑停止序列 —— 否则会反复失能电机，助推"降级 → FAULT → 再降级"循环。
- 离开 `SAFE_HOLD` 时把 `last_degraded_mode_` 复位为 255，避免"记得已降级"造成**漏降**。

**按来源分键去重**：`last_safety_level_by_source_` 以 `msg->source`（如
`robstride/can0`）为键。驱动是**每条 CAN 一个实例**、都往全局 `/safety_status` 发布；
若共用一个全局 level，`can1` 的 OK 会清掉 `can0` 的 FAULT 记忆，同一故障被无限重复告警。

**恢复也要报**：故障位除 `BUS_OFF` 外**每周期重建**，间歇故障会让 level 在
`FAULT ↔ OK` 间反复翻。只报降级不报恢复，日志会像"无缘无故隔几秒降级一次"。

**原因解码**：驱动侧刻意把 `SafetyStatus.message` 留空（拼字符串是非实时操作），
而历史日志只打 `message` → 降级原因冒号后一片空白（历史 356 次降级无一条可查）。
现在桥在非实时路径用 `safety_labels::describe_flags()` 解 `flags`，例如
`flags=0x18 [MOTOR_FAULT|TEMPERATURE_LIMIT]`；`flags=0` 且 level != OK 时显式说明
"该等级与标志位无关"；未知位不吞掉，输出 `UNKNOWN(0x...)`。
若 `flags` 含 `RX_TIMEOUT` / `MOTOR_FAULT`，日志追加一句"具体是哪个关节见驱动侧
同刻的告警" —— 因为 `flags` 是**总线级**位掩码，桥无从知道是哪个关节，**不该猜**。

`safety_labels.hpp` 刻意零 ROS 依赖，代价是位值重复一份；`bridge_node.cpp` 用
一组 `static_assert` 与 `robstride_msgs::msg::SafetyStatus` 的定义逐个对齐，
任何一侧改动都会**编译失败**，不会静默译错。

## 3.7 整机 CSP 直控转发（⚠️ 死路）

`setupCspForwarding()` 解析 `arm_joints`（`"臂名:j1,j2;臂名2:j3,j4"`）：

- `arm_joints` 为空 → 转发**不启用**，打 WARN。
- 否则为每条臂创建 `/<臂名小写>/csp_command` 发布者，建立 `关节名 → 臂名` 映射，
  并订阅 `/lite_bridge/csp_command`。
- `onCspCommand()` 校验 `joint_names` 非空、`positions` 等长、每个关节都属于某条臂，
  然后按臂分组转发（`header` / `relative` / `limit_spd` / `acc_rad` 按位透传）。
  被拒原因去重告警（`fwd_last_reject_`）。

> ⚠️⚠️ **这条链路是死路，不要用它做新集成**：本工作区内**没有任何节点订阅**
> `/<arm>/csp_command`。全工作区搜 `CspCommand` 的 `create_subscription`，只有
> `lite_bridge` 自己订阅 `/lite_bridge/csp_command`；`lite_driver` 重构成
> `SystemInterface` 后**没有**把话题直控订阅搬过来（它现在 0 个话题订阅）。
> 桥启动时会打 WARN 明确说明这一点。**官方的 CSP 入口是
> `~/motion_command` → 控制器 → command interface。**
>
> 另外 `bridge.launch.py` 默认加载的 `config/bridge.yaml` **不含 `arm_joints`**，
> 所以单独起桥时转发甚至不会被创建；只有 `lite_bringup`（默认 `arm_joints`
> 含夹爪）才会启用它 —— 并立刻在日志里声明它是死路。

## 3.8 `motor_monitor` 面板

```
ros2 run lite_bridge motor_monitor          # 实时刷新 TUI（Ctrl-C 退出）
ros2 run lite_bridge motor_monitor --once   # 打印一次快照后退出（便于贴日志）
```

它**不是 argparse 脚本**，用 ROS 参数配置：

| 参数 / 开关 | 默认 | 含义 |
|---|---|---|
| `rate` | `10.0` | TUI 刷新率（内部钳到 `>=0.5`） |
| `joint_state_topic` | `/joint_states` | 实际状态来源 |
| `command_topics` | `[/tracking_controller/command, /csp_tracking_controller/command]` | 目标来源（订阅多个） |
| `target_stale_s` | `1.0` | 目标超过该秒数未更新标"陈旧" |
| `once` | `false` | 等价于 `--once`（`--once` 也会被从 argv 里剔除后再 `rclpy.init`） |

例：`ros2 run lite_bridge motor_monitor --ros-args -p rate:=20.0`。

**TUI 列含义**：

| 列 | 来源 | 用途 |
|---|---|---|
| 关节 | `/joint_states.name` | 按 `left_`/`right_` 分组，内置 7 关节顺序；夹爪单独一段 |
| 目标 | `JointCommand.position`（命令话题） | 驱动钳位**之前**的关节空间目标 |
| 实际 | `/joint_states.position` | 实测 |
| 误差 | 目标 − 实际 | 彩色阈值：>1.0° 黄、>3.0° 红，并计入"误差"汇总 |
| `v` | `/joint_states.velocity` | 实测速度 |
| 力矩 | `/joint_states.effort` | 实测力矩 N·m |
| 额定 | URDF `max_safe_torque`（取不到用内置兜底表） | CSP 的 `limit_cur` 由它折算 |
| 占额 | `\|力矩\| / 额定` | **≥90% 标"饱和"**（红），≥70% 黄；额定取不到显示 `--` |

底部汇总：总 `|力矩|`、最大力矩及其关节、饱和关节清单、误差 >3° 的关节清单。
限位与额定力矩**从 `robot_description` 自动读取**（`/robot_state_publisher/get_parameters`），
取不到才用内置兜底，避免硬编码表与 URDF 漂移。夹爪按 **mm** 显示（`scale=1000`），
其余按度（`scale=57.2958`）。

**为什么看"占额"**：CSP 下力矩由电机内部闭环算出、封顶于 `limit_cur`。占额顶到 100%
说明该关节**饱和** —— 既顶不住（用手推得动），又持续满电流（**发热**）。
若某关节**位置相关地**出现饱和，多半是 `max_safe_torque` 对该姿态不够。

> ⚠️ **命令话题不是 latched 的**：只有源正在发命令时目标列才有值
> （`mode6` / 源停了显示 `--`；`--once` 也要在源正在发时跑）。
> **力矩/占额列不受影响**，任何时候都有效。

## 3.9 设计权衡（为什么这么切）

| 决策 | 代价 | 收益 |
|---|---|---|
| 核心逻辑零 ROS、时间戳外部传入 | 调用方要维护单调钟 | 能穷举测试超时/抢占，不靠 `sleep`（不 flaky） |
| 单话题 + `source` 字段，而非"每源一话题" | source 拼错只在运行期暴露（被计数与告警） | **加数据源不改桥层代码**（订阅列表不变） |
| 桥是**独立节点**而非控制器插件 | 多一跳 DDS；MIT 高频环抖动风险 | 实测控制器插件路线**走不通**：`controller_manager` 只调度 `update()`，**不 spin** 插件自建的 subscription，回调永不触发 |
| 跨协议运行期一律拒绝 | 换协议必须停机重启 | 驱动 `run_mode` 是协议级状态，手册要求运行中不可切 |
| 命令必须全覆盖（I5） | 上层要给全量数组 | 杜绝"未列出的关节奔向零点"这类静默危险 |
| 降级时同时冻结源 | 恢复要多一步 `clear_fault` | 防止源在故障恢复瞬间重新接管 |
| 安全降级跨总线整机执行 | 一次降级要等两臂服务 | 双臂不会半切换 |

---

# 4. 启动命令

> **所有命令都在「工作空间根」执行**（本层有 `src/` `build/` `install/`）。
> 每个新终端先做"环境四件事"：

```bash
cd <工作空间根>                    # 本层有 src/ build/ install/
export ROS_HOME="$PWD/roslog" && mkdir -p "$ROS_HOME"   # ⚠️ 不设可能静默退出
export ROS_DOMAIN_ID=<n>                                # 多机必须隔离域
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

> ⚠️ 若同域内有另一台 Lite 在跑，`/joint_states` 会出现两个发布者、命令会串台。
> 全部终端用**同一个** `ROS_DOMAIN_ID`。

## 4.1 构建

```bash
cd <工作空间根>
source /opt/ros/jazzy/setup.bash
colcon build --packages-select lite_bridge
source install/setup.bash
```

## 4.2 启动

### 单独启动桥（只起桥，不含驱动/控制器）

```bash
cd <工作空间根>
ros2 launch lite_bridge bridge.launch.py
```

| launch 参数 | 默认 | 说明 |
|---|---|---|
| `config_file` | `share/lite_bridge/config/bridge.yaml` | 参数文件；**默认会加载**，所以数据源白名单 = yaml 里的 4 个、协议 = `csp` |
| `log_level` | `info` | 传 `debug` 可看到被丢弃命令的逐条原因（含空闲源首帧被丢） |

> ⚠️ 单独起桥时**电机不会动**：没有驱动/控制器，命令发到的话题没有接收方。
> 它只能用于观察仲裁与 `get_status`。
> ⚠️ 想用内联参数或别的 yaml：
> `ros2 launch lite_bridge bridge.launch.py config_file:=$PWD/src/lite_bridge/config/bridge.yaml`
> —— `config_file` 若给相对路径按 **cwd** 解析，所以先 `cd <工作空间根>`。

### 随整机启动（推荐）

```bash
cd <工作空间根>
ros2 launch lite_bringup lite_bringup.launch.py     # 默认 MIT 组，桥协议 auto→mit mode:=arms
ros2 launch lite_bringup lite_bringup.launch.py start_rviz:=true    #开启rviz
ros2 launch lite_bringup lite_bringup.launch.py control_mode:=csp                  # CSP 组
ros2 launch lite_bringup lite_bringup.launch.py source_names:=moveit,teleop         # 显式授权数据源
ros2 launch lite_bringup lite_bringup.launch.py start_mode_mux:=false               # 不启桥
```

与桥直接相关的 `lite_bringup` launch 参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `mode` | `arms` | 切换有无夹爪`mode:=arms_grippers`|
| `start_mode_mux` | `true` | 是否启动 `lite_bridge`（关掉 = 没有模式切换入口） |
| `initial_control_mode` | `auto` | `auto` / `mit` / `csp`；`auto` 跟随 `controller:=`（`modes→mit`，`csp`/`trajectory→csp`） |
| `source_names` | `''` | 逗号分隔；**空 = 不认任何源**，所有命令被丢弃并告警 |
| `source_priorities` | `''` | 留空按下标派生 `10,20,30...`（**列表越靠后越优先**） |
| `source_exclusive` | `''` | 留空全 `false` |
| `source_timeouts_ms` | `''` | 留空全 `500` |
| `auto_degrade` | `true` | 映射到 `safety_degrade_enabled` |
| `arm_joints` | 双臂 7+夹爪 ×2 | 关节→臂映射（同时派生 `canonical_joints`） |
| `arm_names` | `LiteLeftArm,LiteRightArm` | 整机聚合目标 |

> ⚠️ 四个 `source_*` **填了就必须与 `source_names` 个数一致**，否则 launch
> **直接报错退出**（不静默回退）。留空则自动派生。派生规则的含义是
> "列表越靠后越优先"，把人工接管类源写在最后。

## 4.3 验证

```bash
# ① 桥活着
ros2 node list | grep lite_bridge
ros2 service list | grep lite_bridge
#   期望：set_mode / get_status / standby / set_source / set_active_source / clear_fault

# ② 全景回读
ros2 service call /lite_bridge/get_status robstride_msgs/srv/GetBridgeStatus "{}"
```

| 字段 | 期望 | 不对说明什么 |
|---|---|---|
| `mode_name` | `ZERO_TORQUE`（modes）/ `CSP_MONITOR`（csp） | 与启动方式不符 → `initial_control_mode` 没传对 |
| `controller_active` | `true` | `false` = "以为切了其实没跑起来" |
| `active_controller` | 非空 | 空 = 没有任何模式控制器 active |
| `arbitration_state` | `IDLE`（还没接数据源） | `FAULT` → 先看 `last_reject_reason`，再 `clear_fault` |
| `csp_forwarding_enabled` | bringup 下 `true`，单独起桥时 `false` | 它是死路，见 §3.7 |
| `joint_names` 长度 | `arms` 14 / `arms_grippers` 16 | 与控制器 `joints` 不一致会整帧被拒 |

```bash
# ③ 仲裁状态（latched，100 Hz 发）
ros2 topic echo /lite_bridge/source_status --once

# ④ 安全状态（latched）
ros2 topic echo /safety_status --once

# ⑤ 切模式：组内任意切（同步；无需先经 HOLD）
ros2 service call /lite_bridge/set_mode robstride_msgs/srv/SetMode \
    "{protocol: 255, mode: 1, force: false}"
ros2 service call /lite_bridge/set_mode robstride_msgs/srv/SetMode \
    "{protocol: 255, mode: 2, force: false}"

# ⑥ 数据源：锁定 → 交还自动仲裁
ros2 service call /lite_bridge/set_source robstride_msgs/srv/SetSource \
    "{mode: 1, source: 'moveit', hold_ms: 0}"
ros2 service call /lite_bridge/set_source robstride_msgs/srv/SetSource \
    "{mode: 0, source: '', hold_ms: 0}"

# ⑦ 一键停手 / 清故障
ros2 service call /lite_bridge/standby std_srvs/srv/Trigger "{}"
ros2 service call /lite_bridge/clear_fault std_srvs/srv/Trigger "{}"

# ⑧ 监控面板
ros2 run lite_bridge motor_monitor --once
```

**换协议：运行期做不到**，会被拒绝并返回重启参数：

```bash
ros2 service call /lite_bridge/set_mode robstride_msgs/srv/SetMode \
    "{protocol: 1, mode: 7, force: false}"
#   → ok=false, restart_required=true,
#     required_launch_args="control_mode:=csp"
```

## 4.4 排查

| 现象 | 根因 | 处理 |
|---|---|---|
| 电机不动，日志有 `丢弃未知数据源 'xxx'` | `source_names` 默认空，源未授权 | 用 `source_names:=xxx` 重启；或确认 `bridge.yaml` 已被加载 |
| 电机不动，日志有"未授权"但源已授权 | 空闲源首帧被丢 / 有更高优先级独占源在抢 | 持续发布；`source_status` 看 `active_source` 与逐源状态 |
| 电机不动，`get_status` 显示模式为 `HOLD`/`CSP_HOLD` | 该模式**不跟随上层指令** | 切 `TRACKING`（`mode2`/`mode7`），组内可直接切 |
| 电机不动，命令话题无订阅者 | 协议与 `controller:=` 不匹配（如 modes 下桥是 csp） | 用 `lite_bringup` 的 `initial_control_mode:=auto`，或显式传对 |
| 命令被拒，日志列出缺失关节 | I5：命令未覆盖全部 canonical 关节 | 把其余关节填成当前实测值（从 `/joint_states` 读） |
| 命令被拒，`数组 'velocity' 长度 0 != 关节数 N` | 旧版本 bug；现行代码五个数组无条件填满 | 重新构建 `lite_bridge` |
| `set_mode` 返回 `ok=false` + `restart_required` | 跨协议请求 | 停机，用 `required_launch_args` 重启 |
| `set_mode` 返回"请求自相矛盾" | `protocol` 与 `mode` 不同组 | 传 `protocol: 255`（KEEP）或改成同组 mode |
| `set_mode` 返回"迁移被拒绝" | 仅当 `mode_table` 重新收紧组内规则时才会出现 | 查看该版本 `canTransition`，或用 `force: true` 跳过组内守卫 |
| `set_mode` 返回"目标控制器未加载" | `controller:=` 选的那组控制器没加载 | 用 `ros2 control list_controllers` 核对；换 `controller:=` |
| 降级后命令全被丢弃、`state=FAULT` | 安全降级把仲裁钉在 FAULT | `ros2 service call /lite_bridge/clear_fault std_srvs/srv/Trigger "{}"` |
| `set_active_source` 在 `FAULT` 下无效 | `tick()` 在 FAULT 下不授权 | 用 `clear_fault`（唯一出口） |
| `get_status` 的 `safety_*` 恒为 OK/0/空 | 已知缺陷：`last_safety_*` 未赋值 | 看 `/safety_status` 话题 |
| `ros2 service call` 永不返回 | 回调组/执行器配错（历史坑） | 确认 `MultiThreadedExecutor` 与 `cb_group_`；回调组第二参数为 `true` |
| `ros2 run lite_bridge motor_monitor` 报 `No executable found` | 安装时 `RENAME` 丢了 | 确认 `CMakeLists.txt` 的 `install(PROGRAMS ... RENAME motor_monitor)` |
| `motor_monitor` 目标列全是 `--` | 命令话题非 latched，源没在发 | `mode7` 且源正在发时再跑；**力矩/占额列不受影响** |

---

# 5. 更新说明

> 逐次变更的要点（症状 / 根因 / 修法 / 验证）见下表；详细 changelog 文件
> 不再随仓库分发。下面是筛出的、**影响本包**的脉络。

## 5.1 演进脉络

| # | 主题 | 解决了什么 |
|---|---|---|
| 1 | **接通桥 → 控制器的指令链路**（`CHANGELOG_bridge_command_path.md`） | 三个**串联**缺陷：话题名硬编码发到**无人订阅**处；CSP 分支四个数组长度为 0（`数组 'velocity' 长度 0 != 关节数 14`）；关节列表比控制器多 2 个（**从第 8 个起全部错位**）。修法：话题名改参数、五个数组**无条件填充**、增益兜底（**不能为 0**）、关节列表收敛为单一来源 |
| 2 | **CSP 通路闭环 + 吸收 `mode_manager`**（`CHANGELOG_csp_path_bridge_mode_entry.md`） | CSP 从"能加载但跑不通"做成端到端可用；`mode_manager` **整体吸收**进桥，模式入口收敛为 `~/set_mode{protocol, mode}`（同步）；新增安全不变量 **I5**（禁止部分关节下发）；`controllers_csp.yaml` 的 16 vs 14 漂移修掉 |
| 3 | **launch 暴露桥的协议开关与数据源白名单**（`CHANGELOG_bringup_bridge_wiring.md`） | 桥协议停在 `csp` 而 `modes` 不加载 CSP 控制器 → 指令进订阅者为 0 的话题；`source_names` 默认空 → `丢弃未知数据源 'moveit'`。症状是"桥运行正常、无 ERROR，电机就是不动"。修法：`initial_control_mode` 默认 `auto`（跟随 `controller:=`）+ 四个源参数（**填错长度直接报错退出**） |
| 4 | **安全降级原因解码**（`CHANGELOG_gripper_fault_diag_calibration.md`） | 降级日志过去**只有 level、没有原因** —— 历史日志里 **356 次降级没有一条**能查到原因。修法：在桥的**非实时路径**用 `safety_labels` 解码 `flags`，并**同时报恢复**（间歇故障才看得出来）。新增 `test_safety_labels` |
| 5 | **CSP 力矩 √2 口径修复 + 监控面板**（`CHANGELOG_csp_torque_caliber_and_monitor.md`） | 规格书电流是峰值 Apk 而转矩常数是 Arms 口径，CSP 力矩上限只有预期的 70.7%。修法在驱动侧（`torque/kt×√2`）；**本包收到 `motor_monitor`**（按每关节额定显示占额%，一眼看出饱和） |
| 6 | **文档「两根轴」订正**（`CHANGELOG_docs_two_axes.md`） | 逻辑零改动：订正 `bridge_node.cpp` 里"CSP 是死路"的**过时注释**、`initial_control_mode` 默认值的后果、增益兜底隐患；并订正被陈旧产物虚高的测试计数 |

> 📌 第 2 条**推翻了**第 1 条之后关于"CSP 三层全空"的结论，并删除了 `mode_manager`；
> 第 1 条的"已知遗留"（部分关节命令冲向零位）已被第 2 条的 I5 修掉。
> 读历史 CHANGELOG 时注意这类"后者推翻前者"。

## 5.2 仍然存在的已知问题（本包范围）

| 问题 | 依据 | 影响 |
|---|---|---|
| **`get_status` 安全段恒为 `0/OK/0/""`** | `last_safety_level_` / `last_safety_flags_` / `last_safety_source_` 在 `onSafetyStatus` 中**从未赋值**（grep 确认只有读取点） | 全景回读看不到真实安全状态；必须直接看 `/safety_status` |
| **数据源表无运行期接口** | `source_names` 等只在 `loadConfiguration`（启动）读一次，无参数回调 | 配错/忘了传**只能重启桥** |
| **空闲源第一帧被丢且只打 `DEBUG`** | `onMotionCommand` 中 `allowsCommand` 依赖上一次 `tick()` | 手工 `ros2 topic pub --once` 调试会误判成"桥不工作" |
| **整机 CSP 直控转发是死路** | 全工作区无 `/<arm>/csp_command` 订阅者（只 bridge 自己订阅 `/lite_bridge/csp_command`） | `arm_joints` 非空时白建发布者；桥启动时已打 WARN |
| **`MuxState::PREEMPTING` 永不进入** | 源码无赋值路径 | `source_status.state_name` 永不为 `PREEMPTING`；`set_source` PREEMPT 期间 `override_mode_name` 报 `LOCK` |
| **`MotionCommand.timeout_ms` 被忽略** | `onMotionCommand` 不读该字段；超时只来自 `source_timeouts_ms` | 源想自定义看门狗无效；msg 注释与实现不一致 |
| **`bridge.yaml` 与节点默认不自洽** | yaml 不设 `arm_joints` / `csp_command_topic` / `use_grippers` | 单独 `bridge.launch.py` 起桥时：转发**不启用**、CSP 话题是 `/csp_controller/command`、夹爪被裁掉；与 bringup 行为不同 |
| **`bridge.yaml` 注释里的 `COMMS_ONLY` 不存在** | 现行代码用 `safeModeOf()`（`mode5`/`mode0`）；该四态机从未实现 | 按注释理解"disable = COMMS_ONLY"会误导 |
| **`heartbeat_pub_` 声明未用** | `bridge_node.hpp` 有成员，`bridge_node.cpp` 无 `create_publisher` | 死成员，无运行时影响 |
| **日志里仍写 `set_control_mode`** | `onMotionCommand` 协议不一致分支的提示文案 | 该服务已不存在，应说 `set_mode`（纯文案问题） |
| **`force` 目前无实际作用** | 组内迁移已全部放行；跨协议判断在 `canTransition` 之前且不受 `force` 影响 | `force` 仅为接口兼容保留，传 `true` 不会绕过跨协议限制 |
| **MIT `mode2` 软塌窗口**（控制器侧，经桥可感） | `stale_command_policy: passive` 写 0（松劲） | 数据源掉线时机械臂会塌；CSP 侧已改成"锁存目标顶住" |
| **`SetMode.srv` 注释说"最长阻塞约 15 s"** | 实际是 `switch_timeout_ms`(10 s) + `enable_timeout_ms`(15 s) ≈ 最长 25 s | 客户端超时要按 25 s 留余量 |

## 5.3 测试与回归

```bash
cd <工作空间根>
source /opt/ros/jazzy/setup.bash
colcon test --packages-select lite_bridge
colcon test-result --all
```

四个测试都是**纯逻辑、零 ROS 依赖**，用裸 `add_test`（不是 `ament_add_gtest`），
也可以脱离 ROS 环境直接编译运行：

```bash
cd <工作空间根>/src/lite_bridge
g++ -std=c++17 -I include test/test_source_arbiter.cpp -o /tmp/t && /tmp/t
```

| 测试 | 测什么 |
|---|---|
| `test_source_arbiter` | 初始状态 / 单源 / 未知源计数 / 优先级 / **现任者保持** / **独占抢占** / 超时移交与边界（500 ms 第 500 ms 仍新鲜、501 ms 超时）/ 手动锁定与"锁定源超时→SAFE_HOLD" / HANDOVER vs LOCK / PREEMPT 到期 / `clearOverride` 不优待现任者 / FAULT 冻结与恢复 / **I1 连续多 tick 唯一 ACTIVE** / 同优先级确定性（先注册者胜）/ 计数 |
| `test_command_normalizer` | CSP 按 canonical 下标映射 / **部分关节整帧拒绝（I5）** / 重复列关节不能绕过 / 长度不一致拒绝 / 未知关节部分警告全部失败 / **NaN 拒绝** / CSP 下 effort/kp/kd 告警 / CSP 必须给 position / MIT 五字段映射 / MIT 纯力矩 / MIT 两字段都不给拒绝 / 空关节列表拒绝 |
| `test_mode_table` | 模式编号与名称 / 控制器名 1:1 / 组归属 / `safeModeOf` / `requiredLaunchArgs` / `modeAcceptsCommands` / 合法性穷举（`3/4/8/255` 非法）/ **跨组穷举全拒绝** / **组内穷举全放行**（MIT 3×3、CSP 3×3）/ **6×6 全组合矩阵** |
| `test_safety_labels` | level 解码（未知值带原数）/ 9 个标志位逐位 / **位值与 `SafetyStatus.msg` 一致** / 组合（`MOTOR_FAULT\|TEMPERATURE_LIMIT`）/ `flags=0` 不返回空串 / 未知位不吞掉 |

> ⚠️ 统计数字会被 `build/` 里的陈旧产物虚高（例如已删除测试的结果 XML）。
> 对不上时先 `rm -rf build/lite_bridge install/lite_bridge` 再重跑。
