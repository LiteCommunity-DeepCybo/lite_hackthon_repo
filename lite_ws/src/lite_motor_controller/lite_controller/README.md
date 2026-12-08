# lite_controller —— 「模式 = 哪个控制器在跑」的 ros2_control 控制器插件包

> 本包是整机分层里的**控制器层**：**六个** `ros2_control` 控制器插件，
> 分成两组、组内互斥 ——
> **MIT 组** `0` ZERO_TORQUE / `1` HOLD / `2` TRACKING，
> **CSP 组** `5` CSP_MONITOR / `6` CSP_HOLD / `7` CSP_TRACKING。
>
> 它唯一的职责是：**每拍决定往哪些 command interfaces 写什么值**。
> 它**不做帧编码**（不认识 MIT 类型 1 帧，也不认识 `loc_ref`(0x7016)），
> **不认识任何数据源**（仲裁 / 白名单 / 归一化都在 `lite_bridge`），
> **不做模式编排**（原 `mode_manager` 已删除，`/lite_bridge/set_mode` 是唯一入口），
> **不使能电机**（CSP 的使能 / 失能由 `lite_bridge` 调驱动的 `/<arm>/set_enabled`）。
>
> 它与上下游只通过两种方式耦合：
> 向上订阅自己的 `~/command`（`robstride_msgs/msg/JointCommand`），
> 向下写 `command_interfaces_`（同进程指针直写、零拷贝）。
> 于是**加一个运行模式 = 加一个控制器插件，驱动一行不改**。
>
> 本包**没有可执行节点、没有 launch 文件**；它只被 `controller_manager` 加载。

> 本文中 `<工作空间根>` = 你 clone 后含 `src/ build/ install/` 的那一层目录；下同。

**文档导航**

| 你想知道 | 看哪里 |
|---|---|
| 这个包是什么、六个控制器各声明什么接口、yaml 怎么配 | [§1 简要说明与文件配置](#1-简要说明与文件配置) |
| `JointCommand` 怎么进来、接口值怎么出去、每拍发生什么 | [§2 信息流动](#2-信息流动) |
| 接口布局、激活斜坡、CSP 三态、重力前馈的原理与安全边界 | [§3 原理说明](#3-原理说明) |
| 从构建到切模式、验证、排查的完整命令 | [§4 启动命令](#4-启动命令) |
| 改过什么、还剩哪些已知问题、有哪些测试 | [§5 更新说明](#5-更新说明) |

---

# 1. 简要说明与文件配置

## 1.1 这是什么

**一组 `ros2_control` 控制器插件**，每个插件代表一个「运行模式」。运行时
**同一时刻只有一个控制器 active**，而「谁 active」就等于「现在是什么模式」：

```
"模式"不是控制器里的一个状态变量，而是"哪个控制器正在写命令接口"。
                  ┌─────────────────────────────────────────────┐
   参数 controller:=modes（默认）       参数 controller:=csp
                  │                                             │
     ┌────────────▼────────────┐            ┌───────────────────▼──────────────┐
     │ MIT 组（协议 mit）        │            │ CSP 组（协议 csp）                │
     │  0 zero_torque_controller│            │  5 csp_monitor_controller        │
     │  1 hold_controller       │            │  6 csp_hold_controller           │
     │  2 tracking_controller   │            │  7 csp_tracking_controller       │
     │  命令接口：5 个/关节      │            │  命令接口：position 1 个/关节      │
     └──────────────────────────┘            └──────────────────────────────────┘
```

它**只**做「搬运 + 语义 + 校验」：

- 每拍把配置好的值写进 `command_interfaces_`；
- MIT 组写 5 个接口（position / velocity / effort / stiffness / damping），
  CSP 组**只写 position**（CSP 协议层没有力矩入口）；
- 订阅并**整帧校验**上层 `JointCommand`（关节顺序 / 数组长度 / 有限性），
  不符即整帧丢弃并打 ERROR（限频 2 s）。

它**明确不做**：

| 不做 | 归谁 |
|---|---|
| 把关节目标编码成 CAN 帧 / 写 `loc_ref` / 量程与增益钳位 | `lite_driver`（硬件插件） |
| 多数据源仲裁、语义归一化、安全降级、模式迁移守卫 | `lite_bridge`（独立节点） |
| 选哪个控制器 / `switch_controller` / CSP 使能失能 | `lite_bridge`（`/lite_bridge/set_mode`） |
| 发布 `/joint_states` | `joint_state_broadcaster` |
| 运动规划、逆解、遥操作 | 更上层的数据源 |

> ⚠️ **本包与驱动的接口集合是在 `on_configure` 时固定的。** 驱动始终导出全部
> 5 个接口；CSP 控制器只是**声明**其中 1 个。`switch_controller` 要求
> 「新控制器声明的接口 ⊆ 硬件导出的接口」，所以 CSP 控制器只声明 position
> 是合法的，**不需要改驱动**。

## 1.2 关键产物与对外契约

### 控制器清单

插件库 `lite_controller` 由源码中的 `PLUGINLIB_EXPORT_CLASS` 导出，
插件描述文件是 `lite_controller_plugin.xml`。六个插件的真实名字如下：

| 插件名（`type:`） | C++ 类 | 模式号 / 组 | 声明的 command 接口 | 每拍写什么 | 何时激活 |
|---|---|---|---|---|---|
| `lite_controller/ZeroTorqueController` | `lite_controller::ZeroTorqueController` | `0` MIT | 5 个/关节（全量） | **全 0**：position/velocity/effort/stiffness/damping 都写 `0` → `τ=0` 且 `Kp=Kd=0`（松劲） | MIT 组**启动默认**；任意时刻可进 |
| `lite_controller/HoldController` | `lite_controller::HoldController` | `1` MIT | 5 个/关节（全量） | 普通：`pos=斜坡插值`、`vel=0`、`eff=τ_ff`、`stiffness=α·Kp`、`damping=α·Kd`；`zero_force_drag`：`pos=0`、`vel=0`、`eff=α·ratio·(ĝ(q)+offset)`、`stiffness=0`、`damping=α·Kd` | 任意时刻可进（安全中间态） |
| `lite_controller/TrackingController` | `lite_controller::TrackingController` | `2` MIT | 5 个/关节（全量） | 新鲜命令：把 `JointCommand` 的 5 个数组逐值写入；无/陈旧命令：按 `stale_command_policy` 写全 0（passive）或沿用最后一帧（hold） | 任意时刻可进（组内自由切换） |
| `lite_controller/CspMonitorController` | `lite_controller::CspMonitorController` | `5` CSP | **无**（`NONE`） | 什么都不写（`update()` 空实现） | CSP 组**启动默认**；任意时刻可进 |
| `lite_controller/CspHoldController` | `lite_controller::CspHoldController` | `6` CSP | `position` 1 个/关节 | `position = 激活瞬间捕获的实测位置`（固定不变） | 任意时刻可进（安全中间态） |
| `lite_controller/CspTrackingController` | `lite_controller::CspTrackingController` | `7` CSP | `position` 1 个/关节 | 新鲜命令：锁存该命令的 `position` 并写出；陈旧/无命令：**继续写锁存值**（顶住，不松劲） | 任意时刻可进（组内自由切换） |

### 声明的 state 接口

| 控制器 | state interfaces | 为什么 |
|---|---|---|
| `zero_torque_controller` | **无**（`NONE`） | 全 0 是**无条件安全**的，不依赖任何读数 → 它也是最可靠的故障回退档 |
| `hold_controller` | `position` | 激活时要把当前姿态捕获成目标；激活斜坡也要拿它当起点 |
| `tracking_controller` | **无**（`NONE`） | 被动帧是全 0（松劲），不需要位置 |
| `csp_monitor_controller` | `position` | 激活日志里读一次样；姿态本身由驱动轮询 + JSB 发布 |
| `csp_hold_controller` | `position` | 捕获进档位置；读不到就拒绝激活 |
| `csp_tracking_controller` | `position` | 锁存初始目标（= 进档实测位置） |

### 对外接口

| 接口 | 类型 | 方向 | 谁在用 |
|---|---|---|---|
| `/<控制器名>/command`，如 `/tracking_controller/command`、`/csp_tracking_controller/command` | 话题 `robstride_msgs/msg/JointCommand`（QoS `reliable(10)`） | 收 | `tracking_controller` / `csp_tracking_controller` 订阅；`lite_bridge` 按当前协议发到对应话题 |
| `<关节>/position`、`<关节>/velocity`、`<关节>/effort`、`<关节>/stiffness`、`<关节>/damping` | `command_interfaces_`（同进程） | 发（写） | `lite_driver::write()` 读取并编码 |
| `<关节>/position` | `state_interfaces_`（同进程） | 收（读） | 需要位置的那几个控制器 |

> ⚠️ **没有服务、没有 action、没有自己发布的 topic。** 本包唯一的「输出」
> 是内存里的 command interface 指针；唯一的「输入接口」是 `~/command`。

## 1.3 目录与文件配置

```
src/lite_controller/
├── CMakeLists.txt                    构建：插件库 + 4 个纯逻辑/重力测试 + 安装规则
├── package.xml                       包元数据（version 0.2.0；依赖 pinocchio / yaml-cpp）
├── CPPLINT.cfg                       cpplint 过滤（不查版权头、不查 C++11；行宽 100）
├── lite_controller_plugin.xml        pluginlib 描述：六个 <class>，含每个控制器的说明
├── config/
│   ├── controllers.yaml              MIT 三控制器配置**模板**（含 joints 逐字列表）
│   └── gravity/                      重力前馈资产（三者同源，见下）
│       ├── inertia_params.yaml        lite_dynamics_calib 的重力辨识结果
│       ├── joint_spec.yaml            从 URDF xacro 生成的关节规格（提供 max_safe_torque）
│       └── lite_arm_model.urdf        纯 URDF（无 <ros2_control>），pinocchio 加载用
├── docs/
│   └── 重力补偿零力拖动.md            零力拖动的完整设计与验证记录
├── include/lite_controller/
│   ├── mit_interfaces.hpp            MIT 5 接口的声明/写入/状态读取（单一事实来源）
│   ├── command_layout.hpp            接口布局 + 被动帧语义（纯逻辑，**当前仅测试使用**）
│   ├── joint_index_map.hpp           关节名<->索引 + 顺序校验（纯逻辑）
│   ├── activation_ramp.hpp           激活斜坡数学（纯逻辑）
│   ├── zero_torque_controller.hpp    模式 0
│   ├── hold_controller.hpp           模式 1（含重力前馈参数与缓冲）
│   ├── tracking_controller.hpp       模式 2
│   ├── csp_controllers.hpp           CSP 组三个（5 / 6 / 7）
│   └── gravity_compensator.hpp       重力前馈计算器（pinocchio rnea）
├── src/                              对应的 5 个 .cpp 实现
├── test/
│   ├── test_joint_index_map.cpp      16 条
│   ├── test_command_layout.cpp       22 条
│   ├── test_activation_ramp.cpp      14 条
│   └── test_gravity_compensator.cpp  10 条（链真实 pinocchio/yaml-cpp）
└── launch/                           **空目录**（CMakeLists 会 install，但没有 launch 文件）
```

### 关键头文件逐个说明

| 文件 | 职责 | 为什么存在 |
|---|---|---|
| `mit_interfaces.hpp` | `kMitFieldsPerJoint=5`；`cmdIndex(j,f)=j*5+f`；`mitCommandConfiguration()`（按关节顺序声明 5 接口）、`positionStateConfiguration()`、`zeroAllCommands()`、`setCmd()`、`getState()` | MIT 三个控制器声明的是**同一组接口**，只是写值不同。声明顺序与索引算术集中一处，避免「少声明一个 → 加载失败」「索引写错 → 值写到别的关节上（数值都合理，极难发现）」 |
| `command_layout.hpp` | `CommandLayoutKind{PositionOnly,FullMit}`；`resolveLayoutKind()`；`passiveFrame()` / `passiveFrameUsable()`；`StalePolicy` / `parseStalePolicy()` | 把「被动帧写什么」变成单一事实来源：MIT 全 0 = 松劲；CSP 是**绝对目标**，**绝不能写 0**（写 0 = 命令电机奔向零点）。⚠️ 见 [§5.2](#52-仍然存在的已知问题)：这套 API **当前没有任何控制器调用**，只有单测在用 |
| `joint_index_map.hpp` | `JointIndexMap`：名字↔索引、`hasDuplicates()`、`firstDuplicate()`、`matches()`、`describeMismatch()` | 顺序不符**整帧拒绝**而不是按名字查表。`describeMismatch()` 会报出「第几个不同 + 两边名字」，否则操作员要在 14 个名字里肉眼比对 |
| `activation_ramp.hpp` | `RampState{duration,elapsed}`、`advance(dt)`、`alpha()`、`rampPosition()`、`rampGain()` | 钉住「`alpha=0` ⇒ 增益恰好 0 且位置恰好=实测起点」这条安全性质；纯逻辑，可穷举单测 |
| `gravity_compensator.hpp/.cpp` | `load()`（on_configure 一次）、`compute(q,out)`（每拍：`rnea(q,0,0)` + offset + 逐关节钳位）、`compensated(i)` | 把自重直接算成前馈力矩，让 HOLD 的 `Kp` 可以取 0（零力拖动）；见 [§3.7](#37-重力前馈与零力拖动) |

### `config/controllers.yaml` 参数逐项

> 📌 本文件是**模板**，不是运行期权威。真正生效的是
> `src/lite_bringup/config/controllers_mit.yaml`（MIT 组）与
> `src/lite_bringup/config/controllers_csp.yaml`（CSP 组），由 launch 经
> `--param-file` 传给 `spawner`。本文件只在读源码 / 手工起控制器时参考。

**`controller_manager` 段**

| 键 | 值 / 默认 | 含义 |
|---|---|---|
| `update_rate` | `100` | Hz；六个控制器的 `update()` 都按它被调度 |
| `joint_state_broadcaster.type` | `joint_state_broadcaster/JointStateBroadcaster` | 状态广播器（非本包，但同文件声明） |
| `zero_torque_controller.type` | `lite_controller/ZeroTorqueController` | 模式 0 插件 |
| `hold_controller.type` | `lite_controller/HoldController` | 模式 1 插件 |
| `tracking_controller.type` | `lite_controller/TrackingController` | 模式 2 插件 |

**`zero_torque_controller` 段** —— **无自身参数**（`joints` 由 launch 注入），
所以本文件里这一整块可以不声明。

**`hold_controller` 段**

| 参数 | 代码默认（`on_init`） | 模板 / 生效值 | 含义 |
|---|---|---|---|
| `joints` | `[]`（空 → `on_configure` 报错） | 由 launch 注入 | 关节名列表；顺序 = 接口排布顺序 |
| `stiffness` | `[]` | 模板注释掉 | 逐关节 Kp。**数组非空则用数组**；长度必须精确等于 `joints`，否则 configure 失败 |
| `damping` | `[]` | 模板注释掉 | 逐关节 Kd；同 `stiffness` |
| `stiffness_scalar` | `20.0` | 模板 `0.0` | Kp 标量；`stiffness` 为空时对所有关节生效 |
| `damping_scalar` | `1.0` | 模板 `0.5` | Kd 标量；`damping` 为空时生效 |
| `ramp_duration` | `0.5` | `0.5` | 激活斜坡时长（秒）；`0` = 关闭（打 WARN，仅调试）；`<0` 或非有限 → 报错 |
| `gravity_comp_enabled` | `false` | 模板 `true` | 是否叠加重力前馈。⚠️ **本项目 MIT HOLD 已关闭**（改纯阻尼，重力补偿由上层运控提供） |
| `zero_force_drag` | `false` | 模板 `true` | 开 = **强制 Kp=0**、位置/速度目标写 0；Kd 保留。需要 `gravity_comp_enabled=true`，否则报错 |
| `gravity_feedforward_ratio` | `1.0` | `1.0` | 前馈比例，必须 ∈ `[0,1]`；越界 → 报错 |
| `inertia_config_path` | `""` | 空 | 空 = 本包 share 下 `config/gravity/inertia_params.yaml` |
| `urdf_path` | `""` | 空 | 空 = 本包 share 下 `config/gravity/lite_arm_model.urdf` |
| `torque_limit` | `[]` | 模板未写 | 逐关节 `|τ_ff|` 上限（N·m）；非空时长度必须等于 `joints`；空则按关节名读 `joint_spec.yaml` 的 `max_safe_torque` |
| `torque_limit_scalar` | `5.0` | `5.0` | 上面两条都取不到时的兜底钳位 |

**`tracking_controller` 段**

| 参数 | 代码默认 | 模板 / 生效值 | 含义 |
|---|---|---|---|
| `joints` | `[]`（空 → 报错） | 由 launch 注入 | 关节名列表；顺序 = 数组排布顺序 |
| `stale_command_policy` | `"passive"` | `passive` | `passive` = 陈旧写全 0（松劲）；`hold` = 沿用最后一帧。其它值 → `on_init` 报错 |
| `stale_command_timeout_ms` | `100` | `100` | 命令陈旧阈值；负值 → 报错 |

> ⚠️ `config/controllers.yaml` 不包含 CSP 三个控制器 —— 它们的 type 与参数在
> `lite_bringup/config/controllers_csp.yaml`。本包 config 目录里**没有** CSP 模板。
>
> `csp_monitor_controller` / `csp_hold_controller` **无自身参数**（除注入的
> `joints`）；`csp_tracking_controller` 只有 `stale_command_timeout_ms`（默认 `100`）。

### `config/gravity/*` 逐个说明

| 文件 | 被谁读 | 内容 / 参数 |
|---|---|---|
| `inertia_params.yaml` | `GravityCompensator::load()`（yaml-cpp） | `schema`；`solver`（`parameters_available: 68`、`rank: 42`、`condition: 365.8`、`train_rmse_nm: 0.0635`、`holdout_rmse_nm: 0.0815`、`r_squared: 0.9952`）；`links` —— 每个连杆给 `identified`（哪些分量可辨识）、`first_moment`（3 维）、`mass`（**可为 `null`**）、`com`；`offsets_nm`（逐关节常数偏置，N·m）；`per_joint_rmse_nm`；`baseline_sin_cos`（对照用） |
| `joint_spec.yaml` | `GravityCompensator::load()`（取 `max_safe_torque`） | `schema: 1`；`source`（由脚本生成的溯源信息）；`joints` —— 每个关节 `side` / `can_id` / `model` / `direction` / `interface_type` / `lower_limit` / `upper_limit` / `torque_limit` / **`max_safe_torque`** / `limit_spd` / `acc_rad` / `current_limit` / `is_gripper` |
| `lite_arm_model.urdf` | `GravityCompensator::load()`（pinocchio `buildModel`） | 纯 URDF，**不含 `<ros2_control>`**；`robot name="lite_000_asm"`；含 14 个臂关节 + 夹爪移动副 + 相机固定 joints。与标定同源，必须与 `inertia_params.yaml` 一起更换 |

**`joint_spec.yaml` 里可直接用到的 `max_safe_torque`**（前馈逐关节钳位的来源）：

| 关节类别 | `max_safe_torque` (N·m) |
|---|---|
| `shoulder_pitch` / `shoulder_roll` | `7.0` |
| `shoulder_yaw` | `2.5` |
| `elbow_pitch` | `4.0` |
| `wrist_yaw` | `1.5` |
| `wrist_roll` / `wrist_pitch` | `1.8` |
| `left_gripper` / `right_gripper` | `0.25` |

> ⚠️ **三份重力资产同源，缺一不可。** 换了 URDF 或换了一轮标定，`inertia_params.yaml`、
> `lite_arm_model.urdf`、`joint_spec.yaml` 要一起换，否则 `g(q)` 是错的。
> `inertia_params.yaml` 的 `offsets_nm` 随**哪一轮采集**变化（实测两轮之间肩 roll
> 差 0.1~0.3 N·m），换标定必须重新生成。

### 文件间的装配关系

```
lite_bringup/lite_bringup.launch.py
   │  按 mode 计算 canonical_joints，经 spawner 注入每个控制器的 joints
   ├── 加载 config/controllers_mit.yaml  ──▶ controller_manager（MIT 组 0/1/2）
   ├── 加载 config/controllers_csp.yaml  ──▶ controller_manager（CSP 组 5/6/7）
   └── 启动 lite_bridge ── switch_controller / set_enabled / 发 JointCommand
                                            │
lite_controller（本包） ── pluginlib 加载 lite_controller_plugin.xml
                                            │
                        hold_controller ── ament_index 解析 share/lite_controller/config/gravity/*
```

> ⚠️ 本包的 `config/gravity/*` 是经 `install(DIRECTORY config ...)` 装到
> `share/lite_controller/` 的；`hold_controller` 用
> `ament_index_cpp::get_package_share_directory("lite_controller")` 定位它们，
> 所以**不需要 launch 传绝对路径**，换工作区 / 换机器都不会失效。

## 1.4 路径与依赖约定

**路径可移植**：本文所有命令都在 `<工作空间根>` 执行，包内路径一律写相对路径
（如 `src/lite_controller/config/gravity/`）。**不要**在启动参数里写死安装路径 ——
重力资产由控制器自己按包名解析 share 目录，这是刻意的设计。

**依赖方向**（`package.xml` + `CMakeLists.txt`）：

```
lite_controller 依赖：
  ├─ 接口/框架：controller_interface / hardware_interface / pluginlib /
  │             rclcpp / rclcpp_lifecycle / realtime_tools
  ├─ 消息契约：robstride_msgs（JointCommand）
  ├─ 工具：ament_index_cpp（定位 share）
  └─ 重力前馈：pinocchio（rnea）+ yaml-cpp（读标定 yaml）

谁依赖 lite_controller：
  └─ lite_bringup（launch/yaml 加载它）
     lite_bridge **不依赖**它 —— 两者只通过 /tracking_controller/command 等话题说话
```

**本包不依赖** `lite_driver` / `lite_bridge`（也不依赖 `robstride_msgs` 之外的
任何包内消息）。这保证了「控制器可以被单独替换、单独测试」。

## 1.5 环境与构建

- ROS 2 **Jazzy**；
- `pinocchio`（`ros-jazzy-pinocchio`，提供 C++ 头文件 + CMake + Python 绑定）；
- `yaml-cpp`（系统包）。

```bash
cd <工作空间根>
source /opt/ros/jazzy/setup.bash
colcon build --packages-select lite_controller
source install/setup.bash
```

> ⚠️ **构建环境里不要混入 conda / 其它 Python 发行版。** 本包**直接链接
> `yaml-cpp` 与 `pinocchio`**，若 CMake 通过 `PATH` 找到 conda 自带的
> `yaml-cpp`，加载插件时会报 `libyaml-cpp.so.0.9: cannot open shared object file`
> → 控制器加载失败。判断方法：`which python3` 必须是 `/usr/bin/python3`；
> `CMakeLists.txt` 里已显式把 `Python3_EXECUTABLE` 钉到 `/usr/bin/python3`
> （与 `robstride_msgs` / `lite_driver` 的处理一致）。

---

# 2. 信息流动

## 2.1 接口总表

| 话题 / 接口 | 类型 | 方向 | 频率 / 触发 | 谁在用 |
|---|---|---|---|---|
| `/tracking_controller/command` | `robstride_msgs/msg/JointCommand` | 收 | 数据源发的频率（典型 50~100 Hz） | `tracking_controller`（MIT `mode2`）；桥按 `mit_command_topic` 发到这里 |
| `/csp_tracking_controller/command` | 同上 | 收 | 同上 | `csp_tracking_controller`（CSP `mode7`）；桥按 `csp_command_topic` 发到这里 |
| `<关节>/{position,velocity,effort,stiffness,damping}` | command interface | 写（同进程） | **100 Hz**（`update()` 每拍） | MIT 组三控制器 |
| `<关节>/position` | command interface | 写（同进程） | **100 Hz** | CSP `hold`/`tracking`；`csp_monitor` 不写 |
| `<关节>/position` | state interface | 读（同进程） | 每拍 | `hold` / `csp_hold` / `csp_tracking` / `csp_monitor` |

## 2.2 信息流总图

```
                    ┌───────────────────────────────────────────────┐
                    │ lite_bridge（独立节点，唯一的决策点）            │
                    │  仲裁 → 归一化 → 选路 → 发 JointCommand         │
                    └───────────────┬───────────────────────────────┘
                                    │ /tracking_controller/command（MIT，mode2）
                                    │ /csp_tracking_controller/command（CSP，mode7）
                                    ▼
        ┌───────────────────────────────────────────────────────────────┐
        │ lite_controller（本包，controller_manager 内，100 Hz）           │
        │                                                                 │
        │  ┌─ MIT 组 ────────────────┐   ┌─ CSP 组 ─────────────────────┐ │
        │  │ 0 zero_torque  写全 0    │   │ 5 csp_monitor  什么都不写     │ │
        │  │ 1 hold         锁/前馈   │   │ 6 csp_hold     写捕获位置     │ │
        │  │ 2 tracking     跟命令     │   │ 7 csp_tracking 锁存目标+跟命令│ │
        │  └──────────┬──────────────┘   └──────────┬──────────────────┘ │
        │             │ 5 接口/关节                 │ position 1 接口/关节  │
        └─────────────┼────────────────────────────┼─────────────────────┘
                      ▼                            ▼
        ┌───────────────────────────────────────────────────────────────┐
        │ lite_driver（硬件插件，read()/write()）                          │
        │   MIT → 编类型 1 运控帧（τ=Kp·Δp+Kd·Δv+τ_ff）                    │
        │   CSP → 写 loc_ref(0x7016)（电机内部位置环闭环）                  │
        └───────────────────────────────┬───────────────────────────────┘
                                        ▼
                              SocketCAN → can0 / can1 → 电机
```

## 2.3 一条命令的端到端时序（以 MIT `mode2` 为例）

```
① 数据源 → 桥：MotionCommand
② 桥仲裁/归一化后发 JointCommand 到 /tracking_controller/command
③ 回调（非实时线程）：
       validate(msg)：
         ① index_map_.describeMismatch(msg.joint_names)  —— 顺序必须与配置完全一致
         ② 五个数组长度必须都 == 关节数
         ③ 五个数组都必须全部有限（拒绝 NaN/Inf）
       任一不符 → 整帧丢弃 + ERROR（限频 2 s）；通过 → 记到达时刻 + 写入 RealtimeBuffer
④ update()（100 Hz 实时线程）：
       msg = *cmd_buffer_.readFromRT()
       age = steady_clock::now() - last_arrival_ns_
       if (msg == nullptr)                     → zeroAllCommands()（首帧前松劲）
       else if (age > timeout && policy==passive) → zeroAllCommands()（松劲）
       else                                    → writeCommand(*msg)（写 5 个接口）
⑤ lite_driver::write() 读接口 → 编码 → CAN
```

**关键点**：

- **回调只做「校验 + 写 RT 缓冲」**，绝不阻塞；实时线程从 `RealtimeBuffer` 取，
  两者之间靠 `realtime_tools::RealtimeBuffer` 与一个 `std::atomic<int64_t>` 传递。
- **到达时刻用 `std::chrono::steady_clock`，不用 `header.stamp`** —— 发布方与
  控制器若 `use_sim_time` 不一致，用 stamp 会把每一帧都判成陈旧（上游踩过）。
- **首帧到达前保持松劲**：`on_activate` 会清掉历史命令（写 `nullptr`），
  避免切换时沿用上一轮的过期目标。

## 2.4 本包「不知道」什么

| 本包不知道 | 因为 |
|---|---|
| 有几个数据源、现在听谁的、命令从哪来 | 这些是桥的 `SourceArbiter` 的事；控制器只看到一条话题 |
| 命令是 MIT 帧还是 `loc_ref`、帧怎么编 | 编码在 `lite_driver::write()`；控制器只写抽象接口 |
| 电机有没有使能 | 使能由驱动的硬件生命周期 / 桥的 `set_enabled` 决定；控制器只管写值 |
| 模式迁移守则（组内自由切换、跨组拒绝） | 在 `lite_bridge` 的 `mode_table.hpp` + `set_mode` 里强制 |
| 标定 / 整圈偏移 / 量程钳位 / 看门狗 | 全在驱动 |

> 📌 这正是「模式 = 控制器」架构的代价与收益：控制器是一段**只认识接口值**的
> 纯搬运逻辑，所以能被逐条单测；代价是「现在是什么模式」只能靠
> `ros2 control list_controllers` 或桥的 `get_status` 回读，控制器自己不知道。

---

# 3. 原理说明

## 3.1 接口布局约定（`mit_interfaces.hpp` / `command_layout.hpp`）

**MIT 布局是固定的 5 接口/关节**，写入下标由 `cmdIndex()` 集中定义：

```
command_interfaces_ 的排布（与声明顺序严格一致）：
  [ j0/position, j0/velocity, j0/effort, j0/stiffness, j0/damping,
    j1/position, j1/velocity, j1/effort, j1/stiffness, j1/damping, ... ]

  cmdIndex(j, f) = j * kMitFieldsPerJoint + f     (kMitFieldsPerJoint = 5)
  f: kPosition=0, kVelocity=1, kEffort=2, kStiffness=3, kDamping=4
```

CSP 布局则**只有 position**，索引就是关节下标 `i`（`positionOnlyCommandConfiguration()`），
**不走** `cmdIndex`。

**`command_layout.hpp` 的布局/被动帧 API**：

| 符号 | 语义 |
|---|---|
| `CommandLayoutKind::FullMit` | 写 5 个接口；被动帧 = 全 0 = 松劲 |
| `CommandLayoutKind::PositionOnly` | 只写 position；被动帧 = **最后已知位置**，绝不写 0；从未读到位置时 `passiveFrameUsable()` 返回 `false`，调用方**必须不发帧** |
| `resolveLayoutKind()` | 只接受 `["position"]` 或 `["position","velocity","effort","stiffness","damping"]` 两种组合，其它（含 `[position,effort]`、空、重复）**一律拒绝**，不猜意图 |

> ⚠️ **重要现状**：`command_layout.hpp` 的 `resolveLayoutKind()` / `passiveFrame()` /
> `passiveFrameUsable()` / `parseStalePolicy()` **没有任何控制器调用**，只有
> `test_command_layout.cpp` 在测它。CSP 的实际「陈旧时保持」语义由
> `CspTrackingController` 自己的 `held_target_` 锁存实现，`tracking_controller`
> 也自带一个私有的 `StalePolicy` 枚举（与 `command_layout.hpp` 里的同名枚举
> **不是同一个类型**）。详见 [§5.2](#52-仍然存在的已知问题)。

## 3.2 激活斜坡（`activation_ramp.hpp`）

### 解决什么问题

切换控制器时，**上一个控制器留下的命令接口值仍在总线上**。典型场景是从
`zero_torque`（每拍写 `position=0, Kp=0`）切到 `hold`（Kp 高）。驱动**不看 Kp**，
它每拍照样把 position 编码进 MIT 帧；若切到 HOLD 的瞬间 Kp 一步跳到目标值、
而 position 还是残留的 0，电机看到：

```
τ = Kp · (p_des − p_actual) = Kp · (0 − p_actual)     ← 朝零位冲
```

实测量级（Kp=20，额定仅 5 N·m）：`shoulder_roll` 偏差 1.456 rad → 29 N·m；
`elbow_pitch` 偏差 12.314 rad → 246 N·m。结果电机冲过机械限位顶死，并上报
**堵转过载**（FaultReport `0x10`）。

### 数学

```
alpha = clamp(elapsed / ramp_duration, 0, 1)      ramp_duration <= 0 → alpha = 1

每拍：alpha = ramp_.advance(period.seconds())
        p_des = (1 − alpha) · start + alpha · target      # rampPosition
        k     = alpha · Kp                                # rampGain
        d     = alpha · Kd                                # rampGain
        τ_ff  = alpha · ratio · (ĝ(q) + offset)           # 重力前馈也乘 alpha
```

关键性质：**位置目标与增益同步插值**。`alpha=0` 时 `p_des == 实测起点` 且
`k == 0`，所以第一拍偏差为 0、增益为 0 ⇒ **力矩恒为 0**。

`RampState` 的健壮性规则（都有单测）：

| 情形 | 行为 |
|---|---|
| `duration <= 0` | `alpha()` 恒为 `1`（斜坡关闭 → 立即满刚度） |
| `dt` 为负 / `NaN` / `Inf` | **不推进**（返回当前 alpha）—— 防止时钟回跳把刚度拉回 0 |
| `dt == 0`（某些 CM 的第一个 tick） | 不推进，斜坡多花一拍 |
| `elapsed` 非有限 | `alpha()` 返回 `1`（不放任 NaN 传播） |
| `reset()` | `elapsed = 0`；**每次 `on_activate` 必须调用**，否则 alpha 带着上一次的进度直接满刚度 |

`ramp_duration` 定义在 `hold_controller`（默认 `0.5`，见 `hold_controller.cpp` 的
`declare_parameter`）。**只有 `hold_controller` 用斜坡**；CSP 的 hold/tracking
不需要它（目标就是实测位置，偏差恒为 0，第一拍就不会冲）。

## 3.3 MIT 三态各自的行为

### `zero_torque_controller`（`mode0`）

- **`update()`**：`zeroAllCommands()` —— 5 个接口全写 0。
- **`on_activate()`**：**立刻写一次全 0**，封住 `switch_controller` 的异步窗口
  （上一个控制器可能刚被 deactivate，总线上还是它的高刚度指令）。
- **`on_deactivate()`**：刻意不写（切换由目标控制器负责首拍）。
- 因为不依赖任何状态读数，它是**无条件安全**的，也是故障回退首选。
- ⚠️ 效果是「不出力」，**不是「不带电」**：电机仍使能（驱动 `on_activate`
  已发使能帧），推它有阻尼感。要彻底自由（装配/标定）用
  `enable_on_activate:=false`。
- ⚠️ **CSP 下把 `zero_torque_controller` 配进去是危险的**：CSP 的 `position=0`
  是「命令电机奔向零点」（`raw = direction·0 + homing_offset`），不是松劲。

### `hold_controller`（`mode1`）

- **`on_activate()`**：读取**全部**关节位置；**任一读不到 → 拒绝激活**（返回
  `ERROR`，`controller_manager` 会保持上一个控制器在跑），绝不拿 0 凑合。
  捕获后 `ramp_start_ = held_position_`，`ramp_.reset()`。
  然后**立刻写一帧**，且**这一帧用斜坡起点**（`alpha=0` 的语义）：
  `position=ramp_start_`（`zero_force_drag` 时为 `0`）、`velocity=0`、
  `effort=0`、`stiffness=(ramping?0:Kp)`、`damping=(ramping?0:Kd)`。
- **`update()`**：
  - `held_position_valid_ == false`（激活失败或运行中位置掉线）→ `zeroAllCommands()`；
  - 否则 `alpha = ramp_.advance(period)` → 先**读完所有位置**（位置既是位置环
    输入也是前馈输入）→ 若启用重力前馈则 `gravity_.compute(q_now_, tau_ff_)`；
  - 逐关节写：普通模式 `pos=rampPosition`、`vel=0`、`eff=α·ratio·τ_ff`、
    `stiffness=α·Kp`、`damping=α·Kd`；`zero_force_drag` 模式 `pos=0`、`vel=0`、
    `eff=α·ratio·τ_ff`、`stiffness=0`、`damping=α·Kd`。
- **`on_deactivate()`**：`held_position_valid_=false`，`ramp_.reset()`。
- 诊断：每次激活打印前 4 个关节的捕获目标 / 实测姿态；若**全部读数为 0** 打
  ERROR（说明 state 接口没有真实角度，HOLD 会朝零位使劲）。

### `tracking_controller`（`mode2`）

- 订阅 `~/command`；`on_activate` 清空历史命令 + 到达时刻。
- **`update()`** 按 [§2.3](#23-一条命令的端到端时序以-mit-mode2-为例) 的分支：
  无命令 / 陈旧且 `passive` → 全 0；否则写 5 个数组。
- ⚠️ **陈旧且 `hold`** 会沿用最后一帧 —— 意味着数据源掉线后机械臂**继续发力**。
- ⚠️ **`stale_command_policy: passive`（当前生效）在数据源掉线时会「软塌」**：
  写全 0 = 松劲。CSP 侧已改成「锁存目标顶住」，MIT 侧未改（见
  [§5.2](#52-仍然存在的已知问题)）。

## 3.4 CSP 三态与使能/失能顺序

### 为什么 CSP 必须区别对待

CSP 下 `position` 是**绝对位置目标**（驱动写 `loc_ref`），所以
**写 0 ≠ 松劲**，而是「命令电机奔向零点」—— 机械臂会有动力地冲回原位。
因此这三个控制器：

- **只声明 `position` 一个命令接口**（协议层没有力矩入口，多声明没有意义）；
- **绝不写 0**：需要初值却读不到时**拒绝激活**，不拿 0 凑合；
- `csp_hold` / `csp_tracking` 的「陈旧」处理是**保持**，不是松劲。

### 三态

| 模式 | 控制器 | 电机使能 | 行为 |
|---|---|---|---|
| `5` CSP_MONITOR | `csp_monitor_controller` | **否** | **不声明命令接口**，`update()` 空实现。电机被失能 → **真正 0 力矩**，姿态仍可读（驱动零-MIT 帧轮询）。它存在的意义是「占位」，让 `switch_controller` 把上一个会写 `loc_ref` 的控制器换下去 |
| `6` CSP_HOLD | `csp_hold_controller` | 是 | 激活时捕获实测位置，之后每拍把它作为**绝对目标**写出。目标=实测 ⇒ 偏差为 0 ⇒ 不产生运动；被外力推开会被位置环拉回 |
| `7` CSP_TRACKING | `csp_tracking_controller` | 是 | 维护**锁存目标** `held_target_` 并每拍持续发送：激活时 = 实测位置（**与 `mode6` 同姿态**）；收到新鲜命令 = 该命令 `position`；陈旧/无命令 = **继续写锁存值**（顶住，不松劲） |

> 📌 `csp_tracking` 的 `stale_command_timeout_ms` **不影响输出** —— 陈旧时写的
> 就是最后一条命令的位置；它现在只用来触发**一条**陈旧告警。这与上一版相反
> （上一版陈旧时写「每拍刷新的实测位置」，目标≈实际 → 位置环几乎不出力 →
> 手臂变软下坠）。想要真正 0 力矩请切 `5`；想要锁在进档姿态请切 `6`。

### 使能/失能顺序（**由 `lite_bridge` 执行，本包不参与**）

CSP 下驱动 `on_activate` **不自动使能**（安全默认 = `mode5`）。进 `mode6/7`
时 `lite_bridge` 调驱动的 `/<arm>/set_enabled`，`mode5` 时调失能：

| 方向 | 顺序 | 原因 |
|---|---|---|
| 进 `5` CSP_MONITOR | **先失能，再切控制器** | 切完监视器后驱动仍可能拿旧 `cmd_position_` 发 `loc_ref`；先失能让那个窗口无害 |
| 进 `6` / `7` | **切成功之后才使能** | 若先使能、新控制器还没写第一拍，驱动的 `write()` 会拿着上一个控制器残留的 `cmd_position_` 命令电机（可能是个很远的目标）→ 猛冲。`csp_hold` 在 `on_activate` 立刻写捕获位置、`csp_tracking` 写锁存目标，所以「切完再使能」是安全的 |

驱动侧还有一道门控：CSP 下未使能时 `write()` 不发 `loc_ref`，所以无论哪个先到
都安全。**本包的控制器的职责边界就是「写接口值」**，使能完全在桥 + 驱动。

## 3.5 命令校验与整帧拒绝（`joint_index_map.hpp`）

`JointCommand` 是**具名数组**。本包选择「校验顺序，不符即整帧拒绝」而不是
「按名字逐个查表」：

| 方案 | 后果 |
|---|---|
| 按名字查表（宽容） | 一侧改了顺序**不会报错**，而且每个数值看起来都合理（力矩还是力矩），只是作用到了错的关节上 → 实机上「某关节动作莫名」，排查成本极高 |
| 校验顺序（本实现） | 顺序不一致变成一条明确 ERROR，用 `describeMismatch()` 指出「第几个不同 + 两边名字」。代价是发布方必须保持顺序稳定 —— 这本来就应该是一个显式契约 |

**MIT 与 CSP 的校验范围不同**：

| 控制器 | 校验内容 |
|---|---|
| `tracking_controller`（MIT） | 关节顺序 + **五个数组长度** + 五个数组有限性 |
| `csp_tracking_controller`（CSP） | 关节顺序 + **只校验 `position`** 的长度与有限性；`velocity/effort/stiffness/damping` 即使填了也不生效、不参与校验 |

拒绝告警**限频 2 s**（`kRejectWarnPeriod`），避免 100 Hz 的错帧把日志刷爆、
淹没真正的问题。

## 3.6 陈旧命令策略汇总

| 控制器 | 相关参数 | 无命令 / 陈旧时 |
|---|---|---|
| `tracking_controller`（MIT 2） | `stale_command_policy`（`passive` 默认 / `hold`）、`stale_command_timeout_ms`（100） | `passive` → 写全 0（松劲）；`hold` → 沿用最后一帧 |
| `csp_tracking_controller`（CSP 7） | `stale_command_timeout_ms`（100，**只触发告警**） | **继续写锁存目标**（顶住）；`held_target_valid_ == false` 时什么都不写 |

> ⚠️ 判定陈旧用的是 **`std::chrono::steady_clock`**，不是 `header.stamp`，
> 也不是 ROS 时钟 —— 见 [§2.3](#23-一条命令的端到端时序以-mit-mode2-为例)。

## 3.7 重力前馈与零力拖动

### 解决什么问题

MIT 控制律 `τ = Kp·(p_des − p) + Kd·(v_des − v) + τ_ff`。传统 HOLD 靠**大 Kp**
顶住自重（把重力当位置误差抵消）：力矩随姿态变化、外力一推就产生与位移成正比的
阻力，无法「零力拖动」。本组件把**已知的重力矩**直接算成前馈力矩，于是 Kp、Kd
都可以取 0，机械臂在任意姿态都「失重」，单手可缓慢拖动、松手停住。

### 补偿律

```
τ_ff = clamp( ratio · ( rnea(q, 0, 0)[v] + offset ),  ±limit )     # N·m
```

| 符号 | 来源 | 说明 |
|---|---|---|
| `rnea(q,0,0)` | pinocchio，模型来自 `lite_arm_model.urdf` + `inertia_params.yaml` | 把标定的 `mass` 与 `first_moment` **成对**写回对应连杆再算重力矩 |
| `offset` | `inertia_params.yaml` 的 `offsets_nm` | 力矩读数零偏 + 常摩擦；纯 Pinocchio 模型没有这一项，**必须加** |
| `ratio` | `gravity_feedforward_ratio`（0~1，默认 1.0） | 调试时可从 0 逐步加到 1 找手感 |
| `limit` | 逐关节 `joint_spec.yaml` 的 `max_safe_torque`（兜底 `torque_limit_scalar`=5.0） | MIT 通路驱动只做型号量程钳位，**没有软件夹层**，必须自己钳 |

C++ 结果与离线 `predict_torque`（回归矩阵路线）数学等价，实测差 < 1e-12 N·m。

### 四条铁律（来自标定侧）

1. **按连杆名索引，绝不按下标** —— YAML 的 `links` 是字典序。
2. **`mass` 与 `first_moment` 成对使用** —— 参数本身**不唯一**（标定的
   `solver.rank` 远小于可用参数个数 68），单独解读 `mass` 没有物理意义，
   成对时 `g(q)` 才唯一。
3. **`mass: null` 的连杆**（左右肩 pitch）质量不可辨识，取 `mass=1.0`、
   `com = first_moment / 1.0`。
4. **`offsets_nm` 必须加上**。

### ⚠️ 夹爪不参与前馈（实机踩过的坑）

标定配置 `identify_joints.include_grippers: false` —— **夹爪没有参与辨识**。
`inertia_params.yaml` 里虽列了 `*_gripper` 连杆，但那只是为了 arm 关节的 `g(q)`
拟合完整；它们的 `mass` 在准静态下几乎不可辨识（>0.8 kg，非物理），
**只在「成对用于 arm 关节」时才有意义**。拿它去算夹爪**自己的**移动副重力，
会得到 7~10 N·m 的垃圾，随臂姿态变化，把手指推走
（现象：`mode:=arms_grippers` 下「机械臂换个位置，夹爪自己动」）。

处理：关节名以 `_gripper` 结尾的（与 `lite_bringup` 的 `_joints_for_mode` 同一
约定）**不写进模型**（冻结在辨识参考位形 neutral 0），输出恒 0。
`GravityCompensator::compensated(i)` 暴露该标记，`test_gravity_compensator` 的
`GrippersAreExcludedFromFeedforward` / `GripperOpeningDoesNotPerturbArmTorque`
钉住这条性质。

> 想让夹爪也补偿（不建议）：`GravityCompensator::Config::compensate_grippers=true`。
> 当前控制器**没有把它暴露成 ROS 参数** —— 因为标定根本没辨识夹爪，补了是错的。
> **代价**：模型里夹爪始终按闭合（0）算，真实夹爪敞开时 arm 前馈会差约 0.3 N·m
> （实测上界），小于摩擦导致的漂移，可接受。

### `zero_force_drag`：Kp=0 + 粘滞阻尼

令 `Kp=0`、`v_des=0`，控制律化为：

```
τ = ĝ(q) − Kd·v
```

即「重力前馈 + 一个纯粘滞阻尼」。`Kd>0` 是**耗散项**：微小扰动只会「推一下动
一下」，松手后速度按 `Kd/J` 衰减；它**不产生朝向任何目标位置的回复力**，
所以零力拖动手感仍在（慢拖几乎无感、推快才感到阻力）。`Kd=0` 时系统是纯积分器，
任何一点残余力矩/扰动都会让它**匀速漂走**。

`zero_force_drag=true` 会**只强制 Kp=0**、位置/速度目标写 0，**Kd 保留配置值**。
`hold_controller` 的 `on_configure` 会拒绝矛盾配置：

| 配置 | 结果 |
|---|---|
| `zero_force_drag=true` 且 `gravity_comp_enabled=false` | **报错**（没有前馈时 Kp=Kd=0 等于松劲，机械臂自由落体） |
| 重力前馈 `load()` 失败 | **报错**（fail-closed，不退化成 τ=0 让机械臂掉下来） |
| `gravity_feedforward_ratio` ∉ `[0,1]` | 报错 |
| 任一关节 `stiffness` / `damping` 为负 | 报错（负增益会让位置环变成正反馈→发散，拒绝而不是静默钳位） |
| `stiffness` / `damping` 数组长度 ≠ 关节数 | 报错 |
| `ramp_duration < 0` 或非有限 | 报错；`= 0` 只打 WARN |

### 当前生效配置（`lite_bringup/config/controllers_mit.yaml`）

```yaml
hold_controller:
  ros__parameters:
    stiffness_scalar: 0.0
    damping_scalar: 0.5
    damping: [0.8, 0.6, 0.6, 0.6, 0.4, 0.4, 0.4,
              0.8, 0.6, 0.6, 0.6, 0.4, 0.4, 0.4]   # 数组非空 ⇒ 用数组，忽略 damping_scalar
    gravity_comp_enabled: true
    gravity_feedforward_ratio: 1.0
    zero_force_drag: true
    torque_limit_scalar: 5.0
    ramp_duration: 0.5
```

> ⚠️ `damping` 数组的长度必须精确等于 `joints`；`mode:=arms_grippers`（16 关节）
> 下要换成 16 个值（夹爪夹在各自臂中间，**不在末尾**）。数组与标量是**两个独立
> 参数**，不能写 `damping: []`（ROS 2 不接受空序列）。

### 已知限制

- 当前模型验证残差是各关节静摩擦的 2~29 倍，**纯前馈一定会缓慢漂移**（摩擦未
  辨识，不是 bug）。粘滞阻尼把漂移从「匀速漂走」压成「很慢的爬行」，但不能消除
  静态残差；要「松手完全不动」需后续做摩擦辨识。
- 前馈计算失败（`compute()` 返回 false）时该拍 `τ_ff=0` 并打一条限频 WARN；
  `zero_force_drag` 下这意味着**该拍失去支撑**。

## 3.8 安全不变量汇总

| # | 不变量 | 落点 | 违反的后果 |
|---|---|---|---|
| **C1** | HOLD 激活第一拍力矩恒为 0 | `activation_ramp.hpp` + `HoldController::on_activate` | 电机以 29~246 N·m 冲过限位顶死、堵转过载 |
| **C2** | 位置读不到时**拒绝激活**，绝不拿 0 当目标 | `HoldController` / `CspHoldController` / `CspTrackingController` 的 `on_activate` | MIT：满力矩冲向零点；CSP：命令电机奔向零点 |
| **C3** | 运行中位置掉线 → 退化为写全 0（松劲） | `HoldController::update` | 用过期的目标 + 高刚度在关节被推走后满力矩往回拉 |
| **C4** | CSP 的 `position` **绝不盲写 0** | `csp_controllers.*` / `csp_tracking` 锁存 | 机械臂有动力地冲回原位 |
| **C5** | `zero_force_drag` 必须有重力前馈，且前馈加载失败即拒绝配置 | `HoldController::on_configure` | 没有前馈时 Kp=Kd=0 = 松劲 → 自由落体 |
| **C6** | 命令关节顺序 / 长度 / 有限性不符 → 整帧拒绝 | `TrackingController::validate` / `CspTrackingController::validate` | 数值看似合理但作用到错的关节 |
| **C7** | CSP 数据源掉线时**顶住**，不塌 | `CspTrackingController` 锁存目标 | 位置环几乎不出力 → 手臂受重力下坠 |

> 📌 **为什么本包不做力矩/增益钳位**：MIT 没有位置环兜底，力矩由 `Kp·Δp + τ_ff`
> 合成，量程与增益钳位都在**驱动**里（那是唯一「知道协议量程且每拍必然执行」的
> 地方）。本包只做了**重力前馈自身的钳位**（`torque_limit` / `max_safe_torque`），
> 因为前馈是本包算出来的。

---

# 4. 启动命令

> **所有命令都在「工作空间根」执行**（本层有 `src/` `build/` `install/`）。
> 每个新终端先做一次「环境四件事」：
>
> ```bash
> cd <工作空间根>
> export ROS_HOME="$PWD/roslog" && mkdir -p "$ROS_HOME"   # 不设可能静默退出
> export ROS_DOMAIN_ID=<n>                                # 多机必须隔离域
> source /opt/ros/jazzy/setup.bash
> source install/setup.bash
> ```

## 4.1 构建

```bash
cd <工作空间根>
source /opt/ros/jazzy/setup.bash
colcon build --packages-select lite_controller
source install/setup.bash
```

> ⚠️ 本包的控制器**不能单独启动** —— 它没有节点、没有 launch，必须由
> `controller_manager`（即 `lite_bringup`）加载。`lite_controller` 的构建产物是
> `install/lite_controller/lib/liblite_controller.so` + `share/lite_controller/`
> 下的插件描述与重力资产。
>
> 改了 `config/gravity/*`（在 `src/` 里改）后需要重新 `colcon build
> --packages-select lite_controller`，因为控制器读的是 `install/` 里的 share 副本。

## 4.2 与整机一起启动

控制器由整机 launch 带起（本包不提供 launch）：

```bash
cd <工作空间根>
export ROS_HOME="$PWD/roslog" ROS_DOMAIN_ID=<n>
source /opt/ros/jazzy/setup.bash && source install/setup.bash

# MIT 组（默认）—— 启动后 active 的是 zero_torque_controller（mode0，带电、松劲）
# ⚠️ mode 默认已是 arms_grippers（16 关节）；没有夹爪的机器必须显式 mode:=arms
ros2 launch lite_bringup lite_bringup.launch.py

# CSP 组 —— ⚠️ controller 与 control_mode 必须一起给
ros2 launch lite_bringup lite_bringup.launch.py control_mode:=csp   # controller 留空自动跟随

# 没有夹爪（14 关节）
ros2 launch lite_bringup lite_bringup.launch.py mode:=arms

# 不碰 CAN 的空跑（验证链路）
ros2 launch lite_bringup lite_bringup.launch.py use_fake_hardware:=true
```

> ⚠️ **`controller` 与 `control_mode` 必须匹配**（`modes`↔`mit`、`csp`↔`csp`）。
> 只给一个会让 CSP 控制器加载了、驱动却按 MIT 编帧 —— 症状是「桥运行正常、
> 日志正常，电机就是不动」。launch 已加一致性校验，错配会直接报错。
>
> 📌 `joints` 由 launch 按 `mode` 注入每个控制器（唯一事实来源），
> **不在 yaml 里写** —— 写了会覆盖注入值并漂移（历史故障，见 [§5.1](#51-演进脉络)）。

## 4.3 直接查 / 加载控制器（`ros2 control`）

`controller_manager` 起来后：

```bash
# 看谁 active、谁 inactive
ros2 control list_controllers

# 期望（MIT 组）：
#   zero_torque_controller   lite_controller/ZeroTorqueController    active
#   hold_controller          lite_controller/HoldController          inactive
#   tracking_controller      lite_controller/TrackingController      inactive
#   joint_state_broadcaster  joint_state_broadcaster/...             active
#
# 期望（CSP 组）：
#   csp_monitor_controller   lite_controller/CspMonitorController    active
#   csp_hold_controller      lite_controller/CspHoldController       inactive
#   csp_tracking_controller  lite_controller/CspTrackingController   inactive

# 看接口有没有被占用 / 导出
ros2 control list_hardware_interfaces

# 手工加载 / 卸载某个控制器（本包插件，绕开桥）
ros2 control load_controller --set-state inactive hold_controller
ros2 control unload_controller hold_controller
```

> ⚠️ **别用 `ros2 control switch_controllers` 手工切 CSP 组** —— 它不会帮你
> 做「先失能 / 切完再使能」那套顺序，会拿残留目标命令电机。切模式请走
> `/lite_bridge/set_mode`（见下）。

## 4.4 切模式（唯一入口在桥）

```bash
# 全景回读（模式 / 控制器 / 协议 / 仲裁 / 安全）
ros2 service call /lite_bridge/get_status \
    robstride_msgs/srv/GetBridgeStatus "{}"

# MIT：0 松劲 / 1 保持 / 2 跟踪（组内任意互切）
ros2 service call /lite_bridge/set_mode \
    robstride_msgs/srv/SetMode "{protocol: 255, mode: 0}"
ros2 service call /lite_bridge/set_mode \
    robstride_msgs/srv/SetMode "{protocol: 255, mode: 1}"
ros2 service call /lite_bridge/set_mode \
    robstride_msgs/srv/SetMode "{protocol: 255, mode: 2}"

# CSP：5 只读 / 6 保持 / 7 跟踪（组内任意互切）
ros2 service call /lite_bridge/set_mode \
    robstride_msgs/srv/SetMode "{protocol: 255, mode: 6}"
ros2 service call /lite_bridge/set_mode \
    robstride_msgs/srv/SetMode "{protocol: 255, mode: 7}"
ros2 service call /lite_bridge/set_mode \
    robstride_msgs/srv/SetMode "{protocol: 255, mode: 5}"
```

`protocol: 255` = `KEEP`（沿用当前协议，推荐）。`set_mode` **同步**：
`ok=true` 表示 `controller_manager` 的 STRICT 切换**已经成功**。

## 4.5 发命令（验证 `mode2` / `mode7`）

```bash
# 先拿当前姿态（手工拼命令时，未要动的关节就填这里的实测值）
ros2 topic echo /joint_states --once
```

⚠️ **数组长度必须精确等于控制器的关节数，且 `joint_names` 顺序必须与
控制器的 `joints` 完全一致，否则整帧被拒。** 因此一条合法的命令要列出
**全部**关节 —— 不能只列 `left_elbow_pitch`。手工验证时最省事的做法是用
脚本从 `/joint_states` 读全量、只改要动的那个分量，再按 `canonical_joints`
顺序拼 `JointCommand` 发布。**要动的关节之外，其余填它们的当前实测值** ——
因为下游对每个关节都写目标，留空（长度为 0）会整帧被拒，填 0 则会让它们
奔向零点。

MIT `mode2` 的一条完整命令（示意，实际要按你的关节列表补全）：
`{joint_names: [<全部 N 个关节名，顺序与控制器一致>],
  position: [<N 个值>], velocity: [<N 个 0>], effort: [<N 个 0>],
  stiffness: [<N 个 Kp>], damping: [<N 个 Kd>]}`；
CSP `mode7` 只要求 `position` 长度正确：`{joint_names: [...], position: [...]}`。

> 📌 **走桥更安全**：向 `/lite_bridge/motion_command` 发 `MotionCommand`，
> 桥会做仲裁、归一化，并用不变量 I5 强制「命令必须覆盖全部 canonical 关节」
> （缺一个就整帧拒绝并列出缺失关节）。直接连控制器的话题适合单点调试，
> 但**绕过了**这套保护。

## 4.6 验证与期望输出

| 检查 | 命令 | 期望 |
|---|---|---|
| 插件被加载 | `ros2 control list_controllers` | 六个控制器都能列出，其中每组的启动默认 active |
| MIT 参数被读到 | 看 `controller_manager` 日志 | `HoldController 配置完成：14 个关节，Kp=0.00 Kd=逐关节[0.40..0.80]，激活斜坡 0.50 s，重力前馈=开，零力拖动=开` |
| 重力前馈已加载 | 日志 | `重力前馈已加载：14 关节（其中 14 个参与补偿），ratio=1.00，兜底钳位=5.00 N·m，标定文件=...` |
| 激活第一拍安全 | 日志 | `已激活：零力拖动（重力前馈 + 粘滞阻尼，Kp=0）`，且首拍 `τ_ff` 数值与离线参考一致 |
| CSP 只读可读 | `ros2 topic echo /joint_states --once` | `mode5` 下全量关节位置持续更新（驱动零-MIT 轮询） |
| 命令链路通 | `ros2 topic info /tracking_controller/command` | `Publisher count: 1`（桥）、`Subscription count: 1`（控制器） |

## 4.7 排查

| 现象 | 根因 | 处理 |
|---|---|---|
| `参数 'joints' 为空` | launch 没注入 `joints`，或某份 yaml **又写了** `joints` 覆盖了注入 | 确认 `controllers_mit.yaml` / `controllers_csp.yaml` 里没有 `joints`；用 `ros2 param get /hold_controller joints` 复核 |
| `参数 'stiffness' 长度与 joints(N) 不符` | 逐关节数组长度与当前 `mode` 的关节数不匹配（14 vs 16） | 按 `mode` 换成对应长度的数组，或改用 `stiffness_scalar` |
| `zero_force_drag=true 但 gravity_comp_enabled=false` | 配置矛盾 | 打开 `gravity_comp_enabled`，或关掉 `zero_force_drag` |
| `重力前馈加载失败：...` | URDF / 标定 yaml 路径或内容不对（三份资产不同源） | 用包内默认（路径留空）或检查 `src/lite_controller/config/gravity/` |
| `命令被拒绝（整帧丢弃）：关节列表不符 —— 第 N 个不同...` | 发布方关节顺序/长度 ≠ 控制器 `joints` | 以 launch 注入的 `canonical_joints` 为准重发 |
| `数组 'velocity' 长度 0 != 关节数 N` | MIT 命令只填了 position | MIT 必须填满 5 个数组（桥已无条件填充；手工发要注意） |
| CSP 下切 7 后手臂不动、日志正常 | `controller` / `control_mode` 没配对，或电机未使能 | 两个启动参数一起给；看 `set_mode` 响应里 `set_enabled` 的结果 |
| 切 HOLD 瞬间冲限位 | `ramp_duration` 被置 0（关闭斜坡） | 恢复 `ramp_duration: 0.5`，查日志是否打印了关闭斜坡的 WARN |
| `mode7` 跟上后源掉线手臂下坠 | 这不该发生（本版改为锁存顶住） | 确认 `csp_tracking_controller` 已激活的是当前版本；查是否有陈旧告警 |
| `mode2` 源掉线手臂变软 | **已知问题**：MIT `passive` 写 0 | 属预期；要「顶住」请用 CSP 组 |

---

# 5. 更新说明

> 逐次变更的完整说明（症状、根因、修法、验证）在仓库根的 `CHANGELOG_*.md` 里，
> **一个主题一份**。下面是筛出的、**影响本包**的脉络。

## 5.1 演进脉络

| # | 主题 | 解决了什么（与本包相关部分） |
|---|---|---|
| 1 | **接通桥 → 控制器的指令链路**（`CHANGELOG_bridge_command_path.md`） | 三个**串联**缺陷：① 桥把命令发到硬编码的 `/csp_controller/command`（订阅者为 0），而 MIT 唯一读命令的 `tracking_controller` 订阅 `/tracking_controller/command`；② CSP 模式下 `velocity/effort/stiffness/damping` 四个数组长度为 0，被 `tracking_controller` 整帧拒绝；③ 关节列表比控制器多 2 个（16 vs 14）→ 从第 8 个起全部错位。修法：话题名改参数、五个数组**无条件填充**、增益兜底（**不能为 0**，否则 `tracking_controller` 输出 τ=0 看起来像"没生效"）、关节列表收敛为**单一来源**（launch 注入） |
| 2 | **CSP 通路闭环**（`CHANGELOG_csp_path_bridge_mode_entry.md`） | 本包新增 `csp_controllers.{hpp,cpp}`（`5/6/7`，只声明 `position`）；**删除 `mode_manager`**（模式编排整体迁到 `lite_bridge`，本包不再有可执行节点）；`CspTrackingController` 语义修订为**锁存目标并持续发送**（激活时 = 实测位置，与 `mode6` 同姿态；命令陈旧 → 继续写锁存值 ⇒ 顶住不下坠）。同时明确 **MIT `mode2` 的软塌窗口仍在** |
| 3 | **激活斜坡**（`CHANGELOG_turn_folding.md` §3） | 厘清「切 HOLD 冲限位」的**两个独立成因**：① 上一个控制器残留 `position=0` + Kp 瞬间满值（**所有**关节一起冲）→ 激活斜坡（`ramp_duration` 默认 0.5 s）修复；② `raw` 圈数与标定不同导致偏 2π（**个别**关节冲，日志有「多圈折算」）→ 由驱动的上电锁定修复。判别方法：看日志有没有 `⚠️ 多圈折算汇总` |
| 4 | **被动帧语义**（`command_layout.hpp` + CSP 控制器） | 把「超时未收到命令写什么」的语义集中：MIT = 全 0（松劲）；CSP = **绝不写 0**（写 0 = 奔向零点），无有效位置时**不发帧**。`test_command_layout` 用 22 条钉住（含最重要的 `CspIsUnusableWithoutPositionKnowledge`） |
| 5 | **重力前馈 / 零力拖动**（`lite_controller/docs/重力补偿零力拖动.md`） | 给 `hold_controller` 加 `GravityCompensator`（pinocchio `rnea(q,0,0)` + `offsets_nm`），模式 1 配成 `Kp=0` + 粘滞阻尼 `Kd`。新增 `config/gravity/` 三份同源资产；CMake/package 新增 `pinocchio` / `yaml-cpp` 依赖。**fail-closed**：`zero_force_drag` 下前馈加载失败即拒绝 configure。夹爪不参与前馈（实机踩过） |
| 6 | **文档「两根轴」订正**（`CHANGELOG_docs_two_axes.md`） | 逻辑零改动，订正文档：launch 头部声称 `csp_controller` 是默认，并引用 `lite_controller/JointCommandController` —— 该插件**压根不存在**。本包实际是「组内互斥的六个控制器」，模式入口在桥 |

> 📌 第 2 条**推翻了**早期「CSP 三层全空」的结论，并删除了 `mode_manager`；
> 读历史 CHANGELOG 时注意这类「后者推翻前者」的地方。
> 补充：第 1 条里的「增益兜底不能为 0」是为了让 `tracking_controller` 生效，
> 但它也带来「未列出的关节 = `position=0` + `Kp=20` → 冲向零位」的副作用
> —— 现由**桥的 I5**（命令必须覆盖全部 canonical 关节）在入口挡住。

## 5.2 仍然存在的已知问题

> 只列**本包范围**、且能在源码 / 配置里找到依据的项。

| 问题 | 依据 / 影响 |
|---|---|
| **MIT `mode2` 软塌窗口仍在** | `tracking_controller.cpp` 的 `stale_command_policy: passive`：命令陈旧时写全 0（松劲）→ 数据源掉线时机械臂会塌。CSP 侧已改为锁存顶住，MIT 侧未改 |
| **`command_layout.hpp` 是「死代码」** | `resolveLayoutKind` / `passiveFrame` / `passiveFrameUsable` / `parseStalePolicy` / 其 `StalePolicy` **没有任何控制器调用**，只有 `test_command_layout.cpp` 在用。CSP 实际用 `held_target_` 锁存，`tracking_controller` 另有私有 `StalePolicy`。头文件自己的注释还写着「本项目暂时只做 MIT（5 接口），CSP 布局保留但不用」 |
| **注释与实际行为不符（多处）** | `csp_controllers.hpp` 与 `controllers_csp.yaml` 说 CSP「复用 `command_layout.hpp` 已单测过的被动帧语义」「陈旧 → 走被动帧（保持最后已知位置）」，但实现是锁存目标；`lite_controller_plugin.xml`、`csp_controllers.*`、`config/controllers.yaml` 仍写「由 **mode_manager** 切换」，而 `mode_manager` 已删除 |
| **`csp_monitor` 注释陈旧** | `csp_controllers.hpp` / `.cpp` / `plugin.xml` 说姿态来自「主动上报（类型 24，100 Hz）」；驱动现已**恒关类型 24**，改用零-MIT 帧主动轮询 |
| **`package.xml` 描述与代码不符** | 声称「两种布局由 `interface_names` 参数选择」——**没有任何控制器 declare `interface_names`**；声称「运行模式（四态）DISABLED / COMMS_ONLY / ENABLED / RUNNING」——本包既无 `operating_mode.hpp` 也无该状态机 |
| **`CMakeLists.txt` 顶部注释陈旧** | 提到的 `operating_mode.hpp`、`joint_command_controller.*` 都不存在（现为 `zero_torque_controller.*` / `hold_controller.*` / `tracking_controller.*` / `csp_controllers.*` / `gravity_compensator.*`） |
| **`config/controllers.yaml` 的使用说明失效** | 文件末尾仍写 `ros2 service call /mode_manager/get_mode ...` 与 `SetRunMode` 服务；`mode_manager` 与 `SetRunMode` 均已不存在，正确入口是 `/lite_bridge/set_mode` |
| **`launch/` 是空目录** | `CMakeLists.txt` 执行 `install(DIRECTORY config launch ...)`，但包里没有 launch 文件；`docs/` 与 `test_urdf/` 在工作区里也是空/不存在 |
| **CSP 无「松劲」** | 位置环始终出力；要 0 力矩只能进 `mode5`（失能）。**绝不能**把 `zero_torque_controller` 配到 CSP |
| **CSP 力矩软件层限制不了** | 位置环产生的力矩只能靠固件 `limit_cur`(0x7018)；本包不做（也做不到）力矩钳位 |
| **重力前馈必然会缓慢漂移** | 模型验证残差是各关节静摩擦的 2~29 倍，摩擦未辨识；粘滞阻尼只能压成「很慢的爬行」 |
| **`zero_force_drag` 下前馈失败 = 失去支撑** | `hold_controller.cpp`：`compute()` 失败时该拍 `τ_ff=0`，仅打限频 WARN，姿态会掉 |
| **夹爪补偿不暴露为 ROS 参数** | `GravityCompensator::Config::compensate_grippers` 只能改 C++；标定未辨识夹爪，开它是错的 |
| **`tracking_controller` 不做力矩/增益钳位** | 刻意的（钳位在驱动）；代价是它无法阻止上层给出危险增益 —— 增益兜底值（`default_stiffness_`/`default_damping_`）由桥决定 |

## 5.3 测试与回归

**4 个测试套件、共 62 条断言式用例**（`CMakeLists.txt` 里 `ament_add_gtest`；
模式迁移的 14 条已随 `mode_manager` 迁到 `lite_bridge/test/test_mode_table.cpp`）：

| 测试 | 数量 | 覆盖内容 |
|---|---|---|
| `test_joint_index_map` | 16 | 名字↔索引映射、未知名返回 `nullopt`、重复关节名检测、`describeMismatch` 精确定位（长度差 / 首个不同 / 顺序交换 / 末位不同 / 空表）、重配置、14 关节双臂规模 |
| `test_command_layout` | 22 | 布局解析（只接受两种组合，拒绝部分 MIT / 未知接口 / 空 / 重复）、布局名映射、**MIT 被动帧全 0**、**CSP 被动帧保持最后位置且无位置知识时不可用**、`CommandFrame` 尺寸、`StalePolicy` 解析（大小写敏感） |
| `test_activation_ramp` | 14 | **`alpha=0` ⇒ 零增益 + 位置=起点**（核心安全性质）、起点≠目标时仍安全、第一拍力矩远小于额定、推进/钳位/`duration<=0`、复位、坏 `dt`（NaN/Inf/负/0）不推进也不回退、插值单调性、稳态与无斜坡一致 |
| `test_gravity_compensator` | 10 | C++ `rnea` 路线 **== 离线回归矩阵路线**（零位形、多点、12 组随机位形，容差 1e-6）、逐关节钳位、错误向量长度 / 缺关节 / 坏 yaml 路径被拒、**夹爪必须被排除且夹爪开度不扰动 arm 前馈** |

```bash
cd <工作空间根>
colcon test --packages-select lite_controller
colcon test-result --all
```

> ⚠️ `test_gravity_compensator` **链真实 pinocchio / yaml-cpp 与本包库**，
> 不是纯头文件测试；它通过 `LITE_CONTROLLER_GRAVITY_DIR` 编译宏指向
> `src/lite_controller/config/gravity/`，所以换标定后测试自动跟着换
> （不再写死离线数值）。

---

> 依赖关系与本包在整机中的位置，见 [`../架构总览.md`](../架构总览.md) 与
> [`../README.md`](../README.md)。重力前馈的完整设计 / 真机验证判据见
> [`docs/重力补偿零力拖动.md`](docs/重力补偿零力拖动.md)。
