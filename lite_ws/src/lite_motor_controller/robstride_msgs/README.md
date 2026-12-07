# robstride_msgs —— 跨进程的**编译期接口契约**（8 个 msg / 18 个 srv）

> 这是整条双臂 RobStride 链路的**唯一接口定义包**：只有 `.msg` / `.srv` 文本，
> **没有一行节点代码**。它在 `colcon build` 时由 **rosidl** 生成 C / C++ / Python
> 结构体、类型支持库与话题/服务类型名；所有其它包都依赖它，于是
> **跨进程通信的字段、类型、常量值在编译期就被固定下来** —— 任何一侧改了字段名或
> 类型，另一侧**编译直接失败**，而不是运行期静默错位。
>
> **它负责**：定义数据源 → 桥 → 控制器 → 驱动之间流动的消息与服务。
> **它不负责**：任何行为、逻辑、参数默认值、话题名、QoS。**本包不注册任何话题或
> 服务，也不发布/订阅任何东西**；谁注册、注册在哪、什么 QoS，全部由使用方代码决定。
>
> ⚠️ 本包里**只有 4 个 srv、4 个 msg 是「现行有效」的**（桥实际注册/收发），
> 另有 1 个 msg（`CspCommand`）处于**半死**状态（桥转发但无人订阅）；
> 其余是**历史设计遗留**：CMakeLists 与文件头都标注了「已被取代」「未实现」。
> 这份 README 的最大篇幅正是用来**区分这两类**，并为每一条给出工作区内的引用证据。

> 本文中 `<工作空间根>` = 你 clone 后含 `src/ build/ install/` 的那一层目录；下同。

**文档导航**

| 你想知道 | 看哪里 |
|---|---|
| 这个包是什么、有哪些文件、CMake 怎么登记接口 | [§1 简要说明与文件配置](#1-简要说明与文件配置) |
| 消息/服务在工作区里怎么流、**哪些真被用、哪些是死定义** | [§2 信息流动](#2-信息流动) |
| rosidl 生成机制、定长/稀疏语义、常量口径 | [§3 原理说明](#3-原理说明) |
| 编译、`ros2 interface show`、实跑示例 | [§4 启动命令](#4-启动命令) |
| 接口收敛史、仍然存在的已知问题、测试情况 | [§5 更新说明](#5-更新说明) |

---

# 1. 简要说明与文件配置

## 1.1 这是什么

`robstride_msgs` 是**接口契约包**：把「上层要什么」「桥怎么决策」「控制器怎么执行」
「驱动报什么状态」这些跨进程的字段，抽出来固化成 `.msg` / `.srv`，让实现（`lite_driver`
/ `lite_controller` / `lite_bridge` / 外部数据源）可以**各自独立编译**，只共享这份契约。

包内**没有** `src/`、`include/`、`launch/`、`config/`、`test/` —— 只有：

- `msg/*.msg`、`srv/*.srv`：接口定义；
- `CMakeLists.txt`：用 `rosidl_generate_interfaces()` 把接口登记进构建，并用
  **大段注释分组**标注每个接口「现行 / 已取代 / 未实现」；
- `package.xml`：声明本包属于 `rosidl_interface_packages` 组，依赖 `std_msgs` 与 rosidl。

**本包的价值全在「契约」二字**：它不含任何运行期行为，因此不产生话题、不提供服务，
`ros2 topic list` / `ros2 service list` 里不会出现任何以本包命名的东西。要观察接口，
只能看**使用方**（`lite_bridge` / `lite_driver` / `lite_controller`）在它们自己的节点名下
注册了什么。

## 1.2 关键产物与对外契约

| 产物 | 数量 | 现行有效 | 历史遗留 |
|---|---|---|---|
| `msg/` | **8** | 5（`MotionCommand` / `JointCommand` / `SafetyStatus` / `SourceStatus` / `CspCommand`※） | 3（`MotorState` / `BusStatus` / `CollisionEvent`） |
| `srv/` | **18** | 4（`SetMode` / `GetBridgeStatus` / `SetSource` / `SetActiveSource`） | 14 |

> ※ `CspCommand` 的处境特殊：它**被 `lite_bridge` 订阅并转发**，但转发目标
> `/<arm>/csp_command` **在工作区内无人订阅**，端到端是**死路**。详见 §2.4。

**工作区里真正注册到 ROS 图上的、由本包定义的类型，一共只有 6 个**（`lite_bridge` 注册）：

| 接口 | 类型 | 方向 | 注册处（实数行号） |
|---|---|---|---|
| `/lite_bridge/motion_command` | `MotionCommand` | 订阅 | `lite_bridge/src/bridge_node.cpp:112` |
| `/lite_bridge/source_status` | `SourceStatus` | 发布 | `lite_bridge/src/bridge_node.cpp:141` |
| `/lite_bridge/set_mode` | `SetMode` | 服务 | `lite_bridge/src/bridge_node.cpp:150` |
| `/lite_bridge/get_status` | `GetBridgeStatus` | 服务 | `lite_bridge/src/bridge_node.cpp:156` |
| `/lite_bridge/set_source` | `SetSource` | 服务 | `lite_bridge/src/bridge_node.cpp:169` |
| `/lite_bridge/set_active_source` | `SetActiveSource` | 服务 | `lite_bridge/src/bridge_node.cpp:176` |

另有 **3 个类型由本包定义、但注册方在别的包**：

| 接口 | 类型 | 注册方 | 位置 |
|---|---|---|---|
| `/safety_status` | `SafetyStatus` | `lite_driver`（发布） / `lite_bridge`（订阅） | `lite_driver/src/lite_driver_system.cpp:1030`；`lite_bridge/src/bridge_node.cpp:120` |
| `/tracking_controller/command`、`/csp_tracking_controller/command` | `JointCommand` | `lite_controller`（订阅） / `lite_bridge`（发布） | `lite_controller/src/tracking_controller.cpp:102`、`csp_controllers.cpp:260`；`lite_bridge/src/bridge_node.cpp:133,135` |
| `/lite_bridge/csp_command` → `/<arm>/csp_command` | `CspCommand` | `lite_bridge`（订阅+转发，**转发目标无订阅者**） | `lite_bridge/src/bridge_node.cpp:621,587` |

## 1.3 目录与文件配置

```
src/robstride_msgs/
├── CMakeLists.txt          # rosidl_generate_interfaces() 登记 8 msg + 18 srv；分组注释标注状态
├── package.xml             # 包元数据；member_of_group rosidl_interface_packages
├── README.md               # 本文
├── msg/                    # 8 个消息定义
│   ├── MotorState.msg          # 【遗留】单台电机状态快照（0 引用）
│   ├── BusStatus.msg           # 【遗留】总线汇总（0 引用）
│   ├── CollisionEvent.msg      # 【遗留】碰撞事件（0 引用）
│   ├── CspCommand.msg          # 【半死】CSP 话题直控；桥转发但无订阅者
│   ├── SafetyStatus.msg        # 【现行】分层安全上报（驱动→桥）
│   ├── JointCommand.msg        # 【现行】桥/数据源→控制器
│   ├── MotionCommand.msg       # 【现行】数据源→桥
│   └── SourceStatus.msg        # 【现行】桥→诊断
└── srv/                    # 18 个服务定义
    ├── SetMode.srv             # 【现行】唯一模式入口（协议+运行模式）
    ├── GetBridgeStatus.srv     # 【现行】全景回读
    ├── SetSource.srv           # 【现行】数据源控制（AUTO/LOCK/HANDOVER/PREEMPT）
    ├── SetActiveSource.srv     # 【现行·兼容别名】只等价 LOCK/AUTO
    ├── SetControlMode.srv      # 【已取代】旧「切协议」；桥不再注册
    ├── SetOperatingMode.srv    # 【已取代】从未实现的四态机
    ├── SetRunMode.srv          # 【遗留】旧 mode_manager 模式入口
    ├── ClearFault.srv          # 【未实现】
    ├── CommandCspPosition.srv  # 【未实现】
    ├── ConfigureCsp.srv        # 【未实现】
    ├── GetMotorState.srv       # 【未实现】
    ├── ReadParam.srv           # 【未实现】
    ├── ResetCollision.srv      # 【未实现】
    ├── ScanBus.srv             # 【未实现】
    ├── SetKeepalive.srv        # 【未实现】
    ├── SetPollMode.srv         # 【未实现】
    ├── SetZero.srv             # 【未实现】
    └── WriteParam.srv          # 【未实现】
```

### CMakeLists.txt 的三个分组（**这是判断接口生死的第一手依据**）

`rosidl_generate_interfaces()` 的登记顺序本身分了组，注释原文即状态标注：

| 分组（注释原文） | 成员 | 含义 |
|---|---|---|
| `状态机层（lite_bridge）：模式入口与全景回读（现行）` | `SetMode`、`GetBridgeStatus` | **现行**，桥注册 |
| `已被 SetMode 取代（保留定义供参考，服务已不再注册）` | `SetControlMode`、`SetOperatingMode` | **已取代**，无注册 |
| `数据源仲裁` | `SetSource`（现行）、`SetActiveSource`（兼容别名） | 桥都注册，后者语义窄 |
| `⚠️ 以下 srv 描述的是**从未实现**的 robstride_hardware 设计` | `ConfigureCsp`、`CommandCspPosition`、`GetMotorState`、`ResetCollision`、`ClearFault`、`SetKeepalive`、`SetPollMode`、`ReadParam`、`WriteParam`、`SetZero`、`ScanBus` | **未实现**，全工作区除本文件外零引用 |
| `历史：mode_manager 的服务` | `SetRunMode` | **遗留**，`mode_manager` 已被桥吸收 |
| `状态机层的消息` | `JointCommand`、`MotionCommand`、`SourceStatus` | **现行** |

CMakeLists 顶部还有一条**设计声明**：

> 本包只依赖 `std_msgs` 与 rosidl，**不依赖** `robstride_hardware`，因此上层应用可以
> 只依赖接口，不被迫拉入硬件实现。

> ⚠️ 注释里的 `robstride_hardware` 是**从未落地的历史包名**；现行硬件实现是
> `lite_driver`（见 §5.2）。

CMakeLists 里还有一段**构建期宿主机适配**，与接口无关但会影响 `colcon build`：

```cmake
if(EXISTS "/usr/bin/python3")
  set(PYTHON_EXECUTABLE "/usr/bin/python3" CACHE FILEPATH "..." FORCE)
  set(Python3_EXECUTABLE "/usr/bin/python3" CACHE FILEPATH "..." FORCE)
endif()
```

原因（注释原文）：`ament_package()` 依赖 `catkin_pkg`，本机只有系统 `python3` 装了它，
而 CMake 默认可能选中 `~/.local` 下的解释器 —— 显式钉住 `/usr/bin/python3` 以避免
「找不到 catkin_pkg」的构建失败。

### package.xml

- `<name>robstride_msgs</name>`、`<version>0.1.0</version>`；
- `buildtool_depend`：`ament_cmake`、`rosidl_default_generators`；
- `<depend>std_msgs</depend>`（本包所有含 `std_msgs/Header` 的接口都需要它）；
- `exec_depend`：`rosidl_default_runtime`；
- **`<member_of_group>rosidl_interface_packages</member_of_group>`** —— 这一条让
  `ros2 interface` / Python 绑定 / 其它包的 `find_package` 能正确发现本包；删掉它会导致
  下游「找不到 robstride_msgs」。

> ⚠️ `package.xml` 的 `<description>` 里列的是**规划期**内容（提到 `GetControlMode`、
> `robstride_hardware`），与当前 18 个 srv 的实际清单**不符**：`GetControlMode.srv`
> **根本不存在**（已在接口收敛中删除）。见 §5.2。

## 1.4 路径与依赖约定

- 本包必须与其它包**并列**放在 `<工作空间根>/src/` 下（`src/` 下每个含 `package.xml` 的
  目录就是一个 colcon 包）。
- **依赖方向单向**：所有其它包 → `robstride_msgs`；本包**不依赖**任何工作区内的包
  （只依赖 `std_msgs` + rosidl）。因此外部数据源仓库可以只拷贝/依赖本包，而不拉入
  `lite_driver` 的 CAN / C++ 依赖。
- 工作区里对本包的真实依赖点：
  - `lite_driver`：`#include "robstride_msgs/msg/safety_status.hpp"`（`lite_driver_system.hpp:25`）；
  - `lite_bridge`：`MotionCommand` / `JointCommand` / `SafetyStatus` / `SourceStatus` / `CspCommand`
    与四个服务类型；
  - `lite_controller`：`JointCommand`；
  - `lite_bringup`：仅在注释与 launch 里按名引用 `SetMode` 等服务类型（不编译进 C++）。

> ⚠️ **本包路径可移植**：接口里没有任何绝对路径，只有字段定义。命令统一从
> `<工作空间根>` 执行，本文所有路径均为相对路径。

## 1.5 环境与构建

**环境要求**：ROS 2 **Jazzy**；`rosidl_default_generators` / `rosidl_default_runtime` /
`std_msgs`（随 ROS 安装）；`/usr/bin/python3` 需装有 `catkin_pkg`（Ubuntu 的
`python3-catkin-pkg` 包）。

**构建**（从 `<工作空间根>` 执行）：

```bash
cd <工作空间根>
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robstride_msgs
source install/setup.bash
```

> ⚠️ 改了 `.msg` / `.srv` 后**必须重建本包并重开终端 `source install/setup.bash`**，
> 否则 `ros2 interface show` / 下游节点仍看到旧类型。改了字段还要**重建所有下游包**
> （否则它们链接的是旧结构体）—— 这正是「编译期契约」的代价与保护：漏建会**编译失败**，
> 而不是运行期错位。

## 1.6 接口逐字段参考（8 msg + 18 srv）

> 字段名、类型、常量值、默认语义**逐字取自 `.msg` / `.srv` 原文**。
> 「填 / 读」列给的是工作区内的**真实使用方**；标注「无人」即 §2.4 的 dead/legacy。
> 所有含 `std_msgs/Header header` 的接口，`header` 均由发布方填、订阅方读，下表不再重复。

### 1.6.1 消息（msg，8 个）

#### `MotionCommand.msg` —— 数据源 → 桥（✅ 现行）

常量：`uint8 MODE_CSP = 0`、`uint8 MODE_MIT = 1`。

| 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|
| `source` | `string` | 数据源标识，必须与桥注册的源名一致；不匹配一律丢弃。**安全关键，不是元数据** | 外部数据源填；桥 `reportCommand`/`allowsCommand` 读 |
| `mode` | `uint8` | 本条命令期望的控制模式（`MODE_CSP`/`MODE_MIT`）；与桥当前协议不符则**整帧拒绝** | 外部数据源填；桥 `onMotionCommand` 第④步读（`bridge_node.cpp:537`） |
| `joint_names` | `string[]` | 目标关节名，须与 URDF 完全一致 | 数据源填；桥 `normalize()` 读 |
| `position` | `float64[]` | 位置（CSP 的唯一指令入口；MIT 的 `p_des`） | 数据源填；桥读 |
| `velocity` | `float64[]` | 速度（仅 MIT `v_des`） | 数据源填；桥读 |
| `effort` | `float64[]` | 前馈力矩（仅 MIT `τ_ff`） | 数据源填；桥读 |
| `kp` | `float64[]` | 刚度增益（仅 MIT）；⚠️ 驱动只按**型号协议量程**夹取，`mit_kp_max` **未实现** | 数据源填；桥读 |
| `kd` | `float64[]` | 阻尼增益（仅 MIT） | 数据源填；桥读 |
| `timeout_ms` | `float64` | 命令有效期（ms），`0` = 用状态机默认值 | 数据源可填；⚠️ **桥不读**（超时用每源启动参数），见 §5.2 |

#### `JointCommand.msg` —— 桥/数据源 → 控制器（✅ 现行）

| 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|
| `joint_names` | `string[]` | 关节名，按发布方顺序；控制器校验它与自身 `joints` **完全一致**（元素+顺序），不符则整帧拒绝 | 桥 `dispatchToDriver` 填；`lite_controller` 读 |
| `position` | `float64[]` | 期望位置 rad（MIT 的 `p_des`；CSP 的**绝对目标**，写 `loc_ref`） | 桥填；控制器读（CSP 只读此项） |
| `velocity` | `float64[]` | 期望速度 rad/s（MIT 的 `v_des`） | 桥填；MIT 控制器读 |
| `effort` | `float64[]` | 前馈力矩 N·m（MIT 的 `tau_ff`） | 桥填；MIT 控制器读 |
| `stiffness` | `float64[]` | Kp（注释：驱动只按型号协议量程夹取，无更保守上限） | 桥填；MIT 控制器读 |
| `damping` | `float64[]` | Kd（注释：驱动会按 `mit_kd_max` 钳位 —— ⚠️ 该参数名**不存在**，实际按型号量程，见 §5.2） | 桥填；MIT 控制器读 |

> 长度规则（原文）：**控制器声明了哪个接口，该数组就必须与 `joint_names` 等长**；
> 未声明的接口可留空。CSP 只填 `position`；MIT 五个数组都要填（不驱动的显式填 0）。

#### `SafetyStatus.msg` —— 驱动 → 桥（✅ 现行）

常量：`OK=0` / `WARNING=1` / `FAULT=2` / `CRITICAL=3`；
`FLAG_BUS_OFF=1` / `FLAG_RX_TIMEOUT=2` / `FLAG_TX_QUEUE_OVERRUN=4` / `FLAG_MOTOR_FAULT=8` /
`FLAG_TEMPERATURE_LIMIT=16` / `FLAG_INVALID_FRAME=32` / `FLAG_SERVO_DROP=65536` /
`FLAG_POSITION_CLAMPED=131072` / `FLAG_ESTOP=262144`。

| 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|
| `level` | `uint8` | 严重度递增的等级 | `lite_driver` 填；桥 `onSafetyStatus` 读（非 OK 触发降级） |
| `source` | `string` | 发布方标识（一总线一实例）。⚠️ 注释示例 `"robstride/can0"`，实际为 `"lite_driver/<ifname>"` | 驱动填；桥读 |
| `message` | `string` | 人类可读补充，**允许为空**（拼串非实时）。驱动**刻意留空**，由桥在非实时路径解码 `flags` | 驱动填（常空）；桥读 |
| `flags` | `uint32` | 故障位或值（上表常量） | 驱动填；桥读 |

#### `SourceStatus.msg` —— 桥 → 诊断（✅ 现行，发布无内部订阅者）

常量：`IDLE=0` / `ACTIVE=1` / `PREEMPTING=2` / `SAFE_HOLD=3` / `FAULT=4`；
`MODE_CSP=0` / `MODE_MIT=1`。

| 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|
| `active_source` | `string` | 当前被授权影响电机的源名；空 = 无人控制 | 桥 `onTick` 填（`bridge_node.cpp:864`）；诊断工具/rqt 读 |
| `state` | `uint8` | 仲裁状态机状态（`IDLE`…`FAULT`） | 桥填；诊断读 |
| `state_name` | `string` | 状态文本 | 桥填；诊断读 |
| `control_mode` | `uint8` | 驱动当前实际生效协议（`MODE_CSP`/`MODE_MIT`） | 桥填；诊断读 |
| `control_mode_name` | `string` | 协议文本 | 桥填；诊断读 |
| `names` | `string[]` | 逐源名（与下面三个数组同序） | 桥填；诊断读 |
| `priorities` | `uint8[]` | 逐源优先级 | 桥填；诊断读 |
| `source_states` | `uint8[]` | 逐源状态：`0=IDLE 1=ACTIVE 2=SUSPENDED 3=TIMEOUT` | 桥填；诊断读 |
| `source_state_names` | `string[]` | 逐源状态文本 | 桥填；诊断读 |
| `ms_since_last` | `float64[]` | 距上次收到该源命令的毫秒数；从未收到为 `-1` | 桥填；诊断读 |
| `rejected_commands` | `uint32` | 累计被丢弃命令数（源不匹配/超时/未授权） | 桥填；诊断读 |
| `last_reject_reason` | `string` | 最近一次拒绝原因 | 桥填；诊断读 |

#### `CspCommand.msg` —— CSP 话题直控（⚠️ 端到端死路）

| 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|
| `joint_names` | `string[]` | 关节名（稀疏语义：只写列出的关节） | 外部填；桥 `onCspCommand` 读 |
| `positions` | `float64[]` | 目标位置 rad（关节坐标系，已含 `homing_offset`/`direction` 换算），须与 `joint_names` 等长 | 外部填；桥读 |
| `relative` | `bool` | `false`=绝对位置；`true`=相对**当前实测位置**的增量 | 外部填；原设计驱动读（现无订阅者） |
| `limit_spd` | `float64[]` | 可选速度限制 rad/s，长度 0 或等长；`<=0` 表示不改动。⚠️ 固件持久参数（0x7017），属模式级 | 外部填；原设计驱动读 |
| `acc_rad` | `float64[]` | 可选 CSP 加速度 rad/s²，`0`=不改动 | 外部填；原设计驱动读 |

#### `MotorState.msg` —— 单台电机状态快照（❌ 零引用）

常量语义：`phase` `0=CREATED 1=READY 2=ENABLED 3=RUNNING 4=FAULT`；
`mode_state` `0=Reset 1=Cali 2=Motor`（仅 2 是正常伺服态）；
`control_mode` 本驱动 **CSP-only，恒为 5**（`0=MIT/1=PP/2=速度/3=电流` 不被本驱动使用）；
`fault_severity` `0=OK 1=MINOR 2=MAJOR 3=CRITICAL`。

| 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|
| `joint_name` | `string` | 关节名（同 URDF） | 无人 |
| `motor_model` | `string` | 型号，如 `RS02`/`RS00`/`RS05` | 无人 |
| `can_id` | `uint8` | CAN ID（1~127） | 无人 |
| `phase` | `uint8` | 驱动**以为**的运行相位 | 无人 |
| `phase_name` | `string` | 相位文本 | 无人 |
| `mode_state` | `uint8` | 电机**自身**报出的伺服态（反馈帧 bit22~23）——与 `phase` 不是一回事 | 无人 |
| `mode_state_name` | `string` | 伺服态文本 | 无人 |
| `in_servo_state` | `bool` | `mode_state == 2`；false = 该关节当前不受控 | 无人 |
| `mode_state_drop_count` | `uint64` | 累计观测到「掉出伺服态」的次数 | 无人 |
| `control_mode` | `uint8` | 当前控制模式（本驱动恒为 5=CSP） | 无人 |
| `control_mode_name` | `string` | 模式文本 | 无人 |
| `position` | `float64` | rad，负载端机械角度 | 无人 |
| `velocity` | `float64` | rad/s | 无人 |
| `effort` | `float64` | N·m | 无人 |
| `temperature` | `float64` | ℃，未获取时为 0（配合 `has_temperature`） | 无人 |
| `has_temperature` | `bool` | 温度是否有效 | 无人 |
| `has_feedback` | `bool` | 是否曾收到过反馈（看门狗判定的前提） | 无人 |
| `feedback_timed_out` | `bool` | 是否已超过反馈超时阈值 | 无人 |
| `target_position` | `float64` | 目标位置（下发侧，不是实测） | 无人 |
| `target_velocity` | `float64` | 目标速度；CSP 下不适用，恒为 0 | 无人 |
| `target_torque` | `float64` | 目标力矩；CSP 下不适用，恒为 0 | 无人 |
| `has_target` | `bool` | 是否**真的下发过**位置指令；⚠️ 先查它再使用上面三项 | 无人 |
| `max_safe_torque` | `float64` | 软件层力矩保护值 N·m | 无人 |
| `estop_active` | `bool` | 粘性急停是否生效 | 无人 |
| `estop_reason` | `string` | 首次触发原因 | 无人 |
| `fault_bits` | `uint32` | 故障位（手册 3.3.7，0x3022） | 无人 |
| `warning_bits` | `uint32` | 预警位（0x3023） | 无人 |
| `fault_severity` | `uint8` | 0=OK 1=MINOR 2=MAJOR 3=CRITICAL | 无人 |
| `fault_text` | `string` | 人类可读故障描述（无故障为空） | 无人 |

#### `BusStatus.msg` —— 一条 CAN 总线的汇总（❌ 零引用）

`operating_mode` 语义（原文）：`0=DISABLED / 1=COMMS_ONLY` → **不使能**（不在伺服态属正常）；
`2=ENABLED / 3=RUNNING` → 本该带电（不在伺服态才异常）。

| 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|
| `can_interface` | `string` | 接口名，如 `"can0"` | 无人 |
| `baudrate` | `int32` | 配置的波特率 | 无人 |
| `hardware_state` | `string` | `ros2_control` 生命周期标签（unconfigured/inactive/active/finalized…） | 无人 |
| `motor_count` | `uint8` | 电机总数 | 无人 |
| `active_motor_count` | `uint8` | 相位为 RUNNING 的数量 | 无人 |
| `fault_motor_count` | `uint8` | `fault_bits != 0` 的数量 | 无人 |
| `rx_frames` | `uint64` | 收到的 CAN 帧总数（自驱动启动累计） | 无人 |
| `tx_frames` | `uint64` | 发出的 CAN 帧总数 | 无人 |
| `dropped_frames` | `uint64` | 收到但无法归属到任何电机的帧 | 无人 |
| `rx_errors` | `uint64` | 接收错误计数 | 无人 |
| `tx_errors` | `uint64` | 发送错误计数 | 无人 |
| `bus_open` | `bool` | socket 是否已打开 | 无人 |
| `bus_off` | `bool` | 是否因 `ENOBUFS` 等被判为不可用 | 无人 |
| `estop_active` | `bool` | 全局急停（粘性） | 无人 |
| `estop_reason` | `string` | 急停原因 | 无人 |
| `operating_mode` | `uint8` | 整机运行模式（对应 `OperatingMode`） | 无人 |
| `operating_mode_name` | `string` | 模式文本 | 无人 |
| `enables_motors` | `bool` | 当前模式下电机是否**本该带电**（= 2 或 3） | 无人 |
| `joint_names` | `string[]` | 逐台电机概览：关节名 | 无人 |
| `phases` | `uint8[]` | 逐台相位 | 无人 |
| `fault_bits` | `uint32[]` | 逐台故障位 | 无人 |
| `mode_states` | `uint8[]` | 逐台伺服态：`0=Reset 1=Cali 2=Motor`（反馈帧 bit22~23） | 无人 |

#### `CollisionEvent.msg` —— 碰撞检测事件（❌ 零引用，检测从未实现）

`action_taken`：`0=NONE` / `1=FREEZE`（目标已冻结当前位置）/ `2=ESTOP`。
自适应阈值公式（原文）：`阈值 = base + speed_gain * |velocity| + margin`。

| 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|
| `joint_name` | `string` | 触发碰撞的关节 | 无人 |
| `can_id` | `uint8` | 该关节的 CAN ID | 无人 |
| `position_error` | `float64` | `|目标−实际|` rad，触发瞬间值 | 无人 |
| `threshold` | `float64` | 当时生效的自适应阈值 rad | 无人 |
| `command_position` | `float64` | 目标位置 rad | 无人 |
| `actual_position` | `float64` | 实际位置 rad | 无人 |
| `velocity` | `float64` | 实际速度 rad/s（可区分「碰撞」与「正常跟随滞后」） | 无人 |
| `effort` | `float64` | 实际力矩 N·m | 无人 |
| `duration` | `float64` | 偏差超过阈值的持续时间（秒） | 无人 |
| `base_threshold` | `float64` | 基础阈值 rad（参数 `collision_base_threshold`） | 无人 |
| `speed_ratio` | `float64` | 触发时 `|velocity| / limit_spd` | 无人 |
| `action_taken` | `uint8` | 保护动作（0/1/2） | 无人 |
| `action_name` | `string` | 动作文本 | 无人 |
| `repeat` | `bool` | 是否同一次碰撞的后续周期（上层通常只处理第一次） | 无人 |

### 1.6.2 服务（srv，18 个）

#### `SetMode.srv` —— 唯一模式入口（✅ 现行）

请求常量：`PROTOCOL_MIT=0` / `PROTOCOL_CSP=1` / `PROTOCOL_KEEP=255`。

| 段 | 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|---|
| 请求 | `protocol` | `uint8` | 目标协议；`KEEP` 由桥用当前协议补全 | 调用方填；桥 `handleSetMode` 读 |
| 请求 | `mode` | `uint8` | 目标模式：MIT 组 `0/1/2`、CSP 组 `5/6/7` | 调用方填；桥读 |
| 请求 | `force` | `bool` | 历史字段：组内已全部放行，当前**无实际作用**；对跨协议请求也**无效** | 调用方填；桥读 |
| 响应 | `ok` / `message` | `bool` / `string` | 成败与说明 | 桥填；调用方读 |
| 响应 | `actual_protocol` / `actual_protocol_name` | `uint8` / `string` | 切换后**回读**的协议 | 桥填（取自 `controller_manager` 实际状态） |
| 响应 | `actual_mode` / `actual_mode_name` / `actual_mode_desc` | `uint8` / `string` / `string` | 切换后回读的模式 | 桥填 |
| 响应 | `mode_group` | `string` | `"mit"` / `"csp"` | 桥填 |
| 响应 | `controller_active` | `bool` | 目标控制器是否**真的** active（发现「以为切了其实没跑起来」） | 桥填 |
| 响应 | `active_controller` | `string` | 当前活跃控制器名 | 桥填 |
| 响应 | `zero_torque_loaded` / `hold_loaded` / `tracking_loaded` / `csp_monitor_loaded` / `csp_hold_loaded` / `csp_tracking_loaded` | `bool` ×6 | 各控制器**加载**状态（切不过去的最常见原因） | 桥填 |
| 响应 | `restart_required` | `bool` | 跨协议被拒时置位 | 桥填 |
| 响应 | `required_launch_args` | `string` | 如 `"control_mode:=csp"`（`controller:=` 留空自动跟随） | 桥填 |

#### `GetBridgeStatus.srv` —— 全景回读（✅ 现行）

请求段为空。

| 段 | 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|---|
| 响应 | `ok` / `message` | `bool` / `string` | 成败与说明 | 桥填 |
| 响应 | `protocol` / `protocol_name` | `uint8` / `string` | 协议 `0=mit 1=csp` | 桥填 |
| 响应 | `mode` / `mode_name` / `mode_desc` / `mode_group` | `uint8` / 3×`string` | 模式与所属组 | 桥填 |
| 响应 | `controller_active` / `active_controller` | `bool` / `string` | 控制器实况 | 桥填 |
| 响应 | 六个 `*_loaded` | `bool` ×6 | 同 `SetMode` 响应 | 桥填 |
| 响应 | `active_source` | `string` | 当前被授权源；空 = 无人控制 | 桥填 |
| 响应 | `manual_override` | `string` | 被 `set_active_source` 显式锁定的源；空 = 未锁定 | 桥填 |
| 响应 | `arbitration_state` / `arbitration_state_name` | `uint8` / `string` | `0=IDLE 1=ACTIVE 2=PREEMPTING 3=SAFE_HOLD 4=FAULT` | 桥填 |
| 响应 | `rejected_commands` / `last_reject_reason` | `int64` / `string` | 累计丢弃数与最近原因 | 桥填 |
| 响应 | `source_names` / `source_priorities` / `source_states` / `source_state_names` / `ms_since_last` | 见类型 | 逐源详情（同序） | 桥填 |
| 响应 | `mit_command_topic` / `csp_command_topic` | `string` | 命令入口话题（由 launch 的 `controller:=` 决定） | 桥填 |
| 响应 | `csp_forwarding_enabled` | `bool` | 整机直控入口是否启用（由 `arm_joints` 决定） | 桥填 |
| 响应 | `csp_forwarding_entry` / `csp_forwarding_arms` | `string` / `string[]` | 转发入口与逐臂目标话题 | 桥填 |
| 响应 | `safety_level` / `safety_level_name` / `safety_flags` / `safety_source` / `degrade_enabled` | `uint8`/`string`/`uint32`/`string`/`bool` | 安全累计（`0=OK 1=WARN 2=FAULT`） | 桥填 |
| 响应 | `joint_names` | `string[]` | 桥归一化后的关节顺序（= `canonical_joints`） | 桥填 |

#### `SetSource.srv` —— 源控制（✅ 现行）

请求常量：`MODE_AUTO=0` / `MODE_LOCK=1` / `MODE_HANDOVER=2` / `MODE_PREEMPT=3`。

| 段 | 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|---|
| 请求 | `source` | `string` | 目标源名（`MODE_AUTO` 时忽略；未知名字 `ok=false` 并回列 `available_sources`） | 调用方填；桥 `handleSetSource` 读 |
| 请求 | `mode` | `uint8` | 四种模式之一 | 调用方填；桥读 |
| 请求 | `hold_ms` | `float64` | `MODE_PREEMPT` 窗口（ms），`<=0` 拒绝；其它模式忽略 | 调用方填；桥读 |
| 响应 | `ok` / `message` | `bool` / `string` | 成败 | 桥填 |
| 响应 | `active_source` | `string` | 切换**后**实际持有控制权的源；空 = 无人 | 桥填（已重算仲裁） |
| 响应 | `manual_override` | `string` | 当前受干预源名；空 = 无干预 | 桥填 |
| 响应 | `override_mode` / `override_mode_name` | `uint8` / `string` | NONE / LOCK / HANDOVER | 桥填 |
| 响应 | `override_remaining_ms` | `float64` | 干预剩余毫秒；`-1` = 不限时 | 桥填 |
| 响应 | `arbitration_state` / `arbitration_state_name` | `uint8` / `string` | 仲裁状态 | 桥填 |
| 响应 | `source_online` | `bool` | 目标源现在是否有新鲜命令 | 桥填 |
| 响应 | `available_sources` / `source_states` / `source_state_names` | `string[]` / `uint8[]` / `string[]` | 源枚举（拼错时自查，不必再查 `get_status`） | 桥填 |

#### `SetActiveSource.srv` —— 兼容别名（✅ 注册，语义窄）

| 段 | 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|---|
| 请求 | `source` | `string` | 目标源；**空字符串 = 解除独占**，回自动仲裁 | 调用方填；桥 `handleSetActiveSource` 读 |
| 响应 | `ok` / `message` | `bool` / `string` | 成败 | 桥填 |
| 响应 | `active_source` | `string` | 切换后实际生效的源（可能因目标源无数据而回落） | 桥填 |

> ⚠️ 实现只调 `arbiter_->setManualOverride(source)`：非空即 **LOCK**，**没有** HANDOVER /
> PREEMPT。要完整语义请用 `SetSource`（`bridge_node.cpp:1577`）。

#### `SetControlMode.srv` —— 已取代（❌ 桥不注册）

请求常量：`MODE_CSP=0` / `MODE_MIT=1`。

| 段 | 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|---|
| 请求 | `mode` | `uint8` | 目标协议（`MODE_CSP`/`MODE_MIT`） | 无人 |
| 请求 | `allow_auto_disable` | `bool` | 是否允许状态机自动「停机→切换」；`false`（默认）时使能中直接拒绝 | 无人 |
| 响应 | `ok` / `message` | `bool` / `string` | 成败 | 无人 |
| 响应 | `actual_mode` / `actual_mode_name` | `uint8` / `string` | 切换后**回读**的实际模式（绝不乐观上报） | 无人 |

> 文件头：已被 `SetMode.srv` 取代；桥里**不再注册**本服务。原设计需先
> `set_operating_mode → COMMS_ONLY` 再切、再 `→ ENABLED/RUNNING`。

#### `SetOperatingMode.srv` —— 已取代（❌ 桥不注册）

模式语义（原文）：`0=DISABLED`（不通信）、`1=COMMS_ONLY`（只通信不使能，约 10 Hz 读参数）、
`2=ENABLED`（使能并待机 CSP，锁死在切换瞬间位置）、`3=RUNNING`（使能并跟随周期目标）。
迁移规则：`COMMS_ONLY/DISABLED → RUNNING` **拒绝**，必须先经 `ENABLED`。

| 段 | 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|---|
| 请求 | `mode` | `uint8` | 目标运行模式（0/1/2/3） | 无人 |
| 响应 | `ok` / `message` | `bool` / `string` | 成败 | 无人 |
| 响应 | `operating_mode` / `operating_mode_name` | `uint8` / `string` | 生效模式（接受时返回目标值，被拒时返回当前值） | 无人 |

> 文件头：已被 `SetMode.srv` 取代；描述的是**从未实现**的四态机。切换原设计为**异步**
> （100 Hz 控制周期里串行执行多帧序列）。

#### `SetRunMode.srv` —— 遗留（❌ mode_manager 已删除）

请求常量：`ZERO_TORQUE=0` / `HOLD=1` / `TRACKING=2` / `CSP_MONITOR=5` / `CSP_HOLD=6` /
`CSP_TRACKING=7` / `CSP_RESERVED=8`。

| 段 | 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|---|
| 请求 | `mode` | `uint8` | 目标模式；跨组一律拒绝 | 无人 |
| 请求 | `force` | `bool` | 历史字段：组内已全部放行，当前无实际作用；对跨组无效 | 无人 |
| 响应 | `ok` / `message` | `bool` / `string` | 成败 | 无人 |
| 响应 | `actual_mode` / `actual_mode_name` / `actual_mode_desc` | `uint8` / 2×`string` | 实际生效模式（失败返回切换前值） | 无人 |
| 响应 | `mode_group` | `string` | `"mit"` / `"csp"` | 无人 |
| 响应 | `controller_active` / `active_controller` | `bool` / `string` | 控制器实况 | 无人 |
| 响应 | 六个 `*_loaded` | `bool` ×6 | 控制器加载状态 | 无人 |

> ⚠️ 唯一出现处是 `lite_controller/config/controllers.yaml:207,211,215` 的**注释**。
> `CSP_RESERVED=8` **只存在于本文件**，现行 `SetMode.srv` 没有该常量。

#### `ClearFault.srv` —— 未实现（❌）

| 段 | 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|---|
| 请求 | `clear` | `bool` | `true` 执行清除；`false`（默认）只查询 | 无人 |
| 请求 | `joint_name` | `string` | 可选：只处理指定关节（留空=全部） | 无人 |
| 响应 | `ok` / `message` | `bool` / `string` | 成败 | 无人 |
| 响应 | `had_fault` | `bool` | 操作前是否至少一台处于 FAULT | 无人 |
| 响应 | `faulted_joints` / `still_faulted` | `string[]` / `string[]` | 操作前故障关节 / 操作后仍故障 | 无人 |
| 响应 | `joints` / `fault_bits` / `warning_bits` / `phases` / `phase_names` | 见类型 | 逐关节故障快照 | 无人 |

> ⚠️ 与桥的 `/lite_bridge/clear_fault`（`std_srvs/Trigger`，现行）**同名不同型**。

#### `CommandCspPosition.srv` —— 未实现（❌）

| 段 | 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|---|
| 请求 | `joint_name` | `string` | 目标关节 | 无人 |
| 请求 | `position` | `float64` | 目标位置 rad（语义由 `absolute` 决定） | 无人 |
| 请求 | `absolute` | `bool` | `true`=绝对；`false`=相对当前位置的增量（默认更安全） | 无人 |
| 请求 | `limit_spd` | `float64` | 可选速度限制 rad/s；`<=0` 不改动 | 无人 |
| 响应 | `ok` / `message` | `bool` / `string` | 成败 | 无人 |
| 响应 | `applied_position` | `float64` | 钳位后的实际下发值（绝对位置 rad） | 无人 |
| 响应 | `clamped` | `bool` | 是否发生钳位 | 无人 |
| 响应 | `current_position` | `float64` | 下发前实测位置（便于算增量） | 无人 |

#### `ConfigureCsp.srv` —— 未实现（❌）

| 段 | 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|---|
| 请求 | `joint_name` | `string` | 目标关节 | 无人 |
| 请求 | `limit_spd` | `float64` | 位置模式速度限制 rad/s（0x7017）；`<=0` 用型号默认 `max_velocity` | 无人 |
| 请求 | `acc_rad` | `float64` | 加速度 rad/s²（0x7022）；`<=0` 保持当前值 | 无人 |
| 请求 | `write_current_limit` | `bool` | 是否重写 `limit_cur`(0x7018)；默认 `false`（本项目原则：不改电机持久参数） | 无人 |
| 响应 | `ok` / `message` | `bool` / `string` | 成败 | 无人 |
| 响应 | `applied_limit_spd` / `applied_acc_rad` | `float64` / `float64` | 实际生效（钳位后）值 | 无人 |

> ⚠️ 本文件的注释说「写 0x7017 在运行中立即生效、**不会停止电机、不存在力矩中断**」，
> 与本包**旧 README** 的说法相反。见 §5.2。

#### `GetMotorState.srv` —— 未实现（❌）

| 段 | 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|---|
| 请求 | `joint_name` | `string` | 留空 = 返回全部关节 | 无人 |
| 响应 | `ok` / `message` | `bool` / `string` | 成败 | 无人 |
| 响应 | `bus` | `robstride_msgs/BusStatus` | 总线汇总 | 无人 |
| 响应 | `motors` | `robstride_msgs/MotorState[]` | 逐台详情 | 无人 |

#### `ReadParam.srv` —— 未实现（❌）

| 段 | 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|---|
| 请求 | `can_id` | `uint8` | 目标 CAN ID（1~127）；`0` 且 `joint_name` 非空时按名解析 | 无人 |
| 请求 | `joint_name` | `string` | 目标关节名；非空时优先于 `can_id` | 无人 |
| 请求 | `param_index` | `uint16` | 参数地址，如 `0x7019` | 无人 |
| 请求 | `type` | `uint8` | 期望解释方式：`0=u8 1=u16 2=u32 3=f32`；⚠️ 必须与真实类型一致 | 无人 |
| 请求 | `timeout_ms` | `int32` | 超时（ms）；`<=0` 用驱动默认（通常 100 ms） | 无人 |
| 响应 | `ok` / `message` | `bool` / `string` | 成败 | 无人 |
| 响应 | `raw` | `uint8[]` | 回读原始字节（小端，长度由应答 DLC 决定） | 无人 |
| 响应 | `value_f32` / `value_i64` | `float64` / `int64` | 按 `type` 解出的值，其余字段为 0 | 无人 |
| 响应 | `type_matches` | `bool` | 声明类型与实际字节数是否自洽（false = 值不可信） | 无人 |
| 响应 | `latency_us` | `uint32` | 回读延迟（微秒）；0 = 未测到 | 无人 |

#### `ResetCollision.srv` —— 未实现（❌）

| 段 | 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|---|
| 请求 | `reset` | `bool` | `true` 复位保护；`false` 只查询 | 无人 |
| 请求 | `joint_name` | `string` | 可选：只复位指定关节（留空=全部） | 无人 |
| 响应 | `ok` / `message` | `bool` / `string` | 成败 | 无人 |
| 响应 | `active` | `bool` | 当前是否有保护生效 | 无人 |
| 响应 | `active_joints` | `string[]` | 保护生效的关节名 | 无人 |
| 响应 | `trigger_count` | `uint32` | 累计触发次数（自节点启动） | 无人 |
| 响应 | `last_joint` / `last_error` / `last_threshold` / `last_stamp_sec` | `string`/3×`float64` | 最近一次触发信息 | 无人 |
| 响应 | `joints` / `current_thresholds` | `string[]` / `float64[]` | 当前逐关节自适应阈值 | 无人 |

#### `ScanBus.srv` —— 未实现（❌）

| 段 | 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|---|
| 请求 | `id_start` / `id_end` | `uint8` / `uint8` | 扫描 ID 范围（含两端）；默认 1~32 | 无人 |
| 请求 | `per_id_timeout_ms` | `int32` | 每台等待应答超时（ms）；`<=0` 用默认（通常 20 ms） | 无人 |
| 请求 | `settle_ms` | `int32` | 应答间静默间隔（ms）；`<=0` 用默认（通常 1 ms） | 无人 |
| 响应 | `ok` / `message` | `bool` / `string` | 成败 | 无人 |
| 响应 | `scanned_count` | `uint32` | 实际扫描的 ID 数量 | 无人 |
| 响应 | `found_ids` | `uint8[]` | 应答了的电机；⚠️ 勿假设顺序等于 `id_start..id_end` | 无人 |
| 响应 | `missing_ids` | `uint8[]` | 期望扫到但没应答（`activate` 失败最常见原因） | 无人 |
| 响应 | `uids` | `uint8[]` | 64 位 UID（每个 8 字节），按 `found_ids` 同序 | 无人 |
| 响应 | `latencies_us` | `uint32[]` | 应答延迟（µs），按 `found_ids` 同序 | 无人 |

#### `SetKeepalive.srv` —— 未实现（❌）

| 段 | 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|---|
| 请求 | `enabled` | `bool` | `true` 开启保活；`false` 关闭（`period_ms` 被忽略） | 无人 |
| 请求 | `period_ms` | `int32` | 保活周期（ms）；`<=0` 也表示关闭。建议 20(50 Hz)/10(100 Hz) | 无人 |
| 响应 | `ok` / `message` | `bool` / `string` | 成败 | 无人 |
| 响应 | `applied_enabled` / `applied_period_ms` | `bool` / `int32` | 实际生效值 | 无人 |

#### `SetPollMode.srv` —— 未实现（❌）

| 段 | 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|---|
| 请求 | `mode` | `uint8` | `0=AUTO`（自适应默认）/`1=FORCE_ON`/`2=FORCE_OFF` | 无人 |
| 请求 | `idle_poll_after_ms` | `int32` | 仅 `AUTO`：多久没指令启动兜底轮询；`0`=不改动，`<0`=恢复默认(50 ms) | 无人 |
| 请求 | `idle_poll_period_ms` | `int32` | 仅 `AUTO`：兜底轮询周期；`0`=不改动，`<0`=恢复默认(10 ms) | 无人 |
| 响应 | `ok` / `message` | `bool` / `string` | 成败 | 无人 |
| 响应 | `applied_mode` / `applied_mode_name` | `uint8` / `string` | 实际生效策略 | 无人 |
| 响应 | `applied_idle_poll_after_ms` / `applied_idle_poll_period_ms` | `int32` / `int32` | 实际生效的 AUTO 参数 | 无人 |

#### `SetZero.srv` —— 未实现（❌）

| 段 | 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|---|
| 请求 | `can_ids` | `uint8[]` | 目标 CAN ID 列表（`joint_name` 非空时忽略）；⚠️ 与 `joint_name` 二选一 | 无人 |
| 请求 | `joint_name` | `string` | 目标关节名（单个） | 无人 |
| 请求 | `confirm` | `bool` | 是否已获操作员确认；`false`（默认）时驱动**拒绝**执行 | 无人 |
| 请求 | `force` | `bool` | 是否在使能态强行写零位（固件会静默忽略，**强烈建议保持 false**） | 无人 |
| 请求 | `settle_ms` | `int32` | 电机间间隔（ms），避免 `ENOBUFS`；`<=0` 用默认（通常 50 ms） | 无人 |
| 请求 | `verify_timeout_ms` | `int32` | 回读验证超时（ms）；`<=0` 用默认（通常 500 ms） | 无人 |
| 响应 | `ok` / `message` | `bool` / `string` | 成败 | 无人 |
| 响应 | `zeroed_count` / `total_count` | `uint32` / `uint32` | 成功写零位电机数 / 总数 | 无人 |
| 响应 | `joints_can_ids` | `uint8[]` | 逐台结果（按请求顺序） | 无人 |
| 响应 | `position_before` / `position_after` | `float64[]` / `float64[]` | 写前 / 写后回读的 `mechPos`（rad） | 无人 |
| 响应 | `verified` | `bool[]` | 逐台是否验证通过（`|position_after| < 阈值`） | 无人 |
| 响应 | `failed_joints` | `string[]` | 验证失败的关节名（⚠️ 常见原因是**总线争用**） | 无人 |

#### `WriteParam.srv` —— 未实现（❌）

驱动层**硬编码拒绝**的参数（无论怎么传）：`0x7006 iq_ref`、`0x700B limit_torque`。
运行中（`Phase::RUNNING`）仅允许写白名单：`0x7016 loc_ref` / `0x7017 limit_spd` /
`0x7018 limit_cur`。

| 段 | 字段 | 类型 | 含义 | 填 / 读 |
|---|---|---|---|---|
| 请求 | `can_id` / `joint_name` | `uint8` / `string` | 目标（`joint_name` 非空时优先按名解析） | 无人 |
| 请求 | `param_index` | `uint16` | 参数地址，如 `0x7017` | 无人 |
| 请求 | `type` | `uint8` | 写入值的解释方式：`0=u8 1=u16 2=u32 3=f32` | 无人 |
| 请求 | `value_f32` / `value_i64` | `float64` / `int64` | 写入值（`type=3` 用 `value_f32`，其余用 `value_i64`） | 无人 |
| 请求 | `save_to_flash` | `bool` | 是否随写发类型 22 保存帧（持久化，⚠️ 有闪存寿命） | 无人 |
| 请求 | `allow_safety_critical` | `bool` | 是否放行写安全关键参数（当前指 `0x7018 limit_cur`）；置 true 会打 WARN | 无人 |
| 请求 | `timeout_ms` | `int32` | 超时（ms）；`<=0` 用驱动默认 | 无人 |
| 响应 | `ok` / `message` | `bool` / `string` | 成败 | 无人 |
| 响应 | `written` | `bool` | 参数是否真的被写入（未被拒绝） | 无人 |
| 响应 | `saved_to_flash` | `bool` | 是否发送了类型 22 保存帧 | 无人 |
| 响应 | `verified` / `readback_value` | `bool` / `float64` | 回读校验结果（仅 `ok=true` 有意义） | 无人 |
| 响应 | `reject_reason` | `string` | 拒绝分类：`""`/`DENIED_HW`/`DENIED_RUNNING`/`DENIED_SAFETY`/`TIMEOUT`/`BAD_TYPE` | 无人 |

---

# 2. 信息流动

> 本节回答两件事：① 这些接口在真实工作流里怎么流；② **到底哪些被用了、哪些是死定义**。
> 所有结论均以工作区源码引用（`文件:行号`）为准，本包自身不注册任何接口。

## 2.1 接口总表（本包定义 → 工作区真实使用点）

| 接口 | 类型 | 谁发布/提供 | 谁订阅/调用 | 状态 |
|---|---|---|---|---|
| `/lite_bridge/motion_command` | `MotionCommand` | 外部数据源（遥操 / MoveIt / 脚本…） | `lite_bridge`（`bridge_node.cpp:112` 订阅，`:481` 处理） | ✅ 现行主入口 |
| `/tracking_controller/command` | `JointCommand` | `lite_bridge`（`bridge_node.cpp:135`，默认 `mit_command_topic`） | `lite_controller`（`tracking_controller.cpp:102`）；`motor_monitor.py:260` | ✅ 现行（MIT） |
| `/csp_tracking_controller/command` | `JointCommand` | `lite_bridge`（`bridge_node.cpp:133`，launch 注入 `csp_command_topic`） | `lite_controller`（`csp_controllers.cpp:260`）；`motor_monitor.py` | ✅ 现行（CSP） |
| `/safety_status` | `SafetyStatus` | `lite_driver`（`lite_driver_system.cpp:1030`，reliable + transient_local） | `lite_bridge`（`bridge_node.cpp:120` 同 QoS 订阅） | ✅ 现行 |
| `/lite_bridge/source_status` | `SourceStatus` | `lite_bridge`（`bridge_node.cpp:141`，transient_local） | 诊断工具 / rqt | ✅ 现行（发布，无内部订阅者） |
| `/lite_bridge/set_mode` | `SetMode` | `lite_bridge`（`bridge_node.cpp:150`） | 操作员 / 上层 | ✅ 现行：**唯一模式入口** |
| `/lite_bridge/get_status` | `GetBridgeStatus` | `lite_bridge`（`bridge_node.cpp:156`） | 操作员 / 上层 | ✅ 现行：全景回读 |
| `/lite_bridge/set_source` | `SetSource` | `lite_bridge`（`bridge_node.cpp:169`） | 操作员 / 上层 | ✅ 现行：源控制 |
| `/lite_bridge/set_active_source` | `SetActiveSource` | `lite_bridge`（`bridge_node.cpp:176`） | 老脚本 | ✅ 注册，但**兼容别名**（见 §2.4） |
| `/lite_bridge/csp_command` → `/<arm>/csp_command` | `CspCommand` | 外部（整机直控）→ 桥转发 | 桥订阅（`:621`）；**转发目标无订阅者** | ⚠️ **端到端死路** |
| `~/standby`、`~/clear_fault` | **`std_srvs/Trigger`** | `lite_bridge`（`:162`、`:183`） | 操作员 | ✅ 现行，但**类型不属于本包** |
| `/<arm>/set_enabled` | **`std_srvs/SetBool`** | `lite_driver`（`lite_driver_system.cpp:957`） | `lite_bridge`（`:203` 建客户端） | ✅ 现行，但**类型不属于本包** |
| `MotorState`、`BusStatus`、`CollisionEvent` | msg | **无人** | **无人** | ❌ 全工作区零引用 |
| `ClearFault` / `CommandCspPosition` / `ConfigureCsp` / `GetMotorState` / `ReadParam` / `ResetCollision` / `ScanBus` / `SetKeepalive` / `SetPollMode` / `SetZero` / `WriteParam` | srv | **无人** | **无人** | ❌ 全工作区零引用 |
| `SetControlMode` / `SetOperatingMode` / `SetRunMode` | srv | **无人** | **无人** | ❌ 残留注释引用 |

## 2.2 消息流动（ASCII）

```
                    ┌──────────────────────────────────────────────┐
外部数据源           │  MotionCommand                                │
(遥操/MoveIt/脚本)   │  source, mode, joint_names,                   │
        │            │  position/velocity/effort/kp/kd, timeout_ms   │
        └───────────▶│  → /lite_bridge/motion_command                │
                     └───────────────────┬──────────────────────────┘
                                         ▼  桥：仲裁 + 归一化(I5 全量) + 协议一致性
                     ┌──────────────────────────────────────────────┐
                     │  JointCommand                                 │
                     │  joint_names + position/velocity/effort/      │
                     │  stiffness/damping（定长全量，顺序即契约）      │
                     └──────┬───────────────────────────┬───────────┘
                            ▼ /tracking_controller/command ▼ /csp_tracking_controller/command
                     ┌──────────────────────────────────────────────┐
                     │  lite_controller（订阅 → 写 command interfaces）│
                     └──────────────────────────────────────────────┘

 上行：
   lite_driver ──SafetyStatus──▶ /safety_status ──▶ lite_bridge（非 OK 自动降级）
   lite_bridge ──SourceStatus──▶ /lite_bridge/source_status ──▶ 诊断/可视化
   （关节实测走 ros2_control state interfaces → joint_state_broadcaster，
     不经本包任何消息：那是 sensor_msgs/JointState）

 旁路（半死）：
   外部 ──CspCommand──▶ /lite_bridge/csp_command ──桥转发──▶ /<arm>/csp_command ──▶ ✗ 无人订阅
```

## 2.3 服务流动与谁注册

```
操作员/上层
   │  SetMode {protocol, mode, force}
   ├────────────────────────────▶ /lite_bridge/set_mode   → controller_manager/switch_controller
   │  SetSource {source, mode, hold_ms}
   ├────────────────────────────▶ /lite_bridge/set_source  → SourceArbiter 人工干预
   │  SetActiveSource {source}
   ├────────────────────────────▶ /lite_bridge/set_active_source → arbiter_->setManualOverride()（仅 LOCK/AUTO）
   │  GetBridgeStatus {}
   └────────────────────────────▶ /lite_bridge/get_status   → 全景回读（不改状态）

（standby / clear_fault 同属桥，但类型是 std_srvs/Trigger，不在本包）
```

## 2.4 ⚠️ 核心：**实际使用的** vs **定义了但当前无人使用的**

判断方法：在全工作区对每个类型名做源码检索（`.cpp/.hpp/.py/.yaml/.xml`），
排除本包自身，再剔除**纯注释**提及。下表的「证据」列即可复核。

### ✅ 现行有效的（4 srv + 4 msg）

| 类型 | 证据（真实代码引用） | 说明 |
|---|---|---|
| `MotionCommand` | `bridge_node.cpp:112` 订阅、`:481` 处理、`:537` 读 `MODE_MIT` | 数据源唯一契约 |
| `JointCommand` | `bridge_node.cpp:133,135` 发布；`tracking_controller.cpp:102`、`csp_controllers.cpp:260` 订阅；`motor_monitor.py:260` | 桥→控制器 |
| `SafetyStatus` | `lite_driver_system.cpp:1030` 发布；`bridge_node.cpp:120` 订阅、`:22~51` 一批 `static_assert` 对齐常量 | 驱动→桥 |
| `SourceStatus` | `bridge_node.cpp:141` 发布、`:864` 填充 | 桥→诊断 |
| `SetMode` | `bridge_node.cpp:150` 注册；`mode_table.hpp:53,226` 取值对齐 | 唯一模式入口 |
| `GetBridgeStatus` | `bridge_node.cpp:156` 注册、`:1617` 处理 | 全景回读 |
| `SetSource` | `bridge_node.cpp:169` 注册、`:1454` 处理 | 源控制现行入口 |
| `SetActiveSource` | `bridge_node.cpp:176` 注册、`:1567` 处理 | **兼容别名**；实现直接调 `setManualOverride(source)`，即「空=解除 / 非空=LOCK」，**没有 HANDOVER/PREEMPT** |

### ⚠️ 定义了、端到端是死路的

| 类型 | 现状 | 证据 |
|---|---|---|
| `CspCommand` | 桥**确实**订阅 `/lite_bridge/csp_command` 并转发到 `/<arm>/csp_command`，但**工作区内无任何节点订阅后者** → 消息最终被丢弃。官方 CSP 入口只剩 `motion_command`。 | `bridge_node.cpp:587`（建转发 publisher）、`:621`（订阅）、`:607-612` 注释明说「这条链路当前是死路」、`:626-630` 启动 WARN。`lite_driver` 只有 1 个服务（`set_enabled`）、0 个订阅（`lite_driver_system.cpp:957`） |

> 📌 `CspCommand` 的**语义与 `JointCommand` 相反**：它是**稀疏**的（只写列出的关节），
> 因此**不受**桥的 I5 完整性校验约束；`JointCommand` 是**定长全量**的。将来若恢复该通路，
> 实现侧必须真正保证「只写列出的关节」，否则会重演「未列出的关节奔向零点」。

### ❌ 定义了但当前无人使用（dead / legacy）

| 类型 | 类别 | 证据 / 替代路径 |
|---|---|---|
| `MotorState` | 遗留 msg | 全工作区（除本包）**零引用**。原计划把下层 `MotorInstance::state()` 暴露到 ROS；实际诊断靠 `sensor_msgs/JointState` + `/safety_status` + `motor_monitor` |
| `BusStatus` | 遗留 msg | **零引用**。总线健康改由 `/safety_status` 的 `flags`（含 `BUS_OFF`）+ 驱动日志承担 |
| `CollisionEvent` | 遗留 msg | **零引用**。碰撞检测**从未实现**（`collision_enabled` 是空开关） |
| `SetRunMode` | 遗留 srv | 仅出现在**注释**里：`lite_controller/config/controllers.yaml:207,211,215`；无任何 `create_service`。原属已删除的 `mode_manager`，被 `SetMode` 取代 |
| `SetControlMode` | 已取代 srv | 仅出现在**注释**里：`bridge_node.cpp:146` 说明该服务已删、`command_normalizer.hpp:45` 提到取值对齐；无注册。文件头亦标注「已被 SetMode.srv 取代」 |
| `SetOperatingMode` | 已取代 srv | **零引用**（连注释都无）。文件头标注「已被 SetMode.srv 取代」；描述的是从未实现的四态机 |
| `ConfigureCsp` | 未实现 srv | **零引用**。文件头标注「未实现」。真实 CSP 参数路径：URDF `limit_spd` / `acc_rad` 由驱动进入 CSP 时写固件 |
| `CommandCspPosition` | 未实现 srv | **零引用**。文件头标注「未实现」 |
| `GetMotorState` | 未实现 srv | **零引用**。文件头标注「未实现」 |
| `ResetCollision` | 未实现 srv | **零引用**。文件头标注「未实现」 |
| `ClearFault` | 未实现 srv | **零引用**（注意：桥有一个**同名不同型**的 `/lite_bridge/clear_fault`，类型是 `std_srvs/Trigger`）。文件头标注「未实现」 |
| `SetKeepalive` | 未实现 srv | **零引用**。文件头标注「未实现」 |
| `SetPollMode` | 未实现 srv | **零引用**。文件头标注「未实现」 |
| `ReadParam` | 未实现 srv | **零引用**。文件头标注「未实现」 |
| `WriteParam` | 未实现 srv | **零引用**。文件头标注「未实现」 |
| `SetZero` | 未实现 srv | **零引用**。真实归零路径是 CLI 工具 `ros2 run lite_driver set_zero`（`lite_driver/src/tools/`） |
| `ScanBus` | 未实现 srv | **零引用**。真实扫描路径是 CLI 工具 `ros2 run lite_driver robstride_discover` |

> ⚠️ **别被名字骗了**：`ClearFault.srv`（本包，未实现）与 `/lite_bridge/clear_fault`
> （`std_srvs/Trigger`，现行）**同名不同型**。前者调用会超时，后者才是清除仲裁 `FAULT`
> 的唯一出口。

## 2.5 端到端时序（以一条 `MotionCommand` 为例）

| 步 | 发生什么 | 用到本包哪个字段 |
|---|---|---|
| ① | 数据源发布 `MotionCommand` 到 `/lite_bridge/motion_command` | `source` / `mode` / 五个数组 / `joint_names` |
| ② | 桥 `reportCommand(source)` 记账 | `source` |
| ③ | 桥 `allowsCommand(source)` 授权校验（不变量 I2） | `source` |
| ④ | 桥 `normalize()`：长度、模式与字段匹配、有限性、**全量覆盖（I5）** | `joint_names` / `position` / `velocity` / `effort` / `kp` / `kd` / `mode` |
| ⑤ | 协议一致性：`msg.mode` 必须等于桥当前协议 | `mode`（`MODE_CSP`/`MODE_MIT`） |
| ⑥ | 桥组装**定长全量** `JointCommand` 发到控制器命令话题 | `joint_names` + 控制器声明的那几个数组 |
| ⑦ | 控制器 `update()` 校验 `joint_names` 与自身 `joints` 完全一致 → 写接口 | `joint_names` |
| ⑧ | 驱动按协议编码 CAN 帧 | 不经本包 |
| ⑨ | 驱动回读应答 → 发布 `/safety_status`（变化时） | `SafetyStatus` |

> ⚠️ `MotionCommand.timeout_ms` **字段定义了但桥不读**：桥的超时来自**每源启动参数**
> `source_timeouts_ms`（映射见 `bridge_node.cpp:464`，`default_timeout_ms` 默认 500.0，
> 见 `:254`）。`grep '->timeout_ms'` 在 `lite_bridge/lite_controller/lite_driver` 里
> **查无此用法**。见 §5.2。

## 2.6 本包不知道什么

- **不知道话题名**：`.msg`/`.srv` 只定义字段，话题/服务名由使用方代码给出
  （如 `~/motion_command`、`/tracking_controller/command`）。
- **不知道 QoS**：`SafetyStatus` 的 `transient_local`、`SourceStatus` 的 `transient_local`、
  命令话题的 `reliable` 都由注册方代码决定，不写在本包。
- **不知道默认值/频率/校验规则**：`SetMode.protocol=255` 的 KEEP 语义、超时、I5、
  钳位、模式迁移守卫，全部在 `lite_bridge` / `lite_driver` 源码里。
- **不知道谁在用**：本包无运行期实体，删掉一个未使用类型**不会**有任何运行期报错
  （但删掉在用的类型会让下游**编译失败**）。判断生死只能靠 §2.4 的检索。

---

# 3. 原理说明

## 3.1 rosidl 生成机制与「跨进程编译期契约」

本包只有文本定义，`colcon build --packages-select robstride_msgs` 时由
`rosidl_generate_interfaces()` 触发生成流水线：

```
msg/*.msg srv/*.srv
   │  ① rosidl_adapter：文本 → .idl
   │  ② rosidl_generator_c / _cpp / _py：生成 C / C++ / Python 结构体与类型支持库
   │  ③ rosidl_typesupport_*：生成 FastRTPS 等中间件的序列化/反序列化
   │  ④ rosidl_generator_traits / introspection：类型名、字段名反射
   ▼
install/robstride_msgs/{include,lib,share}/...
   → 下游 #include "robstride_msgs/msg/motion_command.hpp" 即可收发
```

**为什么叫「跨进程编译期契约」**：

- 生成的 C++ 头 / Python 模块是**独立进程各自编译**进去的；
- 消息在 DDS 上按**类型名 + 字段布局**做匹配。类型名相同但字段不同，节点**能发现彼此
  但发不出/收不到**（`ros2 topic info` 会显示类型不一致），或按中间件策略被丢弃；
- 因此**字段/类型/常量**一旦定义就是**二进制级约定**。改一个字段名，所有下游
  **编译失败** —— 这是**保护**，把「运行期静默错位」变成「编译期硬错误」。

> 📌 本工作区刻意利用这一点做了**常量对齐守护**：`lite_bridge/src/bridge_node.cpp:22-51`
> 用一批 `static_assert` 把 `safety_labels.hpp` 的常量与 `SafetyStatus.msg` 的位定义
> 绑死 —— 本包改了 `FLAG_*` 的值，**桥立即编译失败**。同理 `test_mode_table.cpp:77`
> 校验模式取值与 `SetMode.srv` 一致。
> 这是「契约包」最该被使用的方式：**用编译期断言把散落的常量口径钉在一起**。

**代价**：每次改接口都要重建本包 + 所有下游，并重开终端 `source install/setup.bash`。
收益：不可能出现「A 发 16 个关节、B 以为 14 个」这类只在真机上才暴露的错位。

## 3.2 两种关节语义：**定长全量** vs **稀疏**

本包有两类「关节命令」消息，语义**刻意相反**，混用是最危险的错误来源：

| | `JointCommand` | `CspCommand` |
|---|---|---|
| 关节语义 | **定长全量**：下游对**每一个**关节都写目标 | **稀疏**：只写 `joint_names` 里列出的关节 |
| 长度规则 | 控制器声明了哪个接口，该数组就必须与 `joint_names` **等长** | `positions` 必须与 `joint_names` 等长 |
| 未列出的关节 | 不是「不动」，而是**目标 0** ⇒ CSP 下奔向零点 / MIT 下朝零位使劲 | 设计意图是「保持不动」 |
| 是否受 I5 约束 | **是**（桥强制命令覆盖全部 canonical 关节，否则整帧拒绝） | **否**（稀疏语义，不受 I5） |
| 状态 | ✅ 现行 | ⚠️ 转发目标无订阅者，端到端死路 |

> ⚠️ **`MotionCommand` 的注释与桥的**实际**行为矛盾**：`MotionCommand.msg:29-30` 写
> 「允许只列部分关节（未列出的保持不动）」，但桥的 `CommandNormalizer::normalize()`
> 第 ④ 步**强制全量覆盖（I5）**，部分关节**整帧拒绝**。**以桥的源码为准**（见 §5.2）。
> 想只动几个关节，正确做法是把其余关节填成**当前实测值**（从 `/joint_states` 读）。

## 3.3 常量与枚举口径（逐条对照源码）

| 类型 | 常量 | 值 | 现行语义 |
|---|---|---|---|
| `MotionCommand` | `MODE_CSP` / `MODE_MIT` | `0` / `1` | 与桥 `ControlMode` 一致（`bridge_node.cpp:537`） |
| `SourceStatus` | `IDLE/ACTIVE/PREEMPTING/SAFE_HOLD/FAULT` | `0/1/2/3/4` | 仲裁状态机；桥填充 `st.state`（`bridge_node.cpp:866`） |
| `SourceStatus` | `MODE_CSP` / `MODE_MIT` | `0` / `1` | 桥 `st.control_mode = MIT?1:0`（`bridge_node.cpp:868`） |
| `SafetyStatus` | `OK/WARNING/FAULT/CRITICAL` | `0/1/2/3` | `bridge_node.cpp:22-29` 有 `static_assert` 对齐 |
| `SafetyStatus` | `FLAG_*` | 见 §3.4 | `bridge_node.cpp:31-51` 有 `static_assert` 对齐 |
| `SetMode` | `PROTOCOL_MIT` / `PROTOCOL_CSP` / `PROTOCOL_KEEP` | `0` / `1` / `255` | KEEP = 沿用当前协议，由桥补全 |
| `SetSource` | `MODE_AUTO/LOCK/HANDOVER/PREEMPT` | `0/1/2/3` | 现行源控制入口 |
| `SetRunMode`（遗留） | `ZERO_TORQUE/HOLD/TRACKING` | `0/1/2` | 与现行 `SetMode` 的 MIT 组一致（但本服务无人注册） |
| `SetRunMode`（遗留） | `CSP_MONITOR/CSP_HOLD/CSP_TRACKING/CSP_RESERVED` | `5/6/7/8` | 与现行 `SetMode` 的 CSP 组一致；`8` 从未在 `SetMode.srv` 里定义 |
| `SetControlMode`（已取代） | `MODE_CSP` / `MODE_MIT` | `0` / `1` | ⚠️ 与 `MotionCommand` **恰好同值**（都是 CSP=0/MIT=1），但**语义不同**：这里是「切协议」，`MotionCommand` 是「本条命令声明的协议」。`SetMode.srv` 的 `PROTOCOL_*` 反而把 MIT 放 0、CSP 放 1。**务必逐类型核对，不要跨类型套用** |

> ⚠️ **`SetRunMode.srv` 的 `8 = CSP_RESERVED` 只存在于这个已废弃文件里**；
> 现行 `SetMode.srv` **没有** `CSP_RESERVED` 常量，其合法值为 `0/1/2` 与 `5/6/7`。
> 上层不要引用 `SetRunMode` 的常量。

## 3.4 为什么故障用**话题**而不是服务

`SafetyStatus.msg` 头部写清了理由（原文要点）：

- **故障是事件，不是查询**。服务是请求—应答，订阅者无法被动获知故障；而安全逻辑
  （桥的「非 OK 即降级」）必须在**故障发生的当拍**动起来，不能等上层想起来查。
- **必须是 `TRANSIENT_LOCAL`**：迟加入的工具（rqt、`ros2 topic echo`、后启动的桥）能拿到
  **最后一次**故障状态；若用 VOLATILE，按「变化时才发布」的设计，它们将**永远看不到**
  已经发生的故障 —— 对安全通道不可接受。

发布约定（`.msg` 里写明的 4 条，驱动侧实现必须遵守）：

1. **变化时才发布**（`level` 或 `flags` 变化），避免 100 Hz 刷屏；
2. 每次 `on_activate` 重置 `flags` 并**强制发一次 OK**；
3. 故障标志**每周期从当前观测重建**，不累积历史（唯一例外：`FLAG_BUS_OFF`，无法自愈）；
4. `on_configure` 打开总线失败时**也要发**（`CRITICAL + FLAG_BUS_OFF`）。

`SafetyStatus` 的安全等级与故障位定义：

| flag | 值（等价 `1<<N`） | 含义 |
|---|---|---|
| `FLAG_BUS_OFF` | 1（`1<<0`） | CAN 链路 bus-off（粘性，需 configure 往返） |
| `FLAG_RX_TIMEOUT` | 2（`1<<1`） | 电机状态超过期限未更新 |
| `FLAG_TX_QUEUE_OVERRUN` | 4（`1<<2`） | 发送环或内核队列满 |
| `FLAG_MOTOR_FAULT` | 8（`1<<3`） | 电机固件报出故障 |
| `FLAG_TEMPERATURE_LIMIT` | 16（`1<<4`） | 电机过温 |
| `FLAG_INVALID_FRAME` | 32（`1<<5`） | 总线上出现无法解码的帧 |
| `FLAG_SERVO_DROP` | 65536（`1<<16`） | 掉出伺服态（能读不能控且不报错） |
| `FLAG_POSITION_CLAMPED` | 131072（`1<<17`） | 位置指令被量程钳位 |
| `FLAG_ESTOP` | 262144（`1<<18`） | 全局急停（粘性） |

> `.msg` 注释说明：低 6 位是与上游 `bar_msgs/SafetyStatus` 对齐的**跨插件通用词汇表**；
> 高 16 位留给具体驱动，添加时无需改本消息版本。IDL 只接受整数字面量，故写成十进制。

> ⚠️ `SafetyStatus.message` **允许为空**：拼字符串是非实时操作，不应在 RT 路径上做。
> 所以 `lite_driver` 发布时**刻意留空**该字段，由桥在**非实时路径**上解码 `flags` 成可读
> 文本（`lite_bridge/include/lite_bridge/safety_labels.hpp`）。**不要指望从
> `/safety_status` 的 `message` 直接读到原因**。

## 3.5 历史设计的边界：那个「从未实现的四态机」

14 个 srv 中有 11 个的文件头写着同一段警示（原文要点）：

> 本定义描述的是一套**规划过但从未实现**的驱动设计（`robstride_hardware`：带
> `DISABLED / COMMS_ONLY / ENABLED / RUNNING` 四态机 + 运行期 `MotionMode` 切换）。
> 现行驱动 `lite_driver` **刻意删掉了**那个四态机：
> - 使能 → 由硬件生命周期决定，运行期用 `/<arm>/set_enabled`（`std_srvs/SetBool`）；
> - 协议 → 由启动参数 `control_mode:=mit|csp` 决定，运行期**不可切**；
> - 模式 → 由 `lite_bridge` 的 `/lite_bridge/set_mode`（`SetMode.srv`）决定。

**保留价值**：这些文件的注释记录了当时的安全推理（例如 `WriteParam.srv` 记录的
「`0x7006 iq_ref` 会绕过所有力矩钳位」「`0x700B limit_torque` 手册警告不得随意更改」、
`SetOperatingMode.srv` 记录的「降到 COMMS_ONLY 前先发停止帧」），对理解固件行为有参考
价值。**但它们不是可调用的接口** —— 调用会超时。

> ⚠️ **「能编译」不等于「能用」**：这 11 个服务会正常生成 C++/Python 绑定、能构造请求、
> `ros2 service call` 也会发出去，**只是永远没有应答**，最终超时。排查时不要被
> 「接口在、类型对」误导。

## 3.6 `MotorState` / `BusStatus` / `CollisionEvent` 为什么被留下

三者都是**规划期**的「更细粒度状态上报」设计：

- `MotorState`：比 `sensor_msgs/JointState` 更细（温度、`fault_bits`、`mode_state`、
  `has_target`、`target_position`…），原意是把下层 `MotorInstance::state()` 暴露到 ROS；
- `BusStatus`：一条 CAN 总线的汇总（收发计数、`bus_open`/`bus_off`、逐关节 `phases`）；
- `CollisionEvent`：CSP 下基于「目标−实际」偏差的自适应碰撞/堵转检测事件。

现行实现**没有采用**这三条通路：状态走 `sensor_msgs/JointState` + `/safety_status` +
`motor_monitor`，碰撞检测**从未实现**（`collision_enabled` 在 URDF 里存在但驱动不读）。
包内注释保留了 `MotorState.mode_state` 等**踩坑记录**，有参考价值，但消息本身**零引用**。

> 📌 `MotorState.mode_state` 的注释记录了一个隐蔽故障模式：电机内部复位后 `mode_state`
> 掉成 `Reset(0)`，它**照常应答读参数**（能读）、却**静默忽略 `loc_ref`**（不能控）、
> 且 `faultSta` 常为 0（不报错）。`SafetyStatus.FLAG_SERVO_DROP` 就是为这类故障单列的位。
> 这条经验值得保留，即使消息本身不用。

---

# 4. 启动命令

> **所有命令都在 `<工作空间根>` 执行**（本层有 `src/` `build/` `install/`）。
> 本包无节点、无 launch、无参数 —— 本节只讲**构建**与**用工具验证接口**。

## 4.1 环境四件事

每个新终端先做一次：

```bash
cd <工作空间根>
export ROS_HOME="$PWD/roslog" && mkdir -p "$ROS_HOME"   # 不设可能静默退出
export ROS_DOMAIN_ID=<n>                                # 多机必须隔离域
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

> 📌 `ROS_DOMAIN_ID` 用于把本机与同域里的另一台机器隔开。本包本身只是类型定义，
> 不受域影响；但 `ros2 interface show` 之外的实跑示例会与其他节点交互，故一并约定。

## 4.2 构建

```bash
cd <工作空间根>
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robstride_msgs
source install/setup.bash
```

期望：构建成功，`install/robstride_msgs/` 下出现 `include/`、`lib/`、`share/`。
`share/robstride_msgs/msg/` 与 `srv/` 里应能找到全部 8 + 18 个 `.msg`/`.srv`。

只重建本包**不会**更新下游包编译进去的旧结构体 —— 改了字段后还要
`colcon build --packages-select lite_driver lite_controller lite_bridge lite_bringup`
（或直接 `colcon build`）。

## 4.3 验证接口（`ros2 interface show`）

```bash
cd <工作空间根>
source install/setup.bash

# ① 列出本包所有接口
ros2 interface list | grep robstride_msgs

# ② 逐个看定义（示例）
ros2 interface show robstride_msgs/msg/MotionCommand
ros2 interface show robstride_msgs/msg/JointCommand
ros2 interface show robstride_msgs/msg/SafetyStatus
ros2 interface show robstride_msgs/msg/SourceStatus
ros2 interface show robstride_msgs/msg/CspCommand
ros2 interface show robstride_msgs/srv/SetMode
ros2 interface show robstride_msgs/srv/GetBridgeStatus
ros2 interface show robstride_msgs/srv/SetSource
ros2 interface show robstride_msgs/srv/SetActiveSource

# ③ 校验类型名（不构造节点，只看契约）
ros2 interface proto robstride_msgs/msg/MotionCommand
```

**期望 / 判读**：

| 现象 | 含义 |
|---|---|
| `ros2 interface list` 出现 26 行 `robstride_msgs/{msg,srv}/...` | ✅ 接口已生成 |
| 命令报 `The interface robstride_msgs/msg/X does not exist` | 本包没构建 / 终端没 `source install/setup.bash` |
| `ros2 interface list` 里**没有** `GetControlMode.srv` | ✅ 正常 —— 该文件**不存在**（已删除，别照旧文档找） |

## 4.4 实跑示例：现行接口长什么样

本包不提供节点，以下示例用于在**桥运行中**验证「谁在用」：

```bash
cd <工作空间根>
source install/setup.bash

# 桥注册了哪些本包的服务（这是「现行有效」的直接证据）
ros2 service list | grep lite_bridge
#   期望：/lite_bridge/set_active_source /lite_bridge/set_mode
#         /lite_bridge/set_source /lite_bridge/get_status
#         /lite_bridge/standby /lite_bridge/clear_fault（后两个是 std_srvs/Trigger）

# 消息与控制器命令话题
ros2 topic list | grep -E 'motion_command|source_status|safety_status|/command$'
ros2 topic info /lite_bridge/motion_command --verbose   # 看类型与发布者

# 全景回读（现行）
ros2 service call /lite_bridge/get_status robstride_msgs/srv/GetBridgeStatus "{}"

# 唯一模式入口（现行）
ros2 service call /lite_bridge/set_mode robstride_msgs/srv/SetMode \
    "{protocol: 255, mode: 1}"        # 255 = 沿用当前协议；1 = MIT HOLD

# 源控制（现行）
ros2 service call /lite_bridge/set_source robstride_msgs/srv/SetSource \
    "{source: 'moveit', mode: 1, hold_ms: 0.0}"   # mode 1 = LOCK

# 兼容别名（现行但语义窄：只等价 LOCK / AUTO）
ros2 service call /lite_bridge/set_active_source robstride_msgs/srv/SetActiveSource \
    "{source: 'moveit'}"
```

> ⚠️ 上述 `set_mode` / `set_source` 是**同步**服务，会阻塞到切换完成（最长约 10~15 s）。
> 别用「短超时」发起。

## 4.5 排查表

| 现象 | 根因 | 处理 |
|---|---|---|
| 下游编译报 `robstride_msgs/msg/xxx.hpp: No such file` | 本包没先构建，或字段被删/改名 | `colcon build --packages-select robstride_msgs` 后再建下游 |
| 改了 `.msg` 但 `ros2 interface show` 还是旧内容 | 终端没重新 `source install/setup.bash`，或没重建 | 重建本包 + 重开终端 source |
| `ros2 service call robstride_msgs/srv/ConfigureCsp ...` 一直超时 | 该服务**未实现**（本包 11 个未实现 srv 之一） | 别用；CSP 参数走 URDF `limit_spd`/`acc_rad` |
| 按旧 README 找 `GetControlMode.srv` 找不到 | 该服务已删除 | 用 `SetMode` / `GetBridgeStatus` |
| 往 `/lite_bridge/csp_command` 发 `CspCommand` 没反应、电机不动 | 转发目标 `/<arm>/csp_command` **无订阅者**（死路） | 改用 `/lite_bridge/motion_command` |
| `ros2 service call /lite_bridge/clear_fault robstride_msgs/srv/ClearFault ...` 类型报错 | 桥的 `clear_fault` 是 **`std_srvs/Trigger`**，不是本包 `ClearFault` | 用 `std_srvs/srv/Trigger "{}"` |
| 少几个 `joint_names` 就被整帧拒绝 | 桥强制 I5 全量覆盖 | 把其余关节填成当前实测值 |
| 构建报找不到 `catkin_pkg` | CMake 选中了 `~/.local` 的 python | CMakeLists 已钉 `/usr/bin/python3`；确认它存在且装有 `python3-catkin-pkg` |

---

# 5. 更新说明

> 信息源：`src/README.md` §5、`src/架构总览.md`，以及各接口文件头部的
> 「已取代 / 未实现」标注。只保留**与本包相关**的条目。
> 本包为**纯接口描述层**，没有独立版本号轨迹；下面的脉络来自接口收敛相关的变更记录。

## 5.1 演进脉络

| # | 主题 | 与本包相关的改动 | 来源 |
|---|---|---|---|
| 1 | **接口收敛（CSP 通路 + 桥成为唯一模式入口）** | **新增** `SetMode.srv`、`GetBridgeStatus.srv`、`SetSource.srv`；**删除** 4 个死服务 `Enable.srv` / `Disable.srv` / `GetControlMode.srv` / `SetMotionMode.srv`；`SetControlMode.srv` / `SetOperatingMode.srv` 标注**已被取代**；其余 11 个 srv 逐个标注**未实现**并说明真实替代路径；`CspCommand.msg` 标注**当前无订阅者** | `.push_repo/CHANGELOG_csp_path_bridge_mode_entry.md` §6（第 230-244 行） |
| 2 | **`SetMode` 语义改为同步** | 响应带回读 + 控制器加载状态 + `restart_required` / `required_launch_args`。同一文件明确：模式入口原先散在三处（`mode_manager/set_mode`、`lite_bridge/set_control_mode`、`lite_bridge/set_operating_mode`），后两个是**死代码** | `.push_repo/CHANGELOG_csp_path_bridge_mode_entry.md` §3（第 96-127 行） |
| 3 | **`SetSource` 新增 HANDOVER / PREEMPT** | 此前只有 `~/set_active_source`（硬锁），「让 teleop 接管一下、一松手就还给 moveit」做不到；`SetActiveSource` 降级为**兼容别名** | `SetSource.srv` 头注释；`.push_repo/CHANGELOG_csp_path_bridge_mode_entry.md` §3 表（第 105-106 行） |
| 4 | **安全不变量 I5 落到接口语义** | `JointCommand.position` 是**定长全量**数组，未列出的关节在下游是**目标 0**；`MotionCommand` 由「允许部分关节」改为「桥强制全量、否则整帧拒绝」 | `.push_repo/CHANGELOG_csp_path_bridge_mode_entry.md` §4（第 131-171 行） |
| 5 | **`SafetyStatus` 常量与桥对齐** | 新增/稳定 `FLAG_SERVO_DROP`、`FLAG_POSITION_CLAMPED`、`FLAG_ESTOP` 等私有位；桥用 `static_assert` 与 `safety_labels.hpp` 对齐，**任何一侧改动会编译失败** | `.push_repo/CHANGELOG_gripper_fault_diag_calibration.md` 第 134-140 行 |
| 6 | **文档「两根轴」订正** | 明确「协议」与「运行模式」是两根正交轴；`SetMode.srv` 的 `protocol` / `mode` 两个字段即这两根轴 | `.push_repo/CHANGELOG_docs_two_axes.md` |

> 📌 第 1 条**删除了 4 个服务定义**、并把 13 个服务降级为「已取代 / 未实现」。
> 读更早的文档（包括本包旧 README）时请注意：它可能仍在描述这些**已不存在或不可调用**
> 的接口。

## 5.2 仍然存在的已知问题（仅本包范围）

| 问题 | 影响 | 依据 |
|---|---|---|
| **`MotionCommand.timeout_ms` 定义了但无人读** | 消息里写「0 = 用状态机配置的默认值」，但桥**从不读 `msg->timeout_ms`**；超时完全由每源启动参数 `source_timeouts_ms`（缺省 `default_timeout_ms=500.0`）决定。依赖该字段的数据源会得到**与预期不同**的超时 | `MotionCommand.msg:48-54`；`bridge_node.cpp:464,254`；全工作区对 `->timeout_ms` 无命中 |
| **`MotionCommand.msg` 注释与桥行为矛盾** | `.msg:29` 写「允许只列部分关节（未列出的保持不动）」，实际桥的 I5 **整帧拒绝**部分关节。按注释写的数据源会被拒 | `MotionCommand.msg:28-30` vs `bridge_node.cpp:481-560` / I5 |
| **`JointCommand.msg` 内部注释自相矛盾** | `stiffness` 行注释说「`mit_kp_max` **未实现**」，`damping` 行注释却说「驱动会按 `mit_kd_max` 强制钳位」。实际驱动按**型号协议量程** `limits.kp_max` / `limits.kd_max` 钳位（`protocol.hpp:280-281`），**没有**名为 `mit_kp_max`/`mit_kd_max` 的参数 | `JointCommand.msg:47-48`；`lite_driver/include/lite_driver/protocol.hpp:43-44,280-281` |
| **`SafetyStatus.msg` 的 `source` 示例名与实现不符** | 注释举例 `"robstride/can0"`，驱动实际发 `"lite_driver/<ifname>"` | `SafetyStatus.msg:41`；`lite_driver_system.cpp:987,1591` |
| **11 个 srv 会被误当成可用** | 能编译、能构造、`ros2 service call` 能发，但**永不应答**，只能超时。文件头虽有「未实现」大字警示，调用方仍可能照名字用 | 各 srv 头部；全工作区零引用 |
| **`package.xml` 描述与实物不符** | `<description>` 提到 `GetControlMode`（**文件不存在**）、`robstride_hardware`（**包不存在**），且未提及现行为主的 `SetMode` 等 | `package.xml:6-19`；`robstride_msgs/srv/` 无 `GetControlMode.srv` |
| **`CspCommand` 是端到端死路** | 桥订阅 `/lite_bridge/csp_command` 并转发到 `/<arm>/csp_command`，但**无任何节点订阅**。保留代码只为兼容外部订阅者 | `bridge_node.cpp:607-612,626-630` |
| **`MotorState` / `BusStatus` / `CollisionEvent` 零引用** | 三个消息占用维护成本却无消费者；`CollisionEvent` 对应的碰撞检测从未实现 | 全工作区检索；`collision_enabled` 为空开关 |
| **`SetActiveSource` 与 `SetSource` 语义重叠** | 前者只是后者的 `LOCK`/`AUTO` 子集，无 `HANDOVER`/`PREEMPT`。两个入口并存容易误用 | `bridge_node.cpp:1567-1585` vs `:1454-1565` |
| **桥的日志文案仍指向旧服务名** | `bridge_node.cpp:543-546` 提示「请先调用 `~/set_control_mode`」，但该服务已删除，现行入口是 `~/set_mode`。纯粹是日志误导 | `bridge_node.cpp:543-546` |

> ⚠️ 上面最后一条虽在桥的源码里，但**根因在本包的接口收敛**（服务改名/删除），
> 故列在此处，供上层按错误提示排查时留意。

## 5.3 测试与回归

本包**没有** `test/` 目录，也没有 `colcon test` 可跑的用例 —— **纯接口描述包本身无行为
可测**。接口的正确性由两类间接手段保证：

| 手段 | 位置 | 覆盖内容 |
|---|---|---|
| **编译期断言** | `lite_bridge/src/bridge_node.cpp:22-51` | 把 `safety_labels.hpp` 的 level / flag 常量与 `SafetyStatus.msg` 绑定；本包改值即编译失败 |
| **编译期断言（模式取值）** | `lite_bridge/test/test_mode_table.cpp:77` | 校验模式取值与 `SetMode.srv` 常量一致 |
| **下游单元测试** | `lite_bridge/test/`、`lite_driver/test/`、`lite_controller/test/` | 消费本包类型的逻辑（I5 归一化、SafetyStatus 标签解码、协议编解码等） |

```bash
cd <工作空间根>
colcon build --packages-select robstride_msgs
# 本包无测试用例；如需回归下游消费者：
colcon test --packages-select lite_bridge lite_driver lite_controller
colcon test-result --all
```

> 📌 改了接口后的**最小验证**不是跑测试，而是：
> ① `colcon build` 整个工作区（**能编过 = 契约没破**）；
> ② `ros2 interface show robstride_msgs/msg/<X>` 确认字段如预期；
> ③ 启动 `lite_bringup`，`ros2 topic info /lite_bridge/motion_command --verbose`
> 确认类型一致、发布/订阅计数正常。
