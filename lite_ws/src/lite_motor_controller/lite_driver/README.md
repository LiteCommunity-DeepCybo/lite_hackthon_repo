# lite_driver —— RobStride（灵足）电机 ros2_control 硬件插件

> `lite_driver` 是本工程**最靠近电机**的一层：一个 `ros2_control`
> `SystemInterface` 硬件插件，走 **SocketCAN 原生帧 + RobStride 私有协议**
> （29 位扩展 CAN ID + 类型码，**不是 CANopen** —— 实测电机不响应 CANopen SDO）。
>
> 它只做四件事：**把 command interface 的值编成 CAN 帧**、**把反馈帧解码成
> state interface**、**在最靠近电机处做最后一道安全防护**（钳位 / NaN / 看门狗 /
> 轮询 / 故障位解码），以及**把 CAN 收发挪出实时线程**。
>
> 它**不负责**：运动规划、逆解、遥操作、多数据源仲裁、运行模式（松劲 / 锁住 /
> 跟随）。**驱动不认识"运行模式"** —— "写什么值"由 `lite_controller` 的控制器
> 决定；"现在听谁的"由 `lite_bridge` 决定。驱动与它们之间**没有编译期依赖**，
> 只通过 `ros2_control` 的接口 + 一条 `/safety_status` 话题耦合。
>
> 本文中 `<工作空间根>` = 你 clone 后含 `src/ build/ install/` 的那一层目录；
> 下同。所有命令都在这一层执行。

**文档导航**

| 你想知道 | 看这里 |
|---|---|
| 这个包是什么、有哪些文件、配置怎么摆 | [§1 简要说明与文件配置](#1-简要说明与文件配置) |
| 数据/指令怎么进出这个包 | [§2 信息流动](#2-信息流动) |
| 协议、整圈偏移、看门狗、钳位、轮询等原理 | [§3 原理说明](#3-原理说明) |
| 从零到跑起来的完整命令 | [§4 启动命令](#4-启动命令) |
| 改过什么、还剩哪些已知问题 | [§5 更新说明](#5-更新说明) |
| MIT / CSP 两种协议的中文入门 | 本目录 [`lite驱动MIT与CSP协议简介.md`](lite驱动MIT与CSP协议简介.md) |
| 跨包分层、两根轴、安全不变量 | 工作空间 `架构总览.md` |

---

# 1. 简要说明与文件配置

## 1.1 这是什么

一个 `pluginlib` 硬件插件：`lite_driver/LiteDriverSystem`（C++ 类
`lite_driver::LiteDriverSystem`）。把它写进 URDF 的 `<ros2_control>` 段并交给
`controller_manager`，你就得到：

- 一条 SocketCAN 总线上的一批 RobStride 电机被**打开、使能、按指令驱动、读取**；
- 每个关节导出 **3 个 state interface** 与 **5 个 command interface**；
- 一个**变化时才发**的总线级安全话题 `/safety_status`；
- 一个运行期使能服务 `/<组件名>/set_enabled`；
- 4 个诊断 / 调试工具（`robstride_discover` / `robstride_ping` / `set_zero` /
  `mit_slider_gui`）。

**两条运控通路**（源码头文件 `ControlMode`）：

| 轴 1：协议 | 帧形态 | 谁算力矩 | 选入方式 |
|---|---|---|---|
| `mit`（默认） | 类型 1 运控帧，`τ = Kp·(p_des−p) + Kd·(v_des−v) + τ_ff` | 主机给增益，电机内部按公式合成 | 默认 |
| `csp` | 写 `loc_ref`(0x7016) | **电机内部的位置环** | URDF 硬件参数 `control_mode=csp`（显式选入） |

> ⚠️ `mit` / `csp` 是**编译期以外的启动参数**，运行期不可切换（手册：电机的
> `run_mode` 运行中不可切换）。要换通路必须停机重启 bringup。
>
> ⚠️ **CSP 没有"松劲"** —— 位置环始终出力，`position` 是**绝对目标**，
> 写 0 = 命令电机奔向零点。**绝不能**把"零力矩"语义配到 CSP。

`lite_driver` 是从 upstream 的 `bar_robstride` + `bar_socketcan` + `bar_common`
（电机相关部分）**合并成单包**的移植结果（见 `CMakeLists.txt` 顶部注释）。
合并理由：传输层在本工程只有这一个消费者，没有复用价值；合并后少一层
`find_package` 与版本对齐成本。

## 1.2 关键产物与对外契约

| 产物 | 路径 / 名字 | 契约 |
|---|---|---|
| 硬件插件 | `lite_driver/LiteDriverSystem` | 实现 `hardware_interface::SystemInterface` |
| 插件描述 | `lite_driver_plugin.xml` | `pluginlib_export_plugin_description_file(hardware_interface ...)` |
| State interfaces | `<joint>/position`、`<joint>/velocity`、`<joint>/effort` | 每关节 3 个 |
| Command interfaces | `position` / `velocity` / `effort` / `stiffness` / `damping` | **每关节固定 5 个**，任何模式下都全量导出 |
| 安全话题 | `/safety_status`（`robstride_msgs/msg/SafetyStatus`） | RELIABLE + TRANSIENT_LOCAL，深度 1，**level 或 flags 变化时才发** |
| 服务 | `/<ros2_control name>/set_enabled`（`std_srvs/srv/SetBool`） | 运行期使能 / 失能；服务线程**只登记**，RT 的 `write()` 消费 |
| 工具 | `robstride_discover` / `robstride_ping` / `set_zero` / `robstride_param` / `mit_slider_gui` | `ros2 run lite_driver <name>`；`robstride_param` 为**只读**参数回读（类型 17） |

**它不发布 `/joint_states`** —— 那是 `joint_state_broadcaster` 读 state interface
后汇总发布的（默认 100 Hz）。驱动也**没有任何订阅者**（`架构总览.md` 记录：
驱动只有 1 个服务、0 个订阅）。

**command interface 恒为 5 个的原因**（头文件注释）：`ros2_control` 的接口集合在
`on_configure` 后不可变，始终导出全部 5 个才能在 CSP / MIT 之间免重启切换；
配套约定是 **URDF 必须同步声明这 5 个**（`lite_driver_plugin.xml` 与
`single_robstride.urdf.xacro` 都是这么写的）。

## 1.3 目录与文件配置

```
lite_driver/
├── CMakeLists.txt                 构建：插件库 + 4 个 CLI + GUI + 4 个 gtest + lint
├── CPPLINT.cfg                    包级 cpplint 配置（关 copyright / C++11、行宽 100）
├── package.xml                    ament 清单（依赖、exec_depend、硬件插件导出）
├── lite_driver_plugin.xml         pluginlib 类描述（插件名、接口清单、参数说明）
├── README.md                      本文
├── lite驱动MIT与CSP协议简介.md    面向同事的 MIT/CSP 原理入门（非代码）
├── include/lite_driver/
│   ├── lite_driver_system.hpp     插件本体声明、ControlMode、ActiveReportPolicy、全部状态成员
│   ├── gripper_safety.hpp         夹爪安全闸**纯逻辑**（窗口校验/名义端点/增益钳位/力矩包络）
│   ├── protocol.hpp               **纯 C++ 协议编解码**（不依赖 ROS / <linux/can.h>）
│   ├── socketcan_bus.hpp          SocketCAN 传输：非 RT I/O 线程 + 两个 SPSC 无锁环
│   ├── spsc_ring.hpp              单生产者/单消费者无锁环模板
│   ├── rt_utils.hpp               monotonic_ns / clamp / all_finite
│   ├── joint_index_map.hpp        关节名 ↔ 索引双向映射（当前插件未使用，见 §3.11）
│   ├── mit_state.hpp              MIT 观测结构体（当前插件未使用，见 §3.11）
│   └── loaned_interface_helpers.hpp  借用接口辅助（当前插件未使用，见 §3.11）
├── src/
│   ├── lite_driver_system.cpp     插件实现（全部生命周期、read/write、CSP、整圈锁定）
│   ├── socketcan_bus.cpp          传输实现（epoll + eventfd + TX 暂存重发）
│   └── tools/
│       ├── robstride_discover.cpp 扫总线 CAN ID 范围（只读）
│       ├── robstride_ping.cpp     ping 单台电机（默认只读，可选 --read-status）
│       ├── set_zero.cpp          写机械零点 + zero_sta 约定（**持久化**）
│       ├── robstride_param.cpp   **只读**回读任意参数（类型 17，核对固件限值用）
│       └── mit_slider_gui.py      5 条 MIT 滑条的 Qt 调试 GUI
├── launch/
│   ├── single_robstride.launch.py      单轴 bringup（JSB + forward_mit 立即激活）
│   ├── single_robstride_jtc.launch.py  单轴 bringup（forward_mit 以 --inactive 加载）
│   └── single_robstride_gui.launch.py  单轴 bringup（配合滑块 GUI 用）
└── test/
    ├── single_robstride.urdf.xacro       1 个 continuous 关节，默认 can_id=32 / rs-02
    ├── single_robstride_controllers.yaml     台架 controllers（零力矩默认）
    ├── single_robstride_jtc_controllers.yaml 同上（内容相同）
    ├── single_robstride_gui_controllers.yaml 同上（内容相同）
    ├── test_protocol.cpp                20 个协议编解码布局断言
    ├── test_turn_folding.cpp            20 个整圈偏移用例（算法独立复刻）
    ├── test_fault_bits.cpp              6 个故障位解码用例
    └── test_gripper_safety.cpp          19 个夹爪安全闸用例（直接 include 头文件）
```

> 目录里的 `src.zip` 是生成物，不参与构建，可忽略。

**规模（`wc -l` 实测）**

| 区域 | 行数 |
|---|---|
| `include/lite_driver/*.hpp` | 1831 |
| `src/*.cpp`（插件 + 传输） | 2455 |
| `src/tools/*` | 1522 |
| `test/*.cpp` | 1362 |
| `launch/*.launch.py` | 332 |

> ⚠️ 现有旧文档曾写"共 2290 行源代码 / `lite_driver_system.cpp` 764 行"，
> 与源码实际规模不符（该 `.cpp` 现为 2030 行，含 T2 夹爪安全闸）。
> 本表是**实测值**，改了代码请顺手更新。

### 1.3.1 关键文件逐个说明

| 文件 | 被谁读 | 作用 / 改了会怎样 |
|---|---|---|
| `CMakeLists.txt` | colcon / ament | 构建 `liblite_driver.so`、4 个 CLI、GUI、4 个 gtest；注册 lint。**显式钉住 `/usr/bin/python3`**（否则 ament 报 `No module named 'catkin_pkg'`）。同时 `set(ament_cmake_copyright_FOUND TRUE)` 放宽版权检查 |
| `package.xml` | colcon / rosdep | `depend`：`rclcpp` `pluginlib` `hardware_interface` `realtime_tools` `robstride_msgs` `std_srvs` `yaml-cpp`；`exec_depend`：`controller_manager` `robot_state_publisher` `joint_state_broadcaster` `forward_command_controller` `xacro` `rclpy` `sensor_msgs` `std_msgs`。`<export>` 里导出硬件插件 |
| `lite_driver_plugin.xml` | `pluginlib` | `<class name="lite_driver/LiteDriverSystem" base_class_type="hardware_interface::SystemInterface">`。**URDF 的 `<plugin>` 必须写这个名字** |
| `CPPLINT.cfg` | `ament_cpplint` | `filter=-legal/copyright,-build/c++11,-readability/todo`，`linelength=100` |
| `include/lite_driver/protocol.hpp` | 插件 + 4 个 CLI + 4 个测试 | 帧类型、CAN ID 组装、缩放、参数表、型号量程/力矩规格、编解码。**零 ROS 依赖**，故可脱离 ROS 单测 |
| `include/lite_driver/socketcan_bus.hpp` | 插件 + 4 个 CLI | `CanFrame` POD 与 `SocketCanBus` 类。线程模型写在注释里：`open/close` 非 RT，`read_state/write_command` RT |
| `src/socketcan_bus.cpp` | 插件 + 4 个 CLI | `socket/bind/SIOCGIFINDEX/SIOCGIFFLAGS`、`CAN_RAW_LOOPBACK=0`、`epoll` + `eventfd`、RX 每轮 ≤ 64 帧、TX 暂存重发 |
| `src/lite_driver_system.cpp` | `controller_manager` | 全部生命周期与 `read/write`；`PLUGINLIB_EXPORT_CLASS` 在文件末尾 |
| `test/*.cpp` | `colcon test` | gtest，见 §5.3 |
| `launch/*.launch.py` | `ros2 launch` | 单轴台架；读 `test/single_robstride*.yaml` 与 `test/single_robstride.urdf.xacro` |

### 1.3.2 单轴台架 test/ 装配关系

```
single_robstride.launch.py
  ├─ xacro test/single_robstride.urdf.xacro  (can_interface / can_id / model)
  │     → robot_description
  ├─ controller_manager/ros2_control_node     ← robot_description + controllers yaml
  ├─ robot_state_publisher
  ├─ spawner joint_state_broadcaster
  └─ spawner forward_mit_controller

single_robstride_jtc.launch.py / single_robstride_gui.launch.py
  └─ 同上，但 forward_mit_controller 以 --inactive 加载（等操作员手动激活）
```

三个 controllers YAML 的**内容完全相同**：`update_rate: 100`，只声明
`joint_state_broadcaster` 与 `forward_mit_controller`
（`forward_command_controller/MultiInterfaceForwardCommandController`），
`joint: actuator_1`，`interface_names` 为 5 个 MIT 接口。

> ⚠️ `single_robstride_jtc.launch.py` / `single_robstride_gui.launch.py` 里
> `forward_mit_spawner` 变量被**赋值两次**，而 `LaunchDescription` 里
> 又把它列了**两次** —— 结果是**同一个 `--inactive` spawner 被启动两遍**。
> 功能上不致命（第二次 spawn 已加载的控制器会报已存在），但日志会有一条
> 多余报错。另外 `single_robstride_jtc.launch.py` 的模块 docstring 仍写
> `lite_driver::MITJointTrajectoryController`，而实际用的是
> `forward_mit_controller`（`MultiInterfaceForwardCommandController`）。

### 1.3.3 硬件段参数（`<hardware>` 下，由 `on_init` / `on_configure` 解析）

| 参数 | 默认 | 真实读取？ | 去向 / 说明 |
|---|---|---|---|
| `can_interface` | `can0` | ✅ `on_configure` | `SocketCanBus::open(ifname)`；也是 node 名与 `safety_source_` 的一部分 |
| `host_id` | `0xFD`(253) | ✅ `on_init` | 所有命令帧 ID 的 `extra_data` |
| `control_mode` | `mit` | ✅ `on_init` | `mit` / `csp`，非法值**直接 ERROR** |
| `active_report` | `auto` | ✅ `on_init` | `auto`/`on`/`off`。**`auto` 恒关**；`on` 只在 MIT 分支生效（CSP 下早返回，见 §5.2） |
| `poll_interval_ms` | `100` | ✅ `on_init` | 零-MIT 轮询间隔（ms，`0`=关）；`<0` 报错 |
| `calibration_file` | `""` | ✅ `on_configure` | 标定 YAML 路径；空 = 恒等 |
| `rx_timeout_ms` | `200` | ✅ `on_init` | `FLAG_RX_TIMEOUT` 阈值 |
| `no_feedback_warn_ms` | `3000` | ✅ `on_init` | 激活后多久仍零帧就逐个点名 WARN；`0`=关 |
| `no_feedback_fault_ms` | `6000` | ✅ `on_init` | 激活后超过这个时长仍**零帧** ⇒ 置 `FLAG_RX_TIMEOUT`（level=**FAULT**），桥整机降级。`0`=关（退回「只告警不降级」）。⚠️ 必须 > 使能序列耗时（约 2.1 s）；仅在 `enable_on_activate=true` 时生效 |
| `enable_on_activate` | `true` | ✅ `on_init` | **标定专用调试开关**（非运行模式）。`false` 时 `on_activate` 不发使能帧、**关闭整圈折算**，并**跳过夹爪端点窗口校验**（放行 ±100 rad 探针；反之正常运行时挂探针会被拒，见 §3.12.2） |
| `write_firmware_limits` | `false` | ✅ `on_activate`（MIT 分支） | `true` 时在使能后写 `torque_limit`(0x700B) / `current_limit`(0x7018)。与**逐关节** `write_limits_on_activate` 取 **OR**（后者逐帧间隔 2 ms） |
| `baudrate` | — | ❌ **完全不读** | `lite_description` 的 xacro 会下发 `1000000`，驱动**静默忽略**（波特率必须由 `ip link ... bitrate` 设） |
| `collision_enabled` | — | ❌ **完全不读** | `lite_description` 会下发，驱动**没有任何碰撞/堵转逻辑**，静默忽略 |

> 解析位置：除 `can_interface` / `calibration_file` 在 `on_configure` 外，其余全在
> `on_init`。整数参数解析失败、`control_mode`/`active_report`/`enable_on_activate`
> 取值非法、`poll_interval_ms < 0` 都会 `CallbackReturn::ERROR`。

### 1.3.4 逐关节参数（`<joint>` 下，`on_init` 解析）

| 参数 | 默认 | 真实读取？ | 去向 / 说明 |
|---|---|---|---|
| `can_id` | **无默认（必填）** | ✅ | 1..127；越界或非法整数 → ERROR。组装进 `joint_can_ids_`，并建 `can_id→index` 路由表 |
| `model` | `rs-02` | ✅ | `rs-00`..`rs-06`；非法 → ERROR。决定 `MitLimits`（协议量程）、`torque_constant_for_model()`、`torque_spec_for_model()` |
| `direction` | `1` | ✅ | **只接受 `+1` / `-1`**，其它 → ERROR。读：`q = d·(raw−offset)+2πk`；速度、力矩按 `d` 反号 |
| `lower_limit` | `-inf` | ✅ | 关节坐标（rad 或夹爪的 m）。命令在此区间内 `clamp`；也是整圈判据的窗口 |
| `upper_limit` | `+inf` | ✅ | 同上；`lower >= upper`（有限时）→ ERROR |
| `interface_type` | 无 | ✅ | 只有字面量 `gripper_opening` 会置位；此时要求上下限**有限且区间 > 1e-9**，否则 ERROR |
| `max_safe_torque` | `0`（未配置） | ✅ | N·m；**只有 CSP 用**，折算成 `limit_cur`。MIT 下完全无效 |
| `limit_spd` | `0`（不写） | ✅ | rad/s；**只有 CSP 写**（`>0` 才写 0x7017）。MIT 忽略 |
| `acc_rad` | `0`（不写） | ✅ | rad/s²；**只有 CSP 写**（`>0` 才写 0x7022）。MIT 忽略 |
| `torque_limit` | `0`（不写） | ✅ | N·m；MIT 使能后写 0x700B —— 触发条件：`write_firmware_limits=true` **或** 本关节 `write_limits_on_activate=true`（取 OR），且 `>0` |
| `current_limit` | `0`（不写） | ✅ | A（**峰值口径**）；① 同上两条开关任一打开时写 0x7018；② CSP 里作为**不可达的**兜底（见 §5.2） |
| `default_closed_deg` | `0` | ✅ | 度；夹爪**无标定时**的名义闭合端点（signed_raw 空间），与 `default_open_deg` 配对。见 §3.12 |
| `default_open_deg` | `0` | ✅ | 度；`>0` 才启用名义端点（典型 `330`）。`<=0` ⇒ 退回旧的恒等 **0..1 rad** 占位（有 WARN，且开度约 57° 后饱和） |
| `stroke_min_deg` | `0` | ✅ | 度；**正常运行**时允许的最小端点窗口宽度（含端点）。`0` = 不检查 |
| `stroke_max_deg` | `0` | ✅ | 度；允许的最大窗口宽度（含端点）。`0` = 不检查。标定探针 ±100 rad 由「`<360°` + 本上限」在 configure 期拦下 |
| `kp_max` | `0` | ✅ | 夹爪 MIT 通路 Kp 上限（`>0` 生效，单位同协议）；超出 → 钳位 + `WARN_THROTTLE` + 计数 |
| `kd_max` | `0` | ✅ | 同上，Kd |
| `write_limits_on_activate` | `false` | ✅ | 本关节 activate 时是否写 `torque_limit`(0x700B) / `current_limit`(0x7018)；与硬件级 `write_firmware_limits` 取 **OR**，逐帧间隔 **2 ms**（防 gs_usb TX FIFO 溢出）。回读见 §3.12 |
| `homing_offset` | — | ⚠️ **不作为 URDF 参数读取** | 只从 `calibration_file` 的 YAML 里取。写在 URDF `<param>` 里会被**静默忽略** |
| `coeff` / `offset` / `gear_ratio` / `mit_kp_max` / `mit_kd_max` | — | ❌ 源码中零出现 | 曾在旧文档/`src/README.md` 已知问题里被列为"被忽略的 URDF 参数"；`mit_kp_max` 确认**从未实现** |

> **结论：真正会被静默忽略的 URDF 参数是 `baudrate`、`collision_enabled`、
> `<param>` 形式的 `homing_offset`，以及从未被声明的 `gear_ratio`/`offset`/`coeff`。**
> 而 `src/README.md` §5.2 曾把 `limit_spd` / `acc_rad` / `max_safe_torque` /
> `control_mode` 也列入"被静默忽略"——**与源码相反，这四个都被真实读取**
> （`grep get_param` 可逐个核实）。

### 1.3.5 标定文件（`calibration_file` YAML）

顶层是 `{关节名: {...}}` 的映射。逐关节支持：

| 键 | 含义 | 缺省 / 异常行为 |
|---|---|---|
| `homing_offset` | rad，**电机坐标系**的零点偏置（`direction` 未应用） | 缺失 = 0（恒等） |
| `interface_type` | 写 `gripper_opening` 即声明夹爪 | 也接受同义键 `calibration_type` |
| `closed_position` | **direction 已应用**的闭合端点 raw（rad） | 与 `open_position` 成对；缺一 → WARN + 回退恒等端点 |
| `open_position` | **direction 已应用**的全开端点 raw（rad） | 同上；`|open−closed| ≤ 1e-6` 视为无效 |

行为细节（`load_calibration`）：

- 文件**空路径** → 恒等标定；**但夹爪关节仍会启用默认端点**（历史 bug：早先
  直接 return，导致 `interface_type=gripper_opening` 被静默忽略，夹爪退化成
  弧度关节）。默认端点 = `default_closed_deg/default_open_deg`（典型 0/330°）；
  未配置则退回旧的恒等 `0..1 rad` 占位并 WARN。
- 文件**打不开**（`YAML::BadFile`）→ WARN + 默认端点（不失败）。
- 文件**解析失败**或顶层不是映射 → `CallbackReturn::ERROR`（configure 失败）。
- ⚠️ **端点窗口校验（仅 `enable_on_activate=true`）**：每个夹爪的
  `span = |open − closed|` 必须 `0 < span < 360°`，且（配置了的话）落在
  `[stroke_min_deg, stroke_max_deg]` 内（含端点），否则 **ERROR + configure 失败**。
  错误信息含实测 span 与允许窗口。标定模式（`enable_on_activate=false`）跳过校验，
  以便 ±100 rad 探针文件可用；**正常运行时挂探针文件会被这条规则拒绝**。
  加载成功后逐夹爪打印 `closed/open/span_deg/距 2π 余量` 的 INFO。
- 文件里出现 URDF 中不存在的关节名 → 忽略；URDF 中不在文件里的关节 → 保持恒等。
- ⚠️ **源码不读 YAML 里的 `id` 字段**，也不做 `id ↔ can_id` 一致性校验。
  旧 README 声称"文件里的 `id` 与 URDF 的 `can_id` 不一致时拒绝应用该条目"
  —— **该逻辑不存在**（`load_calibration` 只读 `interface_type` /
  `calibration_type` / `closed_position` / `open_position` / `homing_offset`）。
  拿错机器的标定文件**会被静默套用**（但窗口校验会拦下量级明显不对的，如探针）。

示例（形状，非真实数值）：

```yaml
left_shoulder_pitch:
  homing_offset: -2.056194490192345
left_gripper:
  interface_type: gripper_opening
  closed_position: -0.3244
  open_position: 5.7679
```

### 1.3.6 命令行工具的参数（**从源码 argparse / 手写 parse 提取**）

**`robstride_discover`**（只读扫描；`src/tools/robstride_discover.cpp`）

| 参数 | 默认 | 说明 |
|---|---|---|
| `--iface` | `can0` | SocketCAN 接口名 |
| `--scan-from` | `1` | 起始 CAN ID |
| `--scan-to` | `32` | 结束 CAN ID（含）；与 from 一起校验落在 1..127 且 from ≤ to |
| `--host-id` | `253`(0xFD) | 主机 CAN ID（打印为 `0x%02X`） |
| `--per-id-wait-ms` | `8` | 相邻 ping 之间的间隔 |
| `--drain-ms` | `200` | 最后一个 ping 之后再监听多久收迟到应答 |
| `-h` / `--help` | — | 打印用法后 `exit(0)` |

只发 `GetDeviceId`（类型 0）。结果打印 `id=  (0x..)  uid=<8 字节十六进制>`，
并打印 `rx/tx/rx_dropped/tx_failed`。**退出码**：`0` 找到 ≥1 台；`3` 一台没找到；
`1` 打不开接口；`2` 参数错误；写入丢弃只警告不影响退出码。

**`robstride_ping`**（`src/tools/robstride_ping.cpp`）

| 参数 | 默认 | 说明 |
|---|---|---|
| `--iface` | `can0` | SocketCAN 接口名 |
| `--id` | `32` | 目标 CAN ID |
| `--host-id` | `253`(0xFD) | 主机 CAN ID |
| `--timeout-ms` | `500` | 收帧窗口 |
| `--read-status` | off（布尔开关） | 额外发 **Enable + Disable**（间隔 50 ms）诱发 `OperationStatus`，会**短暂使能**电机 |
| `-h` / `--help` | — | 用法后 `exit(0)` |

默认只发 `GetDeviceId`（电机保持失能）。逐帧打印 `RX id=0x… ext= … dlc= … data=`；
识别 `GetDeviceId` 应答、`OperationStatus`（用 `kRs02Limits` 解码）、`FaultReport`。
**退出码**：`0` 收到过任一可识别应答；`3` 没收到；`1` 打不开接口 / 初始 ping 入环失败；`2` 参数错误。

> ⚠️ `--read-status` 的 Enable 是**真使能**（虽然随后立刻 Disable、且无运控帧
> 在飞所以力矩为 0）。用于诊断时不要在带载机构上随手跑。

**`set_zero`**（**持久化写 flash**；`src/tools/set_zero.cpp`）

位置参数：`set_zero <iface> <can_id> [can_id ...]`，至少 2 个位置参数；
ID 会**排序 + 去重**，逐个校验 1..127。

| 参数 | 默认 | 说明 |
|---|---|---|
| `--check` | off | **只读**：读 1 s 打印各电机 `mechPos`，不做任何修改 |
| `--yes` | off | 跳过交互确认（不给且非 `--check` 时要求 stdin 输入 `yes`，其它任何输入取消） |
| `--tolerance` | `2.0` | 回读验证容差，单位**度**（内部 `× π/180` 转 rad） |
| `--host-id` | `253`(0xFD) | 主机 CAN ID |
| `--settle-ms` | `50` | 每台电机之间的间隔（避免 TX FIFO 溢出） |
| `--verify-timeout-ms` | `500` | 归零后回读超时 |
| `--zero-sta` | `1` | 零点约定：`0`=上电默认 0~2π（出厂）／`1`=上电默认 −π~π。只接受 0/1 |
| `--skip-zero-sta` | off | 完全不碰 `zero_sta`（旧行为） |
| `-h` / `--help` | — | 打印用法后 `exit(0)` |

写入序列（加 `--skip-zero-sta` 时跳过第 3 步）：

```
0. 读归零前位置（1 s）                        ← 判断"当前姿态是否符合预期"
1. 类型 24 关主动上报（data[0]=0，逐台）
2. 类型 4 失能（data[0]=0）★ 必须，否则写零帧被固件静默忽略
3. 若未 --skip-zero-sta：
     3a. 类型 18 写 run_mode=0（防止类型 22 固化残留的 CSP）
     3b. 类型 18 写 zero_sta
     3c. 类型 22 保存 flash
     3d. 类型 17 回读核对 zero_sta 与 run_mode（打印表 + ✅/⚠️）
4. 类型 6 设机械零点（data[0]=1）
5. 回读位置验证（零-MIT 帧诱发的类型 2）
```

**退出码**：`0` 全部通过；`1` 有电机未通过验证（或 `--check` 时有电机无应答）；
`2` 参数错误 / 用户取消。

> ⚠️ 归零**必须先停 bringup**（`ros2_control_node` 会以约 10 Hz 抢同一条
> SocketCAN，导致回读拿到旧值、误报"未归零"）。工具会用
> `pgrep -f ros2_control_node` + `/proc/<pid>/comm` 复核并警告。
>
> ⚠️ 与关节标定（`lite_calibration`）**对 bringup 的要求相反**：标定**需要**
> bringup 跑着（读 `/robot_description`），归零**需要**它停掉。
>
> ⚠️ `lite_calibration` 调本工具时用 `--yes --tolerance N`，因此**会**带上默认的
> `zero_sta=1` 写入 + flash 保存。

**`robstride_param`**（**只读**回读参数；`src/tools/robstride_param.cpp`）

用法：`robstride_param read <can_id> <index_hex> [options]`（也接受把接口名放最前：
`robstride_param can0 read 18 700B`）。只发**类型 17**读帧：不写参数、不使能、不动 flash。

| 参数 | 默认 | 说明 |
|---|---|---|
| `--iface` | `can0` | SocketCAN 接口名 |
| `--host-id` | `253`(0xFD) | 主机 CAN ID |
| `--timeout-ms` | `300` | 单次读取超时 |
| `--samples` | `1` | 连续采样次数 |
| `--interval-ms` | `10` | 采样间隔（也是发请求后的等待） |
| `-h` / `--help` | — | 用法后 `exit(0)` |

输出逐样例打印 `bytes / f32 / u32 / u8` —— 协议不自描述类型，**同一 4 字节两种解释都打**
（`0x70xx` 多数是 f32；`0x7005 run_mode`、`0x7029 zero_sta` 是 u8）。
**退出码**：`0` 至少一次成功；`1` 打不开接口 / 全部超时；`2` 参数错误。

常用索引与用途：

| 索引 | 名称 | 类型 | 用途 |
|---|---|---|---|
| `7005` | `run_mode` | u8 | 0=MIT 运控 / 5=CSP 位置 —— 核对 `applyRunMode()` 是否生效 |
| `700B` | `limit_torque` | f32 | **核对 `torque_limit` 是否写进固件**（本包踩过"从未写入"的坑） |
| `7016` | `loc_ref` | f32 | CSP 位置指令回显 |
| `7017` | `limit_spd` | f32 | CSP 速度限制 |
| `7018` | `limit_cur` | f32 | **核对 CSP 的 limit_cur（注意 Apk 峰值口径与 ×√2）** |
| `7019` | `mech_pos` | f32 | 机械位置（只读） |
| `7022` | `acc_rad` | f32 | CSP 加速度 |
| `7029` | `zero_sta` | u8 | 上电零点约定 |

```bash
# 夹爪固件限值是否真的写进去了（配合 write_limits_on_activate:=true）
ros2 run lite_driver robstride_param read 18 700B    # left_gripper limit_torque
ros2 run lite_driver robstride_param read 18 7018    # left_gripper limit_cur
ros2 run lite_driver robstride_param read 11 7005    # left_shoulder_pitch run_mode
```

> ⚠️ bringup 在跑时本工具与 `ros2_control_node` 抢应答，偶发超时：加大
> `--timeout-ms` 或停掉 bringup。它**不会**改动电机状态，可随时使用。

**`mit_slider_gui`**（Qt GUI；`src/tools/mit_slider_gui.py`）

| 参数 | 默认 | 说明 |
|---|---|---|
| `--joint` | `actuator_1` | 关节名（用于标题与从 `--state-topic` 里找读数） |
| `--command-topic` | `/forward_mit_controller/commands` | 发布 `Float64MultiArray`（顺序 = position/velocity/effort/kp/kd） |
| `--state-topic` | `/lite/joint_states` | 订阅 `sensor_msgs/JointState` 显示实测 |
| `--position-range LO HI` | `-3.14159 3.14159` | 滑条范围 |
| `--velocity-range LO HI` | `-1.0 1.0` | 同上 |
| `--effort-range LO HI` | `-1.0 1.0` | 同上 |
| `--kp-range LO HI` | `0.0 10.0` | 同上 |
| `--kd-range LO HI` | `0.0 1.0` | 同上 |
| `--default-kp` | `2.0` | 初值 |
| `--default-kd` | `0.5` | 初值 |

行为：5 条滑条 + 一个实测读数条 + 4 个按钮
（`Snap position to measured` / `Zero vel/eff` / `Gains → 0` / `Send once`）。
`rclpy.spin_once` 由 10 ms QTimer 驱动（100 Hz），发布由 33 ms QTimer 驱动
（**仅在滑块变动时**发，最多 30 Hz）。Ctrl+C 走 `closeEvent`：**先把 5 个值全置 0
并发一帧**再退出（避免把电机留在僵硬状态）。

> ⚠️ 依赖 `python_qt_binding`（Qt），**不是 tkinter**。源码头注释、旧 README
> 与 `CMakeLists.txt` 注释都曾写成 tkinter，且 `package.xml` 未声明 Qt 相关
> `exec_depend`。
>
> ⚠️ 默认 `--state-topic` 是 `/lite/joint_states`，而 `joint_state_broadcaster`
> 在单轴台架里发的是 `/joint_states` —— 直接用默认值时实测读数会一直显示
> "waiting for /joint_states"。要么改 `--state-topic /joint_states`，要么做
> remap。

### 1.4 路径与依赖约定

- **所有命令都在 `<工作空间根>` 执行**（该层有 `src/ build/ install/`）。
- 包内引用一律用相对路径或 `FindPackageShare('lite_driver')`
  （launch 就是这么找 `test/` 的），**不要写绝对路径**。
- 本目录**不要用 `colcon build --symlink-install`**（与工程其余包一致），
  普通 `colcon build` 即可。
- 依赖方向：`lite_driver` 依赖 `robstride_msgs`（安全话题）与 `hardware_interface` /
  `pluginlib` / `realtime_tools` / `rclcpp` / `std_srvs` / `yaml-cpp`。
  它**不被** `lite_bridge` 依赖，也不依赖 `lite_controller`。

```
robstride_msgs  ◀── lite_driver（SafetyStatus）
hardware_interface / pluginlib / realtime_tools / rclcpp / std_srvs / yaml-cpp
        ▲
lite_bringup ── 读 lite_description 的 URDF──▶ lite_driver/LiteDriverSystem
```

### 1.5 环境与构建

- ROS 2 **Jazzy**，C++20（`CMakeLists.txt` 里 `set(CMAKE_CXX_STANDARD 20)`）。
- gs_usb 类 USB-CAN 适配器，CAN 总线 **1 Mbit/s**。
- 运行时需要 `xacro`、`controller_manager`、`robot_state_publisher`、
  `joint_state_broadcaster`、`forward_command_controller`（单轴台架用）。
- GUI 需要 `python_qt_binding`。

```bash
cd <工作空间根>
source /opt/ros/jazzy/setup.bash
colcon build --packages-select lite_driver
source install/setup.bash
```

> ⚠️ **构建环境里不要混入 conda / 其它 Python 发行版。** 实测后果：CMake 会通过
> `PATH` 找到 conda 自带的 `yaml-cpp`（0.9），而系统只有 0.8 →
> `liblite_driver.so` 运行期报 `libyaml-cpp.so.0.9: cannot open shared object file`
> → **硬件插件加载失败 → controller_manager 起不来**。
> 判断：`which python3` 必须是 `/usr/bin/python3`；
> 复核：`ldd install/lite_driver/lib/liblite_driver.so | grep yaml-cpp`。

#### 可选：链接独立通讯核心库 `lite_comm`

`lite_driver` 支持把底层通讯/协议逐步收敛到独立的 `liblite_comm.so`（工程位于
`/data/lite_packet`）。当前阶段（P3a）只做**构建与 ABI 接入**，不改变任何行为：

```bash
# 1) 安装 lite_comm（或使用 /data/lite_packet/prefix）
cmake --install /data/lite_packet/build --prefix /opt/lite_comm

# 2) 打开开关 + 指定前缀构建
export CMAKE_PREFIX_PATH=/opt/lite_comm:${CMAKE_PREFIX_PATH}
colcon build --packages-select lite_driver \
  --cmake-args -DLITE_DRIVER_USE_LITE_COMM=ON
```

- 默认 `LITE_DRIVER_USE_LITE_COMM=OFF`，现有构建零新增依赖。
- 打开后插件会额外链接 `lite_comm::lite_comm`，`ldd .../liblite_driver.so` 能看到
  `liblite_comm.so.1`，`on_init` 会打印 `已链接 lite_comm <version> (API 1)`。
- **接入方式约定**：`lite_comm` 作为独立 CMake 包安装到某个前缀，ROS 侧通过
  `CMAKE_PREFIX_PATH` 找它；不把它做成 ament 包，避免核心库反向依赖 ROS。
- 下一步 P3b/P3c 才会把 `SocketCanBus` 与协议实现替换成 `lite_comm`，当前仍是两套
  实现并存、行为以现有驱动为准。

---

# 2. 信息流动

## 2.1 接口总表

| 接口 | 类型 | 方向 | 频率 / 触发 | 谁在用 |
|---|---|---|---|---|
| `<joint>/position` | state interface | 出 | 每 `read()`（controller_manager 的 `update_rate`，工程默认 100 Hz） | `joint_state_broadcaster` → `/joint_states` |
| `<joint>/velocity` | state interface | 出 | 同上 | 同上 |
| `<joint>/effort` | state interface | 出 | 同上 | 同上 |
| `<joint>/position` | **command interface** | 入 | 每 `write()` | 当前激活的控制器（`zero_torque` / `hold` / `tracking` / CSP 组…） |
| `<joint>/velocity` | command interface | 入 | 每 `write()` | 同上（**CSP 下被忽略**） |
| `<joint>/effort` | command interface | 入 | 每 `write()` | 同上（**CSP 下被忽略**） |
| `<joint>/stiffness` | command interface | 入 | 每 `write()` | MIT 的 `Kp`（**CSP 下被忽略**） |
| `<joint>/damping` | command interface | 入 | 每 `write()` | MIT 的 `Kd`（**CSP 下被忽略**） |
| `/safety_status` | `robstride_msgs/SafetyStatus` | 出 | **level 或 flags 变化时**，RELIABLE + TRANSIENT_LOCAL（深度 1） | `lite_bridge`（非 OK 即降级）、任何监控工具 |
| `/<组件名>/set_enabled` | `std_srvs/SetBool` 服务 | 入 | 调用时（受理后由下一个 `write()` 执行） | `lite_bridge`（CSP 组进出 mode6/7） |
| CAN 总线 | SocketCAN 扩展帧 | 双向 | 见 §2.2 / §2.3 | 电机 |

> 本包**没有订阅者**，**没有发布 `/joint_states`**，也**不提供服务以外的任何
> 话题**。旧文档提到的 `/<arm>/csp_command` 与本包无关（是桥的转发死路）。

## 2.2 下行：从 command interface 到 CAN 帧

```
控制器 update()（100 Hz）
   │ 写 command interfaces（同进程，指针直写，零拷贝）
   ▼
lite_driver::write()
   ├─① 消费 ~/set_enabled 登记（pending_enable_，服务线程只登记）
   ├─② 清 sent_this_tick_
   ├─③ 逐关节：
   │     CSP 分支（control_mode=csp）
   │       门控：!motors_enabled_  → continue
   │             !last_raw_valid_  → continue（整圈未锁定，怕目标落错圈）
   │             !isfinite(cmd_position_) → continue
   │       路径：clamp(joint,[lower,upper]) → raw = d·q + offset − d·2πk
   │             → clamp(raw, ±4π) → 类型 18 写 loc_ref(0x7016)
   │     MIT 分支
   │       NaN 防护：position/velocity/effort/stiffness/damping 任一非有限 → continue
   │       路径：raw_pos = raw_position_from_joint()（内部按 URDF 限位 clamp）
   │             raw_vel = d·v
   │             raw_eff = d·τ
   │             → 类型 1 运控帧（τ 塞进 ID 的 extra_data；payload=pos|vel|kp|kd 大端 u16）
   └─④ pollStaleJoints()：对"本拍没发过命令帧"的关节补发零-MIT 帧
   ▼
SocketCanBus::write_command()  → SPSC tx_ring（64）→ eventfd 唤醒 io_thread
   ▼
io_thread：epoll → ::write(fd)  → 内核 SocketCAN → canX
```

**关键的顺序约束**：`applyRunMode()` / `applyCspLimits()` 必须在**发使能帧之前**
（`run_mode` 属"运行中不可切换"参数）。见 §3.2。

## 2.3 上行：从 CAN 帧到状态接口 / 安全话题

```
io_thread：epoll_wait → ::read() →（跳过 CAN_ERR/RTR）→ SPSC rx_ring（256）
   ▼
lite_driver::read()
   ├─① 重建故障位：fault_flags_ 只保留 FLAG_BUS_OFF（粘性），其余清空
   ├─② while (read_state) 逐帧：
   │      parse_frame() 失败（非扩展帧 / 未知类型码）→ 置 FLAG_INVALID_FRAME
   │      按 extra_data 低字节路由到 can_id_to_index_；未知 ID → 丢弃
   │      通讯恢复：rx_timeout_latched_ 为真则打一条 INFO（含中断时长）
   │      last_rx_ns_=now, rx_seen_=true
   │      类型 2/24（is_status_like）→ decode_status()：
   │            last_raw_position_/valid_ 记录**未平移** raw
   │            latch_turn_offset()  ★ 本次激活首帧锁定整圈 k（只此一次）
   │            state_position_ = joint_position_from_raw()
   │            state_velocity_ = joint_velocity_from_raw()
   │            state_effort_   = direction × torque
   │            fault_bits != 0 → FLAG_MOTOR_FAULT（bit2 另置 FLAG_TEMPERATURE_LIMIT）
   │                             + 按关节"新位"打一次 WARN
   │      类型 21 FaultReport → FLAG_MOTOR_FAULT（data[0]&1 另置 TEMPERATURE_LIMIT）
   ├─③ 逐关节看门狗：rx_seen_ 且 now−last_rx_ns_ > rx_timeout_ms → FLAG_RX_TIMEOUT
   │      首见打一次 WARN（点名关节 / can_id / 断了多久 / iface），恢复在 ② 报
   ├─④ 零帧告警：激活后超过 no_feedback_warn_ms 仍 rx_seen_==false → 逐个 WARN（一次）
   │      再超过 no_feedback_fault_ms 仍零帧 → 置 FLAG_RX_TIMEOUT（FAULT）→ 桥降级
   │      （补「开机就没接上」的盲区：看门狗③有意跳过零帧关节，不升级则完全静默）
   ├─⑤ TX 环溢出：tx_failed() 高于上拍水位 → FLAG_TX_QUEUE_OVERRUN
   ├─⑥ 由 flags 推 level：BUS_OFF→CRITICAL；{RX_TIMEOUT,MOTOR_FAULT,TEMP}→FAULT；
   │      {TX_QUEUE_OVERRUN,INVALID_FRAME}→WARNING；否则 OK
   ├─⑦ 启动汇总：所有关节都收到过反馈，或过了零帧宽限期 → 打印多圈锁定统计 + 零帧名单
   └─⑧ publish_safety_if_changed()（仅在 level/flags 变化时真正发）
```

**本包不知道什么**：不知道运行模式、不知道数据源、不知道"谁在写命令接口"、
不做运动学、不做碰撞检测（`collision_enabled` 被忽略）、不认识关节名与机型语义
（机型只用来选量程表）。

---

# 3. 原理说明

## 3.1 私有协议速查表

**29 位扩展 CAN ID 布局**（`protocol.hpp::make_id`）：

```
 bit28..24    bit23..8          bit7..0
 [comm_type]  [extra_data]      [device_id]
   5 bit        16 bit            8 bit
```

`parse_frame()` 只接受**扩展帧**，且要求 `comm_type` 落在 `kValidCommTypes` 位图里，
否则返回 `nullopt`。

| 类型码 | `CommType` | 功能 | 方向 |
|---|---|---|---|
| 0 | `GetDeviceId` | 读设备 ID / UID | 工具发，电机答 |
| 1 | `OperationControl` | **MIT 运控帧** | 驱动发 |
| 2 | `OperationStatus` | 命令应答（每个命令帧回一帧，1:1） | 电机发 |
| 3 | `Enable` | 使能运行 | 驱动发 |
| 4 | `Disable` | 停止运行 | 驱动发 |
| 6 | `SetZeroPosition` | 设置机械零位（**持久化**） | `set_zero` 发 |
| 7 | `SetDeviceId` | 设置 CAN ID | 未实现 |
| 17 | `ReadParameter` | 读参数（请求/应答） | `set_zero` 发 |
| 18 | `WriteParameter` | 写参数（**掉电丢失**） | 驱动 / `set_zero` 发 |
| 21 | `FaultReport` | 故障反馈帧 | 电机发 |
| 22 | `SaveParameters` | 保存参数到 flash | `set_zero` 发 |
| 23 | `SetBaudrate` | 波特率 | 未实现 |
| 24 | `ActiveReport` | 主动上报开关 / 10 ms 周期推送 | 驱动发；开启后电机推 |
| 25 | `SetProtocol` | 协议切换 | 未实现 |

> **5 与 8..16、19、20 不是合法类型码**，`parse_frame` 会拒收（= `FLAG_INVALID_FRAME`）。

**参数表**（`protocol.hpp::parameter`）：

| 参数 ID | 名字 | 类型 | 读写 | 本包用在哪 |
|---|---|---|---|---|
| `0x7005` | `run_mode` | u8 | 读/写 | `applyRunMode()`（MIT=0 / CSP=5），`set_zero` 写回 0 |
| `0x700B` | `limit_torque` | f32 | 读/写 | 仅 `write_firmware_limits=true` 时写（MIT） |
| `0x7016` | `loc_ref` | f32 | 写 | **CSP 位置指令** |
| `0x7017` | `limit_spd` | f32 | 写 | CSP 速度上限（`limit_spd>0` 才写） |
| `0x7018` | `limit_cur` | f32 | 写 | CSP 力矩上限（由 `max_safe_torque` 折算） |
| `0x7019` | `mechPos` | f32 | 只读 | `set_zero --check` / 类型 17 回读 |
| `0x701B` | `mechVel` | f32 | 只读 | 未用 |
| `0x7022` | `acc_rad` | f32 | 写 | CSP 加速度（`acc_rad>0` 才写） |
| `0x7029` | `zero_sta` | u8 | 读/写 | `set_zero`：0=上电 0~2π（出厂）/ 1=−π~π |
| `0x3022` | `faultSta` | u32 | 只读 | 未用（驱动用类型 2 的 `fault_bits`） |

**字节序两种，别搞混**：

| 帧 | 字段 | 字节序 |
|---|---|---|
| 类型 1 运控帧 payload | pos / vel / kp / kd | **大端** u16 |
| 类型 1 的力矩 | ID 的 `extra_data` | 大端 u16 |
| 类型 2 / 24 反馈 payload | pos / vel / torque / temp | **大端** u16 |
| 类型 17 / 18 参数 | index 与 value | **小端** |

**MIT 缩放**（`scale_signed_u16` / `scale_unsigned_u16`）：

```
有符号（pos / vel / torque）: u16 = ((v / limit) + 1) * 32767   （v 先钳到 ±limit）
无符号（kp / kd）            : u16 =  (v / limit)      * 65535   （v 先钳到 0..limit）
解码（类型 2）               : v = (u16 / 32767 − 1) * limit
温度                         : T[°C] = u16 * 0.1
fault_bits                   : (extra_data >> 8) & 0x3F
device_id                    : extra_data & 0xFF
```

**型号量程表 `MitLimits`**（编码钳位用；解码位置**恒用 ±4π**）：

| 型号 | position | velocity | torque | kp_max | kd_max |
|---|---|---|---|---|---|
| `rs-00` | ±4π | 33 | 14 | 500 | 5 |
| `rs-01` | ±4π | 44 | 17 | 500 | 5 |
| `rs-02` | ±4π | 44 | 17 | 500 | 5 |
| `rs-03` | ±4π | 20 | 60 | 5000 | 100 |
| `rs-04` | ±4π | 15 | 120 | 5000 | 100 |
| `rs-05` | ±4π | 50 | 5.5 | 500 | 5 |
| `rs-06` | ±4π | 50 | 36 | 5000 | 100 |

> ⚠️ `kp_max` / `kd_max` 只是"**协议编得进去**"的上限，**不是安全范围**。
> 给 `Kp=500` 配一个大位置偏差，电机就真的满力矩。MIT 没有位置环兜底。
> 旧文档提过的逐关节 `mit_kp_max` / `mit_kd_max` **从未实现**。

**型号力矩规格与转矩常数**（CSP 折算用，`protocol.hpp`）：

| 型号 | 额定 `rated` | 峰值 `peak`(= `MitLimits::torque`) | kt (N·m/**Arms**) | 额定折算后 `limit_cur` |
|---|---|---|---|---|
| `rs-00` | 5.0 N·m | 14 | 1.48 | 4.778 Apk |
| `rs-01` | 7.0 | 17 | 1.22 | 8.114 |
| `rs-02` | 7.0 | 17 | 1.22 | 8.114 |
| `rs-03` | 21 | 60 | 2.36 | 12.583 |
| `rs-04` | 35 | 120 | 2.10 | 23.570 |
| `rs-05` | 1.8 | 5.5 | 0.94 | 2.708 |
| `rs-06` | 11 | 36 | 1.10 | 14.142 |

（额定折算列 = `rated / kt × √2`，即 §3.8 的口径。）

## 3.2 两条运控通路：MIT 与 CSP

| | **MIT**（默认） | **CSP**（显式选入） |
|---|---|---|
| `on_activate` 做什么 | 写 `run_mode=0` → （可选写固件限值）→ 发**使能帧** → `motors_enabled_=true` | 写 `run_mode=5` → `applyCspLimits()`（`limit_spd`/`acc_rad`/`limit_cur`）→ **不发使能帧**，`motors_enabled_=false` |
| `write()` 做什么 | 每关节编**类型 1 运控帧** | 每关节写 **`loc_ref`(0x7016)**，只读 `position` 命令接口 |
| `write()` 门控 | 仅 NaN 防护；**无条件每拍发** | 三重门控：`motors_enabled_`、`last_raw_valid_`、`isfinite(cmd_position_)`；任一不满足则该关节"本拍无命令"，交给轮询 |
| 力矩从哪来 | 主机给 `Kp/Kd/τ_ff`，电机内部合成 | **电机内部位置环** |
| 力矩上限 | `encode_mit` 钳到型号峰值；`write_firmware_limits` 可写 `limit_torque` | **只能靠 `limit_cur`(0x7018)**（软件层管不了位置环） |
| 空闲反馈 | 每拍命令天然 1:1 换回应答 | 未使能 / 未锁定 → 靠**零-MIT 帧轮询** |
| "松劲" | `mode0`（控制器写全 0） | **没有松劲**；要 0 力矩只能进 `mode5`（不使能） |

CSP 进入序列（手册 §5.4 的落地）：

```
on_activate:  applyRunMode(5)            ← 类型 18 写 0x7005（掉电才清除，故每次显式写）
              applyCspLimits()           ← 类型 18 写 0x7017 / 0x7022 / 0x7018（只写配了的）
              ★ 不使能（安全默认 = mode5 只读监视）
write():      motors_enabled_ ? 写 loc_ref : 交给 pollStaleJoints()
~/set_enabled(true)  →  pending_enable_  →  下一个 write() 发类型 3 使能帧
```

`applyCspLimits()` 的 `limit_cur` 来源优先级（源码 `applyCspLimits`）：

| # | 来源 | 说明 |
|---|---|---|
| ① | URDF `max_safe_torque` | 逐关节自定义，推荐"刚好够用 + 余量" |
| ② | 型号**额定**扭矩 | `max_safe_torque` 未配置（0）时兜底，**不再跳过写入** |
| ③ | URDF `current_limit`（**峰值**口径，不再 ×√2） | 意图是"型号未知时"的兜底，但 `model` 缺省为 `rs-02` 且未知型号会 ERROR，故 `joint_kt_ > 0` 恒成立 → **该分支实际不可达**（见 §5.2） |

无论走哪条，都会按型号 `peak` **钳位 + WARN**。日志把
「保护值 / 型号额定 / 型号峰值 / 折算后电流」四者一起打印。

> ⚠️ `limit_torque`(0x700B) 在 CSP 下**不写**（`write_firmware_limits` 只走 MIT
> 分支）。保持固件原值。

## 3.3 使能策略：硬件生命周期 = 电机带电

只有一条规则：

```
on_activate    → 逐关节发类型 3（使能）   → 电机带电
on_deactivate  → 逐关节发类型 4（停止）   → 电机自由
```

- `on_activate` 会先把 5 个命令缓冲清 0 —— 保证第一拍 `write()` 发的是
  零力矩 / 零增益，而不是上次激活的残留。
- **驱动没有"运行模式"**。历史上曾有 `DISABLED/COMMS_ONLY/ENABLED/RUNNING`
  四态，已删除。理由：`ENABLED` 与 `RUNNING` 在驱动侧完全等价；而"是否接受
  指令"本就是控制器层的职责。
- `enable_on_activate=false` 是**唯一例外**，它是**标定专用调试开关**：
  跳过使能序列，电机保持自由（可手扳）。此时 `write()` 仍每拍发 MIT 帧，
  电机是**响应式上报**（对每条命令帧回一帧），所以 `/joint_states` 照常更新
  （实测 14 关节 601 样本/关节、无 `FLAG_RX_TIMEOUT`）。
- `on_deactivate` **无条件**发 Disable（即使 `enable_on_activate=false` 或 CSP
  未使能）；它**不关闭 socket**。关闭 socket 在 `on_cleanup`。
- 主动上报若本次激活开过（`active_report_enabled_`），`on_deactivate` 会
  **成对关闭**（电机侧状态掉电才清除，不关会一直广播到断电）。

## 3.4 主动上报与零-MIT 帧轮询

`ActiveReportPolicy`（`active_report` 参数）：

| 取值 | 实现行为 |
|---|---|
| `auto`（默认） | **恒关**。CSP 的空闲/自举反馈改由零-MIT 轮询承担 |
| `on` | 恒开（诊断）；**但只在 MIT 分支生效**，CSP 下被早返回跳过 |
| `off` | 恒关 |

**为什么默认关类型 24**（本次修订的核心）：类型 24 是**电机侧周期推送**，与主机
发不发命令**完全无关**。它会刷新 `rx_seen_` / `last_rx_ns_`，于是**命令通路整个
坏掉也永远不报 `RX_TIMEOUT`** —— `/joint_states` 看起来一直在更新，实际电机已经
收不到任何指令。

**零-MIT 轮询**（`pollStaleJoints()`，`write()` 每拍末尾调用）：

```
对每个关节：
  本拍已发过命令帧？           → 跳过（天然 1:1 回帧）
  从未听到过（rx_seen_==false）？ → 立即补询（打破"整圈锁定"的鸡生蛋）
  反馈仍新鲜（< poll_interval_ms）？→ 跳过
  距上次补询 < poll_interval_ms？  → 跳过（限流）
  否则：发一帧零-MIT（pos=0 vel=0 kp=0 kd=0 τ=0）
```

零-MIT 帧编码后 `pos/vel` 恒为中值 `32767`、`kp/kd/τ` 恒为 0，与型号量程无关；
`Kp=Kd=τ=0` ⇒ 不出力、不碰 `loc_ref`。电机照常回类型 2，于是姿态/速度/力矩/温度/
故障位一应俱全。

> ⚠️ **`poll_interval_ms` 应小于 `rx_timeout_ms` 的一半**（默认 100 < 200/2），
> 否则轮询期间会误报 `FLAG_RX_TIMEOUT`。
>
> ⚠️ 真机实测（can0 dev 11/12/15，RS-02/RS-00/RS-05）：CSP 未使能 + 零 MIT →
> type-2 应答 29~39/40；已使能 → 30~42/40；关节位移 ≤ 0.0008 rad。这**证伪**了
> 上游固件文档"只有类型 24 / 类型 6 能触发 type-2"的说法。
>
> ⚠️ 实测总线占用：`mode5` 约 63 帧/s，`mode6/7` 约 700 帧/s；TX:RX = 1:1，
> 类型 24 帧为 0。

## 3.5 关节角 ↔ 电机 raw：标定与夹爪开度

**旋转关节**（`homing_offset` 来自标定文件）：

```
读：q         = direction × (raw − homing_offset) + 2π·k
写：raw_tgt   = direction × clamp(q, lower, upper) + homing_offset − direction × 2π·k
速度：d·raw_vel        力矩：d·torque
```

`raw` 是**多圈累计**机械位置，`homing_offset` 是标定那一刻的**单圈**快照，
`k` 是整圈偏移（见 §3.6）。

**夹爪**（`interface_type=gripper_opening`，URDF 是 prismatic，关节值单位**米**）：

```
读：signed_raw = direction × raw + 2π·k
    opening    = clamp((signed_raw − closed) / (open − closed), 0, 1)
    q[m]       = lower + opening × (upper − lower)
写：opening    = (clamp(q,lower,upper) − lower) / (upper − lower)
    signed_raw = closed + opening × (open − closed)
    raw_tgt    = direction × signed_raw − direction × 2π·k
速度：d × raw_vel × (upper−lower)/(open−closed)
```

`closed` / `open` 是 `direction` **已应用**的原始位置（rad）。若标定文件没有
有效端点，回退到**恒等端点 `0.0..1.0`**——这只是占位值：本机电机行程约 5.6 rad，
`opening` 在 `signed_raw ≈ 1 rad`（≈57°）就饱和到 1，之后 263° 行程完全不产生
变化，RViz 上表现为**「电机在转、夹爪不跟手」**。回退时会打 WARN。

> ⚠️ **`enable_on_activate=false`（标定模式）会整体关闭整圈折算**
> （`turn_folding_applicable` 直接返回 false）。原因：标定器按 `raw = direction×q`
> 反推原始位置（identity 假设），`q` 若被平移过 `2πk`，采样就被**静默污染**、
> 标定结果跟着错。详见 `lite_calibration/README.md`。

## 3.6 整圈偏移：**上电锁定一次**

**问题**：`raw` 多圈累计，`homing_offset` 单圈。圈数一变，`raw − offset` 就差
`2πk`。实机症状：切 HOLD 时 `left_shoulder_roll` 读出 −7.739（真值 −1.4558），
经 `clamp` 钉在限位边界后电机以 **123 N·m** 冲向错误目标顶死；
`left_elbow_pitch` 偏差 12.31 rad → **246 N·m**（额定仅 5）。

**现行策略**（`latch_turn_offset`）——每个关节**每次激活的首帧有效反馈**锁定一次：

```
k = round((center − naive) / 2π),   center = ½(lower + upper)
```

- 旋转关节：`naive = direction×(raw−offset)`，窗口 `[lower, upper]`。
- 夹爪：在 **raw 空间**锁定，`naive = direction×raw`，窗口 `[closed, open]`
  （关节值是米，加减 2π 没有意义）。
- 判据：窗口宽度 **< 2π**，否则 `turn_folding_applicable=false`、**完全不平移**。
- 锁定后整个激活周期**不再改变**。读、写严格用**同一个 k**（`turn_turns_`）。

**为什么不能逐周期折算**（被本次修订推翻的旧实现）：真机运动**允许短暂越过
URDF 软限位**。逐周期判断在越界那一刻找不到合法的 `k`，就把 `naive` 原样发出 ——
相对上一拍**跳整整 2π**。实测 `left_wrist_pitch` 真值 0.8205 被发成 −5.4627；
`left_shoulder_yaw` 同理。锁定后 `q` 对 `raw` **连续**，越界就如实越界。

**锁定那一刻初值就在区间外** → 只报**一次** WARN（说明 `homing_offset` 或 URDF
限位有问题），之后不再按周期告警。**每次激活**还会打一条汇总：

```
多圈检查：N 个关节上电初值均落在区间内、**无需整圈平移**（正常）。
多圈锁定汇总：M/N 个关节上电时平移了整圈（此后固定不变）—— ...；
              其中 K 个初值本就落在 URDF 区间外 —— ...（详见各自的 WARN）。
```

> ⚠️ **为什么必须锁定而不是"每周期判断能不能折回去"**：逐周期实现一旦越界就
> 自造 2π 跳变，既刷屏又制造不存在的巨幅跳变。锁定后越界如实反映，
> 控制器命令侧自会截断。
>
> ⚠️ **窗口就是 URDF 区间本身**（不是"中点 ±π"）：后者恒定 2π 宽、边界又恰好
> 在"只越界一点点"处，曾让 `left_shoulder_roll` 在 −3.3 ↔ +2.96 之间整 2π 跳。
>
> ⚠️ **读写必须同一个 k**：只锁读不锁写 → 目标映回"标定圈"、差整 2π → 跑飞
> （比不改还糟）；只删 clamp 不锁 → 恒等往返能定住但 `/joint_states` 报假值。
> 这三个反例都固定在 `test_turn_folding.cpp` 里。

## 3.7 安全机制：钳位 / NaN / 看门狗 / 故障位

**命令侧（`write()`）**

| 机制 | 行为 | 位置 |
|---|---|---|
| NaN / Inf 防护 | MIT 分支：5 个命令量**任一**非有限 → 整关节本拍不发（静默） | `lite_driver_system.cpp` |
| 关节限位钳位 | `raw_position_from_joint()` 内部对 `q` 做 `clamp(q, lower, upper)` | 同上 |
| 协议量程钳位 | `encode_mit` 把 pos/vel/τ 钳到 `MitLimits`；CSP 把 raw 钳到 `±4π` | `protocol.hpp` / 插件 |
| CSP 门控 | 未使能 / 未锁定整圈 / 非有限目标 → **不发 `loc_ref`** | 插件 |

> ⚠️ **位置钳位是静默的**：`SafetyStatus.msg` 定义了 `FLAG_POSITION_CLAMPED`
> （1<<17），但驱动**从不置位**（源码零出现）。命令被截断时没有日志提示，
> 无法区分"正常截断"与"换算出错被掩盖"。

**反馈侧（`read()`）**

| 机制 | 阈值 / 条件 | 置位 |
|---|---|---|
| `FLAG_INVALID_FRAME` | `parse_frame` 失败（非扩展帧 / 未知类型码） | WARNING 级 |
| `FLAG_MOTOR_FAULT` | 类型 2 `fault_bits != 0` 或收到类型 21 | FAULT 级 |
| `FLAG_TEMPERATURE_LIMIT` | `fault_bits` 的 bit2（= 反馈位 10）或 `FaultReport data[0]&1` | FAULT 级 |
| `FLAG_RX_TIMEOUT` | `rx_seen_` 且 `now − last_rx_ns_ > rx_timeout_ms_`（默认 200 ms） | FAULT 级 |
| `FLAG_TX_QUEUE_OVERRUN` | 本拍 `tx_failed()` 高于上拍水位 | WARNING 级 |
| `FLAG_BUS_OFF` | `on_configure` 打不开总线时置位，**粘性**（唯一在 tick 间保留的） | CRITICAL 级 |
| `FLAG_SERVO_DROP` / `FLAG_ESTOP` | 驱动**从不置位** | — |

**等级推导**（`CRITICAL > FAULT > WARNING > OK`）：见 §2.3 步骤 ⑥。安全话题
**只在 level 或 flags 变化时**发布；`on_activate` 会用不可能的哨兵值种
`last_published_*`，强制每个激活周期至少发一次 OK 基线。`message` 字段
**刻意留空**（拼字符串是非实时操作）；原因解码由 `lite_bridge` 在非实时路径做。

**按关节点名的日志**（这是本包排障体验的关键改进）：

- `fault_bits` 不再被丢成一个笼统的 `FLAG_MOTOR_FAULT`。`describe_fault_bits()`
  把它解成 `欠压 | 栅极驱动 | 过温 | 磁编码器 | 堵转过载 | 未标定`（未知位另标
  `未知位`）。驱动按关节记录"已经报过的位"，**首见或冒出新的位**时打一次 WARN
  （位来回跳不刷屏）。
- `FLAG_RX_TIMEOUT` 也必须逐关节点名（SafetyStatus 是总线级的，只知道
  `flags=0x2 [RX_TIMEOUT]` 无从下手）。首见打一次 WARN（含关节名 / can_id /
  断了多久 / iface），恢复时打一次 INFO（含中断时长）。
- **零帧告警**：`rx_seen_` latch 让"一次都没听到过"的电机不触发 RX_TIMEOUT ——
  副作用是真正没上电/没接/不响应的电机被完全静默。`no_feedback_warn_ms`
  （默认 3000 ms）一到就对仍 `rx_seen_==false` 的关节逐个点名 WARN（每关节一次）。
- **启动汇总**在"所有关节都收到过反馈"**或**"过了零帧宽限期"时打印（后者附
  零帧名单）——否则一台不响应的电机能把汇总无限期压住。

## 3.8 CSP 力矩上限与 √2 口径（最容易踩的坑）

CSP 下位置环产生的力矩**软件层管不了**，唯一手段是固件的 `limit_cur`(0x7018)。
而规格书里**电流栏是峰值 Apk，转矩常数 kt 却是有效值 N·m/Arms**：

```
limit_cur[Apk] = 保护力矩[N·m] ÷ kt[N·m/Arms] × √2
```

漏掉 `√2` 的后果：实际力矩上限只有预期的 `1/√2 = 70.7%`。

实测（`left_shoulder_roll`, rs-00）：写入 3.378（未修正）→ 堵转实测 **3.54 N·m**；
`3.378 × 1.48 ÷ √2 = 3.535` ✅（差 0.1%），而 `3.378 × 1.48 = 5.00` ❌；
反向验证 `3.378 × √2 = 4.78 Apk` ≈ 规格书额定 4.7 Apk。

症状极具迷惑性：关节**顶不住（推得动）却看起来没到上限**（监控按预期额定算
只显示 71%），且**发烫**——其实已经饱和。

该折算被提成纯函数 `csp_limit_current_from_torque()` 以便单测
（`test_protocol.cpp::ProtocolCsp.CspLimitCurrentConvertsArmsToApkPeak`）。
**只用于由扭矩折算的路径**；URDF `current_limit` 那条兜底本来就是 Apk 口径，
不要再乘。

> ⚠️ `max_safe_torque` **只在 CSP 生效**。MIT 限制力矩走另外三条路：
> ① `write_firmware_limits=true` 写 `torque_limit`(0x700B)；
> ② `encode_mit` 软件钳到型号**峰值**（改不到更小）；
> ③ 上层压 `Kp`（驱动侧没有逐关节增益上限）。
>
> ⚠️ 额定是在 **100 rpm、配 150×150 mm 铝散热板**下测的；本机电机装在关节壳
> 里**没有那块板**，长时间静态保持应把 `max_safe_torque` 调到"刚好够用 +
> 20~30% 余量"。
>
> ⚠️ 夹爪是 `gripper_opening`，**CSP 没有力控** —— 夹住后位置误差持续存在，
> 位置环一直饱和在 `limit_cur`。所以**夹持力 = `max_safe_torque`**，想"轻夹"
> 只能压低它。

## 3.9 运行期使能服务

`/<组件名>/set_enabled`（`std_srvs/SetBool`，组件名 = URDF 的
`<ros2_control name="...">`，如 `LiteLeftArm`）。

- 服务回调跑在**独立线程**（`svc_thread_` + `SingleThreadedExecutor`）。
- ⚠️ 回调**只登记** `pending_enable_`，真正的 Enable/Disable 帧由 RT 的
  `write()` 消费 —— **TX 环是单生产者（`write()`）**，服务线程直接
  `write_command` 会破坏 SPSC 假设。
- 响应文案明确写着"已登记（由下一个控制周期在 RT 线程执行）"。
- 服务在 `on_configure` 成功后只创建一次（`service_setup_done_`）；
  `safety_node_` 之前只挂了个 publisher（不需要 spin），现在必须真 spin 才能收请求。
- CSP 组用它做 mode5→6/7 的使能切换；MIT 组基本不用（MIT 靠 `on_activate` 使能）。

## 3.10 传输层：为什么要有 I/O 线程

```
RT 线程（controller_manager update）         I/O 线程（socketcan_bus.cpp）
  write_command() ──push──▶ tx_ring(64) ──eventfd──▶ epoll_wait
                                                        └─ ::write(fd) 到内核
  read_state()    ◀──pop─── rx_ring(256) ◀───────────────┘   ::read(fd)
```

- `open()` 在 `on_configure`（非 RT，允许阻塞）：`socket/bind/
  SIOCGIFINDEX/SIOCGIFFLAGS`、`O_NONBLOCK`、`CAN_RAW_LOOPBACK=0`、`eventfd`，
  起 io_thread 并（可选）绑核。
- **`open()` 会检查 `IFF_UP|IFF_RUNNING`**：socket+bind 对 DOWN 的接口也会成功，
  但之后每次 read/write 都返回 `ENETDOWN`。宁可让 configure 失败，也不要在
  100 Hz 上刷错误日志。失败文案直接给出 `ip link set <iface> up type can bitrate <rate>`。
- `CAN_RAW_LOOPBACK=0` ⇒ **`candump` 看不到本机发出的帧**；要确认发送量看
  `/sys/class/net/can0/statistics/tx_packets`。
- **RX 每轮最多 64 帧**（`kMaxRxPerCycle`）：给 TX 留确定的上界，避免 RX 洪流
  把控制指令的发送延迟拖到不可预期（带宽本身远未饱和）。
- **TX 暂存重发**（`tx_held_frame_` + 20 ms `kTxHoldTimeout`）：`ENOBUFS/EAGAIN`
  这类**暂时性**拥塞把帧暂存、下一轮重试；超时才计丢帧；硬错误（如 `ENETDOWN`）
  立即计丢。理由：**MIT 指令每拍重发，丢一帧无所谓；但使能帧只发一次，丢了就
  再没有第二次机会** —— 电机将永久保持未使能，这是最难排查的静默失败。
- RX 环满 → `rx_dropped++`；TX 环满 → `tx_failed++`（`write_command` 返回 false）。
  `read()` 用 `tx_failed` 水位差置 `FLAG_TX_QUEUE_OVERRUN`。
- 内核合成的 **error frame / RTR 帧被跳过**，不进入上层解码。

## 3.11 设计权衡与遗留

- **单包合并**：传输层只有这一个消费者，合并省一层 `find_package`。代价：将来
  接第二种执行器要再拆。
- **协议层零 ROS 依赖**（`protocol.hpp` 只依赖标准库）：换来可脱离 ROS 单测；
  代价是不能直接用 `<linux/can.h>`，`CanFrame` 是自定义 POD。
- **恒导出 5 个 command interface**：换来免重启切换；代价是 URDF 必须同步声明 5 个。
- **默认不写固件限值**：换来使能帧不被 TX FIFO 溢出丢掉；代价是"逐关节力矩上限"
  在 MIT 下只能间接实现。
- **默认关主动上报**：换来故障可见性（不遮蔽 RX_TIMEOUT）；代价是 CSP 空闲时
  需要主机主动轮询（多一点点主机侧帧）。
- **整圈偏移锁定一次**：换来读数连续；代价是**电机在激活后被单独断电重连**
  （raw 圈数突变而组件仍 active）时**不会自动重新锁定**，需要 deactivate/activate。
- `joint_index_map.hpp` / `mit_state.hpp` / `loaned_interface_helpers.hpp` 三者在
  **当前插件的源码里没有任何 include 或使用**（`grep` 零命中）——它们是随包移植
  过来的通用工具头，供控制器或将来扩展复用，本身不属于本插件运行路径。

## 3.12 夹爪安全闸：端点校验 / 名义端点 / 增益与力矩包络 / 固件限值

> T2 新增。纯逻辑在 `include/lite_driver/gripper_safety.hpp`（只依赖标准库），
> 单测在 `test/test_gripper_safety.cpp`；驱动侧接线在 `on_init`（解析参数）、
> `load_calibration`（端点 + 校验）、`write()`（MIT 分支）、`on_activate`（写固件）。
> **非夹爪关节的行为完全不变**（见 §3.12.6）。

### 3.12.1 四道闸门一览

| # | 时机 | 判据 | 失败后果 | 代码 |
|---|---|---|---|---|
| 1 | `on_configure`（**仅正常运行**） | 夹爪端点窗口 `0 < span < 360°`，且（配置了的话）在 `[stroke_min_deg, stroke_max_deg]` 内 | **ERROR，configure 失败，整机不启动**（fail-closed） | `load_calibration` → `validate_gripper_windows` |
| 2 | `on_configure` | 无标定时用**名义端点** `default_closed_deg/default_open_deg`（典型 0/330°）；未配置才退回旧恒等 0..1 rad | 退回恒等时 WARN（开度约 57° 后饱和） | `default_gripper_endpoint` |
| 3 | `write()` 每拍（仅夹爪） | `kp ≤ kp_max`、`kd ≤ kd_max`（>0 生效）；effort **恒 0** | 钳位 + `WARN_THROTTLE` + 计数 | `clampGripperGains` / `gripperEffortCommand` |
| 4 | `write()` 每拍（仅夹爪，有反馈时） | 软件力矩包络：`Kp·|err| + Kd·|verr| ≤ torque_limit` | 等比缩放 Kp/Kd + `WARN_THROTTLE` + 计数 | `scaleGainsToTorqueCap` |

### 3.12.2 端点窗口：为什么必须 < 360°，以及标定探针为什么会被拒

夹爪的多圈折算在 **raw 空间**做（见 §3.5/§3.6）：把 `signed_raw` 平移整数个 `2π`
使开度落回 `[closed, open]`。**只有当窗口宽度 < 2π 时整圈数才唯一**——
`turn_folding_applicable()` 用 `< 2π` 判定，不满足就**不平移**（宁可不折算也不瞎猜）。

于是出现一个隐蔽的失效模式：
标定工具（`lite_calibration`）为了反解原始位置，会写一份**探针端点**
`closed=-100 rad / open=+100 rad`（窗口 ≈ **11459°**）。如果这份文件被带到
**正常运行**（`enable_on_activate=true`）：

- 真实行程约 6.09 rad 只占探针窗口的 **3%** ⇒ 开度几乎不动 ⇒「电机在转、夹爪不跟手」；
- 整圈折算被关闭 ⇒ 上电圈数不对时开度直接钉在 0 或 1；
- **而且没有任何 ERROR**（旧行为）。

现在 `load_calibration()` 在**正常运行**（`enable_on_activate=true`）下对每个夹爪
调用 `validateGripperWindowDeg(span_deg, stroke_min_deg, stroke_max_deg)`：

```
span_deg = |open − closed| × 180/π
合法 ⇔ 0 < span_deg < 360         （整圈折算唯一性；2π 本身也拒）
     且 stroke_min_deg ≤ span_deg ≤ stroke_max_deg   （两侧 >0 才检查，含端点）
```

不满足 → `RCLCPP_ERROR`（含实测 span 与允许窗口）+ `return false` →
`on_configure` 返回 `ERROR` → 硬件组件 configure 失败。

> 标定模式（`enable_on_activate=false`）**跳过**校验，探针照常可用 ——
> 这是唯一放行路径。`calibrate.launch.py` 自己就设 `enable_on_activate=false`。
>
> 本机真实端点 span：左 **349.07°**、右 **350.47°**（距 2π 只剩 10.9°/9.5°），
> 典型配置 `stroke_min_deg≈300 / stroke_max_deg≈359` 即可同时容纳真实值、
> 拒绝探针（11459°）与超一圈的坏标定。

日志（成功时逐夹爪一条 INFO）：

```
夹爪 'left_gripper'（can_id=18）端点：closed=-0.3244 rad(-18.59°) open=5.7679 rad(330.47°)
span=349.07°（6.0924 rad），距 2π 余量 10.93°
```

### 3.12.3 名义默认端点：没有标定文件时用什么

| 配置 | 端点（signed_raw 空间） | 行为 |
|---|---|---|
| `default_closed_deg=0, default_open_deg=330`（典型） | `0°..330°` | 整段行程线性；WARN 提示"名义端点、非实标" |
| `default_open_deg<=0`（未配置） | `0..1 rad`（旧恒等） | WARN：开度在约 1 rad(≈57°) 后饱和，之后 ~292° 行程无效（仅向后兼容） |

标定文件里**有**有效 `closed_position/open_position` 时永远优先（名义端点只在
"没有端点"时兜底）。端点单位是 **direction 已应用**的 raw（rad）。

### 3.12.4 MIT 通路的夹爪处理：无前馈 + 增益上限 + 力矩包络

**无前馈**：夹爪的 `raw_eff` 恒 0（`gripperEffortCommand()`）。理由：夹爪没有参与
重力/摩擦辨识，任何 `g( τ)` 外推都是非物理值；而且 `τ_ff ≠ 0` 会让包络失去意义
（包络只能压 Kp/Kd 两项）。

**增益上限**：`kp/kd` 先按 `kp_max/kd_max`（>0 生效）钳位。协议对 kp/kd 是
**无符号编码**，超量程会被 `scale_unsigned_u16` **静默饱和**（"调了没效果"），
这里显式钳位并打 `WARN_THROTTLE`（2 s）+ 累计计数。

**软件力矩包络**（有实测反馈时）：

```
τ      = Kp·(p_des − p) + Kd·(v_des − v) + τ_ff,   τ_ff = 0
|τ|   ≤ Kp·|err| + Kd·|verr|                        （三角不等式）
令 p = Kp·|err|, d = Kd·|verr|, cap = torque_limit_[N·m]
  p + d ≤ cap            → 原样下发（不改动，手感连续）
  p + d > cap            → s = cap / (p + d)，Kp' = s·Kp, Kd' = s·Kd
⇒ Kp'·|err| + Kd'·|verr| = cap  ⇒  |τ| ≤ cap
```

- 等比缩放（而不是只砍 Kp）保持刚度/阻尼比例不变；
- `err = raw_pos − last_raw_position_`（关节→raw 后的目标与最近一帧实测 raw 之差），
  `verr = raw_vel − raw_velocity_from_joint(state_velocity_)`；
- **还没收到过反馈**（`last_raw_valid_==false`）时跳过包络（没有 err 可算），
  此时只保留增益上限；
- 浮点兜底：最多 4 次"按剩余余量再缩"，仍超则 Kp=Kd=0；因此单测可以
  无条件断言 `gripperTorqueRequest(result) ≤ cap`。

> ⚠️ 包络是**逐拍软约束**，不是固件保护：它约束"控制器这一拍能让电机出多大力"。
> 固件侧的 `limit_cur/limit_torque` 仍需 §3.12.5 的写入（或 CSP 的
> `applyCspLimits`）——两者互补。

### 3.12.5 固件限值的写入与回读

打开方式（两种，取 **OR**）：

1. 硬件级 `<param name="write_firmware_limits">true</param>`（旧行为，全关节）；
2. 逐关节 `<param name="write_limits_on_activate">true</param>`（T2 新增，夹爪用）。

打开后 `on_activate` 在**使能帧之后**逐关节写：

| 索引 | 参数 | 值来源 | 条件 |
|---|---|---|---|
| `0x700B` | `limit_torque` | `<param name="torque_limit">` | `> 0` |
| `0x7018` | `limit_cur` | `<param name="current_limit">`（**峰值 Apk**） | `> 0` |

- 逐关节开关路径**每帧间隔 2 ms**（`std::this_thread::sleep_for`）——一次性突发会
  撑爆 gs_usb 的 TX FIFO（ENOBUFS）并丢掉使能帧（历史事故）；硬件级开关路径保持
  旧时序（不加间隔），以免改变已验证行为。
- 日志：逐关节 INFO（`limit_torque/limit_cur` 各自一条）+ 汇总
  `固件限值写入完成：N 帧成功 / M 帧失败`。

**回读核对**（唯一可靠手段，`/joint_states` 看不到固件参数）：

```bash
ros2 run lite_driver robstride_param read 18 700B   # limit_torque
ros2 run lite_driver robstride_param read 18 7018   # limit_cur
```

> ⚠️ 写入是**掉电丢失**的 RAM 参数（类型 18）；本项目**不**用类型 22 保存 flash，
> 所以每次 activate 都要重新写（这正是把开关做进 activate 的原因）。

### 3.12.6 与非夹爪关节的隔离

- `on_init`：新参数缺省 `0` / `false`，普通关节不读它们；
- `load_calibration`：窗口校验只遍历 `is_gripper_opening_joint_ || use_gripper_opening_`
  为真的关节，普通关节完全跳过；
- `write()`：夹爪安全块被 `if (is_gripper_opening_joint_[i] || use_gripper_opening_[i])`
  包住，普通关节走原路径（`cmd_stiffness_/cmd_damping_/raw_eff` 逐字节一致）；
- `on_activate`：逐关节开关默认 `false`，普通关节仍只受硬件级
  `write_firmware_limits` 控制（默认 `false`），且不加 2 ms 间隔；
- CSP 通路未改动（夹爪在 CSP 下的力矩上限仍由 `applyCspLimits` 的
  `max_safe_torque` 决定，见 §3.8）。

---

# 4. 启动命令

> 本文中 `<工作空间根>` = 含 `src/ build/ install/` 的那一层目录。

## 4.1 环境四件事

```bash
cd <工作空间根>
export ROS_HOME="$PWD/roslog" && mkdir -p "$ROS_HOME"   # 不设可能静默退出
export ROS_DOMAIN_ID=<n>                                # 多机必须隔离域
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

## 4.2 构建

```bash
cd <工作空间根>
source /opt/ros/jazzy/setup.bash
colcon build --packages-select lite_driver
source install/setup.bash
```

> ⚠️ 不要加 `--symlink-install`（工程统一普通 build）。构建前确认 `which python3`
> 是 `/usr/bin/python3`（见 §1.5 的 yaml-cpp 0.9 陷阱）。

## 4.3 上机前：先扫总线、ping（**只读**）

```bash
# 拉起 CAN（1 Mbit/s）
sudo ip link set can0 up type can bitrate 1000000

# 扫 ID 范围，确认哪些电机真的在线上
ros2 run lite_driver robstride_discover --iface can0 --scan-from 1 --scan-to 32

# ping 单台（默认只发 GetDeviceId，电机保持失能）
ros2 run lite_driver robstride_ping --iface can0 --id 32

# 诊断：额外发 Enable+Disable 诱发 OperationStatus（会短暂使能）
ros2 run lite_driver robstride_ping --iface can0 --id 32 --read-status
```

**期望输出**：`discover` 打印 `found : N actuator(s)` 与每台 `id=/uid=`；
`ping` 打印 `RX  id=0x…` 与 `GetDeviceId reply … uid=…`。
**不对说明什么**：两个工具都会在接口没拉起时明确报错并给出 `ip link` 修复命令；
`found: 0`（退出码 3）说明没有电机应答 —— 先查供电 / 接线 / ID。

## 4.4 单轴台架测试（不拉起整机）

launch 参数（三个 launch 完全一致）：

| 参数 | 默认 | 说明 |
|---|---|---|
| `can_interface` | `can0` | SocketCAN 接口名 |
| `can_id` | `32` | 电机 CAN ID（1..127） |
| `model` | `rs-02` | `rs-00`..`rs-06`（launch 描述里写的是 `rs-00..rs-04`，实际 `limits_for_model` 支持到 `rs-06`） |

```bash
# launch 的设计意图：插件每拍发 MIT(0,0,0,0,0)（forward_mit 无命令发布者时
# 保持 0 初值），电机柔顺可手推
ros2 launch lite_driver single_robstride.launch.py \
    can_interface:=can0 can_id:=32 model:=rs-02
```

验证内容：总线能否打开、状态接口读数是否正确、5 个命令接口是否被正确声明。

要给指令（**首次务必先看 `/joint_states` 拿到当前位置**）：

```bash
ros2 topic list | grep forward_mit_controller    # 确认话题名
ros2 topic echo /joint_states --once             # 拿当前角度
ros2 topic pub -r 100 /forward_mit_controller/commands \
    std_msgs/msg/Float64MultiArray "{data: [<当前角度>,0,0,20,0.5]}"
```

> ⚠️ `position=0` 会命令电机**去零点**。要"保持"，`position` 必须填当前实测
> 位置（数据顺序 = `interface_names`：position / velocity / effort / stiffness /
> damping）。

另两个 launch（`forward_mit_controller` 以 `--inactive` 加载，需手动激活）：

```bash
ros2 launch lite_driver single_robstride_jtc.launch.py can_interface:=can0 can_id:=32
ros2 launch lite_driver single_robstride_gui.launch.py can_interface:=can0 can_id:=32

# 手动激活（建议先看一眼 /joint_states；激活前控制接口值为 0，即零力矩）
ros2 control switch_controllers --activate forward_mit_controller
```

> ⚠️ 三个 launch 的 docstring 都声称会激活 / 切换一个 `zero_torque_controller`
> —— **该控制器在 `test/single_*_controllers.yaml` 里根本没有声明**（只有
> `joint_state_broadcaster` 与 `forward_mit_controller`）。照 docstring 抄
> `--deactivate zero_torque_controller` 会报找不到控制器；以 YAML 为准。

滑块 GUI（依赖 `python_qt_binding`）：

```bash
ros2 run lite_driver mit_slider_gui --state-topic /joint_states
```

> ⚠️ GUI 默认 `--state-topic` 是 `/lite/joint_states`，与单轴台架的
> `/joint_states` 不同；不覆盖参数时实测读数会一直显示 waiting。

## 4.5 归零与零点约定（**持久化**）

```bash
# ⚠️ 先停掉 bringup，否则总线争用会让回读误报失败
ros2 run lite_driver set_zero can0 11 12 13 --check            # 只读
ros2 run lite_driver set_zero can0 11 12 13 --yes              # 归零 + zero_sta=1 + 保存
ros2 run lite_driver set_zero can0 11 12 13 --yes --skip-zero-sta   # 只归零
ros2 run lite_driver set_zero can0 11 12 13 --yes --zero-sta 0      # 约定改回 0~2π
```

> ⚠️ 类型 6 自带持久化（断电不丢）；`zero_sta` 需要**类型 18 写 + 类型 22 保存 +
> 重新上电**才生效。类型 22 保存的是"当前**所有**可存储变量"，所以工具在保存前
> 会**显式写回 `run_mode=0`**，防止残留的 CSP 模式被永久固化。
> 固件需 ≥ 0.0.3.0（实测 0.0.3.22 可用）。

## 4.6 验证

```bash
# 状态接口有数、频率合理
ros2 topic hz /joint_states
ros2 topic echo /joint_states --once

# 安全状态（变化时才发 + latched；刚起来应至少有一条 OK）
ros2 topic echo /safety_status --once

# 运行期使能服务存在（组件名取自 URDF）
ros2 service list | grep set_enabled
ros2 service call /LiteLeftArm/set_enabled std_srvs/srv/SetBool "{data: true}"
```

**期望**：`/joint_states` 有 3 个字段（position/velocity/effort）且随姿态变化；
`/safety_status` 的 `level=0`、`source="lite_driver/<iface>"`。
**不对说明什么**：某关节永远不出现 → 该电机零帧（查零帧 WARN / `discover`）；
`level=2` → 看驱动日志里被点名的关节与 `fault_bits` 解码。

## 4.7 排查速查

| 现象 | 根因 | 处理 |
|---|---|---|
| configure 报 `Interface 'can0' is not up` | CAN 口没拉起 | `sudo ip link set can0 up type can bitrate 1000000` |
| 插件加载失败 / `libyaml-cpp.so.0.9` | 构建环境混入 conda | 用系统 python 重建；`ldd install/lite_driver/lib/liblite_driver.so \| grep yaml-cpp` |
| 命令通路坏了但 `/joint_states` 一直在更新 | 误开了类型 24 主动上报（刷新心跳） | 保持 `active_report:=auto`（恒关），靠零-MIT 轮询 |
| 关节读数相对上一拍跳整整 2π | 旧逐周期折算 | 现行"上电锁定一次"已修；若仍越界属如实上报，查 `homing_offset`/URDF 限位 |
| 夹爪"电机在转、夹爪不跟手" | 用了恒等端点（没标定/没重建 install） | 重跑标定；`colcon build --packages-select lite_calibration` 后重启 |
| `set_zero` 回读总是"未归零" | `ros2_control_node` 在抢总线 | 停掉 bringup 再跑 |
| 电机顶不住 / 推得动 / 发烫，监控只显示 ~71% | CSP `limit_cur` 漏了 `√2` | 已修；确认日志里折算后电流含 `×√2` |
| 日志有 `tx ring full` / `FLAG_TX_QUEUE_OVERRUN` | TX 环或内核队列满（ENOBUFS） | 检查 `write_firmware_limits` 是否被打开、总线是否拥塞 |
| `/safety_status` 只有 `flags=0x2 [RX_TIMEOUT]` 不知道是谁 | 只有总线级 flag | 看驱动日志中逐关节点名的 WARN（含 can_id 与断了多久） |
| `enable_on_activate=false` 后读不到姿态？ | 旧文档的错误说法 | 不成立：`write()` 仍每拍发 MIT 帧，`/joint_states` 照常更新 |

---

# 5. 更新说明

> 逐次变更的完整说明（症状、根因、修法、验证）在工作空间根
> `.push_repo/CHANGELOG_*.md`，一个主题一份。下面只筛出**与 lite_driver 相关**的。

## 5.1 演进脉络

| # | 主题 | 解决了什么（与本包相关的部分） |
|---|---|---|
| 1 | **多圈折算**（`CHANGELOG_turn_folding.md`） | `raw` 多圈累计而 `homing_offset` 是单圈量 → 圈数一变差 `2πk`。实机切 HOLD 时个别关节猛冲顶死（`left_shoulder_roll` 偏差 123 N·m、`left_elbow_pitch` 246 N·m，固件报堵转过载）。修法：读、写**成对**折算，且**折算先于 clamp** |
| 2 | **整圈偏移改为「上电锁定一次」**（`CHANGELOG_turn_lock_once.md`） | 旧**逐周期**折算在运动短暂越过软限位时找不到合法圈数，会发布 `naive = 真值 − 2π`，相对上一拍**跳整整 2π**（实机 6 个关节复现，真值只超限位 0.006~0.035 rad）。改成首帧锁定 `k`、此后固定不变，读写成对 → `q` 对 `raw` 连续 |
| 3 | **夹爪开度通路 + 故障位解码 + 新工具 `set_zero`**（`CHANGELOG_gripper_fault_diag_calibration.md`） | ① 夹爪此前被当**弧度**关节（RViz 手指几乎不动、开度很快饱和）→ 引入 `interface_type=gripper_opening` 与 raw 空间整圈偏移；② `fault_bits` 不再被丢成笼统 `FLAG_MOTOR_FAULT` → `describe_fault_bits()` 逐位点名；③ 新增 `set_zero`（类型 6 + `zero_sta`）；④ 订正"`enable_on_activate=false` 读不到姿态"的错误说法；⑤ 多圈折算窗口从"中点 ±π"改回 **URDF 区间本身**并加浮点容差 |
| 4 | **CSP 通路闭环：零-MIT 帧主动轮询**（`CHANGELOG_csp_path_bridge_mode_entry.md`） | CSP 反馈从依赖类型 24 改为驱动**主动轮询**（`pollStaleJoints()`，`poll_interval_ms` 默认 100 ms）；`ActiveReportPolicy::Auto` 改为**恒关**；`write()` CSP 分支加三重门控；新增 `poll_frames_sent_` 计数。实测证伪了上游固件文档"只有类型 24/6 能触发 type-2" |
| 5 | **CSP 力矩上限 √2 口径 + 型号规格表**（`CHANGELOG_csp_torque_caliber_and_monitor.md`） | `limit_cur = 保护力矩 ÷ kt(N·m/Arms) × √2`；新增 `ModelTorqueSpec` 与 `torque_spec_for_model()`；`max_safe_torque` 未配置时用型号额定兜底、超峰值钳位告警；提纯函数 `csp_limit_current_from_torque()` 以便单测 |

## 5.2 仍然存在的已知问题

| 问题 | 影响 | 依据（源码） |
|---|---|---|
| `FLAG_POSITION_CLAMPED` **从未置位** | 命令被钳位时无日志，无法区分"正常截断"与"换算出错被掩盖" | 全包 `grep` 零命中 |
| `decode_status()` **未解码 `mode_state`**；`FLAG_SERVO_DROP` / `FLAG_ESTOP` 从不置位 | 无法检测"掉出伺服态（能读不能控且不报错）"与急停 | `protocol.hpp::decode_status` 只取 fault_bits；`SafetyStatus.msg` 定义了位但驱动未用 |
| **`active_report:=on` 在 CSP 下不生效** | 想在 CSP 诊断主动上报时，实际不会打开 | `on_activate` 的 CSP 分支在 MIT 的 `applyActiveReport` 逻辑**之前** `return SUCCESS`；头文件注释却写"`on`: 恒开"、另一处写"auto = CSP 开 / MIT 关"——**均与实现不符** |
| **`set_zero` 关主动上报的字节与驱动不一致** | 第 1 步用 `encode_control(ActiveReport, …, &off, 1)`（`data[0]=0`），而 `protocol.hpp` 与 `test_protocol.cpp` 都钉死使能字节在 **`data[6]`** | `set_zero.cpp` vs `encode_active_report()`；不确认 firmware 是否两者都认 ⇒ **待核实** |
| **CSP 的 `current_limit` 兜底分支不可达** | 文档宣称的"型号未知时退回峰值口径"实际永远不会发生 | `model` 缺省 `rs-02`、未知型号 ERROR ⇒ `model_rated_torque_ > 0` 恒成立 ⇒ 总走扭矩折算 |
| **激活后电机被单独断电重连不会重新锁定整圈** | raw 圈数突变而组件仍 active ⇒ 关节角可能偏 `2πk`，需 deactivate/activate | `turn_locked_` 只在首帧锁定、只在 `on_activate` 复位 |
| **夹爪标定跨度离整圈只差约 11°** | 整圈锁定要求窗宽 < 2π；合法但余量小，开度偶发跳到 0/满时先查 `closed/open` | `turn_folding_applicable()` + 标定值（设计意图 320°） |
| **√2 力矩修复尚未上机验证** | 修复后所有关节最大出力变大 41% | `CHANGELOG_csp_torque_caliber_and_monitor.md` §9 |
| **`can_id` 不做唯一性校验** | 两个关节写同一个 `can_id` 时 `can_id_to_index_` 后者覆盖前者，前者的反馈被静默路由到后者 | `on_init` 只校验范围 |
| **`package.xml` 缺 `ament_cmake_gtest` 的 `test_depend`** | 干净环境下 `colcon test` 可能找不到 gtest 依赖 | `CMakeLists.txt` `find_package(ament_cmake_gtest REQUIRED)` vs `package.xml` |
| **`mit_slider_gui` 的依赖表述错误** | 源码用 `python_qt_binding`(Qt)，`package.xml`/`CMakeLists.txt`/旧 README 却写 tkinter，且未声明 Qt `exec_depend` | `src/tools/mit_slider_gui.py` 顶部 import |
| **`single_robstride_jtc/gui.launch.py` 重复 spawn** | 同一个 `--inactive` spawner 被列入 `LaunchDescription` 两次 | launch 源码中 `forward_mit_spawner` 赋值两次、列表出现两次 |
| **三个 launch 的 docstring 都提到 `zero_torque_controller`** | 该控制器在 `test/single_*_controllers.yaml` 里**未声明**，照抄 switch 命令会报错 | `grep zero_torque test/ launch/` 只命中注释/docstring |
| **`baudrate` / `collision_enabled` 被静默忽略** | 碰撞/堵转保护完全没有；波特率必须靠 `ip link` | 全包 `grep` 零命中 |

> ⚠️ 另有**两处旧文档与源码矛盾**（以源码为准）：
> ① `src/README.md` §5.2 把 `limit_spd` / `acc_rad` / `max_safe_torque` /
> `control_mode` 列入"被驱动静默忽略"——**这四个都被真实读取**；
> ② `架构总览.md` 说驱动"保留 `Phase`（电机物理相位事实）"——当前源码里
> **没有 `Phase`**（四态状态机已删除，头文件有明确记载）。

## 5.3 测试与回归

```bash
cd <工作空间根>
colcon test --packages-select lite_driver
colcon test-result --verbose
```

**功能测试（gtest，共 65 个用例）**

| 测试文件 | 用例数 | 覆盖内容 |
|---|---|---|
| `test_protocol.cpp` | 20 | `run_mode`(u8) 值落在 `data[4]`；`loc_ref`(f32) 布局；类型 17 请求/应答（回显 index + f32 小端）；主动上报使能字节在 **`data[6]`**；类型 2 与类型 24 共用布局；`fault_bits` 取自 `extra_data` 高字节；缩放互逆（≤1 LSB）；kt 逐型号；`csp_limit_current_from_torque` 的 Arms→Apk（含"复现实测 3.54 N·m"）；力矩规格表；**峰值与 `MitLimits::torque` 一致**；类型 22 保存帧 `01..08` |
| `test_turn_folding.cpp` | 20 | 锁定后任意圈数读到同一关节角；锁定写回精确往返；区间内初值锁到 0 圈；`left_wrist_pitch` / `left_shoulder_yaw` 的 2π 跳变回归；跨限位连续性；锁定后不再重算；**反例：只锁读 ⇒ 差 2π；只删 clamp ⇒ 往返破坏**；行程 ≥2π / 无限位时不锁定；7 个真实关节行程都窄于一圈；夹爪 raw 空间锁定、线性映射、读写精确往返、窗宽必须 <2π、**标定探针窗口保持恒等** |
| `test_fault_bits.cpp` | 6 | 0 → 空串；逐位名称；**过温必须是 bit2**（驱动据此置 `FLAG_TEMPERATURE_LIMIT`）；多位按位序拼接；未知位不掩盖已知位 |
| `test_gripper_safety.cpp` | 19 | 窗口换算（5.76/6.09/6.28/6.98/200 rad）；`0<span<360°`（2π 本身被拒）；**标定探针 ±100 rad 被判非法**（正常运行 configure 必须失败）；`stroke_min/max` 含端点、单侧配置；默认端点 0/330° 与旧恒等 0..1 的区分；增益上限（负值/非有限→0）；**包络 5000 组随机断言 `kp·|err|+kd·|verr| ≤ cap` 且 `|τ| ≤ cap`**；等比缩放不改比例；effort 恒 0 |

> ⚠️ `test_turn_folding.cpp` 里的算法是**独立复刻**（不复用头文件，因为驱动是
> ROS 插件会拖进整个 ROS）。**改算法必须同步两边** —— 测试只钉行为，不会自动
> 发现两边漂移。
>
> 📌 与上面相反，`test_gripper_safety.cpp` **直接 `#include` 产品的
> `include/lite_driver/gripper_safety.hpp`**（该头文件零 ROS 依赖）—— 它钉的
> 就是生产代码本身，不存在"两边漂移"。以后加夹爪判据请优先走这条路，
> 不要再复制一份算法。

**lint**：`ament_lint_auto` 带入的 7 个套件（cppcheck / cpplint / flake8 /
lint_cmake / pep257 / uncrustify / xmllint）；`copyright` 检查在 `CMakeLists.txt`
里刻意放宽（本包用包级 LICENSE，不逐文件加版权头）。

> ⚠️ 统计数字**被陈旧产物虚高过**（已删除测试的结果 XML 会留在 `build/`）。
> 对不上时先 `rm -rf build/lite_driver install/lite_driver` 再重跑。
