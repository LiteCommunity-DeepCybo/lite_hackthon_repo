# lite_bringup —— Lite 双臂机器人的装配层（launch + 控制器 yaml）

> 这是整套工程的**装配层**：它自己不产生任何数据、不做任何决策、没有一行
> 业务逻辑，也**不含任何节点**。它唯一做的事，是**按一批 launch 参数，把
> `ros2_control` 硬件、控制器、`lite_bridge`、可视化和关节补全这些组件
> 一次装好、并把同一份关节清单/协议/话题名**同时注入到多个消费者**。
>
> 它负责：选择**驱动协议**（`control_mode:=`，`controller:=` 留空即自动跟随）、
> 选择**关节集合**（`mode:=`）、生成 URDF（调 `xacro` 发 `robot_description`）、
> 拉起 `controller_manager` 与各 spawner、把**数据源白名单**与**桥的协议开关**
> 透传给 `lite_bridge`、给出 RViz 配置。
>
> 它**不负责**：电机帧编解码（`lite_driver`）、控制语义/激活斜坡（`lite_controller`）、
> 多源仲裁与模式编排（`lite_bridge`）、URDF/限位/`can_id`（`lite_description`）、
> 标定求解（`lite_calibration`）。它只是"把这些包名和参数拼成一条命令行"。
>
> ⚠️ 本包最容易被忽视、也最容易出事的地方是：**同一份关节列表有三个消费者**
> （驱动 / 控制器 / 桥），而它是**唯一事实来源**。任何两份漂移都不会报错，
> 只会静默拒绝每一帧命令。

**文档导航**

| 你想知道 | 看哪里 |
|---|---|
| 这个包是什么、有哪些文件、参数怎么摆 | [§1 简要说明与文件配置](#1-简要说明与文件配置) |
| 有哪些组件被拉起、参数注入到谁 | [§2 信息流动](#2-信息流动) |
| 校验规则、四份 yaml 的差别、踩过的坑 | [§3 原理说明](#3-原理说明) |
| **从零到跑起来的完整命令 + 全部 launch 参数** | [§4 启动命令](#4-启动命令) |
| 改过什么、还剩哪些已知问题 | [§5 更新说明](#5-更新说明) |

> 本文中 `<工作空间根>` = 你 clone 后含 `src/ build/ install/` 的那一层目录；下同。
> 所有命令都先 `cd <工作空间根>` 再执行，工作区内的路径一律用相对路径。

---

# 1. 简要说明与文件配置

## 1.1 这是什么

一个**纯装配包**（`ament_python` 构建，但 `entry_points` 为空）。跑起来之后：

- `lite_description` 的 `lite.urdf.xacro` 被 `xacro` 展开成 URDF，其中
  `<ros2_control>` 段的关节数由 `mode:=` 决定（14 或 16）；
- `controller_manager`（`ros2_control_node`）读该 URDF，实例化 **2 个硬件组件**
  （`LiteLeftArm` / `LiteRightArm`，或 fake 模式下的 mock 组件）；
- **一组控制器**按 `controller:=` 加载/激活（MIT 组 0–2、CSP 组 5–7、
  或 ROS 标准 `joint_trajectory_controller`）；
- `joint_state_broadcaster` 发布 `/joint_states`；
- `lite_bridge`（默认开）提供唯一的模式入口 `/lite_bridge/set_mode` 与
  数据源仲裁入口 `/lite_bridge/motion_command`；
- 可选：`lite_bridge` 的关节补全节点 `joint_state_completer_node`（按需启动）、`rviz2`（默认关）。

它**不**包含：任何 Python 节点、任何算法、任何话题的直接收发。删掉整个包，
`lite_driver` / `lite_controller` / `lite_bridge` 依然能被手工用 `ros2 run`
逐个起起来 —— 本包只是那条"正确的命令行"的固化。

## 1.2 关键产物与对外契约

| 产物 | 路径 | 作用 |
|---|---|---|
| 主 launch | `launch/lite_bringup.launch.py` | 唯一入口；31 个 `DeclareLaunchArgument` + 一个 `OpaqueFunction(_build)` |
| MIT 组配置 | `config/controllers_mit.yaml` | `controller:=modes`（默认）时加载，三控制器 |
| CSP 组配置 | `config/controllers_csp.yaml` | `controller:=csp` 时加载，三控制器 |
| 轨迹配置（16 关节） | `config/controllers.yaml` | `controller:=trajectory` + `mode:=arms_grippers` |
| 轨迹配置（14 关节） | `config/controllers_arms_only.yaml` | `controller:=trajectory` + 其余 mode |
| RViz 配置 | `config/lite_bringup.rviz` | 订阅**标准** `/robot_description` 的 RobotModel |
| 包标记 | `resource/lite_bringup`（空） | ament 索引资源标记 |

**对外契约（本包保证的）**：

1. **关节列表的单一来源**：`arm_joints`（每臂关节，逗号分隔）× `mode`
   → 同一份 `canonical_joints` 同时注入控制器（spawner `--controller-ros-args`）
   与桥（`canonical_joints` + `use_grippers`）。yaml 里**刻意不写 `joints`**。
2. **控制器的 `type` 与 `update_rate`** 由 launch 内联进 `cm_params` 交给
   `ros2_control_node`，**不**经过 `--params-file`（规避二次施加，见 §3.5）。
3. **桥的命令下发话题**由 `controller:=` 决定（`mit_command_topic` /
   `csp_command_topic`）；协议开关 `initial_control_mode:=auto` 时跟随它。
4. **数据源白名单**由 `source_names` 等四个参数透传；留空 = 不认任何源。

## 1.3 目录与文件配置

```
lite_bringup/
├── launch/
│   └── lite_bringup.launch.py     # 唯一 launch：DeclareLaunchArgument × 31 + _build()
├── config/
│   ├── controllers_mit.yaml       # controller:=modes（默认）—— MIT 组三态
│   ├── controllers_csp.yaml       # controller:=csp        —— CSP 组三态
│   ├── controllers.yaml           # controller:=trajectory + arms_grippers（16 关节）
│   ├── controllers_arms_only.yaml # controller:=trajectory + 其余 mode（14 关节）
│   └── lite_bringup.rviz          # RViz：RobotModel 订阅 /robot_description
├── lite_bringup/
│   └── __init__.py                # 空文件；ament_python 包标记，无任何节点
├── resource/
│   └── lite_bringup               # 空文件；ament 索引标记
├── setup.py                       # 安装 launch/ 与 config/；entry_points 为空
├── setup.cfg                      # script_dir / install_scripts
└── package.xml                    # ament_python；声明被编排的各 exec_depend
```

### 1.3.1 `launch/lite_bringup.launch.py`

结构只有两块：`generate_launch_description()` 里**只声明 31 个 launch 参数**，
真正的组装全部发生在 `OpaqueFunction(function=_build)` 里 —— 因为
`controller` / `mode` / `arm_joints` 的取值要到 launch 阶段才能
`perform(context)`，参数之间还有**校验**与**派生**（见 §3）。

launch 内用到的辅助函数：

| 函数 | 作用 |
|---|---|
| `_as_bool(v)` | `'1'/'true'/'yes'/'on'`（大小写不敏感）→ `True`，其余 `False` |
| `_as_list(v)` | 逗号分隔字符串 → 去空白的字符串列表 |
| `_canonical_from_arm_joints(spec)` | `"臂:j1,j2;臂2:j3"` → 展平的关节名列表（臂序 + 臂内序） |
| `_joints_for_mode(joints, mode)` | `mode=='arms_grippers'` 保留全部；否则剔除**严格以 `_gripper` 结尾**的名字 |
| `_derive(raw, default_fn, what, conv)` | 数据源数组留空则派生、填了但个数不符则**抛 `RuntimeError`** |

### 1.3.2 四份控制器 yaml 的差异（核心对照）

四份文件不是"同一份的变体"，而是**两条正交的轴**（控制器集合 vs 关节数）
选出来的四格：

| 文件 | 何时被选 | 加载的控制器（class） | `joints` 从哪来 | 该文件里写的自身参数 |
|---|---|---|---|---|
| `controllers_mit.yaml` | `controller:=modes`（默认） | `zero_torque_controller`（ZeroTorqueController）、`hold_controller`（HoldController）、`tracking_controller`（TrackingController） | **launch 注入**（`zero_torque` 整块不声明） | `hold_controller`: `stiffness_scalar: 0.0`、`damping_scalar: 0.5`、`damping: [14 个]`、`gravity_comp_enabled: true`、`gravity_feedforward_ratio: 1.0`、`zero_force_drag: true`、`torque_limit_scalar: 5.0`、`ramp_duration: 0.5`；`tracking_controller`: `stale_command_policy: passive`、`stale_command_timeout_ms: 100` |
| `controllers_csp.yaml` | `controller:=csp` | `csp_monitor_controller`（CspMonitorController）、`csp_hold_controller`（CspHoldController）、`csp_tracking_controller`（CspTrackingController） | **launch 注入**（monitor/hold 整块不声明） | 仅 `csp_tracking_controller`: `stale_command_timeout_ms: 100` |
| `controllers.yaml` | `controller:=trajectory` **且** `mode:=arms_grippers` | `arm_controller`（`joint_trajectory_controller/JointTrajectoryController`） | **本文件硬编码 16 个**（含 `left_gripper`/`right_gripper`） | `command_interfaces: [position]`、`state_interfaces: [position, velocity]`、`allow_partial_joints_goal: true`、`open_loop_control: false`、`constraints: {stopped_velocity_tolerance: 0.05, goal_time: 0.5}` |
| `controllers_arms_only.yaml` | `controller:=trajectory` 且 `mode` 为其余值 | 同 `arm_controller` | **本文件硬编码 14 个**（无夹爪） | 与上一份相同 |

三份共同点：

- 都有 `joint_state_broadcaster` 块，且 `frame_id: world_root`
  （必须等于 URDF 根连杆，否则 RViz 里 Fixed Frame `world_root` 与
  `/joint_states` 的 `base_link` 对不上、模型静止）。
- 都保留了 `controller_manager: ros__parameters: update_rate: 100` 与各控制器
  `type` —— 但**launch 不用这块**（用内联 `cm_params`），保留只为这些文件
  仍能**单独**用于手工调试。
- `controllers_mit.yaml` 与 `controllers_csp.yaml` **刻意不写 `joints`**；
  两份 trajectory 文件**仍各自硬编码**一份（第四条列表，见 §5.2）。

> ⚠️ **不要用 YAML 锚点**（`&anchor` / `*ref`）在这四份文件里合并关节列表：
> ROS 2 的参数解析器（rcl）不支持，会直接报
> `Sequences can only be values and not keys in params`，而 `yaml.safe_load`
> 能解析 —— 本地校验会通过、运行期才炸。

> ⚠️ **无自身参数的控制器必须"整块不声明"**，不能留空的 `ros__parameters:` ——
> 那会被解析成 `None` 而报错。这就是 `zero_torque_controller` /
> `csp_monitor_controller` / `csp_hold_controller` 在三份 yaml 里都不出现的原因。

### 1.3.3 `config/lite_bringup.rviz`

只为 RViz 的 `RobotModel` 显示服务，关键字段：

| 字段 | 值 | 含义 |
|---|---|---|
| `Description Source` | `Topic` | 从话题读 URDF，不是从文件 |
| `Description Topic` | `/robot_description` | **标准**话题 —— 本 launch 的 RSP 就发这里 |
| `Durability Policy` | `Transient Local` | latched，后加入也能拿到 |
| `Fixed Frame` | `world_root` | 与 JSB 的 `frame_id`、URDF 根连杆一致 |
| `Displays` | Grid（开）、RobotModel（开）、TF（关） | TF 显示默认关闭以减少杂乱 |

> ⚠️ 为什么用**本包**的 rviz 而不是 `lite_description` 的：后者那份的
> Description Topic 是 `/lite_description/robot_description`（给独立可视化
> RSP 用的），而本 launch 的 RSP 发标准名 —— 用它会让 RViz 监听一个空话题、
> 模型不显示。所以 `rviz_config` 默认指向本包。

### 1.3.4 `setup.py` / `setup.cfg` / `package.xml` / `resource/lite_bringup`

- `setup.py`：`data_files` 把 `launch/*.py` 装到 `share/lite_bringup/launch`、
  `config/*` 装到 `share/lite_bringup/config`；`entry_points` **刻意为空**
  （历史上的上层聚合节点 `lite_mode_mux` 已删除，其职责被 `lite_bridge` 的
  `bridge_node` 吸收）。
- `setup.cfg`：`script_dir` / `install_scripts` 指向 `lib/lite_bringup`。
- `resource/lite_bringup`：空文件，仅作 ament 索引标记。
- `package.xml`：`ament_python` 构建；`exec_depend` 列出被编排的包：
  `lite_calibration`（`calibration_file` 默认值指向它的安装文件）、`launch`、
  `launch_ros`、`rclpy`、`robstride_msgs`、`std_srvs`、`controller_manager`、
  `joint_state_broadcaster`、`joint_trajectory_controller`、
  `robot_state_publisher`、`rviz2`、`xacro`、`lite_description`、`lite_driver`、
  `lite_bridge`、`lite_controller`。

## 1.4 路径与依赖约定

- **命令全部在 `<工作空间根>` 执行**，因为 `FindPackageShare` 依赖
  `source install/setup.bash` 后的 ament 索引，且 `calibration_file` 的默认值
  是**本包在运行时算出**的 `lite_calibration` 安装路径（不是硬编码机器路径）。
- **本包可移植**：launch 里没有任何绝对机器路径；`calibration_file` / `rviz_config`
  默认值都用 `FindPackageShare(...)` + `PathJoinSubstitution` 求值。
- **依赖方向是单向的**（见 [`../架构总览.md`](../架构总览.md) §8）：
  `lite_bringup` 依赖 `lite_description` / `lite_driver` / `lite_controller` /
  `lite_bridge` / `robstride_msgs` / `lite_calibration`，反过来它们不依赖本包。
  本包与它们之间**没有编译期耦合**，只通过"启动命令行 + 话题/服务"耦合。
- ⚠️ 本包**没有 `config_file` 参数**（与上游 `lite_canopen_bringup` 的区别）：
  驱动的配置（关节、`can_id`、方向、限位、型号、`control_mode`）全部在 URDF 的
  `<ros2_control>` 段里，由 `xacro` 参数注入。

## 1.5 环境与构建

- ROS 2 **Jazzy**；`xacro`、`rviz2`、`controller_manager` 等来自系统安装。
- 构建（在工作空间根）：

  ```bash
  cd <工作空间根>
  source /opt/ros/jazzy/setup.bash
  colcon build --packages-select lite_bringup
  source install/setup.bash
  ```

- ⚠️ 构建环境里不要混入 conda / 其它 Python 发行版（会通过 `PATH` 找到不兼容的
  `yaml-cpp`，导致 `lite_driver` 插件加载失败、`controller_manager` 起不来）。
  本包本身是纯 Python，但它是整条链的入口，驱动挂了这里就会看到 spawner 失败。

---

# 2. 信息流动

> 本包**自己**不发布、不订阅、不提供服务。下面讲的是**它装配出来的**数据流与
> 启动时序；只涉及本包"把哪个参数注入到谁"。

## 2.1 本包拉起的组件清单

| 组件 | 可执行 | 启动条件 | 关键参数来源 |
|---|---|---|---|
| `ros2_control_node` | `controller_manager/ros2_control_node` | 总是 | `cm_params`（内联：`update_rate` + 各控制器 `type`）；URDF 由它订阅 `/robot_description` |
| `robot_state_publisher` | `robot_state_publisher/robot_state_publisher` | 总是 | `robot_description`（`xacro` 展开结果）；`joint_states` remap → `joint_states_in` |
| spawner × 1（JSB） | `controller_manager/spawner` | `start_joint_state_broadcaster:=true` | 加载并激活 `joint_state_broadcaster` |
| spawner × 1（从控制器） | 同上 | `start_controllers:=true` | `--inactive` 加载 `hold_controller` + `tracking_controller`（或 CSP 的 `csp_hold` + `csp_tracking`） |
| spawner × 1（主控制器） | 同上 | `start_controllers:=true` | 激活 `zero_torque_controller`（modes）/ `csp_monitor_controller`（csp）/ `arm_controller`（trajectory） |
| `joint_state_completer_node` | `lite_bridge/joint_state_completer_node` | `start_rviz:=true` **且** `mode != arms_grippers`（见 §3.7） | 节点名 `lite_joint_state_completer`，命名空间 `lite_js`，`source_topic: /joint_states`，`rate: 30` |
| `lite_bridge` | `lite_bridge/bridge_node` | `start_mode_mux:=true` | 见 §2.2 |
| `rviz2` | `rviz2/rviz2` | `start_rviz:=true` | `-d <rviz_config>` |

三个 spawner **串行**执行，且都在 `TimerAction(period=spawner_delay)` 之内
（默认 5.0 s），顺序固定：JSB → 从控制器 → 主控制器。原因见 §3.4。

## 2.2 参数注入图（本包的核心工作）

```
                       arm_joints (默认含夹爪) ──┐
mode ──┬─────────────────────────────────────┐ │
       │                                     │ │
       │  xacro: mode=, use_fake_hardware=,  │ │
       │  can_interface_left/right=,         │ │
       │  control_mode=, calibration_file=,  │ │
       │  enable_on_activate=, collision_enabled=,
       │  limit_spd=, acc_rad=, use_sim:=false
       ▼                                     │ │
  lite.urdf.xacro ──robot_description──▶ robot_state_publisher ──/robot_description──▶ controller_manager
                                                 │
                                                 └─(订阅 joint_states)──▶ joint_states_in (默认 /lite_js/joint_states)

  _canonical_from_arm_joints(arm_joints) ──▶ _joints_for_mode(…, mode) ──▶ canonical_joints
                                                                              │
        ┌─────────────────────────────────────────────────────────────────────┤
        │ spawner --controller-ros-args=-p joints:=[…]                        │
        ▼                                                                     ▼
  zero_torque/hold/tracking（或 csp_* / arm）                     lite_bridge.canonical_joints
                                                                  lite_bridge.use_grippers=(mode=='arms_grippers')

  controller:= ──▶ ctrl_file（controllers_mit/csp.yaml / controllers{,_arms_only}.yaml）
              ──▶ cm_params 的 type 表
              ──▶ primary_controller / inactive_controllers
              ──▶ bridge_mit_topic / bridge_csp_topic

  initial_control_mode:=auto ──▶ 'mit' if controller=='modes' else 'csp' ──▶ 桥 initial_control_mode

  source_names/priorities/exclusive/timeouts_ms ──(非空才注入)──▶ 桥的四个 source_* 参数
  arm_names ──▶ 桥 arm_names；update_rate ──▶ cm_params；spawner_delay ──▶ TimerAction
```

## 2.3 启动时序（一次 `ros2 launch` 实际发生了什么）

| 阶段 | 谁 | 发生什么 |
|---|---|---|
| ① 声明参数 | launch | 注册 31 个 `DeclareLaunchArgument`（不做任何求值） |
| ② 求值 + 校验 | `_build(context)` | `perform()` 取值；校验 `controller` 合法；校验 `controller`↔`control_mode`；派生 `canonical_joints`、数据源数组、话题名；**任一校验失败 → launch 直接报错退出** |
| ③ 起常驻节点 | launch | 立即起 `ros2_control_node`、`robot_state_publisher`（两者无依赖关系，同时起） |
| ④ 出 URDF | RSP | `xacro` 展开 → 发布 `/robot_description`（latched）→ CM 订阅 |
| ⑤ 硬件配置 | CM → 驱动 | 解析 `<ros2_control>`：打开 SocketCAN、加载标定、配置电机（真机模式下这一步最慢） |
| ⑥ 等 `spawner_delay` | `TimerAction` | 默认 5.0 s，等 CM 服务就绪；硬件初始化慢时可加大 |
| ⑦ 加载 JSB | spawner #1 | `joint_state_broadcaster` 被加载并激活 → `/joint_states` 开始发布（100 Hz） |
| ⑧ 预加载从控制器 | spawner #2 | `hold`/`tracking`（或 `csp_hold`/`csp_tracking`）`--inactive` 加载 + configure，但**不激活**，不占命令接口 |
| ⑨ 激活主控制器 | spawner #3 | 激活 `zero_torque`（默认，松劲）/ `csp_monitor` / `arm_controller` —— 唯一占命令接口的一步 |
| ⑩ 关节补全 | `lite_bridge` 的 `joint_state_completer_node` | 订阅驱动 `/joint_states`，补上无电机的夹爪关节，发 `/lite_js/joint_states`（仅 `start_rviz:=true` 且 `mode != arms_grippers`） |
| ⑪ 决策层 | `lite_bridge` | 读白名单与协议开关；提供 `/lite_bridge/set_mode`、`/motion_command` 等 |
| ⑫ 可视化 | `rviz2` | 读 `lite_bringup.rviz`，订阅 `/robot_description` + `/lite_js/joint_states` |

## 2.4 本包装配出来的接口（谁在收发）

| 话题 / 服务 | 类型 | 方向 | 频率 / 触发 | 由谁提供 / 消费 |
|---|---|---|---|---|
| `/robot_description` | `std_msgs/String`(latched) | 发 | 启动时一次 | `robot_state_publisher` 发 → CM、RViz、标定器 收 |
| `/joint_states` | `sensor_msgs/JointState` | 发 | 100 Hz | `joint_state_broadcaster` 发 → 所有人（补全器、上层数据源、诊断） |
| `/lite_js/joint_states` | `sensor_msgs/JointState` | 发 | `rate: 30`（补全器启动时才有） | `lite_joint_state_completer`（命名空间 `lite_js`）发 → RSP 收（`joint_states_in`） |
| `/tf`、`/tf_static` | `tf2_msgs/TFMessage` | 发 | `/tf` 15 Hz；`/tf_static` 启动时一次 | `robot_state_publisher` 发 → RViz / MoveIt / 任何 tf2 使用者 |
| `/tracking_controller/command` | `robstride_msgs/JointCommand` | 发 | 源命令到达时 | `lite_bridge` 发 → `tracking_controller` 收（`controller:=modes` 时桥的 MIT 通路） |
| `/csp_tracking_controller/command` | `robstride_msgs/JointCommand` | 发 | 同上 | `controller:=csp` 时桥的 CSP 通路 |
| `/arm_controller/command` | —— | （仅诊断） | —— | `controller:=trajectory` 时桥发到这里，但 JTC **不订阅** `/command`，它走 action |
| `/lite_bridge/set_mode` | `robstride_msgs/SetMode` | 服务 | 调用时 | 桥提供 —— **唯一模式入口**（协议 + 运行期档位） |
| `/lite_bridge/get_status` | `robstride_msgs/GetBridgeStatus` | 服务 | 调用时 | 桥提供 —— 回读模式/控制器/仲裁 |
| `/lite_bridge/motion_command` | `robstride_msgs/MotionCommand` | 订阅 | 源发布时 | 桥订阅 —— 数据源唯一契约 |
| `/controller_manager/switch_controller` 等 | `controller_manager_msgs/*` | 服务 | 调用时 | CM 提供 —— 桥与 spawner 使用 |

> 📌 **`trajectory` 模式下桥的命令通路实际是空的**：`JointTrajectoryController`
> 只接受 `~/joint_trajectory` **action**，不订阅 `/command` 话题。保留
> `bridge_mit_topic = /arm_controller/command` 只为诊断时"看得到桥在发什么"。
> 该模式的真正指令入口是 action，**不经过桥**。

---

# 3. 原理说明

## 3.1 `controller` 与 `control_mode` 的匹配校验

这两个参数是**两根正交的轴**里最容易搞混的一对：

| 参数 | 决定什么 | 取值 |
|---|---|---|
| `controller:=` | **加载哪组控制器**（哪个插件在写命令接口） | **留空=自动**（跟随 `control_mode`）/ `modes` / `csp` / `trajectory` |
| `control_mode:=` | **驱动把命令编成哪种帧**（URDF `<param name="control_mode">`） | `mit`（默认）/ `csp` |

`controller` 留空时按 `control_mode` 派生（`csp → csp`，其它 `→ modes`），
所以**只传 `control_mode:=csp` 就够了**；显式传 `controller:=` 也支持，但必须与
`control_mode` 一致 —— 错配仍然报错。

`_build()` 里依次执行四条校验（**全部 fail-closed，不静默回退**）：

```python
if controller not in ('modes', 'csp', 'trajectory'):
    raise RuntimeError(f"controller 必须是 'modes' / 'csp' 或 'trajectory'，得到 '{controller}'")

if controller == 'csp' and control_mode != 'csp':
    raise RuntimeError("controller:=csp 需要同时传 control_mode:=csp（驱动侧协议）。…")

if control_mode == 'csp' and controller != 'csp':
    raise RuntimeError("control_mode:=csp 需要同时传 controller:=csp（控制器集合）。…")

if not canonical_joints:
    raise RuntimeError("arm_joints 解析后没有任何关节；检查 arm_joints 参数")
```

**为什么必须校验**：错配是**静默失效**而不是报错 —— CSP 控制器只写 `position`
接口，而驱动仍按 MIT 编类型 1 帧；在 `on_activate` 清零后的增益下 `τ=0`，
表现是"桥运行正常、日志正常，电机就是不动"。

> ⚠️ **未校验的边界**：代码只校验了 `csp` 这个组合。`controller:=modes` 配
> `control_mode:=foo`（非 `mit`、非 `csp`）**不会被拦下**，会原样透传给 `xacro`
> 与驱动。文档层面 `control_mode` 只有 `mit`/`csp` 两个合法值。

## 3.2 关节集合的单一来源

这是本包**最重要的不变量**。同一份关节列表有三个消费者（见
[`../架构总览.md`](../架构总览.md) §2.5），任何两处漂移都会**静默出错**：

| 消费者 | 列表从哪来 | 漂移的后果 |
|---|---|---|
| 驱动 | URDF `<ros2_control>` 段（随 `mode` 变） | 命令接口不存在 → 控制器激活失败 |
| 控制器 | spawner `--controller-ros-args=-p joints:=[…]` | configure 阶段失败，或整帧拒绝 |
| 桥 | `canonical_joints` + `use_grippers` | 每帧被拒（`关节列表不符`） |

派生链**只算一次**：

```python
canonical_joints = _joints_for_mode(
    _canonical_from_arm_joints(arm_joints_spec), mode)
bridge_use_grippers = (mode == 'arms_grippers')
```

- `arm_joints` 的**默认值含夹爪**（`left_gripper` / `right_gripper`），因为那份
  列表同时用于"关节 → 臂"的直控转发映射（多几个无害）。
- `_joints_for_mode` 在非 `arms_grippers` 模式下**只剔除严格以 `_gripper`
  结尾**的名字，因此 `*_gripper_passive_joint` / `*_gripper_tip_middle_joint`
  不会被误伤（它们本来就不在命令列表里）。

| `mode` | 驱动关节数 | `canonical_joints` | 说明 |
|---|---|---|---|
| `arms_grippers`（**默认**） | 16 | 16 | 双臂 + `left_gripper`(18) / `right_gripper`(28)。本机默认 |
| `arms` | 14 | 14 | 双臂 7+7，无夹爪。**实机没装夹爪时必须显式用这个** |
| `arms_neck` | （stub） | 14 | 颈部宏目前空实现；仅占位 |

> ⚠️ **实机没装夹爪时不能使用默认的 `arms_grippers`** —— 驱动会去使能不存在的
> id 18/28，导致整块硬件 `activate` 失败、**连两个臂一起起不来**。这类机器必须
> 显式传 `mode:=arms`。

> ⚠️ **yaml 里刻意不写 `joints`**：写了会**覆盖**注入值，而且必然与这里漂移。
> 历史上真的踩过 `16 vs 14`（`controllers_csp.yaml` 硬编码 14，`arms_grippers`
> 下覆盖了注入的 16），症状是"桥每帧都被拒，MoveIt 却显示
> `Trajectory completed successfully`"。修复见 §5.1。

## 3.3 `mode` 如何选 URDF 关节数，以及它同时影响的三处

`mode` 被同时送到**四处**：

1. `xacro ... mode:=<mode>` → `<ros2_control>` 段导出 14 或 16 个关节；
2. `_joints_for_mode()` → `canonical_joints`；
3. 桥的 `use_grippers`（`mode == 'arms_grippers'`）；
4. `controller:=trajectory` 时，选 `controllers.yaml`（16）还是
   `controllers_arms_only.yaml`（14）。

> ⚠️ 第 4 处是**例外**：两份 trajectory yaml 硬编码了关节列表，**不随
> `arm_joints` 变**。按 `mode` 选文件所以自洽，但改 `arm_joints` 时要一并留意
> （见 §5.2）。

## 3.4 三个 spawner 为何必须串行，以及为何要延迟

- **串行**：`spawner` 都抢 `/controller_manager/list_controllers`。若并行，
  某个卡住的 spawner 会**重试并试图激活** `zero_torque_controller`；而此时用户
  可能已手动切到 HOLD，于是报
  `Unable to activate controller 'zero_torque_controller' since the command
  interface 'left_shoulder_pitch/position' is currently claimed by another
  controller.` —— 表现为 spawner exit 1、状态异常、手动切换诡异。
- **顺序**：先加载全部、最后激活主控制器。这样启动完成后状态就是
  "一 active + 两 inactive"，且"唯一占接口的一步"放在最后。
- **延迟**（`spawner_delay`，默认 5.0 s）：真机上 CM 要先收 URDF、打开 CAN、
  配置电机，服务出现得较晚；太早调用会打出极具误导性的
  `waiting for service /controller_manager/list_controllers ...` 然后失败。
  硬件初始化特别慢时可加大。

> ⚠️ `--inactive` 是必需的：`switch_controller` 只能切**已加载**的控制器。
> 三个都预加载，模式切换才快速可预测（load 是慢操作：实例化插件 + 配置）。

## 3.5 为什么不把 `controllers_*.yaml` 当 `--params-file` 传给 CM 节点

这是本包踩过最隐蔽的坑之一。传给 `ros2_control_node` 的**每个** `--params-file`
都会被 `controller_manager`（4.48.0）记成对应控制器的
`"<controller>.params_file"`，随后加载控制器时又把这个文件**二次施加**到控制器
节点，参数重复施加导致 `load_controller` 内部失败并返回 `ok=false`，
而该分支**不打印任何日志**。症状：

```
[spawner_joint_state_broadcaster] [FATAL] Failed loading controller joint_state_broadcaster
[spawner_arm_controller] [FATAL] Failed loading controller arm_controller
```

但 CM 自己的日志看起来一切正常（`Loading controller : 'arm_controller' of type …`）。

**正确分工**（本 launch 采用）：

| 参数 | 给谁 | 怎么给 |
|---|---|---|
| `update_rate`、各控制器 `type`、JSB `type` | `controller_manager` 节点 | **内联 `cm_params`**（`parameters=[cm_params]`，不落成 `.params_file`） |
| 控制器自身参数（`stiffness_scalar` / `ramp_duration` / `stale_command_policy` …） | 控制器节点 | spawner 的 **`--param-file`**（`launch_param_file_args`） |
| 关节列表 `joints` | 控制器节点 | spawner 的 **`--controller-ros-args=-p joints:=[…]`** |

> ⚠️ `joints` **不能**放进 `cm_params`：实测控制器仍报"参数 'joints' 为空"——
> CM 只从自己的参数里取 `<controller>.type` 用于实例化插件，**不会**把其余键
> 转交给控制器节点。

### `--controller-ros-args` 的写法很挑

```python
launch_joints_args = [
    '--controller-ros-args=-p',
    '--controller-ros-args=joints:=[' + ','.join(canonical_joints) + ']',
]
```

两种错法都会失败：

| 写法 | 结果 |
|---|---|
| `'--controller-ros-args', '-p joints:=[…]'`（空格分隔） | `error: expected one argument`（值以 `-` 开头被当成选项） |
| `', '.join(…)`（逗号后带空格） | spawner 按**空白**切分（`spawner.py: args.split()`），数组被切碎，控制器收到残缺的 `joints` |

故必须**带等号**、且用 `','.join`。

## 3.6 数据源白名单：留空派生，填错报错

`source_names` / `source_priorities` / `source_exclusive` / `source_timeouts_ms`
四个等长数组用逗号分隔字符串传参：

| 参数 | 留空时的派生 | 填错（个数不符） |
|---|---|---|
| `source_priorities` | `10, 20, 30, …`（下标递增） | **抛 `RuntimeError`** |
| `source_exclusive` | 全 `False` | 同上 |
| `source_timeouts_ms` | 全 `500` | 同上 |

- 优先级**数值大者优先**，所以派生规则的含义是**列表越靠后越优先** ——
  把"人工接管"类源写在最后。
- 回退到默认值是**静默**的 —— 用户明明传了优先级却被换掉，症状是"我配的源
  优先级没生效"，极难查。所以**宁可起不来**。
- **默认 `source_names` 为空 = 桥不认任何源**，任何 `motion_command` 都被判为
  "未知源"丢弃并计数（日志：`丢弃未知数据源 'xxx' 的命令`）。要接 MoveIt
  就必须显式 `source_names:=moveit`。
- 数据源表**只在桥启动时读一次**，运行期无法增删 —— 配错只能重启桥。

### ⚠️ 为什么"空列表不注入桥"

```python
bridge_source_params = {}
if _src_names:
    bridge_source_params = { 'source_names': _src_names, … }
```

`launch_ros` 的 `normalize_parameters` 把**空列表** `[]` 归一化成**空元组**
`()`，随后 `evaluate_parameter_dict` 的
`ensure_argument_type(value, (float, int, str, bool, bytes))` 直接抛
`TypeError: … but got '()' of type '<class 'tuple'>'`，launch 捕到就 Shutdown
—— 症状是"一条参数都没打印、进程直接退出"，看不出跟空列表有关。
桥侧这四个参数本来就默认空 vector，"不传"与"传空"语义完全等价，故**不传即可**。

## 3.7 关节补全 `joint_state_completer_node`（`lite_bridge` 包）：按需启动

> 2026-11 从 `joint_state_publisher`（Python/rclpy）换成自有 C++ 节点
> `lite_bridge` 包里的 `joint_state_completer_node`。CPU 0.75~0.87%（原 3.6~4.0%）、内存 19 MB
> （原 67 MB）、线程 13（原 44）。

**核心事实：`robot_state_publisher` 自己解析 URDF 的 `<mimic>`。**
实测给它 16 个关节（14 臂 + 2 主动夹爪），它补出 2 个被动夹爪、发出完整的
18 个变换：`left_gripper=0.03` 时 `finger_left` 位移 +0.03、`finger_right` −0.03，
两指对称张开。所以：

| `mode` | 驱动发布 | RSP 收到的变换 | 需要补全吗 |
|---|---|---|---|
| `arms_grippers`（16 电机） | 16 关节 | **18**（mimic 自算） | ❌ 不需要 |
| `arms`（14 电机） | 14 关节 | 14（**4 个夹爪指 link 全缺**） | ✅ 需要 |

启用条件：`start_rviz:=true` **且** `mode != arms_grippers`（且 `complete_joint_states:=true`）。
补全器只为显示服务，边缘部署（`start_rviz:=false`）不启动它。

**RSP 的订阅话题必须跟着切**（`_joint_states_source()`）：

| 补全器 | RSP 订阅 |
|---|---|
| 启动 | `/lite_js/joint_states`（18 关节） |
| 不启动 | `/joint_states`（16 或 14 关节） |

⚠️ 只关补全器而不换话题，RSP 会**一个关节值都收不到** → 整棵动态 TF 树消失
（比"少两个手指"严重得多）。显式传 `joint_states_in:=` 可覆盖自动选择。

**节点内部的三个设计点**：

- 输出用**相对名** `joint_states` + 命名空间 `lite_js` → `/lite_js/joint_states`，
  与驱动的 `/joint_states` 天然不冲突（不做 remap —— 历史上用
  `remappings=[('/joint_states','/joint_states_merged')]` 把**订阅和发布一起改名**，
  结果它订阅自己发布的空话题，什么都不发）。
- 被动关节由参数显式声明 `passive: ['left_gripper_passive_joint:left_gripper:1.0:0.0', …]`
  （不解析 URDF，避免引入 parser 依赖与解析失败路径）。
- 源是 100 Hz、输出 30 Hz，中间用 `rclcpp::GenericSubscription` 拿原始 CDR 字节
  按 `sample_rate: 30` 只解码 1/3，其余直接丢弃（省约 0.15% CPU）。

## 3.8 `enable_on_activate` / `calibration_file` 与标定的关系

这两个参数会被透传进 URDF 硬件段，是**标定链路**依赖的开关：

| 参数 | 默认 | 作用 | 标定时 |
|---|---|---|---|
| `calibration_file` | `lite_calibration/config/calibration.yaml`（`FindPackageShare` 求值） | 关节 `homing_offset` 文件 | **必须显式传空串** `calibration_file:=""`，否则新旧偏置叠加、越标越偏 |
| `enable_on_activate` | `true` | 为 `false` 时驱动 `on_activate` **不发使能帧** | **必须 `false`**，否则电机带电锁死、人手扳不动 |

> ⚠️ `calibration_file` 的默认值已从**空串改成实际路径**。空串 = 恒等标定，
> 电机上电原始读数是 ±0.1 rad 这类近零值，`hold_controller` 捕获它当目标 →
> 不是"锁住当前姿态"而是"朝零位使劲"（实机感受："没上劲 / 很软"）。
> 但标定时仍要显式传空串。
>
> ⚠️ 标定请用 `lite_calibration/calibrate.launch.py`：它 **include 本 launch**，
> 并强制 `calibration_file`（臂空串 / 夹爪探针文件）、
> `enable_on_activate:=false`、`start_controllers:=false`、
> `start_joint_state_broadcaster:=true`、`start_mode_mux:=false`。
> 详见 [`../lite_calibration/README.md`](../lite_calibration/README.md)。

### 3.8.1 夹爪换 330° 机构后必须重标（新旧标定互斥）

夹爪传动换成 **330°** 行程后，xacro 给两个夹爪发射了逐关节安全参数
（`lite_description/urdf/lite.ros2_control.xacro` 的 `lite_left/right_gripper_joint`）：

| 参数 | 值 | 驱动行为 |
|---|---|---|
| `default_closed_deg` / `default_open_deg` | `0` / `330` | **未标定**时的名义端点（度，signed_raw 空间），替代旧的恒等 `0..1 rad` |
| `stroke_min_deg` / `stroke_max_deg` | `325` / `335` | 驱动 `configure`（`load_calibration`）时校验 `span = abs(open−closed)` 必须落在窗口内且 `<360°`，否则 **configure 失败**（硬件组件加载不起来） |
| `kp_max` / `kd_max` | `20` / `3` | MIT 通路增益硬上限（超过钳位并告警） |
| `write_limits_on_activate` | `true` | activate 后写该关节固件限幅（`torque_limit=0.5`、`current_limit=14`） |

**三件事必须知道**：

1. **旧机构（349°/350° 标定）的 `calibration.yaml` 会被驱动拒绝**。
   现网旧标定的夹爪跨度 ≈349°–350°，超出 `325..335` 窗口 ⇒ `on_configure`
   直接 ERROR、硬件组件加载失败。这不是漂移，是**故意的互锁**：
   换机构后必须先重标，再带标定文件起 bringup。
2. **重标流程**：用 `lite_calibration/calibrate.launch.py`（**默认就是**
   `mode:=arms_grippers`；没有夹爪的机器才显式 `mode:=arms`）
   扫行程（驱动自动置 `enable_on_activate:=false`，跳过上面那条窗口校验）。
   2026-11 起标定器**只测夹爪闭合端**：`closed=采样最小值`、`open=closed+330°`，
   跨度恒为 330°（不再有实测窗口判据），因此不必扳到全开端。
3. **探针端点（±100 rad）在正常运行会被拦下**：只有标定模式跳过校验，
   所以"标定完忘记换回正式标定文件"会立刻在 activate 暴露，而不是默默跑偏。

> ⚠️ **写固件上限是独立开关**：`write_firmware_limits:=true`（本 launch 新增，
> 默认 false）会让驱动每次 activate 重写**全部关节**的 `limit_torque`/`limit_cur`；
> 夹爪自己已通过逐关节 `write_limits_on_activate=true` 单独启用。
> 两者 OR，且**固件值掉电保持** —— 要改限幅值必须再开一次。
> 回读方法见 [`../lite_driver/README.md`](../lite_driver/README.md) 的固件参数工具。

## 3.9 `controller:=` → 具体装配结果（一张表看完）

| `controller:=` | yaml | CM 里声明的 type | 激活（primary） | 预加载（`--inactive`） | 桥 MIT 话题 | 桥 CSP 话题 |
|---|---|---|---|---|---|---|
| `modes`（`control_mode:=mit` 时的自动值） | `controllers_mit.yaml` | `zero_torque` / `hold` / `tracking` | `zero_torque_controller` | `hold_controller`, `tracking_controller` | `/tracking_controller/command` | `/csp_controller/command`（**无订阅者**） |
| `csp` | `controllers_csp.yaml` | `csp_monitor` / `csp_hold` / `csp_tracking` | `csp_monitor_controller`（模式 5，不使能只读） | `csp_hold_controller`, `csp_tracking_controller` | `/tracking_controller/command`（未用） | `/csp_tracking_controller/command` |
| `trajectory` | `controllers.yaml`（16）/ `controllers_arms_only.yaml`（14） | `arm_controller` | `arm_controller` | —— | `/arm_controller/command`（JTC 不订阅） | `/csp_controller/command`（无订阅者） |

> 📌 `modes` 下桥的 CSP 话题指向 `/csp_controller/command`，而该控制器插件
> **在本工程里不存在**（历史名 `lite_controller/JointCommandController`），
> 所以这条话题订阅者为 0。这正是 `initial_control_mode` 必须为 `mit` 的原因；
> `auto`（默认）已保证。

### `initial_control_mode:=auto` 的解析

```python
if initial_control_mode == 'auto':
    bridge_control_mode = 'mit' if controller == 'modes' else 'csp'
else:
    bridge_control_mode = initial_control_mode
```

保留 `auto` 而不是写死 `mit`：显式传 `mit`/`csp` 时以用户为准，便于诊断
"到底哪一条通路是活的"。

## 3.10 桥收到哪些参数（由本包注入）

| 桥参数 | 值 / 来源 | 说明 |
|---|---|---|
| `arm_names` | `arm_names` 展平后的列表 | 必须与 URDF 的 `<ros2_control name="…">` 一致 |
| `controller_manager` | `/controller_manager`（写死） | 桥调 `switch_controller` |
| `mode_tick_hz` | `5.0`（写死） | 刷新控制器加载状态的频率 |
| `switch_timeout_ms` | `10000`（写死） | 等 `switch_controller` 应答 |
| `enable_timeout_ms` | `15000`（写死） | 驱动的使能序列是同步的，两臂 14 台约 2.1 s |
| `arm_joints` | `arm_joints` 原始字符串 | 关节 → 臂 映射，用于整机直控转发 |
| `canonical_joints` | 派生结果 | 关节顺序，与控制器注入值同源 |
| `use_grippers` | `mode == 'arms_grippers'` | 桥自己按它兜底裁剪 |
| `safety_degrade_enabled` | `auto_degrade` | 收到 `level>=FAULT` 时自动降级 |
| `mit_command_topic` / `csp_command_topic` | 随 `controller:=` | 见 §3.9 |
| `default_stiffness` / `default_damping` | `20.0` / `1.0`（写死） | 源未给增益时的兜底（**不能为 0**，否则松劲） |
| `initial_control_mode` | `bridge_control_mode` | `auto` 已解析为 `mit`/`csp` |
| `source_*`（四个） | 仅 `source_names` 非空时注入 | 见 §3.6 |

> 📌 `enable_services` 在 `_build()` 开头被算出来
> （`[f'/{a}/set_enabled' for a in arm_names]`）但**没有任何地方使用**；
> CSP 组的使能/失能由桥自己按 `arm_names` 拼 `/<arm>/set_enabled` 调用。
> 这是本包的一处**死代码**（见 §5.2）。

---

# 4. 启动命令

> **所有命令都在「工作空间根」执行**（本层有 `src/` `build/` `install/`）。
> 每个新终端先做一次环境准备：
>
> ```bash
> cd <工作空间根>
> export ROS_HOME="$PWD/roslog" && mkdir -p "$ROS_HOME"   # 不设可能静默退出
> export ROS_DOMAIN_ID=<n>                                # 多机必须隔离域
> source /opt/ros/jazzy/setup.bash
> source install/setup.bash
> ```
>
> ⚠️ `ROS_DOMAIN_ID` 所有终端必须一致。不隔离的后果：`/joint_states` 出现
> 两个发布者、标定混入对面机器人的关节角、RViz 收到别的 `/robot_description`。

## 4.1 构建

```bash
cd <工作空间根>
colcon build --packages-select lite_bringup
source install/setup.bash
```

依赖包（`lite_description` / `lite_driver` / `lite_controller` / `lite_bridge` /
`lite_calibration` / `robstride_msgs`）必须先构建：

```bash
cd <工作空间根>
colcon build
source install/setup.bash
```

## 4.2 launch 参数速查（**与源码逐一对应，共 31 个**）

| 参数 | 默认值 | 说明 | 影响谁 |
|---|---|---|---|
| `mode` | **`arms_grippers`** | 关节集合：`arms_grippers`(16，**默认**) / `arms`(14) / `arms_neck`(stub)。**实机没装夹爪必须显式传 `arms`** | `xacro`（URDF 关节数）· `canonical_joints` · 控制器 `joints` · 桥 `use_grippers` · trajectory yaml 选择 |
| `can_interface_left` | `can0` | 左臂 SocketCAN 接口 | `xacro` → URDF 硬件段 → `lite_driver` |
| `can_interface_right` | `can1` | 右臂 SocketCAN 接口 | 同上 |
| `use_fake_hardware` | `false` | `true` 时用 `mock_components/GenericSystem` 空跑，**完全不碰 CAN** | `xacro` → URDF 插件选择 |
| `start_controllers` | `true` | 是否加载控制器（modes 时三个都加载，只激活 `zero_torque_controller`） | spawner #2 与 #3 的 `IfCondition` |
| `start_mode_manager` | `true` | **【已废弃 · 兼容占位】不再起作用**；`mode_manager` 已被 `lite_bridge` 吸收 | 无（launch 里不被读取） |
| `controller` | `''`（空） | 控制器集合：**留空=自动**（`control_mode:=csp` → `csp`，否则 `modes`）；也可显式 `modes` / `csp` / `trajectory`，但必须与 `control_mode` 一致。三者都占 `position` 接口，**互斥** | yaml 选择 · `cm_params` type · primary/inactive · 桥话题名 |
| `kd_per_arm` | `6,4,4,4,2,2,2,0.5` | `hold_controller` 的逐关节阻尼 Kd，**只配一个臂**（8 个，顺序：肩p,肩r,肩y,肘p,腕y,腕r,腕p,夹爪 = CAN 11..18），自动复制到左右两臂；`mode:=arms` 无夹爪时自动截断前 7 个 | spawner 注入的 `damping:=[...]` |
| `start_joint_state_broadcaster` | `true` | 是否加载并激活 `joint_state_broadcaster`（发布 `/joint_states`）。**标定必须 `true`** | spawner #1 的 `IfCondition` |
| `update_rate` | `100` | `controller_manager` 控制周期（Hz） | `cm_params['update_rate']` → CM |
| `spawner_delay` | `5.0` | 启动后延迟多少秒再拉起 spawner（秒） | `TimerAction` 周期 |
| `joint_states_in` | `''`（空） | `robot_state_publisher` 订阅的关节话题。**留空=自动**：补全器启动时 `/lite_js/joint_states`，否则 `/joint_states` | RSP 的 `joint_states` remap |
| `complete_joint_states` | `true` | 是否允许关节补全。**真正启动还要求 `start_rviz:=true` 且 `mode != arms_grippers`**（见 §3.7） | `lite_joint_state_completer` 节点的 `IfCondition` |
| `start_mode_mux` | `true` | 是否启动 `lite_bridge`（数据源仲裁 + 模式编排 + CSP 直控转发）。关掉它**就没有模式切换入口** | 桥节点的 `IfCondition` |
| `initial_control_mode` | `auto` | 桥的协议开关：`auto` / `mit` / `csp`。`auto` = 跟随 `controller:=`（`modes→mit`，`csp`/`trajectory→csp`） | 桥 `initial_control_mode` |
| `source_names` | `''`（空） | 授权给桥的数据源名（逗号分隔）。**空 = 桥不认任何源**，所有命令被丢弃 | 桥 `source_names`（非空才注入） |
| `source_priorities` | `''`（空） | 各源优先级（**数值大者优先**）。留空派生 `10,20,30…`；**填了必须与 `source_names` 等长** | 桥 `source_priorities` |
| `source_exclusive` | `''`（空） | 各源是否独占。留空全 `false`；等长要求同上 | 桥 `source_exclusive` |
| `source_timeouts_ms` | `''`（空） | 各源失活超时（毫秒）。留空全 `500`；等长要求同上 | 桥 `source_timeouts_ms` |
| `auto_degrade` | `true` | 安全上报自动降级：`level>=FAULT` 时整机切安全档（MIT → **HOLD 纯阻尼**；CSP → CSP_MONITOR）；`false` 可关（调试） | 桥 `safety_degrade_enabled` |
| `arm_joints` | `LiteLeftArm:left_shoulder_pitch,…left_gripper;LiteRightArm:right_shoulder_pitch,…right_gripper` | 关节 → 臂 映射，格式 `"臂名:j1,j2;臂名2:j3,j4"`。**含夹爪无害**（驱动不存在就忽略） | `canonical_joints` · 控制器 `joints` · 桥 `arm_joints` |
| `arm_names` | `LiteLeftArm,LiteRightArm` | 要聚合的硬件组件名，须与 URDF `<ros2_control name="…">` 一致 | 桥 `arm_names` |
| `rviz_config` | `<本包>/config/lite_bringup.rviz` | RViz 配置路径（监听 `/robot_description`） | `rviz2 -d` |
| `start_rviz` | `false` | 是否同时启动 RViz | `rviz2` 的 `IfCondition` |
| `collision_enabled` | `true` | **透传进 URDF 硬件段**的碰撞/堵转保护开关。⚠️ 当前 `lite_driver` **无读取点**（空开关，见 §5.2） | `xacro` → URDF `<param>`（驱动不读） |
| `calibration_file` | `<lite_calibration 安装目录>/config/calibration.yaml` | 关节标定文件路径。**标定时必须显式传空串** `calibration_file:=""` | `xacro` → 驱动加载 `homing_offset` |
| `enable_on_activate` | `true` | ⚠️ **标定专用调试开关**。`false` 时驱动 `on_activate` **不发使能帧**，电机可用手扳动；此时读不到姿态、会报 RX 超时（预期） | `xacro` → 驱动 |
| `write_firmware_limits` | `false` | **固件限幅写入总开关**（新）。`true` 时驱动每次 activate 后把每关节 `torque_limit`(0x700B)/`current_limit`(0x7018) 写进电机固件。**默认 false = 与改动前完全一致**（该硬件参数此前从未发射，固件里一直是出厂值）。⚠️ 固件值**掉电保持**：写过一次后即使改回 false，电机里仍是上次写入的值。逐关节另有 `write_limits_on_activate`（夹爪内置 `true`），二者 OR | `xacro` → URDF 硬件段 `<param>` → `lite_driver` |
| `control_mode` | `mit` | 轴 1 协议：`mit` / `csp`。⚠️ `csp` 写 `run_mode=5` 并每拍写 `loc_ref`，**没有"松劲"**，绝不能配 `zero_torque_controller` | `xacro` → 驱动帧格式；与 `controller` **必须匹配** |
| `limit_spd` | `2.0` | CSP 速度限制（rad/s，全局默认） | `xacro` → URDF 硬件段 → 驱动 |
| `acc_rad` | `10.0` | CSP 加速度（rad/s²） | `xacro` → URDF 硬件段 → 驱动 |

> 用 `ros2 launch lite_bringup lite_bringup.launch.py --show-args` 可在运行前
> 打印全部 31 个参数与说明。

## 4.3 典型启动命令

```bash
cd <工作空间根>
export ROS_HOME="$PWD/roslog" ROS_DOMAIN_ID=<n>
source /opt/ros/jazzy/setup.bash && source install/setup.bash
```

**① MIT 组（默认）—— 最安全的第一跑**

```bash
# 默认 mode:=arms_grippers（16 关节，含夹爪）
ros2 launch lite_bringup lite_bringup.launch.py
# 三个 MIT 控制器都加载，激活 zero_torque_controller（mode0，带电、松劲、可手推）
# ⚠️ 实机没装夹爪：必须显式 mode:=arms（否则 id 18/28 使能失败、整机起不来）
ros2 launch lite_bringup lite_bringup.launch.py mode:=arms
```

**② MIT + RViz**

```bash
ros2 launch lite_bringup lite_bringup.launch.py start_rviz:=true
```

**③ CSP 组 —— 只给 `control_mode` 即可（`controller` 留空自动跟随）**

```bash
ros2 launch lite_bringup lite_bringup.launch.py control_mode:=csp
# 启动即 mode5 CSP_MONITOR：不使能、只读、最安全；之后用 set_mode 在 5/6/7 切换
# 显式写 controller:=csp 也支持，但必须与 control_mode 一致，否则 launch 直接报错
```

**④ 显式指定 16 关节（默认已是 arms_grippers，等价写法）**

```bash
ros2 launch lite_bringup lite_bringup.launch.py mode:=arms_grippers
```

**⑤ 不碰 CAN 的空跑（只验证链路）**

```bash
ros2 launch lite_bringup lite_bringup.launch.py use_fake_hardware:=true
```

**⑥ Action 轨迹模式**

```bash
ros2 launch lite_bringup lite_bringup.launch.py controller:=trajectory
# 指令走 /arm_controller/joint_trajectory action，不经过桥
```

**⑦ 只加载硬件，不加载控制器（隔离测试 read()/write()）**

```bash
ros2 launch lite_bringup lite_bringup.launch.py start_controllers:=false
```

**⑧ 单臂调试（把左右都指到 can0）**

```bash
ros2 launch lite_bringup lite_bringup.launch.py \
    can_interface_left:=can0 can_interface_right:=can0
```

**⑨ 授权 MoveIt 数据源（真正让桥转发命令）**

```bash
ros2 launch lite_bringup lite_bringup.launch.py source_names:=moveit
# 多源：source_names:=teleop,moveit source_priorities:=10,20
```

**⑩ 标定专用（用另一个包的 launch，它 include 本 launch 并强制标定前提）**

```bash
# 默认带夹爪（mode:=arms_grippers，16 关节 + ±100 rad 探针）
ros2 launch lite_calibration calibrate.launch.py
# 没有夹爪的机器必须显式：
ros2 launch lite_calibration calibrate.launch.py mode:=arms
# 然后在另一个终端（它需要 stdin）：
ros2 run lite_calibration calibrate \
    --output src/lite_calibration/config/calibration.yaml
```

## 4.4 启动后验证

```bash
# ① 控制器真相（比服务响应可信）
ros2 control list_controllers
#   期望：joint_state_broadcaster[active]（若开了）
#         zero_torque_controller[active]  hold_controller[inactive]  tracking_controller[inactive]
#        （csp：csp_monitor[active] + csp_hold/csp_tracking[inactive]）
#        trajectory：arm_controller[active]

# ② 桥的协议 / 关节列表 / 数据源（回读运行中节点的实际参数）
ros2 param get /lite_bridge initial_control_mode        # 默认 modes → mit
ros2 param get /lite_bridge mit_command_topic           # /tracking_controller/command
ros2 param get /lite_bridge canonical_joints            # 14 个（arms）
ros2 param get /lite_bridge source_names                # 默认 []

# ③ 关节状态在发
ros2 topic hz /joint_states                             # 期望 ≈ 100 Hz
ros2 topic echo /joint_states --once

# ④ 桥全景
ros2 service call /lite_bridge/get_status robstride_msgs/srv/GetBridgeStatus "{}"
#   期望 mode_name=ZERO_TORQUE（modes）/ CSP_MONITOR（csp），controller_active=true
```

| 现象 | 不对说明什么 |
|---|---|
| `list_controllers` 里 `controller=[]` | spawner 失败（看是否 `Failed loading controller`）→ `spawner_delay` 太小或 params_file 被二次施加 |
| `initial_control_mode` 回读是 `csp` 而启动是 `modes` | 参数没生效（应为 `mit`） |
| `/joint_states` 无发布者 | `start_joint_state_broadcaster:=false` |
| 桥正常、电机不动 | ①命令发到无人订阅的话题（协议/话题错配）；②`source_names` 为空，命令被丢弃 |

## 4.5 排查（现象 | 根因 | 处理）

| 现象 / 原文 | 根因 | 处理 |
|---|---|---|
| `Failed loading controller <name>` 且 CM 日志正常 | 把 `controllers_*.yaml` 当 `--params-file` 传给了 `ros2_control_node`（二次施加） | 什么都别加该参数；`update_rate`/`type` 用内联 `cm_params` |
| `waiting for service /controller_manager/list_controllers …` 后 spawner 失败 | `spawner_delay` 太小，CM 服务未就绪 | 加大 `spawner_delay:=10.0` 或更多 |
| `Unable to activate controller 'zero_torque_controller' … claimed by another controller` | spawner 并行/竞态 | 本 launch 已串行；不要改成并行 |
| `source_* 四个数组长度必须一致：…` | `source_priorities`（等）个数与 `source_names` 不符 | 补齐个数，或整项留空自动派生 |
| `controller 必须是 'modes' / 'csp' 或 'trajectory'，得到 '…'` | `controller:=` 写了非法值 | 用三个合法值之一 |
| `controller:=csp 需要同时传 control_mode:=csp…` | 显式写了 `controller:=` 但 `control_mode` 不是 `csp` | 要么只传 `control_mode:=csp`（`controller` 留空自动跟随），要么两个都传且一致 |
| `命令被拒绝（整帧丢弃）：关节列表不符 —— 长度不符：本控制器 14 个关节，消息 16 个` | 某份 yaml 又硬编码了 `joints`，覆盖了注入值 | 删掉 yaml 里的 `joints`（保持与 `controllers_mit.yaml` 平行） |
| controller activate 失败：`命令接口 xxx/position 不可用` | 选错了 yaml（关节数/接口与 URDF 不一致） | 确认 `controller:=` 与 `mode:=` 组合，见 §3.9 |
| RViz 模型不显示 | 用了非本包的 rviz 配置（监听空话题） | `rviz_config` 用本包默认；确认 `/robot_description` 的 Publisher count = 1 |
| RViz 报 `No transform from [left_gripper_*_link]` | 夹爪关节无人发布 | `complete_joint_states:=true`（默认）；并确认 RSP 的 `joint_states_in` 指向 `/lite_js/joint_states` |
| 补全器什么都不发（`/lite_js/joint_states` 无数据） | ① 条件不满足（`start_rviz:=false` 或 `mode:=arms_grippers`，本就不该启动）② 源话题无人发布 | 先 `ros2 node list \| grep completer` 确认是否该启动；再 `ros2 topic hz /joint_states` |
| 桥日志 `丢弃未知数据源 'moveit' 的命令` | `source_names` 为空 | 显式 `source_names:=moveit`（运行期改不了，需重启桥） |
| 一条参数都没打印、进程直接退出 | 桥参数里传了空列表（历史 `normalize_parameters` 坑） | 本 launch 已只在非空时注入；不要手工加空数组 |
| 标定时所有关节停在"等待采样" | `start_joint_state_broadcaster:=false`（`/joint_states` 无发布者） | 用 `calibrate.launch.py`（它强制开 JSB） |

---

# 5. 更新说明

> 逐次变更的要点（症状、根因、修法、验证）见下表；详细 changelog 文件
> 不再随仓库分发。本节只筛出**与本包相关**的条目。

## 5.1 演进脉络

| # | 主题（来源） | 与本包相关的改动 / 解决了什么 |
|---|---|---|
| 1 | **接通桥 → 控制器的指令链路**（`CHANGELOG_bridge_command_path.md`） | 关节列表收敛为**单一来源**：`canonical_joints = _joints_for_mode(_canonical_from_arm_joints(arm_joints), mode)`；删除 `controllers_mit.yaml` 里三个控制器的 `joints`；确立 `cm_params` 传 `type`、spawner `--controller-ros-args=-p joints:=[…]` 传 `joints` 的分工，并记录 `--controller-ros-args` 的两种错误写法 |
| 2 | **launch 暴露桥的协议开关与数据源白名单**（`CHANGELOG_bringup_bridge_wiring.md`） | 新增 5 个参数：`initial_control_mode`（默认 `auto`，跟随 `controller:=`）+ `source_names` / `source_priorities` / `source_exclusive` / `source_timeouts_ms`。修掉"桥停在 csp、指令发到无人订阅话题"的已知问题 #9；数据源数组**填错长度直接报错退出**（不静默回退） |
| 3 | **CSP 通路闭环 + 桥唯一模式入口**（`CHANGELOG_csp_path_bridge_mode_entry.md`） | 修掉 `controllers_csp.yaml` 的 **16 vs 14 漂移**（删除 3 个硬编码 `joints` 块，与 MIT 那份结构平行）；`mode_manager` 被桥吸收，launch 里移除该节点（`start_mode_manager` 退化为兼容占位）；CSP 组启动默认 `csp_monitor`（mode5） |
| 4 | **「两根轴」文档订正**（`CHANGELOG_docs_two_axes.md`） | launch 头部与控制器选择注释重写：明确默认是 `modes`、`csp` 引用的 `lite_controller/JointCommandController` 插件**不存在**；记录已知问题 #9（桥协议默认 csp 而通路是 MIT） |
| 5 | **夹爪 / 故障位 / 标定器改进**（`CHANGELOG_gripper_fault_diag_calibration.md`） | **本包代码零改动**；但标定链路的参数语义由本包承载：`calibration_file` 默认值改为实际标定文件路径、`enable_on_activate` 的标定语义、`mode` 决定 14/16、夹爪探针文件在 `calibrate.launch.py` 里生成后 include 本 launch |
| 6 | **整圈偏移改为「上电锁定一次」**（`CHANGELOG_turn_lock_once.md`） | **本包未改动**；仅影响 `enable_on_activate` 与标定前提的说明 |
| 7 | **CSP 力矩口径 √2 + 监控面板**（`CHANGELOG_csp_torque_caliber_and_monitor.md`） | **本包未改动**（`limit_spd`/`acc_rad` 仍照常透传） |

> 📌 第 3 条**推翻了** `CHANGELOG_docs_two_axes.md` 里"CSP 三层全空"的结论，
> 并删除了它所提到的 `mode_manager`。读历史 CHANGELOG 时请注意这类
> "后者推翻前者"的地方。

## 5.2 仍然存在的已知问题

| 问题 | 影响 |
|---|---|
| **`controller:=trajectory` 有第四份关节列表** | `controllers.yaml`（16）/ `controllers_arms_only.yaml`（14）各自**硬编码** `joints`，不随 `arm_joints` 变。按 `mode` 选文件所以自洽、不含漂移，但改 `arm_joints` 时要一并留意 |
| **`controller` 参数的描述与实际不符** | 第 864 行的说明写 `csp = csp_controller（单控制器，写 loc_ref）`，而代码实际加载 **3 个** CSP 控制器（`csp_monitor`/`csp_hold`/`csp_tracking`）并激活 `csp_monitor` |
| **`collision_enabled` 是空开关** | launch 把它透传进 URDF 硬件段（默认 `true`），但 `lite_driver` **没有读取点**（全仓无同名 C++ 读取）；launch 参数说明里提到的 `~/collision_status {reset: true}` 复位服务在源码里**不存在**。该参数目前只是自文档化 |
| **`enable_services` 是死代码** | `_build()` 开头算出 `[f'/{a}/set_enabled' …]` 却从未使用；CSP 组的使能/失能由桥自己按 `arm_names` 拼服务名调用 |
| **`start_mode_manager` 是空占位** | 仍以默认 `true` 暴露，但 `_build()` 从不确定它、也不影响任何组件；误以为关掉它能停模式编排是错的（要用 `start_mode_mux`） |
| ~~**`joint_state_publisher` 未列入依赖**~~ | **已修复**：补全器改为自有 C++ 节点 `joint_state_completer_node`，**并入 `lite_bridge` 包**（`exec_depend lite_bridge` 已存在），不再依赖系统 `joint_state_publisher` |
| **`mock_components` 未列入依赖** | `use_fake_hardware:=true` 走 `mock_components/GenericSystem`，`package.xml` 未声明对应 `exec_depend` |
| **两份 trajectory yaml 的头部注释是复制残留** | `controllers_arms_only.yaml` 第 8 行仍写"本文件对应 `mode:=arms_grippers`（16 关节，含夹爪）"，与它实际的 14 关节不符 |
| **`control_mode` 未做取值域校验** | 只校验 csp 组合；`controller:=modes` + `control_mode:=foo` 不会被拦下，会原样透传给 `xacro`/驱动 |
| **数据源表无运行期接口** | `source_*` 只在桥启动时读一次；配错（或忘记传）**只能重启桥** |
| **默认没有数据源** | `source_names` 默认为空 → 任何 `motion_command` 被丢弃并计数。要真正下发命令必须显式授权 |

## 5.3 测试与回归

**本包没有 `test/` 目录，也没有可执行的 Python 节点**，因此没有自己的单元测试；
`package.xml` 里的 `ament_lint_auto` / `ament_lint_common` 仅用于静态检查。
`colcon test --packages-select lite_bringup` 不会产出功能测试项。

本包的正确性由**下游/集成**间接覆盖：

| 验证 | 命令 | 期望 |
|---|---|---|
| 参数清单与源码一致 | `ros2 launch lite_bringup lite_bringup.launch.py --show-args` | 列出 **31** 个参数，默认值与 §4.2 一致 |
| 零风险链路（不碰 CAN） | `ros2 launch lite_bringup lite_bringup.launch.py use_fake_hardware:=true` | 三控制器加载、`zero_torque` 激活、`/joint_states` 有数据 |
| 关节列表单一来源 | 在 fake 模式下 `ros2 control list_controllers` + `ros2 param get /lite_bridge canonical_joints` | `arms`→14、`arms_grippers`→16，控制器与桥逐个一致 |
| 桥协议/话题对齐 | `ros2 param get /lite_bridge initial_control_mode` / `mit_command_topic` | 默认 `mit` / `/tracking_controller/command` |
| 数据源数组校验 | `source_names:=moveit,teleop source_priorities:=5` | 启动即 `RuntimeError`（长度不符） |
| 驱动/控制器/桥单测 | `colcon test --packages-select lite_driver lite_controller lite_bridge` | 依赖包各自的测试全绿（本包不参与） |

> ⚠️ `colcon test-result` 的统计**被陈旧产物虚高过**（已删除测试的结果 XML 会留在
> `build/` 里）。对不上时先 `rm -rf build/<包> install/<包>` 再重跑。
