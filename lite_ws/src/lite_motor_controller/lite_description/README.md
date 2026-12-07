# lite_description —— Lite 双臂机器人的描述层（URDF/xacro + mesh + MJCF + RViz）

> 这是 Lite 双臂（可选夹爪）机器人的**描述层**：它用 **xacro** 描述机器人的
> **运动学（连杆 / 关节 / 位姿 / 限位）**，并在同一份文件里嵌一段
> **`<ros2_control>` 硬件描述**（关节清单、`can_id`、`direction`、型号、限位、
> 力矩/电流保护值），供 `controller_manager` 加载 `lite_driver` 硬件插件。
> 它还提供 **STL 网格**、一份由 URDF 派生的 **MuJoCo MJCF**、两套 **RViz 配置**
> 与两个**只做可视化**的 launch。
>
> **它是纯描述包，不含任何可执行节点。** 它**不碰 CAN**、**不控制电机**、
> **不做运动规划**、**不决定控制协议**——这些分别属于 `lite_driver`、
> `lite_controller`、`lite_bridge` 与启动参数。它对外只有两类产物：
> **一段 URDF 文本**（经 `robot_state_publisher` 变成 `/robot_description` 与 TF）、
> **一份 `<ros2_control>` 硬件段**（由 `lite_driver/LiteDriverSystem` 读参数）。
>
> 耦合方式：`lite_bringup` 通过 `xacro` 参数把这份描述装进整机；
> `lite_calibration` 从 `/robot_description` 读回关节清单与限位；
> RViz / MoveIt 读它的运动学。**改了关节名或 `can_id`，改的是整机的契约**。

> 本文中 `<工作空间根>` = 你 clone 后含 `src/ build/ install/` 的那一层目录；下同。

**文档导航**

| 你想知道 | 看哪里 |
|---|---|
| 这个包是什么、有哪些文件、xacro 参数怎么摆 | [§1 简要说明与文件配置](#1-简要说明与文件配置) |
| 描述怎么变成 `/robot_description` / 硬件段 / MJCF | [§2 信息流动](#2-信息流动) |
| 关节清单、`mode` 分支、驱动读哪些硬件参数 | [§3 原理说明](#3-原理说明) |
| 从零到在 RViz 里看到模型的完整命令 | [§4 启动命令](#4-启动命令) |
| 改过什么、还剩哪些已知问题 | [§5 更新说明](#5-更新说明) |

---

# 1. 简要说明与文件配置

## 1.1 这是什么

`lite_description` 回答一个问题：**这台 Lite 双臂长什么样、有哪些可控关节、
每个关节的电机挂在哪条 CAN 总线的哪个 ID 上、朝哪个方向转、行程多大、用哪个型号。**

- **运动学模型**：一个 `world_root` 固定基座 + 左右各 7 个手臂连杆 + 4 个夹爪手指连杆，
  共 **24 个 link / 23 个 joint**（其中 **18 个非 fixed**，见 §1.2）。
- **电机契约**：`<ros2_control>` 段把「哪些关节有电机」告诉 `controller_manager`，
  并把每个电机的 `can_id` / `model` / `direction` / 限位 / 力矩与电流上限告诉 `lite_driver`。
- **可视化**：两个 launch（静态拖滑块 / 跟真实机器人）+ 两套 RViz 配置。
- **仿真资产**：由 URDF 派生出的 `mjcf/lite.xml`，供 `mujoco_ros2_control` 使用。

它**不**包含：任何 ROS 节点、任何控制器、任何 CAN 收发、任何标定算法、
任何 `homing_offset` 数值（标定产出文件由 `lite_calibration` 生成，路径通过参数注入）。

## 1.2 关键产物与对外契约

| 产物 | 文件 | 谁消费 | 契约内容 |
|---|---|---|---|
| **xacro 主文件** | `urdf/lite.urdf.xacro` | `lite_bringup`、本包 launch、`generate_mjcf.py` | 运动学 + 13 个 xacro 参数（§1.3） |
| **ros2_control 硬件段** | `urdf/lite.ros2_control.xacro` | `controller_manager` → `lite_driver/LiteDriverSystem` | 关节清单 / `can_id` / 型号 / 方向 / 限位 / 力矩电流 / 硬件参数 |
| **MuJoCo 模型** | `mjcf/lite.xml` | `mujoco_ros2_control/MujocoSystem`、MuJoCo 工具链 | body/joint/geom/site/actuator/equality |
| **网格** | `meshes/*.stl`（36 个） | RViz（`package://lite_description/meshes/...`）、MuJoCo | 视觉 + 碰撞（夹爪/相机/腕部） |
| **RViz 配置** | `config/view_lite.rviz`、`config/live_lite_urdf.rviz` | `rviz2` | 订阅哪个描述话题、固定坐标系 |
| **CAD→ROS 命名对照** | `mappings/mesh_mapping.json`、`mappings/name_mapping.json` | **仅人看**（无代码引用，见 §3.6） | 溯源记录 |
| **生成工具** | `scripts/generate_mjcf.py` | 开发者手工 / `ros2 run` | URDF → MJCF |

**关节数量（展开验证过）**：

| 视图 | 数量 | 说明 |
|---|---|---|
| URDF 里全部 joint | **23** | 14 个手臂 revolute + 2 个夹爪主动 prismatic + 2 个夹爪被动 prismatic（`<mimic>`）+ 5 个 fixed |
| URDF 里非 fixed joint | **18** | 上面 18 个运动关节 |
| `<ros2_control>` 里带 `can_id` 的关节 | **16**（`mode:=arms_grippers`，默认）/ **14**（`mode:=arms`） | 只有**主动**关节有电机；两个被动手指不占电机 |

> 📌 **运动学始终 18 个运动关节，与实机是否装夹爪无关**（模型里永远有夹爪外形）；
> `mode` 只裁剪 **`<ros2_control>` 里下发的电机列表**（§3.2）。

## 1.3 目录与文件配置

```
src/lite_description/
├── CMakeLists.txt                 # 纯安装包：装 meshes/urdf/mjcf/mappings/launch/config + generate_mjcf.py
├── package.xml                    # ament_cmake；运行期依赖 xacro/robot_state_publisher/rviz2/lite_driver 等
├── README.md                      # 本文件
├── urdf/
│   ├── lite.urdf.xacro            # ★ 主文件：13 个 xacro arg + 全部 link/joint（运动学）
│   └── lite.ros2_control.xacro    # ★ <ros2_control> 硬件段：关节清单 + 逐关节参数 + 硬件参数
├── meshes/                        # 36 个 STL（视觉 / 碰撞 / 柔性件 / MuJoCo 简化版，见 §3.6）
├── mjcf/
│   └── lite.xml                   # 由 generate_mjcf.py 产出的 MuJoCo 模型（已入库）
├── mappings/
│   ├── mesh_mapping.json          # 61 条：原始 CAD STL 名 → meshes/ 里的最终文件名
│   └── name_mapping.json          # 113 个 joint + 114 个 link：CAD 名 → ROS 名（含中文名）
├── launch/
│   ├── view_lite.launch.py        # 静态查看：RSP + joint_state_publisher_gui + rviz2
│   └── live_rviz.launch.py        # 实时查看：RSP（不含 ros2_control）+ rviz2
├── config/
│   ├── view_lite.rviz             # 订阅 /robot_description
│   └── live_lite_urdf.rviz        # 订阅 /lite_description/robot_description
└── scripts/
    └── generate_mjcf.py           # URDF → MJCF 生成器（见 §3.7）
```

**装配关系一句话**：`lite.urdf.xacro` 第 38 行 `<xacro:include filename="lite.ros2_control.xacro"/>`，
文件末尾用 `<xacro:if emit_ros2_control>` 决定是否调用 `lite_ros2_control` 宏。
两个 launch 都只是把 `xacro` 当命令跑，再喂给标准节点——**本包自己不产生节点**。

### `urdf/lite.urdf.xacro` 的 13 个 xacro 参数

| 参数 | 默认值 | 作用 |
|---|---|---|
| `emit_ros2_control` | `true` | 是否发射 `<ros2_control>` 硬件段。**`live_rviz` 传 `false`**（硬件由驱动 launch 负责），以免同一硬件组件被声明两次 |
| `use_fake_hardware` | **`true`** | `true` → 单块 `mock_components/GenericSystem`（空跑，不碰 CAN）。**真机必须显式传 `false`** |
| `use_sim` | `false` | `true` → 单块 `mujoco_ros2_control/MujocoSystem`（优先于 `use_fake_hardware`） |
| `mode` | `arms_grippers` | 电机集合：`arms_grippers`(16) / `arms`(14) / `arms_neck`（见 §3.2） |
| `can_interface_left` | `can0` | 左臂 CAN 接口名 → 写进 `LiteLeftArm` 的硬件参数 `can_interface` |
| `can_interface_right` | `can1` | 右臂 CAN 接口名 → `LiteRightArm` |
| `calibration_file` | `""`（空） | 标定 YAML 路径；空 = 恒等标定（`homing_offset` 全 0） |
| `collision_enabled` | `true` | **驱动当前不读**（§3.4）；写了只是自文档化 |
| `enable_on_activate` | `true` | `false` = `on_activate` 不发使能帧（标定专用，电机可手扳） |
| `control_mode` | `mit` | 轴 1 协议：`mit` / `csp`；**驱动会读**（写进硬件段） |
| `limit_spd` | `2.0` | CSP 速度限制 rad/s，作为逐关节默认值下传（`>0` 才发射） |
| `acc_rad` | `10.0` | CSP 加速度 rad/s²，同上 |
| `write_firmware_limits` | **`false`** | 硬件段参数：`true` 时驱动每次 activate 后把每关节 `torque_limit`(0x700B)/`current_limit`(0x7018) 写进电机固件。**默认 false = 与改动前一致**；⚠️ 固件值掉电保持，写一次后即使改回 false 也不会自动恢复。见 §3.4 |

> ⚠️ **默认参数是「空跑」而不是「真机」。** 直接跑 `xacro lite.urdf.xacro`
> 得到的是 `use_fake_hardware:=true` + `mode:=arms_grippers` 的 16 关节
> `mock_components/GenericSystem`。真机路径要多传两个参数：
> `use_fake_hardware:=false mode:=arms_grippers`（或 `arms`）。

### `urdf/lite.ros2_control.xacro` 里的宏层次

```
lite_ros2_control                         ← 顶层分派（emit_ros2_control 为真时被调用）
├── use_sim or use_fake_hardware ──▶ lite_ros2_control_combined   ← 单块 ros2_control
│                                        ├── lite_left_arm_joints    (7 关节)
│                                        ├── lite_right_arm_joints   (7 关节)
│                                        └── mode==arms_grippers ? 左右夹爪 (2 关节)
└── 否则（真机） ─────────────────▶ lite_ros2_control_real        ← 两条总线，两块 ros2_control
                                         ├── lite_robstride_bus side=left  → LiteLeftArm
                                         │      lite_left_arm_joints + (夹爪?)
                                         ├── lite_robstride_bus side=right → LiteRightArm
                                         │      lite_right_arm_joints + (夹爪?)
                                         └── mode==arms_neck ? LiteNeck（目前会 xacro 报错，见 §5.2）
每个关节最终由 lite_joint 宏发射：
  <joint><command_interface×5/><state_interface×3/><param…/></joint>
```

### `launch/view_lite.launch.py`

| launch 参数 | 默认 | 说明 |
|---|---|---|
| `mode` | `arms_grippers` | 透传给 `xacro` 的 `mode:=` |
| `rviz_config` | `<包>/config/view_lite.rviz` | RViz 配置路径 |

固定行为：以 `xacro … emit_ros2_control:=true use_fake_hardware:=true mode:=<mode>` 生成描述；
启动 `robot_state_publisher`、`joint_state_publisher_gui`（滑块）、`rviz2`。**不连硬件。**

### `launch/live_rviz.launch.py`

| launch 参数 | 默认 | 说明 |
|---|---|---|
| `model` | `<包>/urdf/lite.urdf.xacro` | 要可视化的 xacro |
| `mode` | `arms_grippers` | 透传给 `xacro` |
| `joint_state_topic` | `/joint_states` | 真实机器人的关节状态话题（remap 到 RSP 的 `joint_states`） |
| `robot_description_topic` | `/lite_description/robot_description` | 本实例发布的描述话题，**刻意与驱动的 `/robot_description` 错开** |
| `rviz_config` | `<包>/config/live_lite_urdf.rviz` | RViz 配置路径 |

固定行为：以 `xacro … emit_ros2_control:=false mode:=<mode>` 生成**纯运动学** URDF；
启动名为 `lite_description_state_publisher` 的 `robot_state_publisher`（带两个 remap）
与名为 `lite_description_rviz2` 的 `rviz2`。**不启动任何硬件。**

### 两套 RViz 配置的差异

两个文件结构完全相同（Grid + RobotModel + TF，`Fixed Frame: world_root`，
显示 Visual、关闭 Collision，`Orbit` 视角），**唯一区别是 RobotModel 订阅的话题**：

| 配置 | `Description Topic` | 配套 launch |
|---|---|---|
| `config/view_lite.rviz` | `/robot_description` | `view_lite.launch.py` |
| `config/live_lite_urdf.rviz` | `/lite_description/robot_description` | `live_rviz.launch.py` |

> ⚠️ 改 `live_rviz.launch.py` 的 `robot_description_topic` 时，
> **必须同步改 `config/live_lite_urdf.rviz` 里的 `Description Topic`**，
> 否则 RViz 起来是空的——这个不一致不会报错，只是「没模型」。

## 1.4 路径与依赖约定

- **绝对路径一律不写死**：xacro 内部用 `package://lite_description/meshes/...`，
  由 ament 索引解析；launch 用 `FindPackageShare('lite_description')`。
  换机器 / 换工作空间不需要改任何文件。
- **上游依赖**（`package.xml`）：`xacro`、`robot_state_publisher`、
  `joint_state_publisher[_gui]`、`rviz2`、`launch`、`launch_ros`；
  运行期还需 `lite_driver`（硬件插件）与 `controller_manager`。
- **被谁依赖**：`lite_bringup`（装配整机）、`lite_calibration`（读关节清单与限位）、
  `lite_bridge`/`lite_controller`（间接：它们的关节列表必须与本文档的 `<ros2_control>` 一致）。
- **单一事实来源**：本包的 `<ros2_control>` 是**驱动侧关节清单的唯一来源**。
  `lite_bringup` 会把 `mode` 映射成给控制器/桥的 `joints` / `canonical_joints`——
  改这里的关节名或数量，必须同步检查 `lite_bringup`（详见 [`架构总览.md`](../架构总览.md) §2.5）。
- `calibration_file` 指向的 YAML **不由本包生成**：它由 `lite_calibration` 产出，
  经启动参数注入硬件段。本包只负责把路径透传给驱动。

## 1.5 环境与构建

**环境要求**

- ROS 2 **Jazzy**
- `xacro`、`robot_state_publisher`、`joint_state_publisher_gui`、`rviz2`
- 生成/重建 MJCF 时额外需要：Python 的 `trimesh`、`scipy`，以及 MuJoCo 的
  `compile` 可执行文件（或设置 `MUJOCO_COMPILE`）
- 真机路径还需要 `lite_driver` 与 `controller_manager` 已构建

**构建（纯描述包，只做安装，不编译代码）**

```bash
cd <工作空间根>
source /opt/ros/jazzy/setup.bash
colcon build --packages-select lite_description
source install/setup.bash
```

`CMakeLists.txt` 做了两件事：把 `meshes urdf mjcf mappings launch config`
装到 `share/lite_description/`；把 `scripts/generate_mjcf.py` 装成可执行
（`lib/lite_description/`，可用 `ros2 run lite_description generate_mjcf.py` 调）。

> 📌 `CMakeLists.txt` 显式把 `PYTHON_EXECUTABLE` 钉到 `/usr/bin/python3`：
> `PATH` 上若解析到用户自装 Python（无 `catkin_pkg`），`ament_package_xml()`
> 会报 `ModuleNotFoundError`。改构建脚本时别把这段删掉。

---

# 2. 信息流动

## 2.1 本包没有运行时接口，但有明确的数据流

本包**不发布也不订阅任何话题**（没有自己的节点）。它参与信息流动的方式是
**被 `robot_state_publisher` 和 `controller_manager` 消费**：

```
        xacro 参数（mode / use_fake_hardware / use_sim /
                   can_interface_left|right / control_mode / limit_spd / acc_rad /
                   calibration_file / enable_on_activate / collision_enabled）
                              │
                              ▼
        urdf/lite.urdf.xacro ──include──▶ urdf/lite.ros2_control.xacro
                              │
                        xacro 展开
                              │
      ┌───────────────────────┼───────────────────────────────┐
      │                       │                               │
      ▼                       ▼                               ▼
 运动学 URDF 文本      <ros2_control> 段               纯运动学 URDF
      │                 (emit:=true)                  (emit:=false)
      ▼                       │                               │
 robot_state_publisher        ▼                     generate_mjcf.py
      │            controller_manager                        │
      │                       │                              ▼
      │                       ▼                        mjcf/lite.xml
      │            lite_driver/LiteDriverSystem      mujoco_ros2_control
      │            （按 can_id/service 读参数）        /MujocoSystem
      │
      ├──▶ /robot_description（latched，描述文本）
      └──▶ TF：world_root → 各级 link、夹爪手指
                 ▲
                 │ /joint_states（sensor_msgs/JointState）
                 │   · view_lite：joint_state_publisher_gui 手动拖滑块
                 │   · live_rviz：真实机器人 joint_state_broadcaster（约 100 Hz）
                 │
              robot_state_publisher
```

## 2.2 三份「描述」分别被谁读、读什么

| 消费方 | 输入 | 读到的内容 | 触发时机 |
|---|---|---|---|
| `robot_state_publisher` | 展开后的 URDF | 全部 link/joint 变换 | 每次启动；`/joint_states` 每帧重算 TF |
| `controller_manager` | `<ros2_control>` 段 | 硬件组件名、plugin、逐关节 `<command_interface>`/`<state_interface>`/`<param>`、`<hardware>` 参数 | `on_init` / `on_configure` |
| `lite_driver/LiteDriverSystem` | `info.joints[i].parameters` 与 `info.hardware_parameters` | 见 §3.4 的两张表 | `on_configure`（读参数）→ `on_activate`（发使能） |
| `lite_calibration` | `/robot_description` 展开文本 | 关节名、`<limit>`、`can_id` | 标定启动时解析一次 |
| MuJoCo / `mujoco_ros2_control` | `mjcf/lite.xml` | body/joint/geom/site/actuator/equality | 仿真启动 |
| RViz | `/robot_description` 或 `/lite_description/robot_description` | 只读描述文本 + TF | 图形界面刷新 |

## 2.3 两条可视化链路的时序差异

| | `view_lite.launch.py` | `live_rviz.launch.py` |
|---|---|---|
| 关节数据来源 | `joint_state_publisher_gui`（人拖滑块，事件驱动） | 真实机器人 `joint_state_broadcaster`（约 100 Hz） |
| 描述话题 | `/robot_description` | `/lite_description/robot_description`（重映射） |
| `<ros2_control>` | **发射**（`use_fake_hardware:=true`，mock 插件） | **不发射**（`emit_ros2_control:=false`） |
| 需要硬件 | 否 | 需要（但**不由本 launch 启动**） |
| 节点名 | `robot_state_publisher` / `rviz2`（默认名） | `lite_description_state_publisher` / `lite_description_rviz2` |
| 典型用途 | 核对模型、网格、关节命名、行程 | 目视真实机器人姿态、标定时唯一反馈 |

> 📌 **`live_rviz` 刻意把描述话题改名**（`/lite_description/robot_description`）：
> 驱动侧也会发 `/robot_description`，同名会让 RViz 可能收到两份描述（甚至收到
> 别的机器人的），表现为 `package://...` 找不到网格。改名后互不干扰。

## 2.4 本包「不知道」什么

- **不知道电机是否真的存在**——它只声明「这些 `can_id` 应该有电机」。
- **不知道标定值**——`homing_offset` / `closed_position` / `open_position`
  都在外部 YAML 里，本包只透传路径。
- **不知道协议语义**——`control_mode` 只是一个字符串参数，怎么写帧是驱动的事。
- **不知道控制模式**（`zero_torque` / `hold` / `tracking` 等）——那是控制器层。
- **不知道实机是否装夹爪**——运动学里永远有夹爪；
  是否下发夹爪电机完全由 `mode` 参数决定。

---

# 3. 原理说明

## 3.1 关节清单：与 xacro 源码逐条核对

下表**逐条取自 `urdf/lite.ros2_control.xacro`**（`lite_left_arm_joints` /
`lite_right_arm_joints` / `lite_left_gripper_joint` / `lite_right_gripper_joint` 四个宏），
限位为硬件段 `lower_limit` / `upper_limit` 参数值（驱动与标定使用的口径）。
**已用 `xacro` 实际展开核对：`mode:=arms` → 14、`mode:=arms_grippers` → 16。**

| 关节名 | `can_id` | 所属臂与总线 | `direction` | 限位 `[lower, upper]` (rad) | 型号 | 是否夹爪 | `<ros2_control>` 块 |
|---|---|---|---|---|---|---|---|
| `left_shoulder_pitch` | **11** | 左臂 / `can0` | `-1` | `[-3.141592653589793, 0.7853981633974483]` | `rs-02` | 否 | `LiteLeftArm` |
| `left_shoulder_roll` | **12** | 左臂 / `can0` | `-1` | `[-1.5707963267948966, 1.9198621771937625]` | `rs-00` | 否 | `LiteLeftArm` |
| `left_shoulder_yaw` | **13** | 左臂 / `can0` | `1` | `[-1.5707963267948966, 1.5707963267948966]` | `rs-00` | 否 | `LiteLeftArm` |
| `left_elbow_pitch` | **14** | 左臂 / `can0` | `-1` | `[-2.356194490192345, 0.0]` | `rs-00` | 否 | `LiteLeftArm` |
| `left_wrist_yaw` | **15** | 左臂 / `can0` | `1` | `[-1.5707963267948966, 1.5707963267948966]` | `rs-05` | 否 | `LiteLeftArm` |
| `left_wrist_roll` | **16** | 左臂 / `can0` | `-1` | `[-0.6981317007977318, 0.6981317007977318]` | `rs-05` | 否 | `LiteLeftArm` |
| `left_wrist_pitch` | **17** | 左臂 / `can0` | `-1` | `[-0.7853981633974483, 0.7853981633974483]` | `rs-05` | 否 | `LiteLeftArm` |
| `left_gripper` | **18** | 左臂 / `can0` | `-1` | `[0.0, 0.047]` **米** | `rs-05` | **是** | `LiteLeftArm`（仅 `arms_grippers`） |
| `right_shoulder_pitch` | **21** | 右臂 / `can1` | `1` | `[-3.141592653589793, 0.7853981633974483]` | `rs-02` | 否 | `LiteRightArm` |
| `right_shoulder_roll` | **22** | 右臂 / `can1` | `-1` | `[-1.9198621771937625, 1.5707963267948966]` | `rs-00` | 否 | `LiteRightArm` |
| `right_shoulder_yaw` | **23** | 右臂 / `can1` | `1` | `[-1.5707963267948966, 1.5707963267948966]` | `rs-00` | 否 | `LiteRightArm` |
| `right_elbow_pitch` | **24** | 右臂 / `can1` | `-1` | `[0.0, 2.356194490192345]` | `rs-00` | 否 | `LiteRightArm` |
| `right_wrist_yaw` | **25** | 右臂 / `can1` | `1` | `[-1.5707963267948966, 1.5707963267948966]` | `rs-05` | 否 | `LiteRightArm` |
| `right_wrist_roll` | **26** | 右臂 / `can1` | `1` | `[-0.6981317007977318, 0.6981317007977318]` | `rs-05` | 否 | `LiteRightArm` |
| `right_wrist_pitch` | **27** | 右臂 / `can1` | `-1` | `[-0.7853981633974483, 0.7853981633974483]` | `rs-05` | 否 | `LiteRightArm` |
| `right_gripper` | **28** | 右臂 / `can1` | `-1` | `[0.0, 0.047]` **米** | `rs-05` | **是** | `LiteRightArm`（仅 `arms_grippers`） |

**非电机化的运动关节（只存在于运动学，不在 `<ros2_control>` 里）**：

| 关节名 | 类型 | 说明 |
|---|---|---|
| `left_gripper_passive_joint` | `prismatic` | 左夹爪第二根手指，`<mimic joint="left_gripper" multiplier="1" offset="0"/>` |
| `right_gripper_passive_joint` | `prismatic` | 右夹爪第二根手指，同上 |

**5 个 fixed joint**：`head_camera_joint`、`left_wrist_camera_joint`、
`right_wrist_camera_joint`、`left_gripper_tip_middle_joint`、`right_gripper_tip_middle_joint`
（对应 TF 中的相机/夹爪尖参考系，无电机）。

### 逐关节力矩 / 电流配置

`torque_limit`（峰值口径，上游遗留）与 `max_safe_torque`（**额定口径，真正下发给驱动的保护值**）
是两个不同意义的量；`current_limit` 只用于 MIT 固件写入。

| 关节 | `torque_limit` | `max_safe_torque` | `current_limit` |
|---|---|---|---|
| 左右 `shoulder_pitch` | `17` | `7.0` | `27` |
| `left_shoulder_roll` | `14` | `7.0` | `16` |
| `left_shoulder_yaw` | `14` | `2.5` | `16` |
| `left_elbow_pitch` | `14` | `4.0` | `16` |
| 左右 `wrist_yaw` | `4.0` | `1.5` | `14` |
| 左右 `wrist_roll` | `4.0` | `1.8` | `14` |
| 左右 `wrist_pitch` | `4.0` | `1.8` | `14` |
| 左右 `gripper` | `0.5` | `0.5` | `14` |
| `right_shoulder_roll` | `14` | `7.0` | `16` |
| `right_shoulder_yaw` | `14` | `2.5` | `16` |
| `right_elbow_pitch` | `14` | `4.0` | `16` |

> ⚠️ **这些值不是按「型号额定」统一取的。** 文件里的注释说
> `max_safe_torque` 应取额定（`RS00 → 5.0 N·m`），但实际 `left/right_shoulder_roll`
> 写的是 `7.0`（`rs-00`），高于同一文件声明的额定 5.0。改动时应以实机发热与
> 堵转表现为准，并保持左右一致。

> 📌 **夹爪的两个力矩上限都是 `0.5`**（`torque_limit=0.5` 峰值口径、
> `max_safe_torque=0.5` 额定口径）。夹爪电机是 `rs-05`（峰值 5.5 / 额定 1.8 N·m），
> 这里刻意压到 0.5 —— 夹持力正比于力矩上限，过大会夹坏工件。
> 与之配套的是逐关节安全参数（见 §3.5）：`kp_max=20` / `kd_max=3` /
> 驱动的软件力矩包络，三者共同把夹爪的实际出力钉在 0.5 N·m 以内。

> ⚠️ **运动学 `<limit>` 与硬件段 `lower_limit`/`upper_limit` 是两份独立数值。**
> 量级一致（`lite.urdf.xacro` 里的 `<limit>` 与 `lite.ros2_control.xacro` 里的
> 参数值相差 < 4e-6 rad），但并非逐位相同。**RViz/MoveIt 用运动学 `<limit>`，
> 驱动与标定用硬件段参数**——两者都要改时别只改一处。

> 📌 `lite.urdf.xacro` 里每个 `<joint>` 还带一段非标准的
> `<hardware><motorType>None</motorType><motorDirection>…</motorDirection><armature>0</armature></hardware>`。
> 这是上游 CAD 导出留下的**注释性标签**，`ros2_control` 与 `lite_driver`
> **都不读**（驱动读的是 `<ros2_control><joint><param>`，不是这个）。

## 3.2 `mode` 参数如何改变输出

`mode` **只影响 `<ros2_control>` 的电机列表**，不影响运动学。代码里只有两处判断：
真实/模拟路径中的 `mode == 'arms_grippers'` 决定是否发射夹爪关节，
以及 `mode == 'arms_neck'` 决定是否发射 `LiteNeck` 块。

| `mode` | `<ros2_control>` 关节数 | 含夹爪？ | 含 neck？ | 适用场景 |
|---|---|---|---|---|
| `arms_grippers`（**默认**） | **16** | 是（id 18 / 28） | 否 | 实机装了夹爪电机 |
| `arms` | **14** | 否 | 否 | 实机没装夹爪 |
| `arms_neck` | 14（模拟路径） | 否 | **否** | 上游预留，**真机路径当前会 xacro 报错**（§5.2） |

> ⚠️ **实机没装夹爪却用 `arms_grippers`** → 驱动会去使能 id 18 / 28，
> 电机不存在 → CSP/使能失败 → **整个硬件组件 activate 失败，两个臂都起不来**。
> 反过来，装了夹爪却用 `arms` → 夹爪电机不被下发，夹爪不动。

> 📌 **`mode` 与运动学无关**：无论哪个 `mode`，URDF 里都有 24 个 link /
> 18 个运动关节（含两根手指与两个 `<mimic>` 被动关节）。所以
> `mode:=arms` 时 RViz 里**仍然看得到夹爪外形**，只是它没有电机数据。

## 3.3 三种硬件后端由 `use_sim` / `use_fake_hardware` 选择

分派逻辑在 `lite_ros2_control` 顶层宏：`if use_sim or use_fake_hardware`
走**单块** `lite_ros2_control_combined`，否则走**双块**真机路径。

| `use_sim` | `use_fake_hardware` | 生成的 `<ros2_control>` | 插件 | 块数 | 说明 |
|---|---|---|---|---|---|
| `false` | `false` | `lite_ros2_control_real` | `lite_driver/LiteDriverSystem` | **2**（`LiteLeftArm` / `LiteRightArm`） | 真机；每条 CAN 总线一个硬件组件 |
| `false` | `true`（默认） | `lite_ros2_control_combined` | `mock_components/GenericSystem` | 1（`LiteSystem`） | 空跑，不碰 CAN |
| `true` | 任意 | `lite_ros2_control_combined` | `mujoco_ros2_control/MujocoSystem` | 1（`LiteSystem`） | MuJoCo 仿真 |

> 📌 **单块 vs 双块不是风格差异**：`LiteDriverSystem` 的一个实例对应**一条 CAN
> socket**，而两条总线是两个独立的硬件组件。`controller_manager` 同时运行两个
> 实例，对控制器仍暴露一个扁平的关节列表——控制器「看不见」这个拆分。

> 📌 只有**真机路径**才发射逐关节的 `can_id` / `model` / 限位等 `<param>`
> （宏内 `<xacro:unless value="${use_sim or use_fake_hardware}">` 包裹）。
> 所以 mock/sim 路径的 `<ros2_control>` 里**没有任何关节参数**——
> 这也是「`use_fake_hardware:=true` 时标定器报 `没找到任何带 can_id 的关节`」的原因。

## 3.4 URDF 与 `<ros2_control>` 硬件段的关系：驱动读什么、忽略什么

**关系一句话**：URDF 的 `<ros2_control>` 段是 `ros2_control` 的**配置载体**，
`controller_manager` 把 `<hardware><param>` 与 `<joint><param>` 原样塞进
`info.hardware_parameters` / `info.joints[i].parameters`，`lite_driver` 在
`on_configure` 里按名字取值。**驱动只认它显式 `get_param(...)` 的键，其余一律静默忽略。**

### 硬件段参数（`info.hardware_parameters`）

真机路径**由本包发射**的硬件参数有 7 个，驱动对它们的态度如下
（交叉核对 `lite_driver/src/lite_driver_system.cpp`）：

| 硬件参数 | 本包发射？ | 驱动读？ | 读取位置 / 默认 | 说明 |
|---|---|---|---|---|
| `can_interface` | ✅ | ✅ | `lite_driver_system.cpp:985`，默认 `can0` | 左/右块分别取 `can_interface_left/right` |
| `control_mode` | ✅ | ✅ | `:289`，默认 `mit` | 只接受 `mit` / `csp`，非法直接 `ERROR` |
| `calibration_file` | ✅ | ✅ | `:990`，默认空 | 空 = 恒等标定 |
| `enable_on_activate` | ✅ | ✅ | `:260`，默认 `true` | 只接受 `true`/`false`，非法 `ERROR` |
| `write_firmware_limits` | ✅（**默认 `false`**） | ✅ | `:1199`，默认 `false` | `true` = 每次 activate 后把逐关节 `torque_limit`/`current_limit` 写进固件。**默认 false 行为与旧版完全一致** |
| `baudrate`（=`1000000`） | ✅ | ❌ | 无读取点 | **静默忽略**；驱动内部固定 1 Mbit/s |
| `collision_enabled` | ✅ | ❌ | 无读取点（全仓仅一处注释） | **静默忽略**；文件里那段「堵转保护」注释是**未落地的设计意图** |

驱动**支持但本包不发射**的硬件参数（因此永远用默认值）：
`host_id`（`:245`）、`rx_timeout_ms`（`:353`）、`no_feedback_warn_ms`（`:366`）、
`active_report`（`:307`）、`poll_interval_ms`（`:327`）。

> ⚠️ `write_firmware_limits` 与逐关节 `write_limits_on_activate` 是 **OR** 关系：
> 前者是"全部关节"的粗开关（默认 false），后者是逐关节精细开关（本机夹爪
> 已在 xacro 里置 `true`，臂关节保持 false）。
> ⚠️ 写固件是**掉电保持**的：打开过一次之后，即使以后传 `false`，电机里仍是
> 上次写入的限幅值 —— 只是"不再覆盖"。改限幅值必须重新打开一次。
> 想临时验证可用 `ros2 param`/驱动提供的回读工具读 `0x700B`/`0x7018`。

### 逐关节参数（`info.joints[i].parameters`）

| 关节参数 | 本包发射？ | 驱动读？ | 读取位置 / 默认 | 说明 |
|---|---|---|---|---|
| `can_id` | ✅ | ✅ | `:119`，**必填** | 1..127，全总线唯一；缺失直接 `ERROR` |
| `model` | ✅ | ✅ | `:145`，默认 `rs-02` | `rs-00..rs-06`；未知型号 `ERROR` |
| `direction` | ✅ | ✅ | `:169` | 必须恰为 `+1` / `-1`，否则 `ERROR` |
| `interface_type` | ✅ | ✅ | `:179` | 仅当等于 `gripper_opening` 时置位开度通路 |
| `lower_limit` / `upper_limit` | ✅ | ✅ | `:182` / `:187` | 驱动校验有限且 `upper > lower`；`gripper_opening` 关节还要求米制区间 |
| `torque_limit` | ✅ | ✅ | `:214` | MIT 固件力矩限幅写入用 |
| `current_limit` | ✅ | ✅ | `:219` | MIT 固件电流限幅写入用 |
| `max_safe_torque` | ✅ | ✅ | `:225` | **CSP** 用它折算固件 `limit_cur` |
| `limit_spd` | ✅（`>0`） | ✅ | `:232` | 仅 CSP 生效 |
| `acc_rad` | ✅（`>0`） | ✅ | `:237` | 仅 CSP 生效 |
| `default_closed_deg` / `default_open_deg` | ✅（**逐个关节，默认 0**） | ✅ | 新增（T2） | 夹爪**未标定**时的名义端点（度，signed_raw 空间）。0/0 = 保持旧的恒等 0..1 rad。本机夹爪 `0 / 330` |
| `stroke_min_deg` / `stroke_max_deg` | ✅（默认 0） | ✅ | 新增（T2） | 允许的行程窗口（度）。驱动 `configure`（`load_calibration`）时校验 `span = abs(open−closed)` 落在窗口内且 < 360°，否则 configure **直接失败**。20261117 版左 314°–318°、右 322°–326° |
| `kp_max` / `kd_max` | ✅（默认 0 = 不钳位） | ✅ | 新增（T2） | MIT 通路 kp/kd 硬上限（>0 才生效）。本机夹爪 `20 / 3` |
| `write_limits_on_activate` | ✅（默认 `false`） | ✅ | 新增（T2） | `true` 时 activate 后写该关节的固件 `torque_limit`/`current_limit`；与硬件级 `write_firmware_limits` 取 OR。本机夹爪 `true` |
| `gear_ratio` | ❌ | ❌ | 无读取点 | 文件头注释声称「驱动认识」，**实际未读**（当前也不发射） |
| `offset` | ❌ | ❌ | 无读取点 | 同上 |

> ⚠️ 上表 4 行夹爪安全参数是**本次（T2/T3）新增的驱动契约**：本包（T3）已如实发射，
> 消费端在 `lite_driver`（T2）里落地。在**旧驱动**上这些键会被静默忽略
> （驱动只认显式 `get_param` 的名字），不会报错 —— 所以"xacro 有值"不等于
> "驱动在管"，升级驱动后可用日志里的窗口校验/钳位告警确认生效。

> 📌 **命令/状态接口固定 5 + 3**：每个关节声明
> `position/velocity/effort/stiffness/damping` 五个 `<command_interface>` 与
> `position/velocity/effort` 三个 `<state_interface>`。
> 这是**刻意的**：`ros2_control` 的接口集合在 `on_configure` 时确定、运行中不可改，
> 而 `lite_driver` 始终导出 5 个命令接口——两侧数量不一致会「导出接口数量与声明不符」
> 而加载失败。收益是 **MIT/CSP 切换不需要 deactivate→configure→activate**（避免力矩中断）。
> 但 CSP 下驱动 `write()` **只读 `position`**，另外 4 个接口写了也不会产生 CAN 帧
> （加载时会打 WARN，不静默）。

> ⚠️ **本文件里有两处注释与代码不符，读的时候以代码为准**：
> 1. 文件头（`lite.ros2_control.xacro` 第 9–16 行）写「本项目驱动为 MIT 运控：
>    `command_interface = position`（唯一）」，与同一文件第 118–160 行的
>    「声明 5 个命令接口」**自相矛盾**；代码实际声明 **5 个**。
> 2. 文件头第 79 行把 `control_mode` 列入「驱动不读」清单，
>    而第 289 行驱动**确实在读**它，第 445 行附近的注释也已写明「✅ 已读取」。
>    同一文件内两处结论相反。见 §5.2。

## 3.5 夹爪：prismatic（米）× 转动电机，由 `interface_type` 换算

夹爪是本包里最容易误解的部分。三件事必须分清：

1. **URDF 运动学里夹爪是 `prismatic`（直线，单位米）**，限位 `[0, 0.047]`，
   两个主动关节 `left_gripper`(18) / `right_gripper`(28) 各驱动一根手指，
   另一根由 `<mimic>` 联动（`left/right_gripper_passive_joint`，轴反向 `-1 0 0`）。
   **手指不转。**
2. **电机是转动的**（0..360°），转动经传动变成手指的直线位移。
3. **换算由 `interface_type="gripper_opening"` 负责**，本包只声明这个键，
   公式与端点由驱动 + 标定完成：

   ```
   opening = clamp((signed_raw − closed) / (open − closed), 0, 1)
   joint   = lower + opening × (upper − lower)          ← 米
   ```

   端点 `closed_position` / `open_position`（`direction` 已应用的原始位置，rad）
   来自 `calibration_file` 指向的标定 YAML。

> ⚠️ 夹爪的多圈折算发生在 **raw 空间**，不在关节空间——关节值是米，
> 对它加减 2π 没有意义。窗口 `[closed, open]` 宽度必须 **< 2π** 折算才唯一，
> 而电机整圈正好是 2π，所以**夹爪实际行程必须严格窄于一整圈**。

> 📌 两个夹爪的 `direction` 都是 `-1`。它只决定 `signed_raw` 的符号，
> 最终符号会被标定出的 `closed`/`open` 吸收。

### 3.5.1 20261117 机构的逐关节安全参数

本包为两个夹爪发射 7 个逐关节 `<param>`（仅真机路径；臂关节保持默认 0/false，
即"未配置 = 不启用"）。它们全部由 `lite_driver` 消费：

| `<param>` | 本机夹爪值 | 驱动侧作用 |
|---|---|---|
| `default_closed_deg` | `0` | **未标定**时的名义闭合端点（度，signed_raw 空间）。与下一项组成默认窗口，替代旧的"恒等 0..1 rad" |
| `default_open_deg` | `330` | 历史名义全开端点（度）。当前两侧窗口都拒绝此名义行程 |
| `stroke_min_deg` | 左 `314`、右 `322` | 允许的行程下限（度）。`span = abs(open−closed)` 越界 → 驱动 configure 失败（硬件组件加载不起来） |
| `stroke_max_deg` | 左 `318`、右 `326` | 允许的行程上限（度）；同时要求 `span < 360°` |
| `kp_max` | `20` | MIT 通路 Kp 硬上限（超过被钳位并告警） |
| `kd_max` | `3` | MIT 通路 Kd 硬上限 |
| `write_limits_on_activate` | `true` | activate 后把本关节的固件 `torque_limit(0x700B)=0.5` / `current_limit(0x7018)=14` 写进去（与硬件级 `write_firmware_limits` 取 OR） |

> 左右夹爪实测跨度分别为 316.07° 和 323.62°。每侧窗口取最接近的
> 整数角度作为中心并保留 ±2° 文件校验容差。实测 YAML 端点决定开闭目标。
> 正常启动需明确选择本机的 `calibration_file`。历史名义端点和默认标定会在
> configure 阶段被拒绝。按固定 330° 推算的标定文件也会触发该校验。
>
> 📌 探针标定用的 ±100 rad 端点（≈±5729°）在**正常运行**时也会被这条窗口判据
> 拦下；只有 `enable_on_activate:=false`（标定模式）才跳过校验。

## 3.6 mesh 命名规律与 `mappings/*.json`

`meshes/` 共 **36 个 STL**，命名规律：

| 后缀 | 数量 | 用途 |
|---|---|---|
| `*_visual.stl` | 19 | RViz/MuJoCo 视觉网格（`<visual><geometry><mesh>` 引用） |
| `*_collision.stl` | 4 | 夹爪四根手指的**旧**碰撞网格；URDF 已改用 `*_flex.STL`，仅 MuJoCo 模型仍引用 |
| `*_flex.STL` | 8 | 20261117 机构柔性件：四根手指 + 左右腕相机 + 左右 wrist_pitch；URDF 的 visual 与 collision **共用**它 |
| `*_visual_mujoco.stl` | 3 | 面数过多、给 MuJoCo 抽稀后的版本 |
| `*.STL` | 2 | `head_camera_link.STL`、`world_root.STL`（20261117 机构实测外形） |
| 合计 | 36 | |

- 视觉网格覆盖：`world_root`、左右各 7 个手臂连杆（`shoulder_pitch/roll/yaw`、
  `elbow_pitch`、`wrist_pitch`、`wrist_roll`/`wrist_roll_motor`、
  `wrist_yaw_motor`）、左右各 2 根手指、左右腕相机与头部相机
  → `world_root` + 14 + 4 + 3 个。
- `*_mujoco.stl` 三个是生成器自动产出的**降面数副本**（`MAX_MUJOCO_STL_FACES = 190_000`），
  源文件见 `generate_mjcf.py` 的 `OVERSIZED_VISUAL_MESHES`：
  `world_root_visual`、`left/right_wrist_yaw_motor_link_visual`。
- 20261117 机构起，三个相机 link（`head_camera_link`、左右 `wrist_camera_link`）
  **带网格**（visual + collision），不再是纯 TF 参考系。
- 20261117 新增的 10 个网格直接以 ROS link 名导出，未进 CAD 映射表
  （`mesh_mapping.json` 仍是 61 条历史记录）。

`mappings/` 下两个 JSON **不被任何代码读取**（`grep` 全仓除自身无引用），
是**CAD 溯源记录**，供人工对照：

| 文件 | 规模 | 内容 |
|---|---|---|
| `mappings/mesh_mapping.json` | **61** 条 | 原始 CAD 导出名 → `meshes/` 最终文件名。如 `LEFT_SHOULDER_ROLL_2NEW.stl → left_shoulder_roll_link.stl` |
| `mappings/name_mapping.json` | **113** joint + **114** link | CAD 里的关节/连杆名（含大量中文名与 `紧固_*` 螺栓） → ROS 名。如 `旋转_1_1 → left_shoulder_yaw`、`滑块_1 → right_gripper`、`root → world_root` |

> 📌 这些映射**记录的是「当初怎么从 CAD 走到 ROS 命名」**，不是运行期配置。
> 重命名关节时**不要**改它们——它们是历史，改了反而失去溯源价值。

## 3.7 MJCF 是怎么生成的（`scripts/generate_mjcf.py`）

`mjcf/lite.xml` 是**由 URDF 派生的**，不是手写。生成流水线：

```
① ensure_decimated_meshes()
     对 OVERSIZED_VISUAL_MESHES 里的 3 个网格：面数 > 190_000 则二次误差抽稀，
     产出 <name>_mujoco.stl（否则直接拷贝）
② xacro <urdf> emit_ros2_control:=false  →  临时 lite_source.urdf
③ 给每个 link 补/规范 inertial：mass ≤ 0 → 0.001；inertia 对角统一 0.0001
     （URDF 里大量体积惯量缺省或为 0，MuJoCo 不接受）
④ symlink meshes/*.stl 到临时目录，供 MuJoCo 编译器按文件名解析
⑤ 调 MuJoCo 的 `compile` 二进制：URDF → 原始 MJCF（body/joint/geom 变换由它算）
⑥ postprocess：
     · mark_collision_geoms  所有编译出的 geom 标成 group=3、半透明灰
     · add_sim_options       compiler(angle=radian, meshdir=../meshes/) + option + visual
     · add_visuals           把 URDF 的 <visual><mesh> + 材质颜色加成 group=1 的 mesh geom
     · add_sites             fixed joint 的 child ∈ 5 个相机/夹爪尖 link → 加 site
     · tune_joints           按 CONTROLLED_JOINTS / PASSIVE_JOINTS 表设
                             actuatorfrcrange / armature / damping / frictionloss
     · add_constraints_and_actuators
                             每个「父链非 world_root」的 joint → <contact><exclude>
                             URDF 的 <mimic> → <equality><joint polycoef="offset multiplier 0 0 0">
                             16 个受控关节 → <actuator><motor forcerange=…>
⑦ 写出 mjcf/lite.xml（模型名 bar_lite_arms_grippers）
```

**命令行参数（`argparse`）**

| 参数 | 默认 | 说明 |
|---|---|---|
| `--xacro` | `<包>/urdf/lite.urdf.xacro` | 输入 xacro |
| `--output` | `<包>/mjcf/lite.xml` | 输出 MJCF |
| `--compile-bin` | `$MUJOCO_COMPILE` → `which compile` → `compile` | MuJoCo 编译器可执行文件 |

**依赖**：Python `trimesh`、`scipy`（`Rotation`）、系统上的 MuJoCo `compile`。
失败时报 `FileNotFoundError: 'compile'`。

> ⚠️ **MJCF 里的电机集合是硬编码的**：`CONTROLLED_JOINTS` 在脚本里写死 16 个
> （`…wrist_pitch` + 左右 `gripper`），每项的 `forcerange` 也是脚本常量
> （±17 / ±14 / ±4）。它**不跟随 xacro 的 `torque_limit`**——
> 改 URDF 的力矩值时 MJCF 不会自动同步，需要同步改脚本常量并重新生成。
> MJCF 有 16 个 actuator，因此它**天然对应 `mode:=arms_grippers`**。

> 📌 已入库的 `mjcf/lite.xml` 与当前 URDF 是同源的；改 URDF 运动学后**必须重跑**
> 生成器，否则仿真的 body/joint 变换会与真机脱节。

---

# 4. 启动命令

> **所有命令都在「工作空间根」执行**（本层有 `src/` `build/` `install/`）。
> 每个新终端先做一次「环境四件事」：
>
> ```bash
> cd <工作空间根>
> export ROS_HOME="$PWD/roslog" && mkdir -p "$ROS_HOME"   # 不设可能静默退出
> export ROS_DOMAIN_ID=<n>                                # 多机/多机器人时必须隔离域
> source /opt/ros/jazzy/setup.bash
> source install/setup.bash
> ```

## 4.1 构建与安装

```bash
cd <工作空间根>
source /opt/ros/jazzy/setup.bash
colcon build --packages-select lite_description
source install/setup.bash
```

期望：`Finished <<< lite_description`。构建后
`install/lite_description/share/lite_description/{urdf,meshes,mjcf,mappings,launch,config}`
应齐全（缺 `meshes` 会让 RViz 报找不到网格）。

## 4.2 静态查看模型（不需要机器人、不需要 CAN）

```bash
cd <工作空间根>
export ROS_HOME="$PWD/roslog" ROS_DOMAIN_ID=<n>
source /opt/ros/jazzy/setup.bash && source install/setup.bash

ros2 launch lite_description view_lite.launch.py                 # 默认 16 关节（含夹爪）
ros2 launch lite_description view_lite.launch.py mode:=arms      # 14 关节（不含夹爪）
```

**launch 参数**

| 参数 | 默认 | 说明 |
|---|---|---|
| `mode` | `arms_grippers` | `arms_grippers` / `arms` |
| `rviz_config` | `share/lite_description/config/view_lite.rviz` | 换配色/视角时替换 |

**期望**：弹出 `joint_state_publisher_gui` 的关节滑块面板 + RViz 里出现
`world_root` 固定的双臂模型。拖动任一关节滑块，模型对应连杆随动。

**验证模型本身**（不依赖 RViz）：

```bash
# 生成并做 URDF 语法/树检查
xacro src/lite_description/urdf/lite.urdf.xacro mode:=arms use_fake_hardware:=false > /tmp/lite.urdf
check_urdf /tmp/lite.urdf
# 期望：robot name is: lite_000_asm
#       ---------- Successfully Parsed XML ---------------
#       root Link: world_root has 3 child(ren)   （3 = head_camera_link + 左右肩）
```

## 4.3 实时查看真实机器人（模型跟手）

**终端 1**：先由 bringup 启动硬件（话题 `/joint_states` 的来源）

```bash
cd <工作空间根> && source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch lite_bringup lite_bringup.launch.py     # 默认 arms_grippers（16 关节）
# 没有夹爪的机器：ros2 launch lite_bringup lite_bringup.launch.py mode:=arms
```

**终端 2**：启动可视化

```bash
cd <工作空间根>
export ROS_HOME="$PWD/roslog" ROS_DOMAIN_ID=<n>     # 必须与终端 1 同一个域
source /opt/ros/jazzy/setup.bash && source install/setup.bash

ros2 launch lite_description live_rviz.launch.py
# 话题名不同时显式指定：
ros2 launch lite_description live_rviz.launch.py joint_state_topic:=/lite/joint_states
```

**launch 参数**

| 参数 | 默认 | 说明 |
|---|---|---|
| `model` | `share/lite_description/urdf/lite.urdf.xacro` | 要可视化的 xacro |
| `mode` | `arms_grippers` | 透传给 xacro |
| `joint_state_topic` | `/joint_states` | 真实机器人的关节状态话题 |
| `robot_description_topic` | `/lite_description/robot_description` | 本实例发布的描述话题（避免与驱动冲突） |
| `rviz_config` | `share/lite_description/config/live_lite_urdf.rviz` | RViz 配置路径 |

**验证**

```bash
ros2 topic info /joint_states                 # Publisher count 应为 1
ros2 topic hz /joint_states                   # 真机路径约 100 Hz
ros2 topic info /lite_description/robot_description   # 本 launch 的发布者
```

期望：RViz 模型姿态与真机一致。若模型在动但**手指不跟手**，多半是
`calibration_file` 里缺 `closed_position`/`open_position`（→ 见 §5.2）。

## 4.4 手动展开 xacro（调试 / 取参数）

```bash
cd <工作空间根>
source /opt/ros/jazzy/setup.bash && source install/setup.bash

# 真机路径、16 关节（默认 mode），看完整 <ros2_control>
xacro src/lite_description/urdf/lite.urdf.xacro \
      mode:=arms_grippers use_fake_hardware:=false emit_ros2_control:=true \
      can_interface_left:=can0 can_interface_right:=can1 \
      control_mode:=mit > /tmp/lite_real.urdf

# 只列带 can_id 的关节（核对契约）
grep -n "can_id" /tmp/lite_real.urdf

# 纯运动学（等价 live_rviz 的输入）
xacro src/lite_description/urdf/lite.urdf.xacro emit_ros2_control:=false > /tmp/lite_kin.urdf
```

> 📌 xacro 的 `include` 相对**被包含文件所在目录**解析，所以从任意 cwd 指定
> `src/lite_description/urdf/lite.urdf.xacro` 都能成功，无需先 build。

## 4.5 （可选）重新生成 MJCF

```bash
cd <工作空间根>
source /opt/ros/jazzy/setup.bash && source install/setup.bash

# 方式一：直接跑脚本（就地读/写 src 下的路径）
python3 src/lite_description/scripts/generate_mjcf.py \
        --xacro src/lite_description/urdf/lite.urdf.xacro \
        --output src/lite_description/mjcf/lite.xml

# 方式二：用安装后的入口
ros2 run lite_description generate_mjcf.py --help
```

期望末行写出（脚本会把 `+ <命令>` 逐条打印）：生成完成后
`mjcf/lite.xml` 顶部为 `<mujoco model="bar_lite_arms_grippers">`，
含 16 个 `<actuator><motor …>`、2 个 `<equality><joint>`、5 个 `<site>`。

> ⚠️ 重建 MJCF 后**要重新 build**（`colcon build --packages-select lite_description`）
> 才会更新 `install/` 里的副本。

## 4.6 排查表

| 现象 | 根因 | 处理 |
|---|---|---|
| RViz 里没有模型，且无报错 | RViz 订阅的描述话题与 RSP 发布的不一致 | `view_lite` 用 `/robot_description`；`live_rviz` 用 `/lite_description/robot_description`（并检查 rviz 配置里的 `Description Topic`） |
| RViz 报 `package://lite_description/meshes/...` 找不到 / `No mesh loaded` | 没 source `install/setup.bash`，或 `meshes/` 没装上 | `colcon build --packages-select lite_description` 后重新 `source install/setup.bash` |
| `view_lite` 里模型静止、没有滑块面板 | `joint_state_publisher_gui` 未安装/未启动 | `sudo apt install ros-jazzy-joint-state-publisher-gui`；确认进程在跑 |
| `live_rviz` 模型不动 | `/joint_states` 无发布者，或话题名不同 | `ros2 topic info /joint_states`；用 `joint_state_topic:=` 指定正确话题 |
| `live_rviz` 模型抖动/跳到别的姿态 | 同域里有另一台 Lite（`/joint_states` 多个发布者） | 给所有终端设同一个非 0 `ROS_DOMAIN_ID`；`ros2 topic info /joint_states` 的 Publisher count 应为 1 |
| `xacro: Invalid parameter "default_limit_spd"` | 用了 `mode:=arms_neck` 的真机路径（已知损坏） | 改用 `mode:=arms` / `arms_grippers`（见 §5.2） |
| 夹爪手指几乎不动 / 开度很快饱和 | `calibration_file` 缺 `closed_position`/`open_position`，退化为恒等端点 | 用 `lite_calibration` 以 `mode:=arms_grippers` 重标并传入 `calibration_file` |
| `generate_mjcf.py` 报 `FileNotFoundError: 'compile'` | 没有 MuJoCo `compile` 可执行文件 | 安装 MuJoCo，或 `--compile-bin /path/to/compile` / `export MUJOCO_COMPILE=…` |
| 生成 MJCF 报 `No module named 'trimesh'` / `'scipy'` | 缺 Python 依赖 | `pip install trimesh scipy`（或系统包） |
| 标定器报「没找到任何带 can_id 的关节」 | 用了 `use_fake_hardware:=true`（该路径不发射关节参数） | 标定必须真机：`use_fake_hardware:=false` |
| `ament_package_xml()` 报 `ModuleNotFoundError: catkin_pkg` | `PATH` 上的 `python3` 不是系统解释器 | 见 §1.5；`CMakeLists.txt` 已钉 `/usr/bin/python3` |

---

# 5. 更新说明

> 本包是**描述层**，没有独立的版本号演进（`package.xml` 恒为 `0.1.0`），
> 但它的 xacro 在若干主题里被**随驱动/桥一起修改**过。下面只筛**与本包相关**的条目。
> 逐次变更的完整说明（症状 / 根因 / 修法 / 验证）见仓库根的 `CHANGELOG_*.md`。

## 5.1 演进脉络

| # | 主题 | 与本包相关的改动 | 来源 |
|---|---|---|---|
| 1 | **夹爪开度通路 + 故障位解码 + 标定器改进** | ① `lite_joint` 宏此前**收了 `interface_type` 参数却从不写进 `<param>`** → 声明了 `gripper_opening` 的关节在驱动侧被当成弧度关节（单位不自洽、无报错）；现如实下发。② 订正两处错误注释：`lower_limit`/`upper_limit` **驱动确实会读**（旧注释写「不读」）；夹爪 `direction` 由 `1` 改为 `-1`。③ 补全夹爪「prismatic 米 ↔ 转动电机」语义说明 | `CHANGELOG_gripper_fault_diag_calibration.md` §1 |
| 2 | **整圈偏移改为「上电锁定一次」** | 硬件参数文档补上驱动支持的 `no_feedback_warn_ms` | `CHANGELOG_turn_lock_once.md` §4；`src/CHANGELOG_turn_lock_once.md` |
| 3 | **文档「两根轴」订正** | `control_mode` 注释做过一次订正；硬件参数清单开始区分「驱动读的」与「只是自文档化」 | `CHANGELOG_docs_two_axes.md` §5 |

> ⚠️ **第 3 条已被后续 CSP 落地推翻一部分。** 那次订正的结论是
> 「驱动不读 `control_mode`、无 CSP 实现」；而**当前**的
> `lite_driver_system.cpp:289` **确实在读** `control_mode`，
> 且 `lite.ros2_control.xacro` 第 388 行注释也写着「✅ 已读取」。
> 但该文件**开头的**参数清单（第 73–74 行）**仍保留旧结论**，未同步——
> 这是目前文件内自相矛盾的来源（见 §5.2）。
> 读历史 CHANGELOG 时注意这类「后者推翻前者」。

## 5.2 仍然存在的已知问题

以下每条都能在本包源码里找到依据。

| # | 问题 | 影响 / 依据 |
|---|---|---|
| 1 | **`mode:=arms_neck` 的真机路径无法展开** | `lite_ros2_control.xacro` 用 `default_limit_spd` / `default_acc_rad` 调用 `lite_neck_joints`，而该宏的 `params` 只声明了 `use_fake_hardware use_sim` → `xacro` 直接报 `error: Invalid parameter "default_limit_spd"`。**实测**：`mode:=arms_neck use_fake_hardware:=false` 退出码 2（`use_fake_hardware:=true` 时反而正常，因为不发射 neck 块）。当前该模式不可用 |
| 2 | **`lite.ros2_control.xacro` 文件头注释与代码自相矛盾** | 第 9–16 行称「驱动为 MIT 运控，`command_interface = position`（唯一）」；第 118–160 行称「声明 5 个命令接口」——**代码实际声明 5 个**。同一文件两处结论相反，误导阅读者 |
| 3 | **文件头把 `control_mode` 列为「驱动不读」** | 第 79 行；但 `lite_driver_system.cpp:289` 读它、第 445 行附近的注释也写「已读取」。旧订正未同步到文件头 |
| 4 | **文件头声称驱动认识 `gear_ratio` / `offset`** | 第 67–68 行；全仓 `grep` 在 `lite_driver` 里**找不到任何读取点**。这两个键当前也未被宏发射 |
| 5 | **`collision_enabled` 是空开关** | 本包在硬件段照常发射 `collision_enabled`（默认 `true`），但 `lite_driver` **完全不读**（全仓仅一处同名注释）。因此文件里「默认开启堵转保护」「关闭它意味着没有任何保护」那段说明**与现状不符**：无论填什么，驱动侧都没有该保护 |
| 6 | **`baudrate` 被发射但无人读** | 硬件段写死 `<param name="baudrate">1000000</param>`，`lite_driver` 无读取点（内部固定 1 Mbit/s）。属自文档化，但容易让人误以为改它有效 |
| 7 | **`max_safe_torque` 未统一按型号额定取值** | 文件注释称「取额定（RS00 → 5.0 N·m）」，但左右 `shoulder_roll`（`rs-00`）实写 `7.0`。见 §3.1 的提醒 |
| 8 | **运动学 `<limit>` 与硬件段 `lower_limit`/`upper_limit` 是两份数值** | 量级一致（差 < 4e-6）但非同一位；RViz/MoveIt 与驱动/标定各读一份，改动需同步 |
| 9 | **MJCF 的电机与力矩常量硬编码在生成脚本里** | `generate_mjcf.py` 的 `CONTROLLED_JOINTS` 写死 16 个关节与 `forcerange`，不跟随 xacro 的 `torque_limit`；改 URDF 力矩后 MJCF 不会自动同步 |
| 10 | **`package.xml` 未声明仿真依赖** | `use_sim:=true` 需要 `mujoco_ros2_control`，但 `package.xml` 只声明了 `lite_driver` / `controller_manager`；仿真环境需自行保证 |

> 📌 与本包相关但**结论已陈旧**的条目：`src/README.md` §5.2 里
> 「**8 个 URDF 参数被驱动静默忽略**（`limit_spd` / `acc_rad` / `max_safe_torque` /
> `collision_enabled` / `control_mode` / `baudrate` / `offset` / `gear_ratio`）」
> —— 其中 `limit_spd`、`acc_rad`、`max_safe_torque`、`control_mode` **当前驱动都会读**
> （§3.4）。当前真正被静默忽略的本包参数只有 `baudrate` 与 `collision_enabled`。

## 5.3 测试与回归

本包**没有功能测试**（无 `test/` 目录，`find` 无测试文件）。
`package.xml` 声明了 `<test_depend>ament_lint_auto</test_depend>` /
`<test_depend>ament_lint_common</test_depend>`，但 `CMakeLists.txt` 里
**没有任何 `ament_lint_auto` 调用**（`grep -c ament_lint CMakeLists.txt` = 0），
因此 `colcon test` 对本包实际不执行任何检查。

```bash
cd <工作空间根>
colcon test --packages-select lite_description
colcon test-result --all
```

**替代的「回归」手段**（手工、但有效）：

```bash
# ① 展开成功 = 语法与参数自洽（这条能抓到 arms_neck 损坏）
xacro src/lite_description/urdf/lite.urdf.xacro mode:=arms_grippers \
      use_fake_hardware:=false emit_ros2_control:=true > /tmp/r.urdf && echo OK

# ② URDF 树结构可解析
check_urdf /tmp/r.urdf

# ③ 关节契约核对：应为 16 个 can_id，且编号为 11..18 / 21..28
grep -c "can_id" /tmp/r.urdf

# ④ MJCF 可被 MuJoCo 解析（有 mujoco 时）
python3 -c "import mujoco; mujoco.MjModel.from_xml_path('src/lite_description/mjcf/lite.xml'); print('mjcf OK')"
```

> ⚠️ 想抓 §5.2 第 1 条这类的退化，**最省事的方式是给 `mode` 的每个取值各跑一次
> `xacro`**——目前 `arms_neck` 会立刻失败。
