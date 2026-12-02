# lite_calibration —— 求 `homing_offset` 与夹爪开合端点的标定工具包

> 这是 Lite 双臂机器人的**首次使用标定工具**：手动把每个关节扳过完整机械行程，
> 由行程极值解出 `homing_offset`（旋转关节）或 `closed_position`/`open_position`
> （夹爪），写进 `calibration.yaml`，让 `/joint_states` 里的关节角与真实机械姿态
> 对上。运行在 **ROS 2 Jazzy** 上。
>
> 它**只做标定**。位置采集走 ROS（订阅 `/joint_states`），关节定义走
> `/robot_description`；本体**不占 CAN、不发话题、不发服务、不控制电机**。
> 唯一的例外是**可选**的固件归零（`--zero`）—— 该动作没有 ROS 服务，只能
> 直连 CAN 发类型 6 帧，本包把它委托给 `lite_driver` 的 `set_zero` 可执行文件
> （`subprocess`），自己只负责按总线分组、确认与提示。
>
> 它**不负责**：把标定文件灌进驱动（那是 `lite_bringup` 传的 `calibration_file`
> 参数）、决定电机使能与运行模式（`lite_bridge`）、以及运行期的多圈折算
> （`lite_driver`）。它也不做仿真空跑 —— `use_fake_hardware:=true` 时 URDF
> 不含 `can_id`，标定器解析到 0 个关节直接失败。

> 本文中 `<工作空间根>` = 你 clone 后含 `src/ build/ install/` 的那一层目录；
> 下同。所有命令都先 `cd <工作空间根>` 再执行，工作区内路径一律用相对路径。

**文档导航**

| 你想知道 | 看哪里 |
|---|---|
| 这个包是什么、有哪些文件、配置怎么摆 | [§1 简要说明与文件配置](#1-简要说明与文件配置) |
| 数据/指令怎么进出这个包 | [§2 信息流动](#2-信息流动) |
| 标定公式、硬性前提、写盘与安全机制 | [§3 原理说明](#3-原理说明) |
| 从零到标定完成的完整命令 | [§4 启动命令](#4-启动命令) |
| 改过什么、还剩哪些已知问题、怎么测 | [§5 更新说明](#5-更新说明) |

---

# 1. 简要说明与文件配置

## 1.1 这是什么

一个**离线标定 + 一个只读查询**两条命令：

| 命令 | 入口 | 作用 |
|---|---|---|
| `ros2 run lite_calibration calibrate` | `lite_calibration/node.py: main()` | 订阅 `/robot_description` 与 `/joint_states`，手扫行程 → 解算 → 原子写盘 → 刷新 install 副本 |
| `ros2 run lite_calibration check_zero` | `lite_calibration/check_zero.py: main()` | 只读打印指定电机的 `mechPos`（转调 `set_zero --check`） |

`calibrate` 的完整生命周期（`node.py` 顶部注释的 5 步，代码里是 `main()`）：

```
0. 从 /robot_description 解析关节（can_id / direction / lower / upper / can_interface）
1. 【可选】--zero：调 set_zero 把当前位置写为电机固件零点（需显式确认）
2. DDS 域自检：/joint_states 或 /robot_description 有多个发布者 → 拒绝继续
3. 订阅 /joint_states，操作员手动扫过每个关节的完整行程
4. 由极值解 homing_offset / 夹爪端点，行程不足者整体拒绝
5. 原子写盘 + 回读校验，失败则回滚；成功后自动刷新 install 副本
```

**它不产生任何话题、服务或参数** —— “输出”是一份 YAML 文件。所以整条标定链对
运行期的影响是 0，唯一的副作用是写盘（以及可选的一次 CAN 固件写）。

## 1.2 关键产物与对外契约

| 产物 | 路径 | 谁消费 | 契约要点 |
|---|---|---|---|
| 标定结果 | `--output`（推荐 `src/lite_calibration/config/calibration.yaml`） | `lite_driver` 的 `load_calibration()`，经 `lite_bringup` 的 `calibration_file` 参数 | 顶层是 `{关节名: 条目}` 映射；臂给 `homing_offset`，夹爪给 `closed_position`/`open_position` |
| install 副本 | `install/lite_calibration/share/lite_calibration/config/calibration.yaml` | `lite_bringup` 默认的 `FindPackageShare('lite_calibration')` 解析目标 | 写盘成功后由 `_publish_to_install_space()` 自动刷新，**通常无需 rebuild** |
| 夹爪探针文件 | 系统临时目录（`tempfile.gettempdir()`，通常 `/tmp`）下 `lite_calibration_probe/gripper_probe.yaml` | **仅标定期间**由 `calibrate.launch.py` 生成并挂给驱动 | 只有 `left_gripper`/`right_gripper` 两条目，端点 ±100 rad；臂关节无条目 → 臂保持恒等 |
| 命令行输出 | stdout（极值表、跨度对比表、写盘提示）；stderr（拒绝原因） | 操作员 | 退出码：成功 `0`；**任何拒绝/取消/异常统一 `2`** |

`config/calibration.yaml` 的实际 schema（`calibration.build_calibration()` 产出，
现网文件 `config/calibration.yaml` 同形）：

```yaml
# --- 旋转关节：只有 homing_offset 会被驱动使用 -------------------------
left_shoulder_pitch:
  id: 11                                 # 信息性：驱动不读
  direction: -1                          # 信息性：驱动从 URDF 读 direction
  homing_offset: 0.055644454369554563    # ← 驱动读这个

# --- 夹爪：给端点，不给 homing_offset ----------------------------------
left_gripper:
  id: 18
  direction: -1
  interface_type: gripper_opening        # 驱动据此走开度换算
  closed_position: -0.324446837970    # 全闭时的**原始位置**（rad，direction 已应用；= 采样最小值）
  open_position: 5.435139693612      # = closed + 330° 推导（不必实扳全开）
```

> ⚠️ **两类关节的键不同，不能互相顶替**：给夹爪写 `homing_offset` 不会生效
> （驱动走的是端点通路，缺端点时回退恒等 `0.0..1.0` 并打 WARN）；反过来给
> 旋转关节**同时**写 `closed_position`/`open_position`，会让驱动把它当夹爪处理
> —— `lite_driver_system.cpp` 的 `wants_gripper_opening` 有三来源：URDF 的
> `interface_type` / YAML 的 `interface_type`（别名 `calibration_type`）/
> 是否同时给了两个端点，任一成立即走开度通路。

## 1.3 目录与文件配置

```
src/lite_calibration/
├── config/
│   └── calibration.yaml            # 标定结果（真机数据）。被 setup.py 装进 share/，驱动读 install 副本
├── launch/
│   └── calibrate.launch.py         # 标定专用 bringup：恒等标定 / 探针 / 不使能 / JSB 开 / 控制器与桥关
├── lite_calibration/
│   ├── __init__.py                 # 包说明与“为什么删掉 CANopen 通信层”的历史注释
│   ├── calibration.py              # ★ 纯逻辑层：URDF 解析 / 求解 / 校验 / 原子写盘（不碰 ROS、不碰 CAN）
│   ├── node.py                     # ★ calibrate 节点：argparse、订阅、面板、DDS 自检、写盘、install 同步
│   ├── zeroing.py                  # 固件归零封装：找 set_zero、直连 CAN 写零、回读校验、总线占用探测
│   └── check_zero.py               # check_zero 入口：只读 mechPos
├── test/
│   ├── test_calibration.py         # pytest：纯逻辑层（求解 / fail-closed / 写盘回滚 / URDF 解析 / 夹爪 / SweepFit）
│   ├── test_dashboard_layout.py    # pytest：极值表按终端显示列宽对齐（需 ROS，导入 node.py）
│   └── test_install_sync.py        # pytest：install 副本自动刷新、临时输出不污染、符号链接跳过
├── resource/lite_calibration       # ament 资源索引标记
├── package.xml                     # ament_python 包清单
├── setup.py                        # 入口点与 data_files（含 config/ 的安装）
├── setup.cfg                       # 脚本装到 lib/lite_calibration
└── README.md                       # 本文
```

**`setup.py`（谁读、改了会怎样）**

- `data_files` 把 `resource/`、`package.xml`、`launch/calibrate.launch.py` 与
  **`config/calibration.yaml`** 装进 `share/lite_calibration/`。**`config/` 必须装**
  —— 否则标定写出的文件只留在 src，驱动打开 install 路径时静默回退恒等。
- `entry_points.console_scripts` 恰好两条：
  `calibrate = lite_calibration.node:main`、`check_zero = lite_calibration.check_zero:main`。
- 版本 `0.1.0`。`setup.cfg` 把脚本装到 `$base/lib/lite_calibration`（ament 的
  libexec 风格目录，**不在 `PATH` 上** —— 这正是 `zeroing.find_set_zero()` 要经
  `AMENT_PREFIX_PATH` 找 `set_zero` 而不是 `shutil.which()` 的原因）。

**`package.xml`**

- `buildtool_depend`: `ament_python`；`exec_depend`: `rclpy`、`sensor_msgs`、
  `std_msgs`、`python3-yaml`；`test_depend`: `ament_flake8`、`ament_pep257`、
  `python3-pytest`。
- ⚠️ **该文件里仍残留 `<exec_depend>robstride_hardware</exec_depend>`**（以及上方
  “归零复用 robstride_hardware 安装的 set_zero”的旧注释）。`robstride_hardware`
  是**参考工程 lite_ros2 的包名，本工作区不存在**；归零实际调用的是
  `lite_driver` 的 `set_zero`（见 `zeroing._PKG = 'lite_driver'`）。这是一条
  陈旧且无法满足的运行依赖，见 [§5.2](#52-仍然存在的已知问题)。

**`launch/calibrate.launch.py`（装配关系）**

它本身不启动任何节点，而是 **Include** `lite_bringup` 的
`lite_bringup.launch.py`，并把一批**硬编码**的标定前提参数灌进去（这些**不是**
`calibrate.launch.py` 的 launch 参数，外部改不了）：

| 传给 bringup 的参数 | 值 | 为什么 |
|---|---|---|
| `calibration_file` | `''`（`arms`）／**探针文件路径**（`arms_grippers`） | 普通关节必须恒等标定，否则新解与旧 `offset` 叠加；夹爪必须挂探针，否则开度被 clamp、原始位置反推不出来 |
| `enable_on_activate` | `'false'` | 不发使能帧，电机松劲、人能扳动；同时驱动据此**关闭整圈折算** |
| `start_joint_state_broadcaster` | `'true'` | `/joint_states` 正是它发布的，关了就永远“等待采样” |
| `start_controllers` | `'false'` | 不需要 `arm_controller`（它会在使能后抢占命令接口） |
| `start_mode_mux` | `'false'` | 标定不需要桥（仲裁层） |
| `collision_enabled` | `'false'` | 与标定无关，驱动本就不读（空开关） |
| `mode` / `can_interface_left` / `can_interface_right` / `start_rviz` | 透传自同名 launch 参数 | 见 [§4.3](#43-launch-参数速查) |

`_write_gripper_probe()` 只在 `mode == 'arms_grippers'` 时写探针文件，端点常量
直接 `import` 自 `lite_calibration.calibration.GRIPPER_PROBE_CLOSED/_OPEN`
（`-100.0 / +100.0`），所以 **launch 与标定器两侧不可能配岔**。探针内容：

```yaml
left_gripper:
  id: 18
  direction: -1                 # ← 探针固定写 -1（实机方向；符号最终由标定的 closed/open 吸收）
  interface_type: gripper_opening
  closed_position: -100.0
  open_position: 100.0
right_gripper: { id: 28, direction: -1, interface_type: gripper_opening,
                 closed_position: -100.0, open_position: 100.0 }
```

> 📌 探针窗宽 200 rad ≫ 2π，因此标定期间驱动的 raw 空间整圈偏移**不会生效**
> （`turn_folding_applicable()` 要求窗宽 < 2π）。这正是设计意图。

## 1.4 路径与依赖约定

- **命令一律从 `<工作空间根>` 执行**。⚠️ 这不是风格建议：`--output` 是**必填**
  参数，并且由 `Path(args.output).expanduser().resolve()` 按**当前工作目录**解析。
  写成相对路径 `src/lite_calibration/config/calibration.yaml` 时，cwd 必须是
  `<工作空间根>`，否则文件会落到别处，且 `_publish_to_install_space()` 会因为
  “install 里没有同名副本”而拒绝同步。**两个终端（launch 与标定器）必须站在
  同一个 `<工作空间根>`**（同一台机器的同一份 clone）；换机器/换 clone 后
  `<工作空间根>` 变了，就必须重新在该根目录下执行，不要复用旧命令里的路径。
- `launch` 的 `output` 参数默认值 = `os.getcwd()/src/lite_calibration/config/calibration.yaml`，
  同样**依赖 launch 启动时的 cwd**；它**只用于打印提示**，不参与实际写盘。
- 依赖方向：本包依赖 `lite_bringup`（launch 里 Include）、`lite_driver`（`set_zero`
  可执行文件）与 `lite_description`（`mode` 决定 URDF 导出 14/16 关节，经 bringup
  传递）。它**不被任何运行期节点依赖** —— 只有 `config/calibration.yaml` 这一份
  数据文件被 `lite_bringup`/`lite_driver` 读取。

## 1.5 环境与构建

```bash
cd <工作空间根>                  # 本层有 src/ build/ install/
source /opt/ros/jazzy/setup.bash
colcon build --packages-select lite_calibration
source install/setup.bash
```

> ⚠️ **绝对不要给本包加 `--symlink-install`**。加了之后
> `ros2 run lite_calibration calibrate` **必崩**：
> `importlib.metadata.PackageNotFoundError: No package metadata was found for lite-calibration`
> —— 它只装一个 `lite-calibration.egg-link`、不复制 `.egg-info`，而 egg-link 指向的
> `build/` 又不在 `sys.path` 上，入口脚本在 import 阶段就退出（连 `--help` 都到不了）。
> 补救：`rm -rf build/lite_calibration install/lite_calibration && colcon build --packages-select lite_calibration`。
> 项目统一用普通 `colcon build`。

> ⚠️ 构建环境里不要混入 conda 等其它 Python 发行版（会影响整条 ROS 链，详见顶层
> [`../README.md`](../README.md) §1.4）。

---

# 2. 信息流动

## 2.1 接口总表

**本包订阅（进）**

| 话题 | 类型 | 方向 | 频率 / 时机 | 谁在发 | 本包用途 |
|---|---|---|---|---|---|
| `/robot_description` | `std_msgs/String` | 收 | **一次**（首条即锁定） | `robot_state_publisher`（bringup 内） | `parse_robot_description()` 解析关节名 / `can_id` / `direction` / `lower_limit` / `upper_limit` / `interface_type` / 硬件段 `can_interface` |
| `--joint-states-topic`（默认 `/joint_states`） | `sensor_msgs/JointState` | 收 | **连续**（实测 ≈100 Hz） | `joint_state_broadcaster` | 采样原始位置极值、面板“当前”列、健康行 |

**本包发布（出）**：**无**。没有话题、没有服务、没有参数服务器写入。

**本包调用/执行（出）**

| 目标 | 形式 | 时机 | 备注 |
|---|---|---|---|
| `set_zero` | `subprocess`（`lite_driver` 的 libexec 或 `ros2 run lite_driver set_zero`） | 仅 `--zero` 时，且在任何采样之前 | 参数 `--yes --tolerance 2.0`；按 `can_interface` 分成 can0/can1 两组分别执行 |
| DDS 图查询 | `Node.get_publishers_info_by_topic()` | URDF 就绪后 + 采样期间每 ≈2 s | 判定 `/joint_states` 与 `/robot_description` 的发布者数 |
| 文件写入 | `write_calibration_atomic()` / `os.replace()` | 按 Enter 后 | `--output` 与 install 同名副本 |

**关键 QoS**：`/robot_description` 订阅用 `TRANSIENT_LOCAL` depth 1 + `RELIABLE`
（`node.py` 构造里显式声明），这样**标定器晚于 `robot_state_publisher` 启动也能
拿到最后一份 URDF**；`/joint_states` 用 depth 10 的默认可靠订阅。

```
                    ┌──────────────────────── lite_calibration ────────────────────────┐
/robot_description ─┤  parse_robot_description()                                        │
  (TRANSIENT_LOCAL) │      └─▶ JointSpec{ name, can_id, direction, lower, upper,         │
                    │                       interface_type, can_interface }            │
/joint_states ──────┤  sample_value_from_joint()                                          │
  (≈100 Hz)         │      ├─ 旋转：raw = direction × q                     （恒等假设）    │
                    │      └─ 夹爪：signed_raw = probe_c + opening×(probe_o−probe_c)     │
                    │      └─▶ JointSamples{ min, max, latest, count }   （极值累积）    │
                    │                                                                   │
                    │  [Enter] build_calibration() ── 门槛不满足 ──▶ CalibrationError     │
                    │            │ 满足                                                 │
                    │            ▼                                                      │
                    │      analyze_sweep_fit()  →  跨度对比表（写盘前打印）                 │
                    │            ▼                                                      │
                    │      write_calibration_atomic(--output)   .tmp → replace          │
                    │            ▼                                                      │
                    │      validate_written_calibration()  失败 → restore_file_atomic()  │
                    │            ▼                                                      │
                    │      _publish_to_install_space()  →  install/.../config/*.yaml    │
                    └───────────────────────────────────────────────────────────────────┘
                                    （subprocess，仅 --zero）
                                          │
                                          ▼
                          ros2_control_node（仍占总线时会被警告）
                                          │
                              set_zero canX <ids> --yes --tolerance 2.0
```

## 2.2 一次标定的端到端时序

| 阶段 | 谁 | 发生了什么 | 失败会怎样 |
|---|---|---|---|
| ① 解析参数 | `_parse_args(remove_ros_args(sys.argv)[1:])` | 14 个参数解析；`--output` 缺失 → argparse 直接退出（**不是** rc 2，是 argparse 的 rc 2 + usage） | — |
| ② 建节点 | `CalibrationNode.__init__` | 订阅两个话题；节点名固定 `lite_calibration` | — |
| ③ 等 URDF | `wait_for_urdf(timeout_s=30.0)` | 首条 `/robot_description` 触发解析；`--joints` 在此过滤 | 30 s 超时 → `CalibrationError` → rc 2 |
| ④ 域自检 | `check_topic_exclusivity(topic, settle_s=3.0)` | 每 0.3 s 轮询两个话题，任一发布者数 > 1 立即拒绝 | 拒绝 → rc 2 |
| ⑤ 归零（可选） | `_run_zeroing()` | 按 `can_interface` 分组、打印清单、要求输入 `yes`、逐组 `zero_motors` | 任何失败 → 整个标定中止 rc 2（**不是**只跳过归零） |
| ⑥ 采样 | `_draw_frame(node.summary(), is_tty, prev_lines)` 循环 | 极值按 `/joint_states` 全速率累积；面板按 `--refresh-hz`（钳到 0.5–50 Hz）重画；每 ≈2 s 复查域隔离；`select` 以刷新周期为超时监听 stdin | — |
| ⑦ 结束 | Enter / EOF | Enter：`set_recording(False)` → 打印最终表 → `write_calibration()`；Ctrl+C / EOF：rc 2 且**不动文件** | 拒绝 → rc 2 |
| ⑧ 写盘 | `write_calibration()` | `build_calibration` → 跨度表 → `.tmp`+`replace` → 回读校验 → 失败回滚 → install 同步 | 校验失败 → 回滚 + rc 2 |

> 📌 采样只在 `_recording` 为真且 URDF 已就绪时累积；但**健康行的时间戳无条件
> 记录**，所以从进程启动那一刻起就能看出 `/joint_states` 到底有没有数据。

## 2.3 本包不知道什么

- **不认识电机协议**：位置采集全程走 ROS，标定期不碰 CAN；只有固件归零那一步
  经由 `set_zero` 实际发类型 6 帧，本包只是转调。
- **不知道传动比**：夹爪的“电机转角 ↔ 手指位移”换算由驱动负责，本包只从驱动
  发布的开度**反解** `signed_raw`（依赖探针窗口）。
- **不校验真实机械限位**：它只能对比“采样跨度”与“URDF 跨度”并报告外溢量，
  真实限位是多少必须由人判断。
- **不决定使能与模式**：那是 `lite_bringup` / `lite_bridge` 的事。本包甚至假设
  电机**未被使能**（否则扳不动）。
- **不重算多圈**：`homing_offset` 是**单圈**量，整圈折算属驱动；标定只在
  `enable_on_activate=false`（折算关闭）时进行。

---

# 3. 原理说明

## 3.1 标定公式：`homing_offset` 从哪来

驱动的读方向是（`lite_driver_system.hpp`）：

```
q = direction × (raw − homing_offset)          direction ∈ {+1, −1}，来自 URDF
```

`raw` 是电机上报的机械原始位置，`q` 是 URDF 关节角。标定期间驱动跑**恒等标定**
（`homing_offset = 0`），于是 `/joint_states` 里 `q = direction × raw`，本包按
其反函数还原原始位置（`calibration.raw_from_joint()`）：

```
raw = direction × q                            （direction 为 ±1，乘除等价）
```

扫过全行程后，采样极值应当对应 URDF 的 `lower`/`upper`。**两端各解一个 offset
再取平均**，抵消方向与装配的对称误差（`calibration.solve_homing_offset()`）：

```
joint_lo = direction × sample_min              （映射回关节侧，保证“小的一端对 lower”）
joint_hi = direction × sample_max
若 joint_lo > joint_hi 则交换

homing_offset = ½ × direction × [ (joint_lo − lower) + (joint_hi − upper) ]
```

等价的直读形式（由函数 docstring 的 `offset_from_lower`/`offset_from_upper`
平均式整理得到）：`offset = ½(raw_min + raw_max) − (½·direction)·(lower + upper)`；
对 `direction=+1` 即“把采样区间居中到 `[lower, upper]`”。

**核心不变量**（单测 `test_offset_makes_tpose_read_zero` 钉住）：当标定姿态正好
是 URDF 零位时，`raw` 等于 `homing_offset`，代回 `q = direction×(raw−offset)`
必须正好为 0。这也是“在 T-pose 把当前读数记为 offset”这句话的数学含义。

> ⚠️ **只扫半程也会过门槛，但零点会偏**：算法把**你采到的范围**居中到 URDF 区间，
> 所以必须真的扳到两端机械限位。偏差 ≈ 半程缺口的一半。门槛（默认 0.5 rad）只
> 是“这次采样作数吗”的下限，**不是**质量保证。

## 3.2 夹爪端点：为什么需要“探针”

夹爪在 URDF 里是 `prismatic`（米），电机是转动的，驱动对 `interface_type=gripper_opening`
的关节发布的**不是原始位置而是开度**：

```
signed_raw = direction × raw
opening    = clamp((signed_raw − closed) / (open − closed), 0, 1)
joint      = lower + opening × (upper − lower)          # 米
```

恒等标定下驱动用硬编码 `closed=0 / open=1`（`load_calibration` 的恒等分支）。
于是只要 `|signed_raw| > 1` 就被 **clamp** —— 原始位置**再也反推不出来**，
`closed_position/open_position` 根本无从标定。

所以标定夹爪时让 bringup 改用一对**远宽于真实行程**的探针端点，使 clamp 永不生效，
上式可精确反解（`calibration.gripper_raw_from_joint()`）：

```
opening    = (joint − lower) / (upper − lower)
signed_raw = probe_closed + opening × (probe_open − probe_closed)
```

- 一旦 `opening <= 1e-9` 或 `>= 1 − 1e-9`（`_OPENING_EPS`），判定为**驱动 clamp 了**，
  抛 `GripperSaturated`：该帧**不计入极值**，只累加计数，面板末尾提示
  “有 N 个夹爪样本被驱动 clamp（原始位置不可反推）”。
- 端点求解（`solve_gripper_endpoints()`，**2026-11 起只测闭合端**）：
  默认极性 `closed = min(signed_raw)`，`open = closed + 330°`（跨度是推导量，
  见 `--gripper-open-span-deg`）；`--gripper-reverse` 时 `closed = max`、
  `open = closed − 330°`。**采样最大值不参与解算**，因此不必把夹爪扳到全开端。
- 驱动侧要求端点**有限且不相等**，且 raw 空间整圈折算要求窗宽 `|open−closed| < 2π`；
  推导跨度恒 330° < 360°，天然满足。
- ⚠️ 仓库里现存的 `config/calibration.yaml` 是**旧机构**的标定（跨度 ≈349°–350°），
  会被新驱动的行程窗口（325°..335°）拒绝（预期互锁）。请在新机构上重标一次：
  新逻辑输出跨度恒为 330°，默认参数即可（详见 §5.2 与 `lite_driver/README.md` §3.12）。

## 3.3 采样与极值：谁被接受、谁被丢弃

| 情况 | 处理 | 落点 |
|---|---|---|
| `msg.name` 里有本包不关心的关节 | 跳过 | `_on_joint_state` |
| `i >= len(msg.position)` | 跳过 | 同上 |
| 值非有限（NaN/Inf） | `JointSamples.update()` 抛 `CalibrationError` → 捕获后**跳过这一拍**，不污染极值 | `calibration.py` |
| 夹爪开度贴端点 | 抛 `GripperSaturated` → 计数 + 跳过 | 同上 |
| 有效样本 < 2 | `JointSamples.valid == False`，面板显示 `—/—/等待采样`；写出时算“无有效采样” | `test_single_sample_rejected` |
| 行程 < 门槛 | 写出时**整体拒绝** | 见 §3.6 |

采样**不受刷新率影响**：极值按 `/joint_states` 的全速率累积，`--refresh-hz`
（`node.py`：`period = 1/max(0.5, min(50.0, refresh_hz))`）只决定多久画一次。
`stream_health()` 用最近 64 条到达时刻算速率，并按最后一条的年龄分档：
`< 0.5 s` → `[ 正常 ]`；`< 2.0 s` → `[ 滞后 ]`；否则 `[ **断了** ]`；
一条都没有 → `[ 无数据 ]`。

> 📌 面板的表头与数据行走**同一个** `_table_row()` / `_pad_cell()`，按**终端显示
> 列宽**（CJK/全角算 2 列，`_display_width()`）补齐。这是为了修一个实测 bug：
> 用 `f'{s:<22}'` 按字符数补齐会让表头比数据行宽 12 列、夹爪行又宽 2 列，
> 数字与表头完全对不上。`test_dashboard_layout.py` 把这条性质钉死。

## 3.4 硬性前提（launch 如何强制）

标定能成立，靠的是**同时满足**下面每一条。`calibrate.launch.py` 已经把它们
全部硬编码（见 [§1.3](#13-目录与文件配置)），**不要手工绕过**：

| 前提 | 值 | 违反的后果 |
|---|---|---|
| **恒等标定**（旋转关节） | `calibration_file: ''` | 采样到的是 `raw − 旧offset`，新解会与旧偏置**叠加**，越标越偏 |
| **夹爪挂探针**（`arms_grippers`） | `calibration_file: <探针文件>` | 开度被 clamp → 原始位置反推不出来，标定器报 `GripperSaturated` |
| **电机不使能** | `enable_on_activate: 'false'` | 电机带电锁死，**人手扳不动关节**，行程永远扫不出来 |
| **`joint_state_broadcaster` 开** | `start_joint_state_broadcaster: 'true'` | `/joint_states` 无发布者 → 所有关节永远“等待采样” |
| **控制器关** | `start_controllers: 'false'` | 不需要 `arm_controller`，且它会在使能后抢占命令接口 |
| **桥关** | `start_mode_mux: 'false'` | 标定不需要仲裁层 |
| **整圈折算关** | 由 `enable_on_activate=false` 自动推出 | 标定器按 `raw = direction×q` 的恒等假设反推；`q` 一旦被平移 `2πk`，极值被**静默**污染 |

> ⚠️ **机械安全**：标定期间电机**松劲**（不发使能帧），机械臂会**因自重下坠**。
> 请先吊装或用人扶住，确认行程内无人无遮挡、急停可用。

> 📌 **不使能 ≠ 读不到姿态**（实测订正）：电机是**响应式上报**（对每条命令帧回一帧），
> 而驱动的 `write()` 每拍仍无条件发 MIT 帧 → `/joint_states` 照常更新。实测 14 关节、
> 每关节 601 样本、无 `FLAG_RX_TIMEOUT`。标定流程**正是依赖**这一点。

## 3.5 写盘：原子性 + 回读校验 + 回滚 + install 同步

`CalibrationNode.write_calibration()` 的顺序是刻意排的：

```
① build_calibration()                 门槛不满足 → 抛错，什么都还没写
② print(sweep_fit_report())           ★ 写盘**之前**打印“采样跨度 vs URDF 跨度”
③ destination = Path(--output).expanduser().resolve()   ← 按 cwd 解析
④ previous = destination.read_bytes() if 存在 else None  ← 为回滚留底
⑤ write_calibration_atomic()          .tmp → os.replace()，读端永远看不到半截 YAML
⑥ validate_written_calibration()      回读并逐键比对；float 用 rel_tol=1e-9/abs_tol=1e-12
       失败 → restore_file_atomic(previous) + 抛“写出的标定回读校验失败，已回滚”
⑦ _publish_to_install_space(destination)   刷新 install 同名副本
```

- 原子写的临时后缀是 `.tmp`（`write_calibration_atomic`），回滚的临时后缀是
  `.rollback`（`restore_file_atomic`）；两者都在 `finally` 里清理。
- 回滚语义：原先**不存在** → 删除该文件；原先存在 → 写回原字节。
- 路径全部由 `Path(...).expanduser().resolve()` 归一，`~` 会被展开。

**install 自动同步（`_publish_to_install_space()`）**

标定器写的是 **src**，而 `lite_bringup` 默认的 `calibration_file` 走
`FindPackageShare('lite_calibration')` → **install** 副本。两份不同步的后果是
驱动拿不到夹爪端点、退回恒等 `0.0..1.0`，开度在约 1 rad（≈57°）就饱和 ——
症状是“**电机在转、RViz 里夹爪不跟手**”。所以写盘成功后自动刷新 install 副本：
`installed = <share>/config/<destination.name>`，用 `.tmp` + `os.replace()` 就地替换。

四种可能的结果：

| 情况 | 输出 | 要做什么 |
|---|---|---|
| install 里存在**同名**副本 | `✅ 已同时刷新 install 副本，**无需 rebuild**：` + 源路径 / install 路径 | 重启 bringup 即生效（记得 `source install/setup.bash`） |
| install 副本是 src 的**符号链接**（`resolve()` 相同） | `✅ 该文件在 install 里就是源文件的符号链接，已直接生效（无需 rebuild）。` | 无需操作（本包不推荐 `--symlink-install`） |
| 自动同步失败的**三种触发条件** | `⚠️⚠️⚠️ 标定写入的是【源路径】… 但 bringup 读的是【install 副本】…` + `现在就执行（否则这次标定等于没做）: colcon build --packages-select lite_calibration && source install/setup.bash` | 手工重建 |

三种触发条件（`_warn_needs_rebuild()` 的三个调用点）：

1. **找不到 install 路径** —— `from ament_index_python.packages import …` 失败
   （ament 索引不可用 / 没 `source install/setup.bash`）。
2. **install 里没有同名副本** —— `--output` 指向临时路径（如 `foo.yaml`），
   或本包还没 build 过。临时输出会被**刻意放行**，不污染 install 的 `config/`。
3. **写 install 副本失败** —— `OSError`（权限等）。

> ⚠️ 这条告警的措辞是“**这次标定等于没做**”，因为驱动仍加载旧副本 —— 不要忽略它。

## 3.6 fail-closed：整体拒绝，绝不部分写入

`calibration.build_calibration()` 先遍历**全部**待标关节做门槛校验，把失败项
收集成列表，**只要有一项失败就抛 `CalibrationError`，一个文件都不写**：

```
标定被拒绝: left_shoulder_pitch: 行程 0.000384 rad < 要求 0.500000 rad;
            left_gripper: 夹爪行程 0.000100 rad < 要求 0.005000 rad;
            right_wrist_pitch: 无有效采样
```

拒绝而非“跳过该关节”是刻意的：部分写入会让操作员以为全标好了，遗漏的关节会
带着**错误的零点**运行 —— 那比直接失败危险得多。

两类关节用**各自**的门槛与产出，不能一刀切：

| 类型 | 产出 | 判据 | 默认 |
|---|---|---|---|
| `joint_position` | `homing_offset`（rad） | `--min-sweep` | `0.5 rad`（≈28.6°） |
| `gripper_opening` | `closed_position`/`open_position`（rad，原始） | `--gripper-min-sweep`（**只测闭合端**） | `0.005 rad`；跨度由 `--gripper-open-span-deg`（330°）推导 |

为什么夹爪门槛小两个数量级：它比的其实是**电机原始转角**的跨度，而那个跨度完全
取决于传动比（不同机型可以从零点几弧度到几弧度）。用 0.5 rad 一刀切会把小跨度
机型**必然拒绝**；把全局 `--min-sweep` 调小又会同时放松对臂关节的校验。
（回归用例 `test_gripper_uses_its_own_smaller_threshold` 钉住这条。）

**2026-11 起不再有“实测行程窗口”**：夹爪**只测闭合端**，`open = closed + 330°`
是**推导量**，因此：

- 不需要把夹爪扳到全开端（省力、也不会因为扫不满/扫过头被拒）；
- 跨度恒为 330° < 360°，driver 的 raw 空间整圈折算天然唯一；
- 判据只剩两条：**闭合端必须真的到机械限位**（由操作员保证，软件无法独立验证）、
  采样区间至少 0.005 rad（`--gripper-min-sweep`，证明确实动过）。

⚠️ 代价：闭合端若没到机械限位，`closed` 会偏，且因为 `open = closed + 330°`，
整个开度映射会整体平移（不会像旧逻辑那样被窗口拒绝）。所以**闭合端一定要扳到
“扳不动”**。

⚠️ `--gripper-reverse`：`closed = 采样最大值`、`open = closed − 330°`，
用于机构极性相反的情况（比改 URDF `direction` 侵入更小，后者还会影响力矩符号）。

⚠️ 仓库里现存的 `config/calibration.yaml` 是旧机构（实测跨度 ≈349°–350°）的标定，
与当前驱动窗口（325°..335°）不一致；必须在新机构上重标一次（新逻辑输出恒 330°）。

## 3.7 整份重写：未列出的关节会**消失**

写出的 YAML 是“**本次标定器知道的全部关节**”的完整集合（`build_calibration`
从 `specs` 全量构造），**不是**与旧文件合并。两个触发面：

- `mode:=arms` 写出的 YAML **只含 14 个臂关节** → 文件里原有的 `left_gripper` /
  `right_gripper` 条目会被删除；下次带夹爪启动时驱动只能用**名义端点 0°/330°**
  （不是实标值，夹持宽度/全开位置可能有偏差）。**注意**：自 2026-11 起，写盘前的
  防删除硬闸默认会**拒绝**这种删除（见 §3.7 末），所以正常路径下已不会静默发生。
- `--joints a,b` 只标 2 个 → 其余 12 个退回恒等（`homing_offset=0`）。

**要重标就一次标全**（`calibrate.launch.py` 的**默认 mode 就是 `arms_grippers`**，
16 个一次覆盖），或先备份旧文件、事后手工合并。

**写盘前的防删除硬闸（默认开启，2026-11）**：旧输出文件里若有夹爪条目
（`interface_type: gripper_opening`，或同时含 `closed_position`+`open_position`），
而本次 `build_calibration()` 结果不含，`write_calibration()` 会在**写盘之前**抛
`CalibrationError` —— 一个字节都不写，不再是“静默删除”：

```
标定被拒绝：本次结果不包含夹爪条目 left_gripper, right_gripper，
但现有标定文件 /…/calibration.yaml 里有。
  直接写入会**静默删除**它们，之后带夹爪启动时驱动退回恒等端点
（症状：电机在转、RViz 里夹爪不跟手）。
  若实机装了夹爪，请用夹爪模式一次标全（16 关节，自动挂 ±100 rad 探针）：
      ros2 launch lite_calibration calibrate.launch.py mode:=arms_grippers
  然后在另一终端运行标定器（它需要 stdin）：
      ros2 run lite_calibration calibrate --output <与旧文件相同的路径>
  若确实没有夹爪、并要删除这些条目，请显式加 --allow-drop-gripper。
```

只有确实没装夹爪、并明确要删除旧端点时才加 `--allow-drop-gripper`
（此时会打 WARN 列出被删的条目）。注意该保护只覆盖**夹爪条目**；
`--joints a,b` 让其它非夹爪关节退回恒等的问题仍然存在。

## 3.8 DDS 域隔离自检（fail-closed）

`CalibrationNode.foreign_publishers()` 用 `get_publishers_info_by_topic()` 取某话题
的全部发布者；判据是“**同话题发布者数 > 1**”（不是 GID 前缀比较，因为不同 RMW
的本地 GID 形态不同）。命中 `/joint_states` 或 `/robot_description` 任一即拒绝：

```
检测到话题上有**多个发布者**，拒绝标定（数据会混入别的机器人）：
  /joint_states: 2 个发布者
      · /lite_calibration  (gid=...)
      · /robot_state_publisher  (gid=...)
  最常见原因：同一 DDS 域（ROS_DOMAIN_ID）里还有**另一台** Lite / 遥操 / MoveIt 在跑。
  正确做法 —— 隔离域（**所有终端都要设成同一个值**）：
      export ROS_DOMAIN_ID=7      # 0~101 里挑一个没被占用的
  …
  确认无误、就是要共用话题时，可显式放行：
      --allow-shared-topics
```

两个容易忽略的细节：

- **必须轮询**：首检用 `settle_s=3.0`、每 0.3 s 复查一次，因为刚收到
  `/robot_description` 时 DDS 图发现往往还没收敛，只看一眼会形同虚设（实测踩过：
  检查放行后采样立刻混入别的机器人）。采样期间每 ≈2 s 再查一次（`settle_s=0.0`），
  中途冒出来的第二个发布者同样会让已采极值无法事后区分，只能整体作废。
- `--allow-shared-topics` 会**完全跳过**检查（`check_topic_exclusivity` 第一行即 return），
  不是“只警告”。

## 3.9 采样跨度 vs URDF 跨度（`SweepFit`）

因为 `homing_offset` 是“把采样区间**居中**到 URDF 区间”，两端最终落在哪里完全
由两个跨度之差决定。写盘前会打印一张按 `|外溢|` 降序的表
（`analyze_sweep_fit()`，**夹爪跳过** —— 它的关节值是米，跨度对比无意义）：

```
采样跨度 vs URDF 跨度（标定居中偏差的来源）
关节                     采样跨度   URDF跨度        差   端点外溢 判断
--------------------------------------------------------------------------------
left_shoulder_roll         0.3697     3.4907   -3.1210    -1.5605 没扫满
left_wrist_pitch           1.8803     1.5708   +0.3095    +0.1548 URDF偏保守
left_shoulder_pitch        3.9210     3.9270   -0.0060    -0.0030 吻合

端点外溢 = gap / 2 = (采样跨度 − URDF跨度) / 2
```

判定阈值（`node.py` 顶部常量）：

| 判定 | 条件 | 含义 | 处理 |
|---|---|---|---|
| `URDF偏保守` | `overhang > 1e-3`（`_FIT_OVER_EPS`） | 真实机械限位在 URDF 之外。标定后停在机械限位时关节角会**越出 URDF 区间** → 控制器 clamp → 电机顶住（堵转）→ 报 `fault_bits` → 安全等级 FAULT → 桥降级 | 按外溢量放宽 URDF 限位：`lower −= 外溢，upper += 外溢` |
| `没扫满` | `overhang < −1e-2`（`_FIT_SHORT_EPS`） | 没扳到两端，居中会被拉偏，零点误差 ≈ \|外溢\| | 扳到“扳不动”为止重标 |
| `吻合` | 其余 | 这次 solve 没有系统性偏差 | 往别处查（可能是别的原因） |

两侧阈值不同是刻意的：外溢 > 0 的后果是顶限位，哪怕 0.001 rad（≈0.057°）也值得
指出；外溢 < 0 只是零点偏差，要大到 0.01 rad（≈0.57°）才值得重标，否则会把
手抖噪声也报成“没扫满”。

## 3.10 固件归零（`zeroing.py`，可选）

这是一次**持久化固件写**（私有协议类型 6，断电不丢，不需类型 22 保存帧），改的是
电机自己的 `mechPos` 基准。已验证序列（来自 `lite_driver/src/tools/set_zero.cpp`）：

```
1. 关主动上报（类型 24）   2. 失能（类型 4，必须 —— 否则固件静默忽略写零帧）
3. 设零位（类型 6，data[0]=1）   4. 回读 mechPos 验证（默认容差 ±2.0°）
```

`zeroing.zero_motors()` 强制 `confirm=True`（防误触硬闸），并**只保留一份实现**：
用 `subprocess` 调已编译的 `set_zero`，而不是自己重写协议。定位可执行文件有两条
路：优先 `AMENT_PREFIX_PATH/<prefix>/lib/lite_driver/set_zero`（**它不在 `PATH` 上**，
所以不能用 `shutil.which()`，实测报错过），找不到再退回 `ros2 run lite_driver set_zero`。

**必须按 CAN 接口分组**（`_run_zeroing()`）：can0/can1 是两条独立总线，把 14 个 ID
全发给其中一条，另一条上的 7 台会**静默失败**（读作“不在线”）。分组依据是 URDF
硬件段的 `can_interface`（`parse_robot_description()` 按 `<ros2_control>` 块捕获）；
关节缺 `can_interface` 时直接报错，不瞎猜。

**总线争用**：`ros2_control_node` 仍在跑时会以约 10 Hz 轮询电机、与 `set_zero`
抢同一条 SocketCAN，后果是写零帧确实发出去了、回读却仍是旧值 —— 看起来像
“归零无效”。`zeroing.driver_holding_bus()` 用 `pgrep -f ros2_control_node` 探测，
再用 `/proc/<pid>/comm` 复核（**不能用 `pgrep -x`**：`/proc/<pid>/comm` 把进程名
截断到 15 字符，`ros2_control_node` 实际登记为 `ros2_control_no`，`-x` 永远匹配
不到，警告形同虚设）。这只是警告，不是硬闸 —— `set_zero` 自带回读验证。

> ⚠️ **与标定的顺序相反**：标定**需要** bringup 跑着（要读 `/robot_description`），
> 归零**最好**先停掉 bringup（避免争用）。两者顺序永远是
> **先归零 → 再标定**（固件零点一变，`homing_offset` 的基准也变了）。

## 3.11 退出码与取消语义

| 情形 | 输出（stderr） | 退出码 |
|---|---|---|
| 正常写出 | `标定已验证并原子写入: <绝对路径>`（stdout） | `0` |
| 门槛不满足 / 域自检失败 / URDF 超时 / `--zero` 失败 | `标定已中止，未接受新标定: <原因>` | `2` |
| 写盘后回读校验失败 | `…: 写出的标定回读校验失败，已回滚: <路径>`；文件已还原 | `2` |
| Enter 之前的 Ctrl+C / stdin EOF | `标定已中止，未接受新标定: 用户取消`；**文件未被修改** | `2` |
| 归零交互拒绝 | `…: 用户未确认，取消归零` | `2` |

---

# 4. 启动命令

> **所有命令都在 `<工作空间根>` 执行**。每个新终端先做一次“环境四件事”：
>
> ```bash
> cd <工作空间根>
> export ROS_HOME="$PWD/roslog" && mkdir -p "$ROS_HOME"   # ⚠️ 不设可能静默退出
> export ROS_DOMAIN_ID=<n>                                # ⚠️ 隔离域，见下
> source /opt/ros/jazzy/setup.bash
> source install/setup.bash
> ```
>
> ⚠️⚠️ **必须隔离 DDS 域**：同域（默认 0）上可能还有**另一台 Lite** 在跑。
> 不隔离的后果是 `/joint_states` / `/robot_description` 出现两个发布者，标定器会
> **拒绝继续**（见 §3.8），或（若用 `--allow-shared-topics` 放行）把对面机器人的
> 关节角**混入采样**、`homing_offset` 静默算错。所有终端必须用**同一个**
> `ROS_DOMAIN_ID`。验证：`ros2 node list` 只应看到本机节点；
> `ros2 topic info /robot_description` 的 `Publisher count` 必须是 **1**。

## 4.1 构建

```bash
cd <工作空间根>
source /opt/ros/jazzy/setup.bash
colcon build --packages-select lite_calibration
source install/setup.bash
```

期望：`install/lite_calibration/share/lite_calibration/config/calibration.yaml` 存在。
不存在 → `config/` 没被装（检查 `setup.py`），或构建失败。

## 4.2 前置检查（CAN 与电机）

标定位置采集走 ROS，但**电机必须有反馈**才有的可采（驱动每拍发 MIT 帧、电机响应式回帧）。
所以 CAN 仍必须先通：

```bash
for c in can0 can1; do sudo ip link set "$c" up type can bitrate 1000000; done
ros2 run lite_driver robstride_discover --iface can0     # 左臂 id 11~17（+夹爪 18）
ros2 run lite_driver robstride_discover --iface can1     # 右臂 id 21~27（+夹爪 28）
```

判据：`tx_failed` 必须为 0；接口名变了（重新插拔适配器会变成 `can2`/`can3`…）就在
launch 上传 `can_interface_left` / `can_interface_right`。

## 4.3 launch 参数速查

`calibrate.launch.py` 只声明 5 个参数（其余前提是硬编码，见 §1.3）：

| 参数 | 默认 | 说明 |
|---|---|---|
| `can_interface_left` | `can0` | 左臂 SocketCAN 接口 |
| `can_interface_right` | `can1` | 右臂 SocketCAN 接口 |
| `mode` | **`arms_grippers`** | 关节集合：`arms_grippers`（16，含夹爪，**默认**）/ `arms`（14）。⚠️ **必须与实机一致**：默认带夹爪；**没有夹爪的机器必须显式传 `mode:=arms`**（否则驱动会去使能不存在的 id 18/28、整块硬件 activate 失败）。`arms_grippers` 会自动生成并挂载探针标定文件 |
| `output` | `<cwd>/src/lite_calibration/config/calibration.yaml` | 标定输出路径。**只用于 launch 里打印提示**；⚠️ 依赖启动 launch 时的 cwd |
| `start_rviz` | `true` | 是否启动 RViz。标定建议开着（模型跟手是唯一的目视反馈）；机器 OpenGL 不可用就传 `false` |

## 4.4 启动标定（两个终端）

**终端 1 —— 标定专用 bringup（保持运行；RViz 默认开）**

```bash
cd <工作空间根>
export ROS_HOME="$PWD/roslog" ROS_DOMAIN_ID=<n>
source /opt/ros/jazzy/setup.bash && source install/setup.bash

ros2 launch lite_calibration calibrate.launch.py
```

启动后 launch 会打印它算出的输出路径，并提示在另一个终端运行标定器。常用变体：

```bash
# 默认：带夹爪（16 关节，自动挂 ±100 rad 探针）
ros2 launch lite_calibration calibrate.launch.py

# 没有夹爪的机器：**必须显式** 14 关节（默认是带夹爪的 16 关节）
ros2 launch lite_calibration calibrate.launch.py mode:=arms

# 接口名不是 can0/can1
ros2 launch lite_calibration calibrate.launch.py \
    can_interface_left:=can2 can_interface_right:=can3

# 图形栈不可用
ros2 launch lite_calibration calibrate.launch.py start_rviz:=false
```

**终端 2 —— 标定器**（新终端，同样在 `<工作空间根>`；它需要 stdin，所以不放进 launch）

```bash
cd <工作空间根>
export ROS_HOME="$PWD/roslog" ROS_DOMAIN_ID=<n>
source /opt/ros/jazzy/setup.bash && source install/setup.bash

ros2 run lite_calibration calibrate \
    --output src/lite_calibration/config/calibration.yaml
```

> ⚠️ `--output` **必填**，且按**当前工作目录**解析。两个终端都必须站在
> 同一个 `<工作空间根>`，否则标定文件会写到别处，install 同步也会失败。

`--zero` 的用法（可选，先想清楚再动）：

```bash
# 只归零指定 CAN ID（仍会先做 URDF 解析与 DDS 自检）
ros2 run lite_calibration calibrate \
    --output src/lite_calibration/config/calibration.yaml \
    --zero --zero-can-ids 11,12,13 --yes
```

## 4.5 `calibrate` 全部 argparse 参数

以下 17 个参数全部来自 `node.py: _parse_args()`（`remove_ros_args` 会先剥掉
`--ros-args` 等 ROS 参数）：

| 参数 | 类型 | 默认 | 含义 / 核实要点 |
|---|---|---|---|
| `--output` | str，**required** | — | 输出 YAML 路径。缺省会报 `the following arguments are required: --output`。按 cwd 解析（`Path(...).resolve()`） |
| `--joint-states-topic` | str | `/joint_states` | 关节状态话题。若启用了 joint_state 补全，实际话题可能是 `/lite_js/joint_states` |
| `--min-sweep` | float | `0.5` | **旋转关节**最小采样行程（rad）。不足 → **整体拒绝** |
| `--gripper-min-sweep` | float | `0.005` | **夹爪**采样区间的最小原始行程（rad），只证明“确实动过”；夹爪行程天生窄，不能套用 `--min-sweep` |
| `--gripper-reverse` | flag | `False` | 交换夹爪 `closed/open`。默认“开度随原始值增大而增大”；标完发现读数反了再加 |
| `--gripper-open-span-deg` | float | `330.0`（`GRIPPER_OPEN_SPAN_DEG`） | 夹爪**全开端相对闭合端的原始转角跨度**（度）。标定只测闭合端（采样最小值），`open = closed + span`；必须 `0 < span < 360`。⚠️ 是电机 raw 转角，不是手指的米制开度 |
| `--allow-drop-gripper` | flag | `False` | 允许本次标定**删除**旧文件里的夹爪条目。默认拒绝（防止 `mode:=arms` 静默删端点）；放行时会 WARN 列出被删条目 |
| `--gripper-probe-closed` | float | `-100.0`（`GRIPPER_PROBE_CLOSED`） | 探针下界，**必须与 launch 挂载的一致**（默认即同一组常量，一般不用传） |
| `--gripper-probe-open` | float | `+100.0`（`GRIPPER_PROBE_OPEN`） | 探针上界，同上 |
| `--joints` | str | `''`（=全部） | 只标这些关节（逗号分隔）。⚠️ 写盘是**整体替换**，未列出的会从文件里消失；指定了 URDF 里不存在的关节会打 ERROR 并**卡在 URDF 等待直到 30 s 超时** |
| `--refresh-hz` | float | `5.0` | 面板刷新率（Hz）。内部钳到 `0.5~50`。**不影响采样** —— 极值按 `/joint_states` 全速率累积 |
| `--zero` | flag | `False` | 标定前把当前位置写为**电机固件机械零点**（类型 6，**持久化**）。接口由 URDF 的 `can_interface` 自动决定，按总线分组 |
| `--zero-interface` | str | `''` | **[已废弃]** 归零接口改由 URDF `can_interface` 决定。传了会被忽略并打 WARN（保留仅为兼容旧命令） |
| `--zero-can-ids` | str | `''`（=URDF 全部） | 只归零这些 CAN ID（逗号分隔）。指定 URDF 里不存在的 ID 会直接报错 |
| `--yes` | flag | `False` | 跳过归零的交互确认（危险，仅脚本化用） |
| `--allow-shared-topics` | flag | `False` | 放行多发布者。**默认拒绝**：多发布者 = 数据会混入别的机器人 |

> 📌 `--zero` 与 `--yes` 是**两个独立开关**：`--zero` 决定“要不要归零”，
> `--yes` 决定“要不要问”。只给 `--zero` 会在终端等你输入 `yes`。

`check_zero` 的参数（`check_zero.py`，位置参数）：

| 位置参数 | 类型 | 含义 |
|---|---|---|
| `interface` | str | SocketCAN 接口，如 `can0` |
| `can_ids` | int，`nargs='+'`（至少 1 个） | 要查看的 CAN ID 列表 |

## 4.6 操作步骤

1. 标定器先解析 URDF，打印 `已从 /robot_description 载入 14 个关节`（`arms_grippers` 为 16）。
2. **DDS 域自检**：`/joint_states` 或 `/robot_description` 若有多个发布者，直接拒绝。
3. 打印门槛行：
   `门槛：旋转 ≥ 0.5 rad，夹爪 ≥ 0.005 rad（任一关节不够 → 整体拒绝写出）。`
4. 开始采样，屏幕默认 **5 Hz** 刷新极值表（数值取决于你实际扫了多远）：

   ```
   关节                   类型                当前        最小        最大       行程
   ----------------------------------------------------------------------------------
   left_shoulder_pitch    旋转             +0.0640     -0.0395     +0.0640     0.1035
   left_gripper           夹爪(开度)       -0.5005     -6.3524     -0.5005     5.8519
   right_wrist_pitch      旋转             +0.0391     —           —           等待采样

   [  正常  ] /joint_states 最后一条  0.01s 前，累计 12345 条，≈ 100 Hz
   ```

   **臂关节**：用手缓慢从一端限位扳到另一端（往返几次更好，确保碰到两端）。
   **夹爪**：只需扳到**全闭端**（扳不动为止），不必扳开；`closed` 取采样最小值，
   全开端由 `closed + 330°` 推出。
   表里的数值是**已按 direction 换算的原始位置**（不是关节角）；`行程 = 最大 − 最小`。
   夹爪行显示 `夹爪(开度)`；有效样本 < 2 的行显示 `—/—/等待采样`。
5. 底部健康行用来区分“行程不动”是**手没动**还是**话题断了**：
   `[ 正常 ]`（< 0.5 s）/ `[ 滞后 ]`（< 2 s）/ `[ **断了** ]`（≥ 2 s）/ `[ 无数据 ]`。
6. **按 Enter 写出**；`Ctrl+C`（或 stdin EOF）**放弃且不修改文件**（退出码 2）。

## 4.7 写出后的提示分别代表什么

| 提示 | 含义 |
|---|---|
| `标定已验证并原子写入: <path>` | ✅ 成功。写盘原子（`.tmp` → `replace`）并回读校验 |
| `写出的标定回读校验失败，已回滚: <path>` | ❌ 回读比对不过，已还原旧文件（原先不存在则删除）→ 不会留下半截 YAML |
| `✅ 已同时刷新 install 副本，**无需 rebuild**：` + 源 / install 路径 | 写盘成功后自动刷新了 install 同名副本 → 重启 bringup 即生效（记得 `source install/setup.bash`） |
| `✅ 该文件在 install 里就是源文件的符号链接，已直接生效（无需 rebuild）。` | install 副本与 --output 是同一个文件（`resolve()` 相同） |
| `⚠️⚠️⚠️ 标定写入的是【源路径】…但 bringup 读的是【install 副本】…` + `colcon build --packages-select lite_calibration` | 自动同步失败（三种触发条件见 §3.5）→ 必须手工重建 |
| `标定已中止，未接受新标定: 标定被拒绝: <关节>: 行程 … < 要求 …; …` | ❌ 有旋转关节行程不够。**一个文件都不写**（fail-closed） |
| `… 标定被拒绝: left_gripper: 夹爪行程 … < 要求 …` | ❌ 夹爪行程不够 |
| `… 标定被拒绝: <关节>: 无有效采样` | ❌ 该关节有效样本 < 2（一帧都没收到 / 电机不在总线上） |
| `标定已中止，未接受新标定: 用户取消` | 你按了 Ctrl+C / stdin EOF —— **文件未被修改** |
| `⚠️ 有 N 个夹爪样本被驱动 clamp（原始位置不可反推）…` | 手工起的 bringup **没挂探针标定文件** → 改用 `calibrate.launch.py mode:=arms_grippers` |

## 4.8 生效与验证

```bash
# ① 重启正常 bringup（install 副本通常已自动刷新，无需 rebuild）
cd <工作空间根> && source install/setup.bash
ros2 launch lite_bringup lite_bringup.launch.py     # 默认 arms_grippers（16 关节）
#   arms_grippers（默认）：期望每块硬件（7 臂 + 1 夹爪）出现 7 homing offsets + 1 gripper
#         opening endpoint、0 identity。
#   arms（没有夹爪的机器，需显式 mode:=arms）：期望 Loaded calibration_file '…'
#         (14 homing offsets, 0 gripper opening endpoints, 0 identity gripper endpoints; 14 joints).
#   若是 "No calibration_file param set; using identity calibration" → 标定没被读到。

# ② 关节角应落在 URDF 区间内、与真实姿态相符
ros2 topic echo /joint_states --once

# ③ 切 HOLD，确认是“锁在当前姿态”而不是“往零位走”
ros2 service call /lite_bridge/set_mode robstride_msgs/srv/SetMode "{protocol: 255, mode: 1}"
```

> ⚠️ 上面第 ③ 条的接口是**桥**（`/lite_bridge/set_mode`，消息 `SetMode`，
> `protocol: 255` 表示沿用当前协议）。旧文档里的 `/mode_manager/set_mode`
> 与 `SetRunMode` **已不存在**（`mode_manager` 已被桥吸收，见顶层 README §5.1）。

**只读查看固件 `mechPos`（不改任何东西）**

```bash
ros2 run lite_driver set_zero can0 11 12 13 --check
ros2 run lite_calibration check_zero can0 11 12 13     # 等价封装
```

## 4.9 常见报错与解决

| 现象 / 原文 | 根因 | 处理 |
|---|---|---|
| `等待 /robot_description 超时 —— 请确认 bringup 已启动…` | bringup 没跑着（标定器第一步就要 URDF），或 `--joints` 指定的关节名 URDF 里没有、或 URDF 解析失败 | 用 `calibrate.launch.py` 起硬件；**不要**为了“避免总线争用”先停 bringup。若是 `--joints` 拼错，先看日志里上一行的 `--joints 指定了 URDF 里不存在的关节: [...]` |
| 某关节一直 `等待采样` | 该关节没有反馈帧 | 查 CAN 是否 UP、`robstride_discover` 能否发现该 id、电机是否接好 |
| **所有**关节都 `等待采样` | `/joint_states` 没有发布者（JSB 没起来） | 用 `calibrate.launch.py`（它强制 JSB 开）；`ros2 topic info /joint_states` 看 Publisher count |
| 面板正常但 `当前` 值几乎不变、`行程≈0` | **手没动**（不是故障） | 继续扳；若显示 `[ 滞后 ]` / `[ **断了** ]` 才是话题断 |
| 某关节“**自己扫了**”一段行程 | 混入了**另一台** Lite 的关节角 | 设 `ROS_DOMAIN_ID`（所有终端一致）后重标 |
| `检测到话题上有**多个发布者**，拒绝标定…` | 同域里有对面的机器人 | 设 `ROS_DOMAIN_ID`；确认无误要共用时才 `--allow-shared-topics` |
| `行程 … < 要求 0.500000 rad` | 行程没扫够 | 扳到“扳不动”为止；⚠️ 一个文件都不写 |
| `夹爪行程 … < 要求 0.005000 rad` | 没真的扳动夹爪，或被机械卡住 | 扳到全闭端（扳不动为止）；仍不动就用 `check_zero can0 18` 确认夹爪电机在线 |
| `gripper_open_span_deg … 非法` | `--gripper-open-span-deg` 不在 `(0, 360)` | 用默认 330；确属特殊机构才显式改，且必须 <360°。⚠️ 一个文件都不写 |
| `标定被拒绝：本次结果不包含夹爪条目 … 但现有标定文件 … 里有` | 用 `mode:=arms` 重标，整份重写会删掉旧夹爪端点（2026-11 新增硬闸；**launch 默认已是 `arms_grippers`，只有显式选了 arms 才会出现**） | 不要传 `mode:=arms`（用默认值即带夹爪）；确要删才加 `--allow-drop-gripper` |
| `在 /robot_description 中没找到任何带 can_id 的关节` | 用了 `use_fake_hardware:=true`（该路径 URDF 不含 `can_id`） | 标定**无法空跑**，必须真机 |
| `importlib.metadata.PackageNotFoundError: … for lite-calibration` | 这个包用过 `--symlink-install` | `rm -rf build/lite_calibration install/lite_calibration` 后 `colcon build --packages-select lite_calibration`；**以后别加** |
| 极值表出现 `⚠️ 有 N 个夹爪样本被驱动 clamp` | 手工起的 bringup **没挂探针标定文件** | 改用 `calibrate.launch.py mode:=arms_grippers` |
| 夹爪极性反了（合上显示最大） | 默认约定是“开度随原始值增大而增大” | `--gripper-reverse` 重标 |
| 标定写好了但姿态还是不对 | src 与 install 副本不同步，或 `mode` 选错 | 先看写盘时是否打印 `✅ 已同时刷新 install 副本`；若是 `⚠️⚠️⚠️…这次标定等于没做` 则按提示重建。再确认启动日志里的 `N homing offsets / N gripper opening endpoints / 0 identity` |
| 标定文件里少了某些关节 | 写盘是**整份重写**（`mode` 或 `--joints` 只覆盖了一部分）。夹爪条目现在会被写前保护拦住（默认拒绝），其它关节仍可能被删 | 一次标全（`arms_grippers` = 16），或先备份再手工合并；夹爪条目确要删时加 `--allow-drop-gripper` |
| `--zero` 后回读仍不是 0 | **总线争用**：bringup 还在抢同一条 CAN | 先停 bringup，再单独重跑 `set_zero` |
| `归零列表为空` / `关节 'x' 在 URDF 中没有 can_interface` | URDF 缺硬件段 `can_interface` 参数 | 检查 `lite_description` 的 `<hardware><param name="can_interface">` |
| `--zero-can-ids 指定了 URDF 里不存在的 CAN ID: [...]` | ID 拼错或该电机不在本次 `mode` 的 URDF 里 | 用 `robstride_discover` 核对 ID；装了夹爪就用 `mode:=arms_grippers` |

## 4.10 归零后必须重标

```
先归零（--zero）  →  再标定  →  （install 已自动同步）→  正常启动验证
```

固件零点一变，`homing_offset` 的基准也跟着变。反过来先标定再归零，标定即作废。

---

# 5. 更新说明

> 逐次变更的完整说明（症状、根因、修法、验证）在仓库的 `.push_repo/CHANGELOG_*.md`
> 里，一个主题一份。下面是筛出的**与本包相关**的脉络。

## 5.1 演进脉络

| # | 主题 | 解决了什么 |
|---|---|---|
| 1 | **删掉 CANopen 通信层，改为 ROS-native** | 旧版直接开 SocketCAN 用 SDO 读 0x6041/0x6064，实测**本项目电机不响应 CANopen**（私有协议 7/7 应答、CANopen SDO 7/7 超时）。改为订阅 `/joint_states` + `/robot_description`，标定器不再需要 CAN 权限、不与 bringup 抢总线，逻辑可单测（`calibration.py` 不碰 ROS/CAN） |
| 2 | **夹爪开度通路 + 探针机制** | 夹爪原被当**弧度**关节处理，单位不自洽（RViz 手指几乎不动、开度在约 1 rad 就饱和）。新增 `interface_type=gripper_opening` 通路与“探针端点”机制：launch 自动生成只含夹爪、端点 ±100 rad 的标定文件，使 clamp 不生效、原始位置可精确反解；新增 `solve_gripper_endpoints()` 与 `GripperSaturated` 检测 |
| 3 | **夹爪独立行程门槛** | `--gripper-min-sweep`（默认 0.005 rad）与臂的 `--min-sweep`（0.5 rad）分开，避免“小跨度机型必然被拒”与“放松 14 个臂关节校验”二选一（回归用例 `test_gripper_uses_its_own_smaller_threshold`） |
| 4 | **DDS 域隔离自检 fail-closed** | 同域里有另一台 Lite/遥操时，可能解析到**别人的 URDF**、采样**混入别人的关节角**，结果静默出错。改为发现 `/joint_states` 或 `/robot_description` 发布者 > 1 即**拒绝**，且**轮询 3 s**（因为 DDS 图发现未收敛时只看一眼形同虚设），采样期间每 ≈2 s 复查 |
| 5 | **写盘后自动刷新 install 副本** | 标定器写 src、驱动读 install，靠“记得 colcon build”实测会漏（症状：电机在转、RViz 里夹爪不跟手）。`_publish_to_install_space()` 就地刷新同名副本 → **无需 rebuild**；失败时 `_warn_needs_rebuild()` 给出两条路径与要执行的命令 |
| 6 | **极值表按终端列宽对齐 + 健康行 + `--refresh-hz`** | `f'{s:<22}'` 按字符数补齐，而 CJK 占 2 列 → 表头比数据行宽 12 列、数字完全对不上；刷新率原为硬编码 1 Hz，手动扫行程时明显跟不上手。统一走 `_display_width()`/`_pad_cell()`/`_table_row()`，新增“数据还在来吗”健康行与可调刷新率 |
| 7 | **`SweepFit`：采样跨度 vs URDF 跨度** | `homing_offset` 是“把采样区间居中到 URDF 区间”，两端落点完全由两个跨度差决定；这个量此前**从未被算出**，导致“停机越界 → clamp → 堵转 → FAULT → 桥降级”这条链只能靠猜。现在写盘前打印外溢表并给出可执行的处理建议 |
| 12 | **旋转关节零点：试过单边锚定，最终回退两端平均** | 中途实现过“单边锚定 + 肩 roll 零点下移/限位 0..200°”，按现场要求**已全部回退**：`solve_homing_offset()` 恢复两端平均，肩 roll 限位恢复原值（左 `[-90°,+110°]`、右 `[-110°,+90°]`），`calib_anchor` 参数移除。最终口径见 §3.1/§3.9 |
| 8 | **`set_zero` 固件归零 + 按总线分组** | 新增归零工具（私有协议类型 6，持久化）。`lite_calibration/zeroing.py` 封装它：强制显式确认、回读校验、总线占用探测。早期实现把 14 个 ID 全发给 can0，导致 can1 上 7 台**静默失败**（实测左臂正常、右臂全失败）—— 现按 URDF `can_interface` 分组 |
| 9 | **整圈折算语义收口（对本包的影响）** | 折算窗口/越界语义多次修订，最终改为“**上电锁定一次 `k`**”。对标的直接影响：`enable_on_activate=false`（标定模式）下折算**整体关闭**（`turn_folding_applicable()`），否则 `q` 被平移 `2πk` 会**静默污染采样**。文档与提示语从“折算”改为“上电锁定一次” |
| 11 | **夹爪端点改为“只测闭合端” + 防静默删除夹爪条目** | 手扳全开端易扫不满/扫过头，且实测窗口会误拒旧机构。2026-11 起：`closed = 采样最小值`（`--gripper-reverse` 取最大值），`open = closed + --gripper-open-span-deg`（默认 330°）；跨度是推导量、恒 <360°。判据只剩 `--gripper-min-sweep`。**代价：闭合端必须真到机械限位**。另加 `gripper_entry_names()`/`check_gripper_entries_preserved()` 写盘前防删夹爪（默认拒绝，`--allow-drop-gripper` 才放行）。回归用例 `test_gripper_open_*`、`test_drop_guard_*` |
| 10 | **`--symlink-install` 禁用与成因记录** | 该模式下只装 egg-link、缺包元数据，`ros2 run lite_calibration` 在 import 阶段即崩；`find_set_zero()` 也从 `shutil.which` 改为走 `AMENT_PREFIX_PATH`（`set_zero` 在 libexec 目录、**不在 PATH**），并修掉指向参考工程 `robstride_hardware` 的旧包名 |

## 5.2 仍然存在的已知问题

| 问题 | 影响 | 依据 |
|---|---|---|
| **`package.xml` 仍依赖不存在的 `robstride_hardware`** | 一条无法满足的 `exec_depend`（该包是参考工程 lite_ros2 的，本工作区没有）。归零实际用 `lite_driver/set_zero` | `package.xml` 第 17–18 行；`zeroing._PKG='lite_driver'` |
| **`__init__.py` 包说明仍写 “由 robstride_hardware 在 on_configure 加载”** | 文档陈旧，容易把读者引向不存在的包名 | `lite_calibration/__init__.py` |
| **仓库里的夹爪标定仍是旧机构（349°/350°）** | `config/calibration.yaml` 的夹爪跨度 ≈349°（左 6.0924 rad / 右 6.1169 rad），而当前 **330° 机构**的行程窗口是 325°..335° ⇒ 带新驱动启动会被 **configure 拒绝**（预期互锁）。**上线前必须在新机构上重标**；旧文件只适用于旧机构 | 本文件 §5.2；`lite_driver_system.cpp` 的 `validate_gripper_windows()` / `gripper_safety.hpp` |
| **`--joints` 打错关节名会退化成 30 s 超时** | `_on_urdf` 打 ERROR 后**不置 `_urdf_done`**，于是 `wait_for_urdf` 直到 30 s 超时才报错，报的是“等待 /robot_description 超时”，与真实原因不符 | `node.py: _on_urdf` / `main()` |
| **写盘是整份重写，无法“只更新一个关节”** | 用 `mode:=arms` 重标会删掉夹爪条目 —— 现已由写前保护**拒绝**（确要删需 `--allow-drop-gripper`）；`--joints` 仍会让其余**非夹爪**关节退回恒等。没有合并/增量写盘路径 | `calibration.build_calibration()`；`node.py: write_calibration()` |
| **标定无法空跑** | `use_fake_hardware:=true` 时 URDF 不含 `can_id`，解析到 0 个关节直接失败 | `parse_robot_description()`；`calibration.py` 顶部注释 |
| **`--zero` 与标定对 bringup 的要求相反** | 标定需要 URDF（bringup 必须跑），归零怕总线争用（最好停）。本包只能**警告**争用，不能阻止 | `zeroing.driver_holding_bus()` 的注释与 `node.py: _run_zeroing` |
| **`--zero-interface` 是废弃参数** | 传了不报错、只打 WARN 并忽略（归零接口改由 URDF `can_interface` 决定） | `node.py: _parse_args()` / `main()` |
| **`driver_holding_bus()` 只是启发式** | 它靠 `pgrep -f` + `/proc/<pid>/comm`，只给警告、不是硬闸；最坏情况是回读误报“未归零” | `zeroing.py` 同函数注释 |

## 5.3 测试与回归

纯逻辑层（`calibration.py`）不碰 ROS/CAN，可完全脱离硬件单测；另两个测试文件
需要 ROS 环境（导入 `node.py`，无 `rclpy` 时整文件 `pytest.importorskip` 跳过）。

```bash
cd <工作空间根>
source /opt/ros/jazzy/setup.bash && source install/setup.bash
colcon test --packages-select lite_calibration
colcon test-result --all --verbose
```

| 测试文件 | 覆盖内容 |
|---|---|
| `test/test_calibration.py`（908 行，最大的一份） | **求解**：`direction=±1` 的 `homing_offset`、T-pose 读零不变量、缺限位/单样本/非有限值被拒；**fail-closed**：某关节行程不足或无采样 → 整体拒绝（`test_short_sweep_rejected_without_output`、`test_missing_samples_rejected`）；**写盘**：原子写 + 回读校验 + 篡改检测 + 新增文件回滚删除 + 旧文件回滚恢复 + 无 `.tmp` 残留；**URDF 解析**：缺 `can_id` 的 sim 关节跳过、`direction` 缺省为 +1 且非 ±1 报错、按硬件块捕获 `can_interface`、空/坏 XML 转 `CalibrationError`；**归零安全闸**：`confirm=False` 拒绝、空列表拒绝、`parse_zeroed_ids` 解析、`find_set_zero` 三条路径（AMENT 前缀 / `ros2 run` 兜底 / 可操作报错）；**夹爪**：探针窗口下正反演互逆、恒等端点下 clamp 饱和检测（上下端各一例）、无效限位拒绝、分派正确、默认与 `reverse` 极性、schema（有 `interface_type` 无 `homing_offset`）、独立小门槛通过而“几乎没动”仍拒绝、混合臂+夹爪；**夹爪只测闭合端**：`closed=min`、`open=closed+330°`、采样最大值不参与解算、跨度可配/非法值拒绝、`reverse` 取 max 并减跨度、旧 349.5° 采样不再触发窗口拒绝、拒绝路径零写入；**防删除**：`gripper_entry_names` / `check_gripper_entries_preserved` 表驱动、旧有夹爪而新结果无 → 拒绝且文件未动、`--allow-drop-gripper` 放行仍返回 missing；**`SweepFit`**：外溢符号语义、负外溢=没扫满、精确吻合为 0、夹爪被跳过、无效样本/退化区间被跳过 |
| `test/test_dashboard_layout.py`（88 行） | 极值表**排版**：`_display_width()` 把 CJK 算 2 列；样本行单元格数与 `_TABLE_COLUMNS` 一致（防 `zip()` 静默截断）；表头 / 臂关节行 / 夹爪行 / 等待行的**显示宽度完全一致**且等于 `_table_width()`；任何单元格不超出列宽 |
| `test/test_install_sync.py`（110 行） | install 副本同步：install 里有同名副本 → 就地刷新且不留 `.tmp`；`--output foo.yaml` 这类临时输出**不污染** install `config/`；install 副本是符号链接时**保留**链接不动；兜底路径只打印 `colcon build --packages-select lite_calibration` 告警、**不抛异常**（标定已写盘成功，不能因此失败） |

> ⚠️ 统计数字容易**被陈旧产物虚高**（已删除用例的结果 XML 会留在 `build/`）。
> 对不上时先 `rm -rf build/lite_calibration install/lite_calibration` 再重跑。
