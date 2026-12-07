# Lite 机器人开发包

目标环境为 Ubuntu 24.04 x86-64、ROS 2 Jazzy、系统 Python 3.12。归档中保留了原 ROS 包名、消息和服务。Move、IK、电机驱动和底层控制器使用预编译库。Move 使用随版本固定的双臂动力学辨识结果。

## 安装

解压后进入包含本文件的目录。**前提：这台机器已经装好 ROS 2 Jazzy**（仅 Ubuntu 24.04
noble 有二进制包）。如果还没装，第一条命令加 `--install-ros` 让脚本装（约 1.5 GB，
需要 root 与网络）；也可以按 `./tools/install_deps.sh` 报错里给出的命令手动装。

社区包声明了本轮使用的 pick_ik 和 MoveIt KDL 插件依赖，便于复现同一套求解器。

```bash
cd <工作区>
./tools/install_deps.sh --preflight     # 只读预检：先看缺什么、要下多大，不改系统
./tools/install_deps.sh --install-ros   # 确认后再装；新机器还没有 ROS 2 Jazzy 时它会先装
./tools/check_deps.sh
./tools/build.sh
./tools/check_build.sh
./tools/select_domain.sh     # 只需一次：选本组 DDS 域号（10 个组）
source tools/env.sh          # 之后每个新终端都只要这一句
```

`install_deps.sh` 一次做完四件事：校验 `SHA256SUMS`（942 项，含 `third_party` 里
pinocchio 4.0.0 的全部库）、载入 ROS 2 Jazzy 环境、
`rosdep install --from-paths lite_ws/src --ignore-src -r -y`、补齐 rosdep 管不到的包：

- **编译链与 CAN**：`build-essential` / `cmake` / `git` / `iproute2` / `can-utils`
- **RealSense 相机栈**：`ros-jazzy-realsense2-camera` / `camera-info-manager` /
  `image-transport-plugins`，以及 `v4l-utils` / `ffmpeg` / `python3-pydantic`
- **MoveIt 组件**：`moveit-planners` / `ros-move-group` / `simple-controller-manager` /
  `configs-utils` / `ros-visualization` / `setup-assistant`

这些都没有被任何 `package.xml` 声明，rosdep 不会装，必须显式拉。`cmake` / `g++` / `ip`
多数会随 `ros-jazzy-ament-cmake` 间接带出来，显式列出只是为了不依赖那层细节；
`can-utils`（`candump`）只影响排查，不影响构建和运行。想先看一遍不改系统，用
`./tools/install_deps.sh --preflight`。

`install_deps.sh --preflight` 是陌生机器上的第一步，**只读不安装**：报告系统/路径/locale、
ROS 与 rosdep 状态、归档是否完整、apt 索引新鲜度、pinocchio 兼容层，以及「缺哪些包、
要下多大、从哪个源来」。有缺失时退出码 1，齐全时 0，可以直接当脚本判断用。它不做
`apt-get update`，所以索引过旧时会提示你先更新。

`check_deps.sh` 紧接着做自检：OS/ROS 版本、26 个 ROS 包是否齐全、yaml-cpp / Eigen / curl /
zlib / 编译链、pinocchio 兼容层（含构建后的 SONAME 软链）、Python 库、CAN 工具与接口。
只有全部 ✓ 才退出 0，`!` 是可以忽略的提醒。构建完再跑一次，它会检查 `lite_ws/install/` 下的软链。

`build.sh` 在 `lite_ws/` 里做三件事：`colcon build --base-paths src`（PATH 前置 `/usr/bin:/bin`，避开 conda）、
接着跑 `setup_pinocchio_compat.sh` 把 4.0.0 的 SONAME 软链进 `lite_ws/install/`、最后校验
`lite_ws/install/setup.bash` 能否找到 `lite_move_controller`。`--clean` 先删 `lite_ws/build/`、`lite_ws/install/`
再全量构建，`--debug` 换 Debug 构建，其余参数原样透传给 colcon。

`check_build.sh` 接着查：16 个包是否都进了 `lite_ws/install/`、关键库与可执行文件是否齐全、
`ldd` 有没有 not found、pinocchio 是否解析到 4.0.0（兼容层是否生效）、插件 XML 与
`move_msgs` / `robstride_msgs` 接口、Python 包导入，以及两个 launch 的 `--show-args`。

清单由 `./tools/gen_sha256sums.sh` 生成，覆盖 `README.md`、`version.json`、`lite_ws/src/`、
`third_party/`、`tools/`；改了这些内容后重跑一次即可，`./tools/gen_sha256sums.sh -c`
只复核不改文件。`lite_ws/build/`、`lite_ws/install/`、`lite_ws/log/`、`lite_ws/roslog/` 与
`tools/domain.env` 不入清单。

`dsh`（DeepSeek Harness）工作台是**可选**的，不参与本包构建，单独安装即可 ——
见文末「附录：安装并打开 dsh」。

脚本改不了你当前终端的变量，所以最后那条 `source tools/env.sh` 要自己执行。

### DDS 域号（10 个组）

多组共用同一网络时不能都用默认域 0，否则会互相看到对方的话题、标定时混入另一台机器人的
关节角。约定是**一个组一个域**：

| 组 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
|---|---|---|---|---|---|---|---|---|---|---|
| 域 | 11 | 12 | 13 | 14 | 15 | 16 | 17 | 18 | 19 | 20 |

`./tools/select_domain.sh` 只需跑一次，结果写进 `tools/domain.env`（后面所有终端自动读）。
同组所有人用同一个域号；本组另有约定时也可以直接输入任意 0~101 的域号。

之后**每个新终端只要一句**：

```bash
source tools/env.sh
```

它一次配好四件事：工作区路径、`ROS_DOMAIN_ID`（读 `tools/domain.env`）、`ROS_HOME`（指向
`lite_ws/roslog/`，避开 `~/.ros` 权限问题）、并依次载入 `/opt/ros/jazzy` 与本工作区的
`lite_ws/install/`；顺带把 conda 从 `PATH` 里摘掉。没选域又没设 `ROS_DOMAIN_ID` 时它会直接报错，
而不是悄悄落到域 0。

域号选好后，可通过 `ros2 interface show move_msgs/msg/MoveTargetArray` 查看接口，通过 `ros2 launch lite_move_controller move_controller.launch.py --show-args` 查看启动参数。模型、话题名称、调试用配置仍位于各自的 ROS 包中。

## 在模拟硬件上运行左圆右方

以下三个命令分别在三个已 `source tools/env.sh` 的终端执行。第一条显式选择模拟硬件和双臂 16 轴（含夹爪）模式。

```bash
ros2 launch lite_bringup lite_bringup.launch.py use_fake_hardware:=true start_rviz:=true mode:=arms_grippers controller:=modes control_mode:=mit source_names:=lite_move_controller
```

底层启动需要数秒。在第二个终端运行启动 Move。此时 Move 可以通过原有切换流程申请 TRACKING。

```bash
ros2 launch lite_move_controller move_controller.launch.py mode:=regular joint_mode:=arms_grippers task_target_format:=tf2
```

等待 `/lite_move_controller/status` 报告 STANDBY 且桥已授权，在第三个终端运行示例。默认轨迹左侧直径 12 cm，右侧是边长 8 cm 的圆角方形。示例使用公开服务进行 IK 预检、预摆位、使能和停用。

```bash
ros2 run lite_move_controller run_circle_square.py --enable-gripper --duration 45 --stats-file /tmp/lite-circle-square.csv
```

上面用的是 16 关节（双臂 + 夹爪）。没装夹爪的机器则把三处一起换掉：`mode:=arms`、`joint_mode:=arms`、`--no-gripper` —— 否则驱动会去使能不存在的 id 18/28。实机接入方式、CAN 映射、标定与启动参数见 `lite_ws/src/lite_motor_controller/lite_bringup/README.md`。模拟硬件结果与实机跟踪记录应分别评估。

## 清理残留进程

反复调试后终端里容易留下好几套 bringup / move_controller，尤其是被 Ctrl-Z 挂起的
（`T` 状态，不再响应但仍在图里注册）。重复的发布者会让 Move 直接进 FAULT
（`发现重复的运动命令/状态/机器人描述发布者`）。用脚本查询和清理：

```bash
./tools/cleanup_ros_processes.sh                 # 只查询，打印进程表和角色
./tools/cleanup_ros_processes.sh --kill -y       # 清理全部
./tools/cleanup_ros_processes.sh --keep-newest   # 每类只保留最新一套，其余清理
```

脚本先 `SIGCONT` 再 `SIGTERM`（`T` 状态收不到 TERM），超时后升级 `SIGKILL`；
只处理本工作空间 `lite_ws/install/` 下的进程和 `ros2 launch lite_*` 父进程，
不会碰其它工程的 `ros2_control_node` / `rviz2`。

标定栈（`ros2 launch lite_calibration calibrate.launch.py`）同样在清理范围内 ——
它的 `ros2_control_node` / `robot_state_publisher` 命令行里不带工作空间路径，
是靠父进程被一起圈进来的。注意 `--keep-newest` 只保留 bringup 和 move_controller
两类，**标定栈不参与"保留"，会被整体清掉**。


## 在实机上运行左圆右方

和模拟硬件相比只有三件事不同：CAN 要通、电机要能被发现、标定文件要对。**动臂之前**每一项都要确认。

### 1. 打开 CAN（每次开机 / 插拔适配器后）

```bash
source tools/env.sh
sudo tools/can_up.sh apply      # 真正拉起（需要 root），拉起后自动扫一遍电机
./tools/can_up.sh                 # 复查：接口状态 + 电机扫描
# 只想查接口、不扫电机：tools/can_up.sh --no-scan
# 或手动拉起：
# sudo ip link set can0 up type can bitrate 1000000
# sudo ip link set can1 up type can bitrate 1000000
```

`ip -br link | grep can` 里 `can0` / `can1` 必须是 **UP**。开着 DOWN 的接口启动，
`ros2_control` 会在 configure 阶段 abort，表现成「RViz 里没有手臂」——日志里的线索是
`[lite_driver]: Interface 'can1' is not up (flags=0x80)`。

CAN 通了也不代表电机在总线上，所以 `can_up.sh` 接着会跑 `robstride_discover`：`can0` 对左臂、
`can1` 对右臂，正常应各发现 8 个电机（7 关节 + 夹爪）：

```
  ✓ can0 发现 8 个电机（id: 11,12,13,14,15,16,17,18）
  ✓ can1 发现 8 个电机（id: 21,22,23,24,25,26,27,28）
```

`found: 0` 配 `rx=0` 说明总线上没人 ACK（电机没上电 / CANH-CANL 接反 / 没终端电阻）。
想单独扫某一路：`ros2 run lite_driver robstride_discover --iface can0`。

### 2. 标定

#### 2.1 替换标定文件（机器人按现场工作人员演示状态摆放）

手工替换标定文件（比如用这台机器之前备份的那份）后，不需要重新 `colcon build`：
需要把电机**编码器归零**时：

```bash
./tools/sync_calibration.sh --zero-check   # 只读：查看各电机当前 mechPos
./tools/sync_calibration.sh --zero         # 归零双臂（先停 bringup；加 --yes 跳过确认）
./tools/sync_calibration.sh --zero --sync  # 归零后立即写回已有标定（固定夹具流程）
```

`can0` 与 `can1` 分开归零（默认 ID：左臂 11–18、右臂 21–28，可用
`--zero-can0-ids` / `--zero-can1-ids` 覆盖）。

**固定夹具流程**（摆回夹具 → 归零 → 写回备份标定）用 `--zero --sync`：它会先只读打印
各电机 `mechPos` 作为「是否已在零位」的证据，归零成功后把已有标定文件写回 `lite_ws/install/`。
前提是当前姿态**就是这份备份标定所依据的零位**，否则整条臂的姿态会整体偏移。

不走固定夹具时（随便一个姿态归零）用普通的 `--zero`：固件零点改变后
`calibration.yaml` 里的 `homing_offset` 全部作废，必须重新标定再同步。

#### 2.2 人工标定（**两个终端**）

标定器需要键盘输入（按提示扳动关节，最后按 Enter 才写出），所以**不能**放进 launch。

**终端 1** —— 起硬件栈（不使能电机，人可以自由扳动关节）：

```bash
source tools/env.sh
ros2 launch lite_calibration calibrate.launch.py
# 装了夹爪（16 关节）用默认值即可；没装夹爪必须显式指定：
# ros2 launch lite_calibration calibrate.launch.py mode:=arms
```

**终端 2** —— 跑标定器，按屏幕提示把每个关节**慢速扳过完整行程**（到两端机械限位）：

```bash
source tools/env.sh
ros2 run lite_calibration calibrate \
    --output lite_ws/src/lite_motor_controller/lite_calibration/config/calibration.yaml --zero
```

几点说明：

| 项 | 说明 |
|---|---|
| 为什么先标定 | `homing_offset` 决定「电机原始读数 ↔ 关节角」的换算；不标定，RViz 姿态和实物对不上 |
| launch 为什么不使能 | 标定要用手扳动扫行程；使能后电机锁死，扳不动，标定会一直「等待采样」 |
| 只标某个关节 | `--joints left_elbow_pitch,right_elbow_pitch` |
| 标完检查 | `ros2 topic echo /joint_states --once`，与实物姿态对照 |
| 输出路径 | 由 `--output` 指定；示例是 `lite_ws/src/lite_motor_controller/lite_calibration/config/calibration.yaml`（**相对当前目录**，所以要在仓库根执行） |
| 不用重新编译 | 标定器写盘时会自动把结果同步到 `lite_ws/install/` 里驱动真正读取的那份，**重启 bringup 即生效** |

标定完成后 **Ctrl-C 停掉终端 1**，再用新标定重新起栈（下一步）。

> 上面那条 `calibrate` 命令带 `--zero`：它会在采样**之前**把当前位置写成固件零点。
> 这一步**不可逆**，确认当前姿态就是想要的零位再运行；只想归零、不想标定，用
> `./tools/sync_calibration.sh --zero`。

### 3. 终端 1：底层（真机）

```bash
source tools/env.sh
ros2 launch lite_bringup lite_bringup.launch.py \
  use_fake_hardware:=false mode:=arms_grippers \
  can_interface_left:=can0 can_interface_right:=can1 \
  controller:=modes control_mode:=mit \
  source_names:=lite_move_controller
```

- **`mode:=arms_grippers` 是 16 关节（双臂 + 夹爪）**，本机标定文件里含 `left_gripper` / `right_gripper`，必须用它；只有**没装夹爪**的机器才改成 `mode:=arms`，否则驱动会去使能不存在的 id 18/28，整块硬件 activate 失败、两个臂一起起不来；
- 默认只激活 `zero_torque_controller`（**带电松劲、可用手推动**），`hold_controller` / `tracking_controller` 预加载但 `inactive`；
- `calibration_file` 默认指向 `lite_calibration` 的 `calibration.yaml`，**正常运行不要传空串**——空串等于恒等标定，`hold_controller` 会把接近零位的读数当目标，"锁住当前姿态"变成"朝零位使劲"；
- 真机初始化比 mock 慢，spawner 报超时就把 `spawner_delay` 调大（如 `spawner_delay:=10`）。

若本机没装 `ros2controlcli`（`ros2 control ...` 会报 `invalid choice: 'control'`），改用服务调用确认状态：

```bash
ros2 service call /controller_manager/list_controllers \
  controller_manager_msgs/srv/ListControllers "{}" | grep -E "name=|state="
```

期望：`zero_torque_controller` 为 `active`，另外两个为 `inactive`。

### 4. 终端 2：Move

```bash
source tools/env.sh
ros2 launch lite_move_controller move_controller.launch.py \
  mode:=regular joint_mode:=arms_grippers task_target_format:=tf2
```

等到日志出现 `启动自检通过：…数据源 'lite_move_controller' 已授权` 和 `lite_move_controller 已启动`。**起得太早会 fail-fast 退出**（`exit 1`，桥还没授权），之后示例就会报 `/lite_move_controller/get_status 不可用`。

### 5. 终端 3：确认就绪，先短跑再正式跑

```bash
ros2 topic echo /lite_move_controller/status --once
```

要看到 `state_name: STANDBY` 且 `bridge_authorized: true`。先来一次 20 秒低速，确认 IK 预检、预摆位、使能、运行、`disable 已受理` 整条链路都正常：

```bash
ros2 run lite_move_controller run_circle_square.py \
  --enable-gripper --duration 20 --speed 0.01 \
  --stats-file /tmp/lite-circle-square-hw-dry.csv
```

没问题再跑正式的 45 秒：

```bash
source tools/env.sh
ros2 run lite_move_controller run_circle_square.py \
  --enable-gripper --duration 45 --speed 0.08 \
  --stats-file /tmp/lite-circle-square.csv
```

> 也可以用包装脚本，它按环境变量给默认值：`DURATION=200`、`SPEED=0.01`、`PREPOSE=30`、`PLANE=vertical`、`DIST_SYM=0.20`。
> 例如 `DURATION=45 ros2 run lite_move_controller run_circle_square.sh`。

### 6. 安全

- 急停放手边，首次运行保证工作空间内无人、无障碍；
- `enable_on_activate` 默认 `true`：硬件 activate 的瞬间电机就上劲，别把手放在关节活动范围内；
- 桥 `auto_degrade` 默认 `true`，安全等级 ≥ FAULT 时自动降级到 HOLD（纯阻尼），不会继续追目标；
- 驱动运行/使能期间**不要** `ip link set canX down`；
- 示例结束会主动 `disable`，但这不能替代急停。

**收工不要直接 Ctrl-C 或杀进程。** `lite_driver` 停发后，电机会一直执行收到的最后一条
MIT 指令 —— 表现为"进程都停了，手臂还带电、甚至持续抖动"。用安全停止脚本：

```bash
./tools/safe_stop.sh                  # 停运动 → 桥降安全档 → 优雅关闭整套栈
./tools/safe_stop.sh --keep-running   # 只降安全档，不关进程（还要继续用）
./tools/safe_stop.sh --disable-motors # 额外让电机彻底失能（臂会立刻下沉，需有人扶）
```

脚本的动作顺序：`disable` 停轨迹 → 调 `/lite_bridge/standby` 解除源锁定并降到本组安全档
（MIT 组 = HOLD 纯阻尼，CSP 组 = CSP_MONITOR）→ 等 1 秒让安全档帧落到电机 → 按
"先 Move、后底层"的次序 `SIGINT` 各 `ros2 launch`，**默认绝不 SIGKILL** → 最后报告残留进程
并校验 CAN 总线是否已静默。

## 附录：安装并打开 dsh（DeepSeek Harness）

`dsh` 是配套的 Web 工作台，**不参与本包的构建与运行**，装不装都不影响机器人。它没有并进
`install_deps.sh`：dsh 装的是 Node 工具链，失败了不该让「依赖安装」整体报错。

### 1. 安装

```bash
chmod +x tools/install-dsh.sh
./tools/install-dsh.sh                     # 系统级，需要 sudo（推荐）
# ./tools/install-dsh.sh --user            # 用户级，装到 ~/.local，不需要 sudo
# ./tools/install-dsh.sh --registry https://registry.npmmirror.com   # 国内换 npm 镜像
```

脚本依次做：装 apt 依赖（`curl` / `ca-certificates` / `gnupg` / `build-essential` /
`python3` / `bubblewrap`）→ 准备 Node ≥ 24.9（系统级走 NodeSource，用户级走官方 tarball）→
`npm install -g @deepseek-ai/dsh` → 验证 `dsh --version` 和 `--help`。想顺带做一次 Web
冒烟测试，加 `--verify-web`。

### 2. 打开

```bash
dsh web
```

默认监听 `127.0.0.1:3080` 并自动打开浏览器；不想自动打开用 `dsh web --no-open`。

### 3. 首次添加 API Key

第一次打开会要求填 Key，**联系现场工作人员获取**。填在界面的 Models 页即可，也可以：

```bash
export DEEPSEEK_API_KEY=sk-...
```

Key 只保存在 `~/.dsh/` 下（权限 600），**不要提交到仓库，也不要随交付包分发**；换机器需要重新填。


