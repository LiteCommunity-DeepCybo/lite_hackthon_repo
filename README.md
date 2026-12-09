# Lite 机器人开发包

目标环境为 Ubuntu 24.04 x86-64、ROS 2 Jazzy、系统 Python 3.12。归档中保留了原 ROS 包名、消息和服务。Move、IK、电机驱动和底层控制器使用预编译库。Move 使用随版本固定的双臂动力学辨识结果。

## 安装

解压后进入包含本文件的目录。**前提：这台机器已经装好 ROS 2 Jazzy**（仅 Ubuntu 24.04
noble 有二进制包）。如果还没装，第一条命令加 `--install-ros` 让脚本装（约 1.5 GB，
需要 root 与网络）；也可以按 `./tools/install_deps.sh` 报错里给出的命令手动装。

社区包声明了本轮使用的 pick_ik 和 MoveIt KDL 插件依赖，便于复现同一套求解器。

**系统源会自动测速**：`install_deps.sh` 正式安装前会跑一次
`tools/switch_apt_source.sh --apply`，对中科大 / 清华 / 阿里云 / 华为云 / 官方五个镜像各测一次
下载速度，选最快的写进 `/etc/apt/sources.list.d/ubuntu.sources`（写前备份为
`ubuntu.sources.bak.<时间戳>`）。不想动系统源就加 `--no-mirror`；也可以单独执行：

```bash
./tools/switch_apt_source.sh          # 只测速、只打印（默认不改文件）
sudo ./tools/switch_apt_source.sh --apply        # 测速并替换系统源
sudo ./tools/switch_apt_source.sh --apply --ros  # 顺带把 ROS 源也换成同一镜像
```

ROS 的 apt 源默认用**中科大镜像**（`https://mirrors.ustc.edu.cn/ros2/ubuntu`），换源可设 `ROS_MIRROR`（例如 TUNA 或官方源）。

```bash
cd <工作区>
./tools/install_deps.sh --preflight     # 只读预检：先看缺什么、要下多大，不改系统
./tools/install_deps.sh --install-ros   # 确认后再装；缺 ROS 2 Jazzy 时先装 ROS，缺 rosdep 数据库时也会初始化
./tools/check_deps.sh
./tools/build.sh
./tools/check_build.sh
./tools/select_domain.sh     # 只需一次：选本组 DDS 域号（10 个组）
./tools/install_env.sh       # 只需一次：写进 ~/.bashrc，之后新终端自动生效
source tools/env.sh          # 当前终端立即生效（新终端不用再敲）
```


### DDS 域号（10 个组）

多组共用同一网络时不能都用默认域 0，否则会互相看到对方的话题、标定时混入另一台机器人的
关节角。约定是**一个组一个域**：

| 组 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
|---|---|---|---|---|---|---|---|---|---|---|
| 域 | 11 | 12 | 13 | 14 | 15 | 16 | 17 | 18 | 19 | 20 |

`./tools/select_domain.sh` 只需跑一次，结果写进 `tools/domain.env`（后面所有终端自动读）。
同组所有人用同一个域号；本组另有约定时也可以直接输入任意 0~101 的域号。

**`./tools/install_env.sh` 只跑一次**（建议就在上面安装流程的第 7 步、`select_domain.sh`
之后执行）。之后新开任何终端都自动生效，**不需要再输入 `source tools/env.sh`**；
只有当前已开着的终端要补一句 `source ~/.bashrc`（或 `source tools/env.sh`）：

```bash
./tools/install_env.sh        # 往 ~/.bashrc 写一段带标记的配置
```

它会追加一段（幂等、可撤销）：

```bash
# >>> lite_ws env (tools/install_env.sh) >>>
if [ -f "<仓库>/tools/env.sh" ]; then
  . "<仓库>/tools/env.sh" >/dev/null 2>&1 || true
fi
# <<< lite_ws env <<<
```

`./tools/install_env.sh --remove` 可撤销；不想改 shell 配置的，仍可每个终端手动
`source tools/env.sh`。



## 在模拟硬件上运行左圆右方

以下三个命令分别在三个已 `source tools/env.sh` 的终端执行。第一条显式选择模拟硬件和双臂 16 轴（含夹爪）模式。

```bash
source tools/env.sh
ros2 launch lite_bringup lite_bringup.launch.py use_fake_hardware:=true start_rviz:=true mode:=arms_grippers controller:=modes control_mode:=mit source_names:=lite_move_controller
```

底层启动需要数秒。在第二个终端运行启动 Move。此时 Move 可以通过原有切换流程申请 TRACKING。

```bash
source tools/env.sh
ros2 launch lite_move_controller move_controller.launch.py \
  mode:=regular joint_mode:=arms_grippers task_target_format:=tf2
```

等待 `/lite_move_controller/status` 报告 STANDBY 且桥已授权，在第三个终端运行示例。默认轨迹左侧直径 12 cm，右侧是边长 8 cm 的圆角方形。示例使用公开服务进行 IK 预检、预摆位、使能和停用。加 `--check-only` 只做 IK 预检、
不动机器人（轨迹点解算不过就不发指令）；`--target-topic` 可改目标话题，
`--joint-states-topic` 可改实测来源。

```bash
source tools/env.sh
ros2 run lite_move_controller run_circle_square.py --enable-gripper --duration 45 --stats-file /tmp/lite-circle-square.csv
```

上面用的是 16 关节（双臂 + 夹爪）。没装夹爪的机器则把三处一起换掉：`mode:=arms`、`joint_mode:=arms`、`--no-gripper` —— 否则驱动会去使能不存在的 id 18/28。实机接入方式、CAN 映射、标定与启动参数见 `lite_ws/src/lite_motor_controller/lite_bringup/README.md`。模拟硬件结果与实机跟踪记录应分别评估。

## 清理残留进程

反复调试后终端里容易留下好几套 bringup / move_controller，尤其是被 Ctrl-Z 挂起的

```bash
# 全机范围：连别的终端/遗留栈/rviz/gazebo 一起清
./tools/cleanup_ros_processes.sh --all           # 只查询
./tools/cleanup_ros_processes.sh --all --kill -y # 清理，并顺带停 ros2 daemon、清 /dev/shm 残留
```

`--all` 收尾会删除本用户在 `/dev/shm` 里的 `fastrtps_*` / `sem.fastrtps_*` /
`fast_datasharing_*` 段 —— 反复 launch 后出现
`Failed to create segment ... Permission denied` 时就是它们没清干净。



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



### 2. 标定（下述两种方式二选一）

#### 2.1 替换标定文件（机器人按现场工作人员演示状态摆放）

手工替换标定文件（比如用这台机器之前备份的那份）后，不需要重新 `colcon build`：
需要把电机**编码器归零**时：

```bash
./tools/sync_calibration.sh --zero --sync  # 归零后立即写回已有标定（固定夹具流程）
```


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


### 3. 真机操作 

#### 终端 1：底层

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

#### 终端 2：Move

```bash
source tools/env.sh
ros2 launch lite_move_controller move_controller.launch.py \
  mode:=regular joint_mode:=arms_grippers task_target_format:=tf2
```

**先等控制器就绪再起 Move。** `zero_torque` 先激活，`hold` / `tracking` 由另一个
spawner 以 `--inactive` 异步加载，实测晚 1~3 秒；这之前起 Move 会因
「切 MIT TRACKING 失败：tracking_controller 未加载」直接进 FAULT。
`wait_stack_ready.sh` 等两件事：三个 MIT 控制器（`zero_torque` / `hold` / `tracking`）
都已加载，且 `/joint_states` ≥ 20 Hz —— 后者不满足时 Move 会因 `state_timeout_ms`
超时直接进 FAULT（报「待命中 /joint_states 不新鲜」）。

等到日志出现 `启动自检通过：…数据源 'lite_move_controller' 已授权` 和 `lite_move_controller 已启动`。**起得太早也会 fail-fast 退出**（`exit 1`，桥还没授权），之后示例就会报 `/lite_move_controller/get_status 不可用`。

#### 终端 3：确认就绪，先短跑再正式跑

```bash
source tools/env.sh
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


#### 主要接口

| 方向 | 接口 | 类型 | 说明 |
|---|---|---|---|
| 输入 | `/lite_move_controller/task_target` | `tf2_msgs/msg/TFMessage` | 末端位姿目标；`task_target_format:=tf2`（默认）为 TF，`legacy` 时退化为 `MoveTargetArray` |
| 输入 | `/lite_move_controller/joint_target` | `move_msgs/msg/MoveTargetArray` | 关节目标 / IK 结果（`TARGET_JOINTS`，每臂 7 维） |
| 输入 | `/gripper/command` | `sensor_msgs/msg/JointState` | 夹爪开合，归一化 `0..1`；话题名由 `gripper_command_topic` 决定，默认 `/lite_move_controller/gripper_command` |
| 服务 | `/gripper/set_opening` | `move_msgs/srv/SetGripperOpening` | 按每指位移（米）设置夹爪开合 |
| 状态输入 | `/joint_states` | `sensor_msgs/msg/JointState` | 关节实测位置 |
| 输出 | `/lite_bridge/motion_command` | `robstride_msgs/msg/MotionCommand` | 下发给桥的 MIT/CSP 命令 |
| 状态输出 | `/lite_move_controller/status` | `move_msgs/msg/MoveStatus` | 状态机（`IDLE/STANDBY/RUNNING/DWELL/FAULT`…） |
| 服务 | `/lite_move_controller/enable` | `std_srvs/srv/Trigger` | 使能（进入可跟踪状态） |
| 服务 | `/lite_move_controller/disable` | `std_srvs/srv/Trigger` | 停止运动并回到保持 |
| 服务 | `/lite_move_controller/get_status` | `move_msgs/srv/GetMoveStatus` | 查询状态详情 |
| 服务 | `/lite_move_controller/ik_query` | `move_msgs/srv/QueryIk` | 单点位姿可达性预查（不动机器人） |

### 4. 安全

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

### 安装

```bash
cd <工作区>
chmod +x tools/install-dsh.sh
./tools/install-dsh.sh                     # 系统级，需要 sudo（推荐）
```

脚本依次做：装 apt 依赖（`curl` / `ca-certificates` / `gnupg` / `build-essential` /
`python3` / `bubblewrap`）→ 准备 Node ≥ 24.9（系统级走 NodeSource，用户级走官方 tarball）→
`npm install -g @deepseek-ai/dsh` → 验证 `dsh --version` 和 `--help` → **把随包的标定/抓取
两个 skill（`lite_ws/.dsh/skills/`）复制到 `<仓库根>/lite_ws/.dsh/skills/`**（DSH 的项目级 skill 目录）。
想顺带做一次 Web 冒烟测试，加 `--verify-web`。

skill 随包分发，**不需要联网克隆**，也不要求 gh 登录；不想装 skill 就加 `--no-skills`，
想换目录用 `--skills-dir DIR`。

### 打开

```bash
dsh web
```

默认监听 `127.0.0.1:3080` 并自动打开浏览器；不想自动打开用 `dsh web --no-open`。

### 首次添加 API Key

第一次打开会要求填 Key，**联系现场工作人员获取**。填在界面的 Models 页即可，也可以：

```bash
export DEEPSEEK_API_KEY=sk-...
```

Key 只保存在 `~/.dsh/` 下（权限 600），**不要提交到仓库，也不要随交付包分发**；换机器需要重新填。


