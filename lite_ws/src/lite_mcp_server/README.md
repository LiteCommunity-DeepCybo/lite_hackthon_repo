# lite_mcp_server

**给 agent 用的运动服务**：一个常驻 ROS 2 节点，对外只说 MCP（Streamable HTTP + Bearer Token）。
它把 agent 的**稀疏、事件式指令**（"去这个位姿"/"拉起这个策略"）变成 `lite_move_controller`
要的 **30 Hz 目标流**，并保证任何时刻**只有一个写者**在下发。

> 使用方法（怎么连、每个工具的入参/返回/局限/倾向、典型配方、排障表）见 **[`docs/mcp_usage.md`](docs/mcp_usage.md)**。
> 本文只讲设计思路与包间关系。

## 1. 它解决的问题

LLM/agent 的动作是**离散**的：一次调用给一个目标，间隔可能是几百毫秒到几秒；
运控要的是**连续**流：30 Hz、每帧都有目标、超过 60 ms 没新帧就进 DWELL。
把这两头直接对接会出两类错误——要么运控反复超时抖动，要么 agent 被迫自己写实时循环。

所以本节点的存在理由只有一条：**在两者之间放一个可常驻、可被审核、可被多个来源切换的适配层**。
它自己不做智能：不规划任务、不猜意图、不兜底安全，只做"指令 → 轨迹 → 定时下发"与"谁在产指令"的选择。

```
agent ──MCP(HTTP, Bearer)──► motion_server (ROS 2 节点, 常驻)
                               ├─ 30 Hz timer → ControlLoop → MoveControllerSink
                               │      ├─ /lite_move_controller/task_target  (位姿 14 维)
                               │      └─ /lite_move_controller/joint_target (关节 16 维)
                               ├─ MoveGroup action(plan_only) ──► move_group（独立进程）
                               ├─ 策略子进程（openpi serve_policy）──websocket──► 推理
                               ├─ /lite_mcp/status(JSON) + /lite_mcp/enable|stop
                               └─ 订阅 /joint_states、/lite_move_controller/status、TF
```

## 2. 设计决策

**① 用节点内的定时器，不用回调驱动。**
`create_timer(1/30)` 每拍只做非阻塞工作：取一拍动作 → 下发 → 记录。
网络、规划、TF 查询**都不在 tick 里等**（MoveGroup 走 action future 回调入队，
规划结果在后续 tick 里取）。tick 里抛异常只记日志，不能杀掉 30 Hz 流。

**② 三条接口，而不是一条万能接口。**
关节直通（线性插值）、位姿直通（线性 + slerp，限小范围）、位姿全局（MoveIt 规划 + 关节重定时）。
三条都收敛到"关节或位姿的目标流"，但**代价与适用范围不同**：位姿直通便宜但必须靠近，
全局位姿要等规划但能避障。让 agent 显式选择，比让服务器偷偷降级更可预测。

**③' 规划后端要么真的在，要么明说不在。**（issue #21）
`enable_moveit_planner=true` 只代表"建了客户端"，不代表 `/move_action` 可发现。所以
`MoveItPlanner.availability()` 用 action 图实时探测，`capabilities.planning.state` 如实上报
（`ready|starting|unavailable`），后端不在时 `pose_global` **不列在** `interfaces` 里、
③ 调用**同步**返回 `ok:false`。受理之后的失败仍走异步 `last_plan_error`，并用
`last_plan_error_kind` 区分 `planning|timeout|bad_result`——"算不出来"与"根本没算"不再混为一谈。

**③'' 规划可由 MCP 拉起，但永远是独立进程，且必须按「进程组」拥有。**
（2026-12-02 S100 真机复现）``ros2 launch`` 被杀后 **不会** 带走它拉起的 ``move_group``：
只 ``terminate()`` 直接子进程会留下一个 ppid=1 的孤儿，继续占着 ``/move_action``，而
supervisor 以为自己还在管它。所以拉起用 ``start_new_session=True``（独立进程组），
停止用 ``killpg`` 全组收掉；不看 ``PR_SET_PDEATHSIG``（它绑定的是 fork 的那个**线程**）。
另外加了 1 Hz 看门狗：``supervise()`` 不阻塞地复探存活、崩溃按 ``restart_max`` 重启，
``ensure_running()`` 返回缓存的 ``ready`` 前必须复探。

**③'' 规划可由 MCP 拉起，但永远是独立进程。**
`move_group` 是 C++ 节点，塞不进 rclpy 进程，所以"自动拉起"= 起一个子进程并监督它：
方案 A 由 `motion_server.launch.py` 的 `planner:=moveit` 一起拉起（默认），方案 B 由节点按
`planner_autostart:=true` 自己 spawn（PDEATHSIG 不死留孤儿、先探测不重复拉起、退避重启封顶）。
两种都靠同一个 `availability()` 门控，不存在"启动中说可用"的窗口。

**④ 规划异步、失败不伪装成调用错误。**
`move_pose_global` 立刻返回 `planning`，规划期间的旧轨迹**冻结**（机器人保持不动，不会继续走），
超时/无解/被新目标取消都写进 `last_plan_error`，迟到结果按 `request_id` 丢弃。
理由：规划要秒级，MCP 调用要亚秒级；把二者绑在一起会让 agent 卡在单次工具调用里。

**④ 工具不抛异常，拒绝也要可行动。**
统一 `{"ok": false, "reason": "..."}`，`reason` 是给模型读的英文句子（说清"为什么 + 下一步"）。
协议层永远是成功，业务失败靠内容表达——这样 agent 能自我纠正，而不是看到堆栈后重启。

**⑤ 工具描述即契约。**
每个注册工具的 docstring 就是模型看到的描述，强制三段：**用途 / 局限 / 使用倾向**，
且必须是英文 ASCII（中文只留在注释）。`tests/test_tool_descriptions.py` 用 AST 守这条，
缺一段、混中文、太短都会失败——文档漂移在这里是测试失败，不是 review 意见。

**⑥ 服务端只平滑，不兜底安全。**
限幅、关节限位、急停属于运控层（`limit_guard` + 四道闸）与物理急停；
本节点只做插值、速度上限、时长/过期冻结，以及在缺反馈时**拒绝起步**。
唯一的自设闸是 `arm(confirm=true)`：它不保证安全，只是确保"人确认过"。

**⑦ 单写者 + 运行期换源。**
agent 指令、策略动作、遥操源都实现抽象层的 `ActionSource`，由 `SourceArbiter` 选路。
"策略接管"不是多开一个 publisher，而是**换掉同一个槽位里的源**（切换时先落 HOLD）。
下游永远只看到一个 30 Hz 流，两个来源不会打架。

**⑧ 策略只能按白名单拉起。**
`launch_policy` 只能执行注册表拼出的 argv，agent 给不了任意命令或任意 checkpoint 路径；
没有注册表的部署根本不注册这组工具。否则"能拉进程的 MCP"等于远程 shell。

**⑨ 夹爪是"斜坡 + 自停"，不是位置阶跃。**
运控层对夹爪用位置阻抗（`gripper_kp=20 N/m`、力矩上限 0.25 N·m）：把 0→47 mm 塞进一帧，
它会按"误差 47 mm"猛压，接触冲击全落在结构上（issue #4）。所以 MCP 自己走限速斜坡
（速度/加速度双限），并以"指令领先实测的滞后持续增长"作为接触判据（机械事实，不是力矩尖峰），命中即把指令退回实测值，
接触模式只留亚毫米预载。下行用运控层既有的 `/gripper/command`（归一化），
`MoveTarget.gripper` 那条路径运控层并未消费。

**⑩ 深度走"服务触发"，不走话题订阅。**
D435i 的点云约 5 MB/帧，30 Hz 就是 ~150 MB/s；agent 需要的是"决策那一刻的一张"。所以视觉侧
提供一次性服务（收到请求才临时订阅、取一帧、立刻取消），本节点只在工具调用时触发。
这也让"头部是 usb_cam"的部署完全不受影响：工具照样注册，只返回一段可行动的报错文字。

**⑪ 图像在服务端缩放，且有沙箱。**
1280×720 直接内联，多数客户端会折算成 1.5k+ token，三路轮询很快吃满上下文；所以默认**原样 720p**
（`max_width=1280`，不缩放）但按 `quality=75` 重编码，需要省上下文时调用方显式传 640，需要度量精度时
传 `max_width=0` + `quality=95`。写盘只允许落在 `camera_save_dir`（默认系统临时目录），
不让"取图工具"变成任意文件写入。

**⑫ 子任务描述是请求态，不是启动态。**
openpi 把指令放在观测里（`obs["prompt"]`），所以 prompt 由工具随时下发、下一动作块生效，
换子任务不需要重启服务。

## 2.5 运行依赖（必读）

**本仓库的正常运行依赖 MoveIt 仓库 `lite_moveit2`。** 语义分三档，部署前请对照：

| 依赖 | 缺了会怎样 | 补齐方式 |
|---|---|---|
| `lite_moveit2`（SRDF / joint_limits / kinematics / ompl 配置 + `launch/move_group.launch.py`） | ③ 全局位姿规划不可用；`planner:=moveit` 的 launch 直接报错（不静默降级） | 构建该包：`colcon build --packages-select lite_moveit2` |
| `moveit_ros_move_group`（`move_group` 可执行） | 没有 `/move_action`，③ 同步返回 `planner_unavailable`（①② 不受影响） | `sudo apt install ros-jazzy-moveit`（至少 `ros-jazzy-moveit-ros-move-group`） |
| `move_msgs` + `lite_move_controller` | ①②③ 都发不出去（没有任何合法下发通道） | 构建运控包并 `enable` |

`lite_mcp_server` 自己**不 vendor、不复制** MoveIt：它只是 `/move_action` 的 action 客户端，
`move_group` 永远是独立进程（C++ 节点，进不了 rclpy 进程）。"自动拉起"只是把该进程的
生命周期接管过来（launch 的 `planner:=moveit` 或节点的 `planner_autostart:=true`）。

## 3. 与其它包的关系

依赖是**单向**的：本节点依赖别人提供的接口/消息，别人不依赖本节点。

| 包 / 组件 | 它是什么 | 本节点怎么用它 | 边界（我们不做什么） |
|---|---|---|---|
| `lite_move_controller` | 运控层：真正的限幅、IK、四道闸、急停 | 往 `task_target` / `joint_target` 发 `MoveTargetArray`；订阅其 `status`（`MoveStatus`）做反馈 | 不装/不管运控；不重复它的限幅与安全判断 |
| `lite_moveit2`（**运行依赖**） | 独立进程的规划服务：SRDF/kinematics/ompl 配置 + `launch/move_group.launch.py` | action 客户端 `/move_action`（`plan_only=true`），用它的 SRDF 单臂 group；可选由 launch 或节点自拉起 | 不 vendor、不复制它的仓库；不塞碰撞场景 |
| `lite_vision_ros2` | 视觉：单帧服务（`lite_frame_service` 腕部 V4L2 MJPEG + `lite_realsense` 头部） | 彩色：按需调 `/lite_vision/frame/capture` 抓一帧（**不订阅话题、不做持续推流**），`/lite_vision/cameras` 报可用性；深度：调 `/lite_vision/{depth,points}/capture` | 不启停相机、不做标定、不解码/编码（节点给原生 JPEG）；取帧与反投影都在视觉仓库完成 |
| `lite_abstract_policy_source`（`dcpolicy`） | 策略层抽象：`ActionSource` / `CommandSink` / `ControlLoop` / `SourceArbiter` / conformance；`integrations/` 里有 `MoveControllerSink`、lite schema/limits 与 openpi 编解码 | 运行时、下沉、契约全部来自它；本仓库只写"lite 部署"的装配与工具面 | 不在本仓库定义/修改契约；不写具体策略实现 |
| openpi（`serve_policy.py` 那份 fork） | 策略推理服务：websocket + msgpack，`/healthz`，观测里带 `prompt` | ② 按白名单拉起子进程并探活；动作块经 `PolicyActionSource` 进同一条 `ControlLoop` | 不复制它的训练/推理代码；不 import 它的包 |
| 遥操源（Aruco / VR 两个仓库的 `refactor/abc-policy-source` 分支） | 位姿来源，实现同一个 `ActionSource` | 概念上与本节点并列：谁接管通道由仲裁器决定 | 不感知它们的存在（它们也不需要本节点） |
| RoboDriver / 数据集侧 | 采集与训练回路 | 无直接依赖 | - |
| MCP SDK（`mcp>=1.8`） | 协议实现 | `mcp_compat` 同时兼容 v1 `FastMCP` 与 v2 `MCPServer` | 不锁定单一 SDK 大版本 |

分层（谁定义什么）：

```
dcpolicy（抽象层）:  ActionSource / CommandSink / ControlLoop / SourceArbiter / schema / conformance
      ▲                                   ▲
      │ 实现                               │ 实现
integrations（抽象层内的 lite 适配）   本仓库的工具面与装配
      │                                   │
      ▼                                   ▼
lite_move_controller（真机运控）      motion_server（本节点）──MCP──► agent
```

## 4. 模块

| 目录 / 文件 | 作用 |
|---|---|
| `service_as_policy/mcp_server.py` | MCP 描述层：注册工具 + 参数签名 + 模型可见的英文 docstring |
| `service_as_policy/tools.py` | 13 个运动/状态工具的实现与守卫（不抛异常） |
| `service_as_policy/session.py` / `plans.py` | 会话状态机（arm/stop/hold/expires）与三条轨迹曲线 |
| `service_as_policy/moveit_planner.py` | MoveGroup action `plan_only`，future 回调入队，单臂合并成 14 维；`availability()` 实时探测 |
| `service_as_policy/planner_supervisor.py` | 可选自拉起 move_group：外部接管 / spawn（独立进程组）/ killpg 收尾 / 1 Hz 监督与重启封顶 |
| `service_as_policy/runtime.py` / `sources.py` | 30 Hz `ControlLoop` + `SourceArbiter` + `MoveControllerSink` 的装配；agent 侧两个源 |
| `service_as_policy/ros_io.py` | 参数、`JointStateBuffer`、`StatusBuffer`、`PoseTracker`(TF)、状态快照 |
| `service_as_policy/{mcp_http,mcp_compat}.py` | Streamable HTTP + Bearer（常量时间比较，非 loopback 必须带 token）、SDK 兼容 |
| `service_as_policy/node.py` | 节点装配：订阅/发布、30 Hz 定时器、`/lite_mcp/*`、MCP 线程 |
| `service_as_policy/gripper.py` | 夹爪限速斜坡 + 接触/卡死/力矩守护（纯逻辑，无 ROS） |
| `service_as_policy/frames.py` / `frame_ros.py` / `images.py` | 单帧服务客户端（名字解析/错误归一/describe 缓存）+ 非阻塞 ROS 传输 + 旋转/缩放/重编码 |
| `call_policy_tools/` | ② 策略组：白名单注册表、进程管理、探活、`PolicyActionSource`、prompt 通道（装配见其 README） |
| `docs/` | **使用文档**（工具参考 / 调用方法 / 配方 / 排障） |
| `config/`、`launch/` | 默认参数与 launch |

## 5. 快速开始

```bash
pip install "git+https://github.com/TeamLite-DeepCybo/lite_abstract_policy_source@main"
pip install "mcp>=1.8" "uvicorn>=0.30"      # 受 PEP 668 保护时用 venv 或 --user --break-system-packages

colcon build --packages-select lite_mcp_server && source install/setup.bash

# 前置：运控（规划器由下面的 launch 一并拉起，或自己起 move_group）
ros2 launch lite_move_controller move_controller.launch.py joint_mode:=arms_grippers
ros2 service call /lite_move_controller/enable std_srvs/srv/Trigger "{}"

# MCP 运动服务（默认 planner:=moveit，会同时拉起 lite_moveit2 的 move_group）
ros2 launch lite_mcp_server motion_server.launch.py
#   只要 ①②：planner:=none enable_moveit_planner:=false
#   让节点自己拉起规划：-p planner_autostart:=true
# 跨机：-p mcp_host:=0.0.0.0 -p mcp_port:=8765 + token（参数或 MCP_AUTH_TOKEN）

# 头部换成 RealSense D435i（可选）：驱动 + 一次性深度/点云服务
colcon build --packages-select lite_vision_interfaces lite_realsense   # 在视觉仓库里
ros2 launch lite_realsense realsense_head.launch.py
ros2 run lite_mcp_server motion_server --ros-args -p head_camera:=realsense

# ② 策略管理（可选）
ros2 run lite_mcp_server motion_server --ros-args \
  -p policy_registry_file:=$HOME/.dsh-ros2/policies.yaml -p policy_log_dir:=/tmp/policy_logs
```

参数全表见 [`docs/mcp_usage.md`](docs/mcp_usage.md) 与 `config/motion_server.yaml`。

## 6. 文档

| 文档 | 内容 |
|---|---|
| [`docs/hackathon_guide.md`](docs/hackathon_guide.md) | **给黑客松同学的入门指南**：架构速览、连接、24 个工具速查、配方、礼仪、选题 |
| [`docs/mcp_usage.md`](docs/mcp_usage.md) | 连接/鉴权/调用方式、24 个工具的参数·返回·局限·倾向、实现落点、配方、排障 |
| [`call_policy_tools/README.md`](call_policy_tools/README.md) | ② 的装配：feed 的两半、prompt 通道时序 |
| [`config/policy_registry.example.yaml`](config/policy_registry.example.yaml) | 策略白名单示例 |

## 7. 安全语义（摘要）

1. **不 arm 不动**：`arm(confirm=true)` 或 `/lite_mcp/enable`；缺关节/末端反馈直接拒绝。
2. **只平滑不兜底**：限幅、限位、急停仍在运控层与物理急停。
3. **有界**：② 限小范围；全部受 `max_duration_s`；`expires_s` 到点冻结并计数。
4. **不阻塞**：所有网络/规划调用都不在 tick 里等。
5. **单写者**：同一时刻只有一个源在同一条通道上。

## 8. 测试

```bash
python -m pytest        # 纯逻辑：插值/规划服务/状态机/契约套件/工具/HTTP 鉴权/ROS 配置
```

不需要 ROS。装了 `mcp` 与 `uvicorn` 后额外跑真实 HTTP 用例（工具注册齐全、
无 token→401 / 有 token→可访问）；`tests/test_tool_descriptions.py` 守工具描述的三段式与英文；
`tests/test_policy_*.py` 覆盖 ② 的白名单、进程状态、prompt 通道与"策略占用时 ① 必须拒绝"。

## 9. 视觉定位服务（`physbrain_mcp`，独立进程）

同一个仓库里还带一个**不依赖 ROS** 的 MCP 服务：把 PhysBrain 1.5 的视觉能力收成
"指出某个对象在图像中的位置"这一个工具，供 agent 在动之前先看。

与本仓主线的分工：**运动走 `motion_server`，定位走 `physbrain_mcp`**。
两者并列、无代码依赖，靠共享图像文件衔接
（`get_camera_image(save_path=...)` 存盘 → `pb_locate(image_path=...)` 读取）。

```bash
python -m physbrain_mcp -c config/physbrain.yaml          # 默认 127.0.0.1:8800，端点 /mcp
python -m physbrain_mcp -c config/physbrain.yaml --print-config
python bench/physbrain_make_synthetic.py                  # 生成合成测试图（真值已知）
```

* 使用指南：[`docs/physbrain_guide.md`](docs/physbrain_guide.md)
* 弱能力边界（预研）：[`docs/physbrain_boundaries.md`](docs/physbrain_boundaries.md)
* 实现与取舍：[`physbrain_mcp/README.md`](physbrain_mcp/README.md)

工具面刻意只有两个：`pb_capabilities`、`pb_locate`。描述/框选/规划在同一模型上输出
质量参差，不进入主线；它们以 `PHYSBRAIN_PRESTUDY=1` 开关的形式存在并有量化边界。

测试不依赖抽象层（`dcpolicy`），可单独跑：

```bash
python -m pytest --noconftest -q tests/test_physbrain_*.py
```
