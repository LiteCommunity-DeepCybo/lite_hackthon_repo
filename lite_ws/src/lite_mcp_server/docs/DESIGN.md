# `service_as_policy` 设计说明

## 1. 目标

给 agent 一个**低频、可解释、安全**的运动接口，同时让下游运控看到的是它要求的
**高频、流式、带超时**的目标流。

两条硬约束来自下游（`Lite_move_controller`）：

* `MoveTarget.timeout_ms` 默认 60 ms，`target_timeout_ms` 上限 200 ms：断流就进 DWELL；
* 目标必须是单位四元数、`frame_id` 与配置一致、每帧全臂覆盖。

## 2. 分层（ROS 2 节点形态）

```
node.py           MotionServerNode（可 ros2 launch）
   ├─ 30 Hz timer ──► runtime.tick()（非阻塞）
   ├─ MCP HTTP 线程 ──► mcp_server.build_server(runtime)（FastMCP + Bearer 中间件）
   ├─ /lite_mcp/status（2 Hz JSON）+ /lite_mcp/enable|stop
   └─ MoveItPlanner（/move_action，plan_only，future 回调）
        │
tools.py          框架无关工具：参数校验 → session；异常 → {"ok": false, "reason"}
runtime.py        AgentRuntime：ControlLoop + SourceArbiter（POLICY=位姿槽 / TELEOP=关节槽）
                  └─ MoveControllerSink（抽象层 integrations，负责契约/超时/双通道）
session.py        MotionSession：轨迹状态机 + 异步规划结果接入
plans.py          三条轨迹（关节线性 / 位姿线性+slerp / 关节三次多项式路径）
planner_service.py 异步规划协议（request/cancel/poll）+ Scripted/InProcess 实现
moveit_planner.py  MoveGroup action 客户端（rclpy；plan_only；回调链）
ros_io.py         ROS 参数、话题、TF、状态缓存
```

**为什么用抽象层**：`ActionSource`/`ActionPacket`/`CommandSink`/`ControlLoop` 已经定义了
"一拍一个动作、跨进程不传时刻、记录生效值、下游权威反馈"这些语义；本服务只负责
"agent 指令 → 每拍一小步"，不重复实现下发契约。

## 2a. 异步规划（③ 为什么不阻塞）

```
tools.move_pose_global ──► session.move_pose_global
                              ├─ 取消上一个 pending plan，登记 request_id
                              └─ planner_service.request(...)   # 立即返回
30 Hz tick ──► session.poll_plan(now)
                 ├─ planner.poll() （MoveItPlanner 里是 deque，回调线程写入）
                 ├─ request_id 与 pending 不一致 → 丢弃（过期结果）
                 ├─ 失败/超时 → last_plan_error，agent 从 get_status 看到
                 └─ 成功 → waypoints(14) + 夹爪列 → JointCubicPathPlan → 开始下发
```

超时由 session 侧计时（`plan_timeout_s`），到点 `cancel()`，不依赖 action 自己返回。

## 2b. 三条接口

| 接口 | 轨迹 | 时长 | 输出 | 硬边界 |
|---|---|---|---|---|
| ① `move_joints_linear` | 关节空间线性 | `max(Δq)/v_joint` | 16 维关节 | `max_duration_s` |
| ② `move_pose_linear` | 位置线性 + 姿态 slerp | `max(Δp/v_lin, Δθ/v_ang)` | 14 维位姿 | 位移 ≤ 0.15 m、转角 ≤ 0.6 rad、`max_duration_s` |
| ③ `move_pose_global` | IK + RRT 路径，三次多项式时间缩放 | 路径弦长 / 速度 | 16 维关节 | `max_duration_s`、规划失败即拒绝 |

**③ 的三次多项式**：路径按关节空间弦长参数化 `u_i`，时间上用
`s(t) = 3t² − 2t³`（起止速度为零、C¹ 连续），再在 `u(s)` 对应的相邻 waypoint 之间线性插值。
这样 waypoint 之间不会停顿，起止又缓入缓出；比"逐段三次、每段起停"更平滑。

**③ 的规划后端**：独立进程的 `move_group`（`/move_action`，`planning_options.plan_only=true`）。
只规划**单臂 group**（SRDF 只有 `left_arm`/`right_arm`），另一臂用实测关节值补齐；
从 `planned_trajectory.joint_trajectory` 取 waypoints，**不用** MoveIt 的 `time_from_start`，
而是按我们的限速用三次多项式重定时。

进程内 `ClassicRRTPlanner` 仍保留，但只作为 `InProcessPlanner` 用于测试/无 MoveIt 联调，
真机默认走 MoveIt；规划失败直接拒绝（不静默回退）。

## 3. 状态机

```
        arm(confirm=true)                move_to_pose / move_joints
IDLE ───────────────────► ARMED ─────────────────────────────────► STREAMING
  ▲                         │                                        │
  │      disarm/stop        │  expires_s 到点                          │ 到位后持续重发
  └─────────────────────────┴────────────────────────────────────────┘
```

* **IDLE**：`poll()` 返回 `None`，控制环每拍 `sink.hold()`（运控自行保持）。
* **ARMED**：接受目标；没目标时同样不发。
* **STREAMING**：每拍 `ramp` 推进一小步；到位后**继续按 30 Hz 重发**当前目标，
  这是"不让下游超时"的关键。
* `stop()` → 回到 IDLE 且 `armed=False`；`hold()` 只冻结目标，不改 arm 状态。

## 4. 两种模式与仲裁槽

| 模式 | 维度 | 下游 topic | 仲裁槽 |
|---|---|---|---|
| `pose` | 14（双臂 x,y,z,q） | `/lite_move_controller/task_target` | `POLICY` |
| `joints` | 16（左臂7→右臂7→左爪→右爪） | `/lite_move_controller/joint_target` | `TELEOP` |

仲裁器原本用于"策略 vs 遥操"；这里把两个槽当作"两条可选通道"用。之所以不改抽象层：
两槽足以覆盖本服务，真正的第三方来源（`call_policy_tools` 拉起的策略）应当替换
**槽里的 source**，而不是在服务层再开一条写者。

`AgentRuntime` 启动时用 `sink.accepts()` 探测哪条通道真的接了；只注册可用模式，
`capabilities()` 会如实报告 `available_modes`。

## 5. 单位与契约

* 位姿：米 + 单位四元数（`xyzw`，容差 1e-3，与运控 `MoveTarget` 校验一致）；
* 关节：臂 `rad`、夹爪 **米**（URDF 行程 0~0.047），顺序固定；
* 夹爪在位姿模式下通过 `ActionPacket.meta["gripper"]` 携带，`MoveControllerSink`
  会校验 `joint_mode=arms_grippers`，否则拒绝整帧（不静默丢）。

## 6. 失败语义

| 情况 | 行为 | 原因 |
|---|---|---|
| 未 arm | 拒绝，reason 提示先 `arm(confirm=true)` | 防止 agent 静默动机器人 |
| 缺反馈通道（关节/位姿） | 拒绝 arm | 无法平滑起步 |
| ② 位姿位移/转角超限 | 拒绝，提示改用 ③ | 位姿直通依赖下游 IK，远端无路径规划 |
| ③ 未配置规划服务 | 拒绝，提示改用 ② | 不在服务层假装能规划 |
| ③ 规划失败/超时 | 请求已受理但 `last_plan_error` 有原因，轨迹不启动 | 异步失败必须可观察 |
| 规划期间来了新命令 | 取消旧请求，旧结果晚到即丢弃 | 避免"旧规划落到新目标上" |
| 轨迹预计超 `max_duration_s` | 拒绝，提示分段或提高限速 | 防止 agent 让机器人跑很久没人管 |
| 目标过期 | 冻结在当前值，`counters.expired+1` | agent 可能已经"忘了"这件事 |
| 下游 FAULT/被抢占 | `ControlLoop` 当拍落 HOLD（抽象层行为） | 权威在下游 |
| 单拍异常 | 线程捕获并继续 | 30 Hz 流不能因一次异常断掉 |

## 6b. 部署形态与鉴权

* 包形态：ament_python（`package.xml` + `setup.py` + `launch/` + `config/`），`motion_server` 单节点；
* tick 用 `node.create_timer(1/rate_hz)`（executor 线程），tick 内不做任何阻塞调用；
* MCP：Streamable HTTP（`app.streamable_http_app()`）在独立线程跑，纯 ASGI 中间件校验
  `Authorization: Bearer`；非 loopback 且无 token → 启动即拒绝；
* 话题名走 ROS 参数（默认绝对名），支持 launch 参数与 remap；`/joint_states` 14/16 维都接受。

## 6c. 本体状态查询（只读）

```
ros_io.JointStateBuffer ──┐
                          ├─► RosStateProvider ──► tools.get_joint_state / get_gripper_state
ros_io.PoseTracker ───────┘                    └─► tools.get_ee_state
   （每 tick 读一次 TF，保留 8 帧历史，用相邻两帧差分算 twist）
```

* 纯逻辑在 `state.py`（`JointStateSnapshot` / `EeStateSnapshot` / `twist_from_poses` / `gripper_report`），
  不依赖 rclpy，便于单测；
* 关节速度/力可能缺失（广播端只发位置），字段按关节为 `null`，不伪造；
* 末端速度是**差分估计**（`velocity_estimated: true`），四元数差分走最短弧；
* 所有状态工具返回 `age_s`，且**从不等新数据**；agent 需自行判断新鲜度；
* 工具 docstring 全部英文（用途 / 局限 / 使用倾向），FastMCP 直接把它作为模型可见描述。

## 7. 未决项

1. **`/joint_states` 只有 14 个臂关节**：16 维观测（训练用）应由谁发布仍未定；
   本服务在 14 维时用最近一次夹爪指令补齐，仅够"能动"，不足以训练对齐。
   （`joint_states_topic` 可参数化，先指向含夹爪那一路即可。）
2. **enable 流程**：目前假定操作员已 `ros2 service call /lite_move_controller/enable`；
   是否把 enable/clear_fault 也做成工具（需要额外权限模型）待定。
3. **MCP SDK 版本（已验证）**：本机装的是 mcp 2.3.0（v2 把 `FastMCP` 改名为
   `MCPServer`）。已加 `mcp_compat.build_app()` 同时兼容 v1/v2，传输仍由我们自己的
   uvicorn + Bearer 中间件负责；`tests/test_mcp_http_e2e.py` 实测"无 token→401、
   有 token→非 401"。真机若用 v1/v2 任一侧，无需改业务代码。
4. **③ 回零/预摆位**：`vr_teleop` 的分段回零路线尚未搬进来；agent 侧想要
   "先回 home 再执行"需要一个受限的 `run_posture(name)` 工具。
5. **多 agent 并发**：单写者靠"只有本服务发"保证；若同机跑第二个 agent，
   需要抽象的仲裁器扩展第三个槽（或一个显式的 lease）。
