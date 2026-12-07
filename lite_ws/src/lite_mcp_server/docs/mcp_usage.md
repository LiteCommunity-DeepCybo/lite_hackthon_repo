# MCP 使用文档

面向调用方（agent / 脚本 / HMI）：**怎么连、每个工具怎么调、参数与返回、局限与选择倾向、以及实现落在哪**。
设计思路与包间关系见根 [`README.md`](../README.md)。

约定：单位一律 SI（关节 rad、夹爪与位移 m、四元数 `x y z w` 且已归一化）；
16 维关节顺序 = 左臂 7 → 右臂 7 → 左爪 → 右爪；所有工具**返回 JSON、从不抛异常**。

---

## 0. 前置条件（本仓库的正常运行依赖 MoveIt 仓库）

`lite_mcp_server` 不是自包含的：**③（全局位姿规划）依赖 MoveIt 仓库 `lite_moveit2` 与
`move_group` 可执行文件**。缺它们时 ①② 照常工作，但 ③ 会同步返回 `planner_unavailable`
（不会假装可用）。

| 组件 | 作用 | 缺失后果 |
|---|---|---|
| `lite_moveit2` | SRDF / `joint_limits.yaml` / `kinematics.yaml` / ompl 配置 + `launch/move_group.launch.py` | ③ 不可用；`planner:=moveit` 的 launch 报错 |
| `moveit_ros_move_group` | 提供 `move_group` 节点（`/move_action`） | ③ 不可用（`/move_action` 不存在） |
| `move_msgs` + `lite_move_controller` | 唯一的合法下发通道 | 三条接口都发不出去 |
| `lite_vision_interfaces` + `lite_frame_service` | 单帧取图服务（`/lite_vision/frame/capture`、`/lite_vision/cameras`） | `get_camera_image` 不注册（节点 WARN 说明原因）；其余工具不受影响 |

## 0. 一页速查

| 组 | 工具 | confirm | 一句话 |
|---|---|---|---|
| 能力 | `capabilities` | - | 本节点支持哪些接口/维度/frame/限速 |
| 会话 | `arm` | ✅ | 开始接受运动指令（缺反馈直接拒） |
| 会话 | `disarm` | - | 停止接受新指令，保留会话状态 |
| 会话 | `stop` | - | 停止下发 + 取消在飞规划 + 解除 arm |
| 会话 | `hold` | - | 冻结在当前输出（保持 arm，可继续下发） |
| 状态 | `get_joint_state` | - | 关节 position/velocity/effort + `age_s` |
| 状态 | `get_ee_state` | - | 末端位姿 + 差分估计速度（TF） |
| 状态 | `get_gripper_state` | - | 夹爪开度（m 与行程占比） |
| 状态 | `get_status` | - | 一把梭：arming/轨迹进度/规划中/下游状态 |
| 相机 | `get_camera_image` | - | 取头部/左腕/右腕最新帧（内联图像 + 可选落盘） |
| 深度 | `get_depth_image` | - | 头部 RealSense 触发一帧深度（+可选点云）；非 RealSense 返回报错文字 |
| 深度 | `get_point_at_pixel` | - | 一个 RGB 像素 → 相机坐标系下的三维点（深度中值 + 置信度） |
| 运动① | `move_joints_linear` | - | 关节空间线性插值 → `joint_target` |
| 运动② | `move_pose_linear` | - | 位置线性 + 姿态 slerp → `task_target`（小范围） |
| 运动③ | `move_pose_global` | - | MoveIt 规划 + 三次多项式重定时 → `joint_target`（异步） |
| 夹爪 | `set_gripper` | - | 走到指定开度（限速斜坡 + 守护） |
| 夹爪 | `open_gripper` | - | 全开（不用记行程常量） |
| 夹爪 | `close_gripper` | - | 闭合到接触即停，留亚毫米预载 |
| 策略② | `list_policies` | - | 白名单 + 进程状态 + 当前 prompt |
| 策略② | `policy_health` | - | 探测 `http://host:port/healthz` |
| 策略② | `launch_policy` | ✅ | 按白名单拉起策略服务进程 |
| 策略② | `stop_policy` | - | 停掉本节点拉起的进程（生效中先交还通道） |
| 策略② | `set_active_policy` | ✅ | 关节通道交给策略；`name=""` 交还 agent |
| 策略② | `set_policy_prompt` | - | 下发子任务描述（openpi `obs["prompt"]`） |

需要 `confirm=true` 的三个：`arm`（让机器人接受运动）、`launch_policy`（占显存）、
`set_active_policy`（拿走关节通道）。缺省时返回 `{"ok": false, "reason": "…requires confirm=true…"}`。

---

## 1. 连接与调用

### 1.1 端点

```
http://<host>:8765/mcp        # Streamable HTTP，路径固定 /mcp
```

`mcp_host` 默认 `127.0.0.1`（只本机）；跨机访问必须同时设 `mcp_host:=0.0.0.0` 与 token，
否则节点**启动即报错**（不静默裸奔）。

### 1.2 鉴权

`Authorization: Bearer <token>`，token 来源（二者取并集）：

* ROS 参数 `mcp_auth_tokens: ["token-a", "token-b"]`；
* 环境变量 `MCP_AUTH_TOKEN`（名字可用 `mcp_token_env` 改）。

无 token 时只允许 loopback；token 为空列表 + 非 loopback = 拒绝启动。校验是常量时间比较。

### 1.3 推荐调用方式（Python）

```bash
pip install "mcp>=1.8"        # 依赖随 SDK 装好（v2 用 httpx2）
```

下面的片段在 mcp **2.x** 上验证过（`streamable_http_client` + `httpx2.AsyncClient` 带鉴权头）：

```python
import asyncio, json
import httpx2
from mcp import ClientSession
from mcp.client.streamable_http import streamable_http_client

URL   = "http://127.0.0.1:8765/mcp"
TOKEN = "token-a"

async def main():
    client = httpx2.AsyncClient(headers={"Authorization": f"Bearer {TOKEN}"}, timeout=10.0)
    async with streamable_http_client(URL, http_client=client) as streams:
        read, write = streams[0], streams[1]          # v1 还会多一个 get_session_id
        async with ClientSession(read, write) as session:
            await session.initialize()
            print([t.name for t in (await session.list_tools()).tools])

            caps = await session.call_tool("capabilities", {})
            print(json.loads(caps.content[0].text))

            await session.call_tool("arm", {"confirm": True})
            await session.call_tool("move_joints_linear",
                                    {"positions": [0.0] * 16, "speed_scale": 0.3})

asyncio.run(main())
```

mcp **1.x** 的写法差别只有两处：工厂名是 `streamablehttp_client(url, headers={...})`，
返回值解包成 `read, write, get_session_id`。`call_tool` 的返回恒为文本内容，
`json.loads(res.content[0].text)` 就是下文各工具的 JSON；业务拒绝（`ok=false`）也是**正常返回**，
不要靠异常处理业务失败。

### 1.4 HTTP 裸调（仅排障）

`POST /mcp`，必须带 `Accept: application/json, text/event-stream`；`initialize` 的响应头
`Mcp-Session-Id` 要在后续请求里回带，`tools/call` 的 body 形如
`{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"get_status","arguments":{}}}`。
401/403 表示 token 缺失或不匹配（这一条有 e2e 测试守着）。

### 1.5 返回值约定

* 成功：`{"ok": true, ...}`；拒绝：`{"ok": false, "reason": "<给模型读的一句话>"}`。
  `reason` 一律**英文、可行动**（"call set_active_policy('') to hand control back …"）。
* 运动类接口返回 `{"ok": true, "status": {...}}`，`status` 即 `get_status()` 里的 `status` 子集。
* 状态类接口带 `age_s`：**不阻塞等新数据**，超过 ~0.2 s 就应当先查话题/TF，而不是继续发指令。

### 1.6 推荐节奏

```
1. capabilities()                     # 本机支持哪些接口（cameras 空 = 没接视觉）
2. get_joint_state() / get_ee_state() # 确认反馈新鲜（age_s 小）
   get_camera_image(camera="head")    # 需要看现场时；先看 age_s 再相信画面
3. arm(confirm=true)                  # 操作员确认现场安全之后
4. move_* / set_gripper               # 一次发一个目标
5. get_status() 轮询                  # 看 plan.progress / planning / last_plan_error
6. stop() 或 disarm()                 # 结束
```

---

## 2. 工具参考

### 2.1 能力与会话

#### `capabilities()`

* **用途**：启动期自检——本节点接了哪些通道、维度、frame、限速、是否 arm、安全边界。
* **返回**：`{ok, rate_hz, available_modes, pose_frame, arms, pose_dim, joint_dim, joint_names,
  gripper_names, limits{linear_m_s,angular_rad_s,joint_rad_s,gripper_m_s,max_duration_s},
  planning{backend,state,ready,detail,checked_at}, armed, safety, state, interfaces[],
  tools[], cameras{name:{topic,available,age_s,frames,...}}}`；
  `planning.state ∈ ready|starting|unavailable|external`——**只有 ready 时** `interfaces`
  才包含 ③；`planning.detail` 是给人读的原因（例如"没有 /move_action"）。
  `cameras` 为空表示本节点没接视觉。
* **局限**：反映**启动时**配置；规划器事后挂掉仍会出现在 `interfaces` 里；不代表运控已 enable。
* **倾向**：在 `move_pose_linear` 与 `move_pose_global` 之间做选择前调一次；被拒后调一次看真实可用项。
* **实现**：`service_as_policy/tools.py::capabilities` ← `session.available_interfaces` / `limits`。

#### `arm(confirm=False)`

* **用途**：让本节点开始接受运动指令；这是**服务器自己的闸**，不是运控的 enable。
* **返回**：`{ok, status}`；缺关节反馈或末端反馈时直接拒绝（没有安全起点）。
* **局限**：运控仍需单独 `enable`（`/lite_move_controller/enable`），否则只发不动的目标；
  不做任何限幅/急停兜底。
* **倾向**：每个会话一次，放在操作员确认之后；`stop` 之后必须重新 arm。
* **实现**：`tools.arm` → `session.arm(confirm)`；`/lite_mcp/enable` 服务同源。

#### `disarm()`

* **用途**：停止接受新指令，但保留 `_last_sample` 与会话状态（下游继续按超时保持）。
* **局限**：不会主动发"停止"帧；下游靠自己的超时（60→120→250 ms 链）进 DWELL。
* **倾向**：只是想暂停指令时用它；要明确停机用 `stop`。
* **实现**：`session.disarm`（`armed=False`）。

#### `stop()`

* **用途**：停止下发 + 取消在飞规划 + `armed=False`、`stopped=True`。
* **局限**：**不是急停**，不掉扭矩、不走运控故障路径；物理急停仍是唯一硬停。
* **倾向**：任务结束、有异常、操作员要求停时立刻调。
* **实现**：`session.stop`（`_cancel_pending_plan` + 清 plan/hold）；`/lite_mcp/stop` 服务同源。

#### `hold()`

* **用途**：冻结当前输出并取消在飞规划，**保持 armed**，之后可继续下发。
* **局限**：冻结的目标会被 30 Hz 重发（机器人主动保持该位姿，不是松劲）；`stop` 之后调会因未 arm 被拒。
* **倾向**：中途要暂停、或发一条无关指令之前。
* **实现**：`session.hold`（`_hold_sample = _last_sample`）。

### 2.2 状态

#### `get_joint_state(joints=None)`

* **参数**：`joints: [str]`（可选）只取这些关节名，未知名字直接拒绝并列出可用名。
* **返回**：`{ok, age_s, stamp_s, joints{name:{position,velocity,effort}}, units{...}}`。
* **局限**：广播端没发速度/力时对应字段为 `null`（不编造）；数值是**最近一帧**，不阻塞刷新。
* **倾向**：`move_joints_linear` 之前取起点，或抓取后确认关节到位；要精确值用它，不要用末端反推。
* **实现**：`tools.get_joint_state` ← `RosStateProvider.joint_state` ← `JointStateBuffer`（`ros_io.py`）。

#### `get_ee_state(arm=None)`

* **返回**：`{ok, frame, arms{arm:{position,orientation,linear_velocity,angular_velocity,
  velocity_estimated:true, age_s}}}`。
* **局限**：来自 TF `world_root → *_gripper_tip_middle_link`；速度是相邻两帧 TF 的**差分估计**
  （量化 + 抖动敏感，别当标定过的传感器）；TF 断流就缺项或变旧。
* **倾向**：规划小范围 `move_pose_linear` 前取当前位置；`move_pose_global` 后确认真的到位。
* **实现**：`tools.get_ee_state` ← `PoseTracker`（TF2 + 8 帧历史，`ros_io.py`）。

#### `get_gripper_state()`

* **返回**：`{ok, travel_m:0.047, grippers{arm:{opening_m,opening_fraction}}, command{arm:{mode,phase,target_m,commanded_m,contact_m,held,aborted}}, gap_m{arm}}`。
* **局限**：需要广播夹爪关节（16 维模式），14 维模式下为 `null`；占比按 URDF 行程 0.047 m 算，
  换硬件要重标；**开度不是夹持力**。
* **倾向**：接近前确认张开、闭合后确认闭合；`command[arm].phase` 告诉你斜坡还在走
  （`moving`）、已接触（`contact`）、到位（`done`）还是被守护中止（`aborted`，原因在 `aborted` 字段）。
* **实现**：`tools.get_gripper_state` → `state.gripper_report`（`GRIPPER_TRAVEL_M = 0.047`）。

#### `get_status()`

* **返回**：`{ok, status{armed, stopped, mode, pose_frame, interfaces, limits,
  plan{…,elapsed_s,progress,remaining_s,expires_in_s}, planning{request_id,arm,elapsed_s,timeout_s},
  planner{backend,state,detail,ready,error_kind,supervisor{state,pid,pgid,restarts,attempts,log_path}},
  last_plan_error, last_plan_error_kind,
  current_pose, gripper_m, counters{…,plan_failures,space_switch_skips,tick_errors}, downstream{available,…},
  runtime{running,rate_hz,available_modes,mode_slot,loop}, last_tick{dropped,warnings,obs_age}}}`。
* **局限**：采样自最近一拍，最多滞后一个控制周期；`downstream` 只在收到 `MoveStatus` 时才有内容。
* **倾向**：发完指令确认"真的开始了"并看进度；被拒或规划失败后读 `last_plan_error`。
* **实现**：`tools.get_status` → `runtime.status()` = `session.status()` + 下游反馈 + 循环统计。

### 2.3 运动：三条接口

共同语义：一次只保留**一个**目标（新指令取消旧轨迹/在飞规划）；速度只能**变慢**
（`speed_scale ∈ [0.05, 1.0]`）；`max_duration_s=30` 封顶；`expires_s` 到点冻结并计 `expired`。
到位后仍按 30 Hz 重发最后一个目标（否则下游 60 ms 超时会 DWELL）。

#### `move_joints_linear(positions|named, speed_scale=1.0, duration_s=None, expires_s=None)`

* **用途**：接口①，关节空间等速线性插值，直发运控关节入口；最常用的一条。
* **参数**：`positions` 16 个数（rad / m）；或 `named` **局部**映射——没给的维度按**当前实测关节**
  补齐（因此需要 `/joint_states`；拿不到反馈时会明确拒绝并让你改用 `positions`）；
  `duration_s` 是最短时长（服务器不会超过自己的限速）。
* **返回**：`{ok, status}`。
* **局限**：无碰撞/无 IK 推理，关节限位由运控层兜底，被拒只会在运控层看到；
  大范围但有障碍时应该用 ③。
* **倾向**：任务本来就以关节值描述（预位、收回、回已知姿态）。
* **实现**：`tools` → `session.move_joints_linear`（`JointLinearPlan`）→ `AgentJointSource`
  → `MoveControllerSink` → `/lite_move_controller/joint_target`。

#### `move_pose_linear(arm, x,y,z, qx,qy,qz,qw, speed_scale=1.0, duration_s=None, expires_s=None)`

* **用途**：接口②，位置线性 + 姿态 slerp，直发运控位姿入口，由运控自己做 IK。
* **局限**：目标离当前末端超过 **0.15 m / 0.60 rad** 会被拒（没有路径规划，大跳可能不可达或扫过障碍）；
  路径在笛卡尔空间是直线；不可达时表现为运控残差/走不到位。
* **倾向**：几厘米/几度的精细调整、伺服到物体、小幅退让与接近偏移。更大的动作用 ③。
* **实现**：`session.move_pose_linear`（`PoseLinearPlan`）→ `AgentPoseSource`
  → `MoveControllerSink` → `/lite_move_controller/task_target`（夹爪值随 `meta.gripper` 一起走）。

#### `move_pose_global(arm, x,y,z, qx,qy,qz,qw, speed_scale=1.0, duration_s=None, expires_s=None)`

* **用途**：接口③，**异步**：向 `move_group` 发 MoveGroup action（`plan_only=true`），
  拿回 waypoints 后用**关节空间三次多项式**重定时（不用 MoveIt 的 `time_from_start`），
  因此与 ①② 共用同一套限速，并经关节通道下发。
* **返回**：立刻 `{ok, status}`；后端不可用时**同步返回** `{ok:false, reason:"planner_unavailable: …", planner:{state,detail}}`。
  受理后如果 **1 s 内 goal 没被 move_group 受理**（服务端已死、动作图还滞后），会立刻失败并在
  `last_plan_error` 说明「未在 1.0 s 内受理 goal」，不会让你等满 `plan_timeout_s` 再看"规划超时"。
* **局限**：受理之后的失败仍然是异步的——超时（`plan_timeout_s=10`）/无解/被新目标取消写进
  `get_status().last_plan_error`，并用 `last_plan_error_kind ∈ planning|timeout|bad_result`
  区分"算不出来"与"根本没算"；规划期间旧轨迹冻结（机器人保持不动）；迟到结果按
  `request_id` 丢弃；SRDF 只有单臂 group，故只支持单臂；碰撞检查依赖 MoveIt 场景，
  本节点不往里塞障碍物。
* **倾向**：超出 ② 的小范围窗口、或需要碰撞感知路径时。
  `move_pose_linear` 用于几厘米，`move_joints_linear` 用于已知关节值。
* **实现**：`session.move_pose_global` → `MoveItPlanner`（ActionClient on `/move_action`，回调入队）
  → `session.poll_plan`（tick 内非阻塞）→ `JointCubicPathPlan` → 关节通道。

#### 夹爪：`set_gripper` / `open_gripper` / `close_gripper`

三个工具共用一条**受保护的指令通道**：目标不会阶跃，由 30 Hz 限速斜坡逼近；
一旦判定接触/卡死或被力矩守护命中，指令**立刻退回实测值**（绝不持续顶）。

| 工具 | 参数 | 语义 |
|---|---|---|
| `set_gripper` | `arm`, `opening_m` | 走到指定开度（米/指，0 = 闭合，0.047 = 全开） |
| `open_gripper` | `arm` | 全开（等价 `set_gripper(travel)`，不用记常量） |
| `close_gripper` | `arm`, `min_opening_m=0.0` | **闭到接触为止**，命中后只保留 `gripper_preload_m`（0.6 mm）预载 |

* **返回**：`{"ok": true, "status": {...}}`，其中 `status.grippers[arm]` 是
  `{mode, phase, target_m, commanded_m, measured_m, effort, contact_m, held, aborted}`。
  `phase ∈ moving / contact / done / aborted / stale_feedback / no_feedback`。
* **为什么不再"一帧到位"**：运控层的夹爪是**位置阻抗**（`gripper_kp=20 N/m`、
  `gripper_torque_limit=0.25 N·m`）。把 0→47 mm 塞进一帧，它按"误差 47 mm"去压，
  接触冲击全落在结构上（issue #4 的损坏就是这样来的）。
* **速度**：`gripper_max_speed_m_s=0.005`（全行程约 9.4 s）、闭合 `gripper_close_speed_m_s=0.003`
  （更慢是为了给接触判据留时间）、`gripper_max_accel_m_s2=0.10` 限制起停。
  ⚠️ 这组默认值**按 lite 真机标定**（issue #26）：10 mm/s 的指令斜坡下实测跟踪滞后就有 1.5~2 mm，
  配合旧的 1.5 mm 阈值会在正常起步阶段误判"被挡住"。换夹爪/换机器需要重新标定，见下。
* **接触判据是机械事实**：指令还在推进而实测位移的**滞后**超过 `gripper_contact_lag_m`
  （4 mm）并连续 `gripper_stall_ticks`（8）拍 → 判定接触/卡住。
  新指令后的前 `gripper_startup_grace_ticks`（30）拍只推进、不判守护：实机起步有 1~2 拍跟随延迟、
  effort 也会尖起，把正常起步判成"卡死"是 issue #18 的第二个根因。
* **力矩的角色按模式区分**（issue #27）：`|effort| > gripper_effort_cap` 时
  ⚠️ effort 来自**电机转矩**，电机与夹爪之间是齿轮齿条传动，含额外摩擦阻力，**不是夹持力**（issue #28）：
  - `close_gripper`（contact 模式）→ **判成接触**（`phase=contact`、`held` 按接触开度给出、
    `contact_cause` 说明是力矩判到的）。夹住了却被报成失败会让上层误判"没夹到"；
    ~ 接触后若预载把力矩再顶过上限 → 撤掉预载（`preload_released=true`），**仍算接触**；
  - `set_gripper`（position 模式）→ 判成 `aborted` 并卸力（没按预期走到目标）。
* **局限**：
  * **不阻塞**：工具立刻返回，斜坡在 30 Hz 流里继续；用 `get_gripper_state` 看进度与结果；
  * 需要**新鲜的夹爪位置反馈**（来自 `/joint_states` 的 16 维关节；力矩若有就一起用）。
    反馈缺失或超龄（> `gripper_feedback_max_age_s=0.25`）时斜坡**冻结**——它不会闭眼压；
  * 无法测夹持力：硬上限仍是运控的 `gripper_torque_limit`（默认 0.25 N·m）；
  * `held` 只是"接触开度 > 4 mm"的启发式（区分夹到物体 vs 空夹两指互抵），不是力反馈；
  * 需要运控跑 `joint_mode:=arms_grippers`（14 关节模式没有夹爪关节）。
* **换机器时怎么标定**（issue #26 的方法）：先用 `gripper_max_speed_m_s=0.002` 慢速张开一次，
  记下运动中实测落后指令的稳定值 `L`；把 `gripper_contact_lag_m` 设为 `2L`（留一倍余量），
  `gripper_stall_ticks` 设为 `8`；再测一次闭合限位的保持 `effort`，把 `gripper_effort_cap` 设在它之上、
  运控 `gripper_torque_limit`（0.25）之下（lite 的实测值：`L≈2 mm`、保持力矩 `≈0.19 N·m`）。
* **真机验收脚本**：`scripts/verify_gripper_on_robot.py`（**只用标准库**，S100 上直接 `python3` 跑）：
  ```bash
  # 只读自检（不动硬件）
  python3 scripts/verify_gripper_on_robot.py --url http://127.0.0.1:8765/mcp
  # 完整验收（会动夹爪；确认工作空间无人、夹爪里没有东西）
  python3 scripts/verify_gripper_on_robot.py --url http://127.0.0.1:8765/mcp \
      --allow-motion --expect-object --close-target-mm 31 --save-json /tmp/gripper_verify.json
  ```
  逐条输出 `PASS/FAIL/SKIP`，失败会把 `get_gripper_state().command` 的原始字段打出来，可直接贴回 PR。
* **倾向**：抓取用 `close_gripper`（自动停在接触，不压坏东西）；需要特定开度（预先张开、
  按物体宽度半开）用 `set_gripper`；释放/准备接近用 `open_gripper`。
* **实现**：`service_as_policy/gripper.py`（`GripperChannel`：trapezoid 斜坡 + 守护状态机）→
  `session.set_gripper/open_gripper/close_gripper`（每拍在 `_step` 里推进）→
  `node._publish_gripper_command`（30 Hz 发 `/gripper/command` 归一化 0..1）→
  **运控层 `gripper_node`** 换算成米、50 Hz 并进 16 轴帧。
  ⚠️ `MoveTarget.gripper` 这条路径在运控层**没有被消费**（`onTarget` 里只读 `joint_positions`），
  所以夹爪必须走 `/gripper/command`。

### 2.4 相机

图像来自 `lite_vision` 的**单帧服务**（`lite_frame_service` + `lite_realsense`，
见视觉仓库 `lite_vision_ros2#7`）：**没有持续推流**，每次工具调用才抓一帧。
腕部走 V4L2 MJPEG 直通、头部走 RealSense；节点不做二次编码，
MCP 侧只做"解码 → 旋转 → 缩小 → 重编码"。

服务名默认 `/lite_vision/frame/capture`（抓帧）与 `/lite_vision/cameras`（哪几路可用），
可用 `frame_service` / `describe_service` 参数改。视觉侧没部署时，取图工具**不注册**
（`capabilities().cameras` 会说明原因），不会谎报有相机。

#### `get_camera_image(camera="head", max_width=1280, quality=75, wait_s=None, rotate_deg=0, save_path="")`

* **用途**：让 agent 真的"看一眼"——整场景看头部、抓取对准看腕部。
* **参数**：
  * `camera`：`head` / `wrist_left`（别名 `left`）/ `wrist_right`（别名 `right`）/ `all`（三路，按 head → 左腕 → 右腕顺序）；
  * `max_width`：等比缩到最宽这么多像素，默认 **1280**（= 720p 原样透传，不放大）；
    要省上下文就显式给更小的值（`640` ≈ 1/4 像素量），`0` = 保留原尺寸。**只缩不放**；
  * `quality`：重编码 JPEG 质量 30..95，默认 75；
  * `wait_s`：这一次抓帧最多等多久；**不给就用节点参数 `camera_wait_s`（默认 2.0 s）**，
    不会写死一个小值。服务端只缓存**最新一帧**（新鲜度上限约 0.5 s），够新就立刻返回，
    所以这个等待只在**停流/冷启动**时才会真的发生；**超时就是失败**，不会给你一张旧图。
    返回里带 `latency_ms`（服务往返）、`age_s`（这一帧离现在多久）与 `waited_s`（本次调用实际耗时，
    **成功与失败都给**）；
  * `rotate_deg`：0/90/180/270（顺时针）。腕部相机是侧装，原始帧方向与操作员看到的差 90°；
  * `save_path`：可选，同时落盘一份（受沙箱限制，见下）。
* **返回**：`[文本块, 图像块 × N]`。文本块是
  `{ok, camera, count, images[{camera, age_s, latency_ms, width, height, source_width,
  source_height, bytes, source_bytes, mime, rotate_deg, quality, saved_to?, save_error?}],
  errors[], waited_s, note}`；失败时是 `{ok: false, reason, errors[], waited_s}`。
  图像块是内联 JPEG（MCP `image` content），客户端直接渲染。
* **局限**：
  * 三路是**各自一次服务调用**，不是同步采集：`camera="all"` 时三张相差几百毫秒，`age_s` 说明各自多新；
  * 默认不缩放（720p 原样），但**仍会重编码**（`quality` 默认 75），所以别拿像素做度量；
    要完全原始字节请让视觉侧落盘（`save_file`）或用 `max_width=0` + `quality=95`；
  * `save_path` 只能落在 `camera_save_dir`（未配置时是系统临时目录 `lite_mcp_images/`），
    超出范围的绝对路径会被拒绝并把原因写进 `save_error`（图仍然返回）；
  * 某路不可用时，它出现在 `errors` 里而不是变成一张黑图；先看 `capabilities().cameras`
    哪个 `available=false`；视觉服务没起时整次调用失败并给出原因；
  * 需要 Pillow（`pillow>=10`），缺依赖时调用返回明确的重装提示。
* **倾向**：抓取前判断物体在哪一侧、移动后确认手臂到位、动作异常时先看图再猜关节数；
  不看图就不要凭关节值推断场景。
* **实现**：`service_as_policy/camera_tools.py::get_camera_image` →
  `service_as_policy/frames.py`（`FrameClient`：名字解析/错误归一/describe 缓存 2 s）→
  `service_as_policy/frame_ros.py`（`RosFrameTransport`：`call_async` + 事件等待，
  **不阻塞** 30 Hz 执行器；srv 类型懒加载）→ 视觉侧 `lite_frame_service` →
  `service_as_policy/images.py::process_jpeg`（PIL 解码/旋转/缩放/重编码）。

### 2.5 深度（头部 RealSense D435i）

深度**不是**持续话题订阅，而是调用视觉侧的一次性服务（`lite_realsense` 的
`/lite_vision/depth/capture`、`/lite_vision/points/capture`）：
收到请求才临时订阅、取一帧、立刻取消订阅。D435i 点云约 5 MB/帧，30 Hz 就是 ~150 MB/s，
所以"触发即取"是唯一合理用法。

前置条件（缺任何一条都会在返回里说明）：

1. 头部确实是 D435i，且 `ros2 launch lite_realsense realsense_head.launch.py` 在跑；
2. 本节点以 `-p head_camera:=realsense` 启动；
3. 本机装了 `lite_vision_interfaces`（视觉仓库的接口包）。

#### `get_depth_image(include_points=False, voxel_m=0.0, timeout_s=0.0, inline_preview=True)`

* **用途**：回答 RGB 答不了的几何问题——那面墙多远、物体在 3D 里在哪、手指前方是否有空间。
* **参数**：
  * `include_points`：同一次调用里再触发一帧点云（多出点数/包围盒/质心/PCD 路径）；
  * `voxel_m`：点云体素下采样边长（米），`0` = 节点默认（通常 0.01）；
  * `timeout_s`：单次服务超时，`0` = 节点参数 `depth_timeout_s`（默认 8 s）；
  * `inline_preview`：是否把彩色化深度预览作为图像块返回。
* **返回**：`[文本块, 预览图?]`。文本块形如
  `{ok, camera:"head", driver:"realsense", depth{width,height,encoding,frame_id,stamp_s,
  min_m,max_m,mean_m,median_m,valid_ratio,png_path,preview_path}, points{points,raw_points,
  frame_id,pcd_path,bbox_m,centroid_m}?, note}`。
* **局限**：
  * **只在头部是 RealSense 时有效**；否则返回 `{"ok": false, "reason": "...not a RealSense..."}`
    并提示改用 `get_camera_image`（工具本身不隐藏，历史调用日志里能看到为什么失败）；
  * 单帧快照，不是流：与前后两张 RGB 之间可能隔几十毫秒；
  * 预览里的黑区表示"无有效深度"（超量程/无回波/透明/反光），不是 0 m；
  * PCD 落在机器人宿主机的 `~/.cache/lite_vision/depth`，只有能读该文件系统的一方用得上；
  * 点云默认由"对齐深度 + 内参"反投影，需要 `camera_info`；缺失时请把视觉侧的
    `points_topic` 指向驱动的点云话题。
* **倾向**：抓取前测距离、判断物体是否在可达范围、白色/透明物体 RGB 看不出边界时；
  `include_points=True` 只在确实要 3D 结构时开，它是最贵的一段。
* **部署前提（2026-12-03 真机反馈）**：深度工具只在**节点真的接了 RealSense** 时注册。
  标准 `stack_up` / grab flow 起的是 `realsense2_camera`，且 `motion_server` 没带
  `-p head_camera:=realsense`，所以默认流程里这两个工具不存在。要启用须自己起视觉侧的
  `lite_realsense` 并让节点连它：
  ```bash
  ros2 launch lite_realsense realsense_head.launch.py depth_profile:=1280x720x30
  ros2 run lite_mcp_server motion_server --ros-args \
      -p head_camera:=realsense -p camera_enabled:=false
  ```
  接上后 `capabilities().tools` 里会出现 `get_depth_image` / `get_point_at_pixel`；
  没接就不会出现（不谎报）。
* **实现**：`service_as_policy/depth_tools.py::get_depth_image` →
  `service_as_policy/depth.py`（`DepthConfig`/`DepthTransport` 协议，纯逻辑可测）→
  `service_as_policy/depth_ros.py`（`call_async` + 事件等待，不在 30 Hz 执行器上阻塞）→
  视觉仓库 `lite_realsense`（`MultiThreadedExecutor` + 临时订阅）。

#### `get_point_at_pixel(u, v, window_px=1, search_radius_px=0, timeout_s=0.0, inline_preview=True)`

* **用途**：把"图上看到的东西"变成数字。给彩色图一个像素，返回它在**相机光学坐标系**
  下的位置（米）：`x` 向右、`y` 向下、`z` 沿光轴向前。
* **参数**：
  * `u` / `v`：彩色图像素（列/行，0 起，左上角原点）。深度已 align 到彩色，
    所以彩色像素与深度像素一一对应；
  * `window_px`：邻域边长（奇数），取邻域**中值**深度抗散斑；`1` = 只看该像素；
  * `search_radius_px`：该像素没有回波时（物体边缘空洞、透明/镜面/纯黑、强光），
    在这个半径内找**最近的有效像素**兜底；`0` = 不搜索；
  * `timeout_s`：服务超时，`0` = 节点默认；
  * `inline_preview`：是否附一张带十字准星的深度预览（准星中心留空，不遮挡被测像素）。
* **返回**：`[文本块, 标记预览图?]`。文本块形如
  `{ok, camera, driver, point{u,v,used_u,used_v,depth_m,x,y,z,frame_id,stamp_s,
  valid_pixels,spread_m,marker_path}, note}`；`note` 会明确写出坐标系约定，
  并在这些情况下加一句提示：深度 < 0.3 m（低于 D435i 可靠下限，测量可疑）、
  实际用的是搜到的邻近像素、`spread_m` 偏大（点可能落在两个面的交界上）。
* **局限**：
  * 只在头部是 RealSense 时有效，否则返回报错文字并给出改法；
  * D435i 是**主动红外双目立体**（两颗红外相机 + 红外点阵投射器），不是 ToF 也不是
    传统结构光；玻璃/镜面/纯黑/阳光直射会**测不到**，这是传感器物理限制，不是本工具的问题；
  * 可靠量程约 0.3–3 m；更近的读数会保留但会被标注为可疑；
  * 一个像素就是一次测量：邻域跨过物体边缘时会混合两个面，用 `spread_m` 判断；
  * 结果是单帧快照，且标记图落在机器人宿主机上。
* **倾向**：`get_camera_image` 定位到物体之后取它的三维位置；或者只想知道光轴方向的
  距离而不需要整片点云（点云用 `get_depth_image(include_points=true)`）。
* **实现**：`service_as_policy/depth_tools.py::get_point_at_pixel` →
  `depth_ros.py::capture_pixel`（`PixelToPoint` 服务）→ 视觉仓库
  `lite_realsense` 的 `/lite_vision/pixel/point`（一次性取深度 + 内参 → 反投影，
  并在 `depthmath.pixel_point` 里做中值/最近有效像素搜索）。

### 2.6 策略组（②）：谁在产生动作

只在配置了 `policy_registry_file`（且 `policy_enabled=true`）时注册；否则这些工具**不存在**。
两者都通过抽象层的 `ActionSource` 接入同一条 `ControlLoop`，切换即**换槽**，下游永远只有一个写者。

#### `list_policies()`

* **返回**：`{ok, count, active, policies{name:{config, dir, endpoint, state, pid?, uptime_s?, log?,
  prompt, active}}}`；`state ∈ stopped | running | external`。
* **局限**：只看得见白名单；`external` = 端口上已有别人拉起的服务（本节点不接管、不停止）。
* **倾向**：开始任务、`launch_policy` / `set_active_policy` 之前。
* **实现**：`call_policy_tools/tools.py::list_policies` → `PolicyProcessManager.list`。

#### `policy_health(name)`

* **返回**：`{ok, name, endpoint, latency_s, managed, pid}`。
* **局限**：`/healthz` 的 200 只证明 HTTP 服务活着，**不证明** checkpoint 加载正确或动作合理；探测不启动任何东西。
* **倾向**：`launch_policy` 之后轮询到 ok；策略流卡住时区分"服务死了"还是"观测有问题"，回头再用 `get_joint_state` 看输入。
* **实现**：`manager.health` → `http_healthz`（urllib GET `/healthz`，1.5 s 超时）。

#### `launch_policy(name, confirm=False)`

* **用途**：按注册表 argv 拉起 `uv run scripts/serve_policy.py policy:checkpoint --policy.config=… --policy.dir=… --port=…`。
* **返回**：`{ok, state: starting|running|external, pid, argv, endpoint, name}`。**不等就绪**。
* **局限**：只能执行注册表拼出的命令（agent 给不了任意命令/路径）；载入 checkpoint 需要几十秒与显存；
  日志写到 `policy_log_dir`；`start_new_session=True`（节点退出不会带走子进程）。
* **倾向**：任务需要学习策略、且 `list_policies` 显示 stopped 时；拉起来后轮询 `policy_health`。
* **实现**：`manager.launch`（`subprocess.Popen` 白名单 argv）→ `PolicyRegistry.argv`。

#### `stop_policy(name)`

* **返回**：`{ok, state: stopped|not_running|error, pid, restored}`。
* **局限**：若它是当前生效策略，**先交还关节通道再杀进程**（避免运动中丢写者）；`external` 服务不会被动。
* **倾向**：换 checkpoint、任务里的策略段结束。
* **实现**：`manager.stop`（terminate → 5 s → kill）；必要时先 `set_active_policy("")`。

#### `set_active_policy(name="", confirm=False)`

* **用途**：`name` 给注册表名字 = 把关节通道交给该策略；`""`/`agent`/`none`/`manual` = 交还 agent。
* **返回**：`{ok, state: active|unchanged|agent, active, source, prompt, endpoint, capabilities,
  released?}`。
* **局限**：必须先 `running` 且健康、且该部署有对应 feed（`register_feed` 登记过），否则拒绝；
  生效期间 ① 的 `move_joints_linear`/`move_pose_linear`/`move_pose_global`/`set_gripper` 全部拒绝，
  `stop`/`hold`/`disarm` 仍可用；切换本身不 arm / 不 enable / 不停机。
* **倾向**：任务从"agent 手动"切到"策略执行"，或中止策略段交还手动。
* **实现**：`call_policy_tools/tools.py::set_active_policy` → `SourceArbiter.set_source(TELEOP, PolicyActionSource)`
  + `session.set_mode("joints")` + `request(TELEOP)`；交还时换回 `AgentJointSource`。

#### `set_policy_prompt(prompt, name="")`

* **用途**：给策略下发子任务描述（openpi 的 `obs["prompt"]`，例如 "pick up the red block"）。
* **返回**：`{ok, name, prompt, active, effective:"next chunk request"}`；`prompt=""` 清空。
* **局限**：**下一次动作块请求**才生效，不打断已执行的块（最多一个 chunk 延迟）；只校验长度（≤512），
  无法验证措辞是否是该 checkpoint 训练用过的；给未激活策略设 prompt 只是先记下。
* **倾向**：新子任务开始、或指令描述有偏差时。
* **实现**：`PromptBook.set`（线程安全）→ `PolicyActionSource._refill` 调 `feed(prompt=…)`
  → `OpenPIFeed.__call__` → `obs_builder(prompt=…)` → websocket 推理。装配见 `call_policy_tools/README.md`。

---

## 3. 典型配方

### 3.1 关节预位 + 小范围调整

```python
arm(confirm=True)
move_joints_linear(named={"left_shoulder_pitch": -0.3, "left_elbow_pitch": 0.6},
                   speed_scale=0.3)
# …等 get_status().status.plan.progress 到 1.0
move_pose_linear(arm="left", x=0.32, y=0.02, z=0.19, qx=0, qy=0, qz=0, qw=1,
                 speed_scale=0.2)     # ≤0.15 m / 0.6 rad
```

### 3.1b 先让规划后端可用（③ 的前提）

> **为什么默认只允许 `move_group.launch.py`**（S100 实测）：只拉 move_group 时
> `/robot_description` 的 publisher 数是 **0**；而 demo 家族会 include `rsp.launch.py`，
> 于是根命名空间出现**第二个** `robot_state_publisher`（publisher 数 1 → 2），
> 运控的"重复发布者"守卫会判 FAULT。所以要跑 demo 家族，用命名空间隔离：
>
> ```bash
> ros2 run lite_mcp_server motion_server --ros-args \
>     -p planner_autostart:=true \
>     -p planner_launch_file:=demo_planning.launch.py \
>     -p planner_launch_args:="[use_rviz:=false]" \
>     -p planner_namespace:=planner      # → /planner/robot_description、/planner/move_action
> ```


```bash
# 方案 A（推荐默认）：launch 同时拉起 move_group（只含 move_group，不含 rsp/rviz）
ros2 launch lite_mcp_server motion_server.launch.py                 # planner:=moveit
# 方案 B：MCP 自己拉起（适合 ros2 run / 容器里的单进程部署）
ros2 run lite_mcp_server motion_server --ros-args -p planner_autostart:=true
# 只想要 ①②，不要规划
ros2 launch lite_mcp_server motion_server.launch.py planner:=none enable_moveit_planner:=false
```

拉起后先用 `capabilities().planning.state` 确认是 `ready` 再发 ③ 指令；
`starting` 表示还在起，`unavailable` 的 `detail` 会说清是"没装 move_group"还是"没起来"。

### 3.2 大范围移动（③，异步）

```python
r = move_pose_global(arm="right", x=0.55, y=-0.20, z=0.30, qx=0, qy=0, qz=0, qw=1)
# r["status"]["planning"] 有值 = 规划中
while True:
    st = get_status()["status"]
    if st["planning"]: continue
    if st["last_plan_error"]: print("规划失败:", st["last_plan_error"]); break
    if (st["plan"] or {}).get("progress", 0) >= 1.0: break
```

### 3.3 抓取一次

```python
open_gripper(arm="left")              # 全开（限速，约 4.7 s）
move_pose_linear(...)                 # 接近
move_pose_linear(...)                 # 再压 2 cm（分两步更好查）
close_gripper(arm="left")             # 闭到接触即停，留 0.6 mm 预载
st = get_gripper_state()["command"]["left"]
#   phase=contact / held=true  → 夹到了；aborted=... → 守护中止（看原因）
move_pose_linear(...)                 # 抬起
```

不要用 `set_gripper(arm, 0.0)` 代替 `close_gripper`：前者会一直往 0 压到守护触发，
后者一接触就停。

### 3.4 看一眼现场

```python
r = get_camera_image(camera="head")                       # 默认 720p 原样、q=75、最多等 2 s
r = get_camera_image(camera="all", max_width=480)         # 三路一起，省 token
r = get_camera_image(camera="left", rotate_deg=90)        # 腕部侧装：转正了再看
r = get_camera_image(camera="head", max_width=0, quality=95,
                     save_path="inspect/")                # 原尺寸 + 落盘待查
```

### 3.5 看一眼深度（头部 RealSense）

```python
r = get_depth_image()                                  # 深度统计 + 彩色预览
r = get_depth_image(include_points=True, voxel_m=0.02)  # 再加一帧点云（点数/包围盒/PCD）
r = get_depth_image(timeout_s=3.0, inline_preview=False)  # 只要数值，不要图
# 头部不是 RealSense 时：
# {"ok": false, "reason": "head camera is 'usb_cam', not a RealSense: ...",
#  "hint": "... -p head_camera:=realsense ..."}
```

### 3.6 从一个像素问三维位置

```python
img = get_camera_image(camera="head")        # 先看图定位物体（像素来自这里）
r = get_point_at_pixel(u=322, v=241)         # 该像素的三维位置（相机坐标系，米）
r = get_point_at_pixel(u=322, v=241, window_px=5)          # 散斑多时取 5x5 中值
r = get_point_at_pixel(u=322, v=241, search_radius_px=8)   # 没回波时贴近邻像素
# 返回示例：point.depth_m=0.842, x=-0.010, y=0.004, z=0.842,
#           frame_id=camera_color_optical_frame, spread_m=0.003
```

### 3.7 策略接管与交还

```python
launch_policy("pi05_lite", confirm=True)
while not policy_health("pi05_lite")["ok"]: await asyncio.sleep(2)
set_policy_prompt("pick up the red block")
set_active_policy("pi05_lite", confirm=True)     # 此刻起 ① 的动作工具被拒
# …策略跑完这一段
set_policy_prompt("place it in the blue box")    # 下一块生效，不用重启
set_active_policy("")                            # 交还，agent 运动工具恢复
stop_policy("pi05_lite")                         # 释放显存
```

### 3.5 排障对照

| 现象 | 先看 | 常见原因 |
|---|---|---|
| `move_*` 返回 `ok=false` | `reason` 原文 | 没 arm / 没该通道 / 大跳被 ② 拒 / 策略占用通道 |
| 发出去了机器人不动 | `get_status().status.downstream` | 运控没 enable、`MoveStatus` 报 LAUNCH/FAULT、超时链触发 |
| ③ 直接返回 `planner_unavailable` | `capabilities().planning` | move_group 没起/没装：`planner:=moveit` 或 `planner_autostart:=true`；S100 需 `apt install ros-jazzy-moveit` |
| `planning` 一直是 `null` 也没动 | `last_plan_error` + `last_plan_error_kind` | 规划超时、无解、被新目标取消、`move_group` 不在 |
| 状态 `age_s` 变大 | 话题/TF | `/joint_states` 断、TF 断、frame 名不匹配 |
| `capabilities` 里没 `pose_global` | `enable_moveit_planner` | 规划器没开或 SRDF 没找到单臂 group |
| 夹爪不动、phase 一直是 `stale_feedback`/`no_feedback` | `get_joint_state` 的 `age_s` | `/joint_states` 没收全 16 维、或夹爪关节没发；斜坡在冻结（故意不闭眼压） |
| 夹爪 `phase=aborted` 且 `aborted` 提到 no-follow | 实测开度 vs 指令开度 | 夹到物体/到限位/被挡住；`commanded==measured` 是卸力后的正常结果 |
| 夹爪开合"还是快" | `gripper_max_speed_m_s` | 有人把速度调到接近运控的阶跃；按需求降 `0.005` 以下 |
| 取图 `ok=false` 说没有帧 | `capabilities().cameras` | 话题名不对（namespace 改了）、usb_cam 没起、相机被别的进程占用 |
| 图有但"看不到东西" | 返回里的 `age_s` / `rotate_deg` | 用了旧帧、腕部相机没转正、需要 `max_width=0` 看细节 |
| 深度 `ok=false` 说不是 RealSense | `capabilities().cameras` / 启动参数 | 头部还是 usb_cam；改 `-p head_camera:=realsense` 并换硬件 |
| 深度 `ok=false` 说服务不可用 | `ros2 service list | grep lite_vision` | `lite_realsense` 没起、或没装 `lite_vision_interfaces` |
| `get_point_at_pixel` 说没有有效深度 | 返回里的 `message` | 点落在玻璃/镜面/黑面/边缘空洞；换点、加 `window_px` 或 `search_radius_px` |
| 三维点明显不对 | `spread_m` / `used_u,used_v` | 窗口跨了物体边界，或实际用的是搜到的邻近像素（`note` 会写明） |
| 深度重试才成功 | 首次调用的 `message` | RealSense 首帧较慢（驱动初始化），把 `depth_timeout_s` 提到 8~10 s |
| 策略 `ok=false` 说没 feed | `register_feed` | 该部署没给该策略装配 `obs_builder`/`infer` |

---

## 4. 参数与 ROS 侧接口

全部可调项都是 ROS 参数（`config/motion_server.yaml` 是默认值的权威副本）。

| 参数 | 默认 | 说明 |
|---|---|---|
| `pose_frame` | `world_root` | 目标与反馈的 frame |
| `joint_states_topic` | `/joint_states` | 关节反馈（14 或 16 维均可；缺的字段返回 `null`） |
| `moveit_status_topic` | `/lite_move_controller/status` | 下游 `MoveStatus`，进 `get_status().downstream` |
| `task_target_topic` / `joint_target_topic` | `/lite_move_controller/{task,joint}_target` | 两个下发入口 |
| `joint_mode` | `arms_grippers` | 只支持 16 关节（契约含夹爪）；`arms` 模式直接启动失败 |
| `timeout_ms` | `60` | 帧有效期，必须 < 运控 `target_timeout_ms=200` |
| `rate_hz` / `status_rate_hz` | `30` / `2` | tick 频率 / `/lite_mcp/status` 频率 |
| `linear_m_s` / `angular_rad_s` / `joint_rad_s` / `gripper_m_s` | 0.05 / 0.5 / 0.5 / 0.02 | 三条接口共用的限速 |
| `max_duration_s` / `plan_timeout_s` | 30 / 10 | 轨迹封顶 / 规划超时 |
| `pose_lead_m` / `pose_lead_rad` | 0.15 / 0.60 | ② 的小范围窗口（超出即拒） |
| `enable_moveit_planner` / `move_action` | true / `/move_action` | ③ 的规划后端（`false` 时 ③ 不可用） |
| `plan_group_left` / `plan_group_right` | `left_arm` / `right_arm` | SRDF 单臂 group（无双臂 group） |
| `tip_frame_left` / `tip_frame_right` | `left/right_gripper_tip_middle_link` | 末端 frame，用于 `get_ee_state` 与 ② 的起点 |
| `planning_time_s` / `planning_attempts` / `velocity_scaling` | 3.0 / 3 / 0.2 | 传给 MoveGroup 的规划参数 |
| `planner_autostart` | false | ① 方案 B：节点自己 spawn `move_group`（与 launch 的 `planner:=moveit` 二选一） |
| `planner_launch_package` / `planner_launch_file` | `lite_moveit2` / `move_group.launch.py` | 自拉起用的 launch |
| `planner_launch_args` | 空 | 透传的 `k:=v` 列表 |
| `planner_start_timeout_s` / `planner_restart_max` | 60 / 3 | 等就绪的时限；重启次数上限（超限转 unavailable，不再无限重启） |
| `planner_log_dir` | 空 | 自拉起的 move_group 日志目录 |
| `planner_namespace` | 空 | 非空时把规划栈拉进 `/<ns>`：`/robot_description` 变 `/<ns>/robot_description`，动作服务变 `/<ns>/move_action`（本节点自动跟随） |
| `planner_allow_duplicate_rsp` | false | demo 家族（`demo.launch.py`/`demo_planning.launch.py`/`rsp.launch.py`）会多起一个 `robot_state_publisher`，默认**拒绝拉起**；显式设 true 才接受风险 |
| （行为）监督 | - | 1 Hz 复探存活；崩溃按 `planner_restart_max` 重启，超限转 `unavailable`；停止时 `killpg` 收掉整个进程组 |
| `mcp_enabled` / `mcp_transport` | true / `http` | `stdio` 仅本机调试 |
| `mcp_host` / `mcp_port` | `127.0.0.1` / `8765` | MCP 绑定（非 loopback 必须带 token，否则启动失败） |
| `mcp_auth_tokens` / `mcp_token_env` | `[""]` / `MCP_AUTH_TOKEN` | token 白名单与读取的环境变量名 |
| `gripper_command_topic` | `/gripper/command` | 夹爪下行（归一化 0..1，`sensor_msgs/JointState`） |
| `gripper_travel_m` | 0.047 | 单指行程（URDF prismatic 上限） |
| `gripper_max_speed_m_s` / `gripper_close_speed_m_s` | 0.005 / 0.003 | 张开/闭合速度上限（真机标定值） |
| `gripper_max_accel_m_s2` | 0.10 | 起停加速度上限 |
| `gripper_contact_lag_m` / `gripper_stall_ticks` | 0.004 / 8 | 接触判据（指令领先实测的阈值 / 连续拍数） |
| `gripper_startup_grace_ticks` | 30 | 新指令后前 N 拍只推进、不判接触/力矩（实机起步有 1~2 拍延迟，issue #18） |
| `gripper_effort_cap` | 0.6 | **仅硬兜底**：effort 是电机转矩，经齿轮齿条传动含额外阻力（空载闭合端 0.44~0.47、全开 0.28），不能当夹持力（issue #28） |
| `gripper_held_min_m` | 0.004 | 接触开度超过它才算 `held`；空载终点实测 ~1 mm，可按臂标定（PR #13 真机评论的 4.68 mm 未复现，判为误报） |
| `gripper_preload_m` | 0.0006 | 接触后保留的预载 |
| `gripper_feedback_max_age_s` | 0.25 | 反馈超龄就冻结斜坡 |
| `camera_enabled` | true | 相机总开关；`false` 或视觉服务类型缺失 = 不注册 `get_camera_image` |
| `frame_service` | `/lite_vision/frame/capture` | 单帧抓取服务（`lite_frame_service`） |
| `describe_service` | `/lite_vision/cameras` | 相机可用性服务（`capabilities().cameras` 用，结果缓存 2 s） |
| `camera_wait_s` | 2.0 | 单次取帧最多等多久；超时即失败（服务端只在停流时才会真的等，正常是毫秒级返回缓存帧） |
| `camera_save_dir` | 空 | `save_path` 的沙箱根目录；空 = 系统临时目录 |
| `head_camera` | `usb_cam` | `usb_cam` \| `realsense`；非 realsense 时深度工具返回报错文字 |
| `depth_service` / `points_service` / `pixel_service` | `/lite_vision/depth/capture` / `/lite_vision/points/capture` / `/lite_vision/pixel/point` | 视觉侧一次性服务名 |
| `depth_timeout_s` | 8.0 | 深度/点云服务单次超时 |
| `depth_save_png` / `depth_save_preview` | true / true | 视觉侧是否落盘 16 位 PNG 与彩色预览 |
| `policy_registry_file` | 空 | ② 白名单；空 = 不注册 ② 工具 |
| `policy_log_dir` | 空 | ② 子进程日志目录（空则丢弃） |
| `policy_enabled` | true | ② 的总开关 |

ROS 侧附加接口（不接 MCP 也能用，便于运维脚本/HMI）：

* `/lite_mcp/status`（`std_msgs/String`，JSON，默认 2 Hz）：与 `get_status()` 同源；
* `/lite_mcp/enable`、`/lite_mcp/stop`（`std_srvs/Trigger`）：等价于 `arm(confirm=true)` / `stop`。

---

## 5. 实现索引

| 层 | 文件 | 职责 |
|---|---|---|
| MCP 描述层 | `service_as_policy/mcp_server.py` | 工具**描述**（英文 docstring = 模型看到的内容）+ 参数签名；`build_server(runtime, policy_tools)` |
| 工具层① | `service_as_policy/tools.py` | 13 个运动/状态工具的实现与守卫（`_guard_mode` / `_guard_policy`），不抛异常 |
| 工具层② | `call_policy_tools/tools.py` | 6 个策略工具；`PolicyTools` 持有 manager + runtime + feeds |
| 会话/轨迹 | `service_as_policy/session.py` | 状态机（arm/stop/hold）、三条接口、限速与冻结、异步规划结果接入 |
| 轨迹曲线 | `service_as_policy/plans.py` | `JointLinearPlan` / `PoseLinearPlan` / `JointCubicPathPlan`（smoothstep） |
| 规划自拉起 | `service_as_policy/planner_supervisor.py` | 探测/外部接管/spawn/PDEATHSIG/退避重启上限 |
| 规划 | `service_as_policy/moveit_planner.py` | MoveGroup action `plan_only`，future 回调入队，单臂合并成 14 维 |
| 运行时 | `service_as_policy/runtime.py` | 30 Hz `ControlLoop` + `SourceArbiter` + `MoveControllerSink` 装配 |
| 源 | `service_as_policy/sources.py` | `AgentJointSource` / `AgentPoseSource`（把轨迹采样成每拍一行） |
| 单帧客户端 | `service_as_policy/frames.py` | `FrameClient`（别名解析 / 错误归一 / `DescribeCameras` 缓存 2 s），纯逻辑无 ROS |
| 单帧传输 | `service_as_policy/frame_ros.py` | `RosFrameTransport`：`call_async` + 事件等待，srv 类型懒加载 |
| 图像处理 | `service_as_policy/images.py` | PIL：解码 → 旋转 → 等比缩小 → 重编码；缺依赖时报可行动错误 |
| 相机工具 | `service_as_policy/camera_tools.py` | `get_camera_image` 返回 `[文本, 图像…]`，含落盘沙箱 |
| 像素→三维 | `service_as_policy/depth_tools.py::get_point_at_pixel` + 视觉侧 `depthmath.pixel_point` | 中值抗噪 / 最近有效像素搜索 / 低于 0.3 m 标注可疑 |
| 深度工具 | `service_as_policy/depth_tools.py` | `get_depth_image`：非 RealSense 返回可行动报错；点云失败不牵连深度 |
| 深度传输 | `service_as_policy/depth.py` / `depth_ros.py` | 协议 + 纯逻辑（可无 ROS 测试）/ ROS 实现（call_async + 事件等待、预览体积校验） |
| 策略源 | `call_policy_tools/source.py` | `PolicyActionSource`：动作块 → 每拍一行，`feed(prompt=…)` |
| 策略装配 | `call_policy_tools/{registry,manager,feed,prompt}.py` | 白名单 / 进程 / 观测与推理接缝 / prompt 存储 |
| ROS 集成 | `service_as_policy/ros_io.py` | 参数声明、`JointStateBuffer`、`StatusBuffer`、`PoseTracker`、状态快照 |
| 传输 | `service_as_policy/{mcp_http,mcp_compat}.py` | Streamable HTTP + Bearer、mcp v1/v2 兼容 |
| 节点 | `service_as_policy/node.py` | 参数、订阅/发布、30 Hz 定时器、`/lite_mcp/*`、MCP 线程 |
| 抽象层 | `dcpolicy`（外部包） | `ActionSource` / `CommandSink` / `ControlLoop` / `SourceArbiter` / conformance |

工具描述本身由 `tests/test_tool_descriptions.py` 用 AST 守着：必须英文 ASCII、必须写 Limitations 与使用倾向。
