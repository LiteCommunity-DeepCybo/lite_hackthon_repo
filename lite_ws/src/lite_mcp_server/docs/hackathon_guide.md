# Prime Lite MCP 使用指南（黑客松版）

版本 1.0 · 2026 年 11 月 · Lite 事业部

本文面向参加黑客松的同学，说明如何在 Prime Lite 上使用 MCP 服务。阅读前不需要 ROS 基础，也不需要读我们的源码；会写 Python，或者会用 Claude Desktop、Cline 一类客户端即可。

全文分三部分：§0 介绍 MCP 与 Agent 的基本概念；§1 至 §3 说明这台机器人的结构与可用工具；§4 起是可直接套用的操作示例。时间有限时，读「准备」、§2、§4 三节即可上手；需要某个工具的参数细节时，查 [`mcp_usage.md`](mcp_usage.md)。

---

## 准备

### 现场提供与自行配置

机器人是现场拼装的，每队至少一台 Lite（双臂、三路相机）。MCP server 运行在一台个人 PC 上，技术方案中由它承担机器人这一侧的主控；你们会拿到这台机器的管理员权限。

下面三项由各队自行配置，主办方不统一提供：

| 项目 | 负责方 | 说明 |
|---|---|---|
| 网络 | 各队 | 主办方不搭建网络。需保证运行 MCP 服务的 PC 与你们的开发机互通，可用 `ping` 检查 |
| PC 的 IP | 各队（有管理员权限） | 静态地址或 DHCP 均可。建议记在队内白板上，避免重装后找不到设备 |
| 访问 token | 各队 | 自行设定一个字符串，通过 `mcp_auth_tokens` 参数或 `MCP_AUTH_TOKEN` 环境变量传入；主办方不统一分发 |

在这台 PC 上首次启动服务，大致需要以下几步（具体依赖以仓库 README 为准）：

```bash
# 0) 仓库地址以主办方提供的为准（私有仓库）
git clone <仓库地址> && cd lite_mcp_server

# 1) 安装依赖。若系统 Python 受 PEP 668 保护（Ubuntu 23.04+、Debian 12+ 等），
#    需使用 --user --break-system-packages 或虚拟环境
pip install --user --break-system-packages numpy PyYAML "mcp>=1.8" uvicorn "pillow>=10"

# 2) 构建本包
colcon build --packages-select lite_mcp_server && source install/setup.bash

# 3) 设定 token，并让服务监听全部网卡（默认只监听本机）
export MCP_AUTH_TOKEN='<你们设定的 token>'
ros2 launch lite_mcp_server motion_server.launch.py mcp_host:=0.0.0.0 mcp_port:=8765
```

启动后，MCP 地址为 `http://<PC 的 IP>:8765/mcp`。

需要注意：`mcp_host` 一旦不是 `127.0.0.1`，服务端要求必须配置 token，否则拒绝启动。这样处理是为了避免出现没有鉴权的服务。

### 只读自检

在让机器人运动之前，建议先确认它能被读到。仓库中提供了一个只读脚本，不会下发任何运动指令：

```bash
pip install "mcp>=1.8"
python examples/hackathon_probe.py --url http://<PC 的 IP>:8765/mcp --token '<你们设定的 token>'
```

脚本会输出当前支持的接口、各关节角度、末端位置，并把头部相机的一帧保存为 `head.jpg`。这条命令能跑通，说明网络、token、客户端三项配置都正确，后续问题基本不在这三处。若不通，参考 §6。

### 三条使用约定

**一、运动前必须先 arm。** 调用 `arm(confirm=true)` 之后，服务端才开始接受运动指令。`confirm` 参数的作用是留一次人工确认：确认现场、确认速度、确认机器人周围没有人和障碍物。

**二、同一时刻只保留一个目标。** 新的目标会自动取消上一个目标，包括正在规划的那一个。机器人身上只应有一个指令来源，这是设计如此。

**三、`stop()` 并不能停住一切。** 它停止下发、取消在跑的规划并解除 arm；按协议，下游还会按自己的超时策略保持或 DWELL。

还有一个事实需要明确说明：**Lite 目前没有急停。** 它是 3D 打印的样机，既没有物理急停按钮，软件急停也没有实现。真正能立刻让它停下来的是断电。因此开始前请注意：`speed_scale` 从 0.1 至 0.2 起步；人不要站在运动范围内；电源开关放在伸手可及的位置。

---

## 0. MCP 与 Agent 的关系

这一章不涉及这台机器人，只说明概念。之所以放在前面，是因为后面会遇到几个反复出现的问题：工具为什么会拒绝指令、动作返回成功是否等于已经到位、模型为什么选错了工具。这些都能在这一章找到答案。

本章内容参考开源书 *Agentic Design Patterns* 第 10 章 “Model Context Protocol (MCP)”（<https://github.com/evoiz/Agentic-Design-Patterns>），按黑客松的需要做了删减。

### 0.1 模型的能力边界

大模型的本职工作是预测下一段文字。请它规划“把方块放进盒子”，它能给出合理的步骤：张开夹爪、移到方块上方、下降、闭合、抬起。

但它的能力到此为止。它没有实时数据，因而不清楚方块此刻在哪里；它没有执行能力，因而按不动夹爪；它也没有反馈，因而不知道自己上一步是否成功。

Agent 与聊天机器人的差别并不在模型是否更聪明，而在有没有把上面三件事补给模型。补法很直接：提供一组可调用的工具，并让模型处在一个循环中。

```
① 观察：把当前状态和上一步结果放进上下文
② 决定：模型判断是否调用工具、调用哪个、参数如何填写
③ 执行：由外部程序实际执行（查询数据库、发送请求、驱动机器人）
④ 回灌：把执行结果（成功、失败或数据）作为新的上下文交回模型，回到 ①
```

循环建立之后，模型才具备影响外部世界的能力。MCP 要解决的，正是 ②③④ 三步如何标准化的问题。

### 0.2 MCP 的作用：统一接口

在 MCP 之前，每接入一个工具都要为每个模型单独写一层适配代码：3 个模型乘 10 个工具，就是 30 份胶水代码，换模型还要重写。

MCP（Model Context Protocol）把这件事变成 N 加 M：工具提供方按协议暴露一次，任何支持 MCP 的 Agent 都可以直接使用。常见的类比是 USB-C：它本身不提供设备，但符合规格的设备都能接入。

概括地说，MCP 规定了能力如何被发现、如何被调用、结果如何返回。

### 0.3 MCP 与工具调用的区别

这两件事经常被当成同义词，实际层次不同。

| 维度 | 工具调用（function calling） | MCP |
|---|---|---|
| 格式由谁定义 | 各家模型厂商自定，互不通用 | 开放标准，与厂商无关 |
| 范围 | 一次“调用某个已写好的函数” | 一套“发现、调用、返回”的框架 |
| 架构 | 一对一：模型与应用内的工具代码 | 客户端与服务端：一个客户端可以连多个服务端 |
| 工具来源 | 应用启动时全部写进上下文 | 可由客户端动态发现（`tools/list`） |
| 复用性 | 与该应用、该模型绑定 | 服务端独立存在，任何客户端都可接入 |

区分方式可以概括为两句话：

* 工具调用回答的是“模型如何表达要调用某个函数”；
* MCP 回答的是“模型如何知道有哪些能力、如何连接、结果如何返回”。

二者不冲突。MCP 客户端内部仍然依赖模型的工具调用能力来决定用哪个工具，MCP 负责的是外层连接与发现。

### 0.4 一次调用涉及的角色

除了模型和工具，中间还有两层。理解它们，排查问题才知道该看哪里。

```
   模型（决定下一步做什么、是否调用工具）
        ▲ 上下文
   宿主应用（运行模型、管理会话）+ 客户端（握手、列出工具、发起调用、接收结果）
        ▲ JSON-RPC（stdio 或 Streamable HTTP）
   MCP 服务端（封装真实能力为 tools / resources / prompts，负责鉴权、校验与执行）
        ▲ 读写
   真实世界（数据库、文件系统、机器人本体）
```

| 角色 | 职责 |
|---|---|
| 模型 | 决策：这一步做什么、是否需要调用工具 |
| 宿主应用（Claude Desktop、你们写的脚本） | 运行模型、管理会话、决定是否允许调用 |
| 客户端 | 与某个服务端的连接：握手、列出工具、发送调用、接收结果 |
| 服务端 | 把真实能力封装成接口，负责鉴权与执行 |
| 后端服务 | 实际完成工作的系统（数据库、API、机器人控制器） |

一次调用分五步。出问题时，先判断卡在其中哪一步：

1. 发现：客户端询问服务端有哪些能力，服务端返回清单；
2. 成形：模型从清单中选择工具并填写参数；
3. 发送：客户端按协议格式把调用发出去；
4. 执行：服务端鉴权、校验并实际执行。这一步失败是常见情况；
5. 回灌：结果或错误返回客户端，进入模型上下文，开始下一轮。

对应的时序如下（GitHub 会渲染；若看不到图，按上面五步阅读）：

```mermaid
sequenceDiagram
  participant U as 用户
  participant H as 宿主应用（含客户端）
  participant M as 模型
  participant S as MCP 服务端
  U->>H: 把左手抬高 5 cm
  H->>S: initialize（握手：协议版本与能力）
  H->>S: tools/list
  S-->>H: [arm, get_ee_state, get_camera_image, ...]
  H->>M: 上下文加上工具清单
  M-->>H: 调用 get_ee_state(arm="left")
  H->>S: tools/call {"name":"get_ee_state","arguments":{"arm":"left"}}
  S-->>H: {"ok":true,"arms":{"left":{...}}}
  H->>M: 回灌结果
  M-->>H: 调用 move_pose_linear(...)
  H->>S: tools/call {...}
  S-->>H: {"ok":true,...}
  H-->>U: 已抬高 5 cm
```

第 2 步有一个容易被忽略的细节：模型是照着清单选的。工具名称、描述和参数说明写得是否清楚，直接决定它选得对不对。工具的 description 面向模型，它的内容决定模型如何判断，这一点在 §3 会反复出现。

### 0.5 服务端提供的三类原语

| 原语 | 由谁决定是否使用 | 含义 | 示例 |
|---|---|---|---|
| tools | 模型 | 可执行的函数：读取实时数据，或改变外部状态 | `send_email`、`move_pose_linear` |
| resources | 应用（宿主） | 只读数据，可被挂进上下文 | 一份日志、一张表 |
| prompts | 用户 | 预置的指令模板，通常是界面上的斜杠命令 | `/总结这份周报` |

可以用一句话记忆：tools 负责执行，resources 负责读取，prompts 负责提问方式。

此外还有两个进阶原语（sampling、elicitation），用于服务端反向请求模型或用户，本次用不到。

### 0.6 协议格式与传输方式

MCP 使用 JSON-RPC 2.0，报文就是普通 JSON：

```jsonc
// 客户端：有哪些工具？
{"jsonrpc": "2.0", "id": 2, "method": "tools/list", "params": {}}

// 服务端：工具清单（模型看到的就是这里的 name / description / inputSchema）
{"jsonrpc": "2.0", "id": 2, "result": {"tools": [
  {"name": "read_temperature",
   "description": "返回某城市当前温度（摄氏度）",
   "inputSchema": {"type": "object",
                   "properties": {"city": {"type": "string"}},
                   "required": ["city"]}}
]}}

// 客户端：执行
{"jsonrpc": "2.0", "id": 3, "method": "tools/call",
 "params": {"name": "read_temperature", "arguments": {"city": "beijing"}}}
```

承载这些报文的传输方式有两种，业务消息在 `initialize` 握手之后才开始收发：

| 传输方式 | 运行方式 | 适用场景 |
|---|---|---|
| stdio | 客户端把服务端作为子进程启动，通过标准输入输出传递 JSON | 本机、单用户，配置最简单；多数客户端只支持这一种 |
| Streamable HTTP | 服务端常驻，客户端通过 HTTP POST 访问一个 URL（可带 SSE 流） | 跨机器、多客户端、需要鉴权；Prime Lite 采用这一种 |

### 0.7 设计工具接口时的六个常见问题

这一节解释这 24 个工具为什么长成现在这样。你们现在是使用者，后续如果要自己封装服务端，这些问题都会遇到。

**一、只把已有 API 包一层，往往不好用。** Agent 的行为是非确定性的，底层接口如果缺少过滤、分页、排序这类确定性支持，数据量一大就容易出错。因此这里提供的是“下发目标加轮询进度”，而不是一次性返回整条轨迹。

**二、数据格式模型读不懂，等于没有。** 一个只返回 PDF 的文档服务，对模型几乎没有用处。因此相机工具默认把 720p 原样（不缩放）重编码成一张图像直接返回，而不是抛出原始码流。

**三、安全要在设计时考虑。** 能连上就能操作，因此需要鉴权、最小权限和审计。这里的做法是 Bearer token 加白名单：例如 `launch_policy` 只能启动注册表内的模型，不能执行任意命令。

**四、错误信息要让模型看得懂。** 直接抛出堆栈，模型只能道歉；说明原因和下一步，模型才可能调整。因此所有工具统一返回 `{"ok": false, "reason": "..."}`，不抛异常。

**五、工具并非越多越好。** 每个工具的描述都会占用上下文，数量过多时模型容易选错。因此这 24 个工具按用途分组，每组适用范围明确（见 §3）。

**六、本地与远程是两种部署形态。** 本机 stdio 速度快、隔离好；远程 HTTP 便于共享和扩容，但要处理网络与鉴权。这里选择远程方式，因为一台机器人需要多个客户端连接。

### 0.8 小结

```
真实世界（数据库、文件系统、机器人本体）
      ▲ 读写
MCP 服务端：把能力封装为 tools / resources / prompts，负责鉴权、校验与执行
      ▲ JSON-RPC（stdio 或 Streamable HTTP）
宿主应用与客户端：发现工具、执行调用、把结果放回上下文
      ▲ 上下文
模型：决定下一步是调用工具、修改参数，还是结束
```

三点结论：

1. Agent 由模型加一个“观察、决定、执行、回灌”的循环构成；
2. MCP 把循环中的执行环节标准化：能力可发现、调用有格式、结果有约定；
3. 工具描述是给模型看的说明书，写得好不好直接影响它的选择。

### 0.9 落到 Prime Lite

以上是通用知识。对应到 Prime Lite，情况要简单一些。

服务端代码已经写好（就是本仓库），但需要你们自己在这台 PC 上部署，不是开机就有。启动后它是一个名为 `motion_server` 的节点，把查看状态、获取图像、下发运动目标、切换策略封装成 20 个 tools。你们不需要实现服务端，只需要作为宿主应用和客户端接入。

于是工作集中在两件事上：

1. 连上它（§2）；
2. 在 §0.1 的循环里，用这 24 个工具实现任务逻辑（§4 提供了可直接套用的示例）。

接下来两章分别说明系统结构与连接方式。

---

## 1. 系统结构

### 1.1 概览

一台双臂、带三路相机的移动操作机器人。底层是自研运控（MIT 与 CSP 两类控制器，100 Hz 插值升频）；上层可以接多种策略模型，例如 OpenPI、Diffusion Policy（DP）、ACT、GR00T、PhysBrain VLA；同时支持录制 LeRobot 格式的数据。LeRobot 是开源工具链与数据格式标准，本身不是某个策略模型。

MCP server 处在“人和 Agent 的指令”与“机器人 30 Hz 动作流”之间。

用 §0.4 的说法：② 层的 Agent 是宿主应用与客户端，③ 层的 `motion_server` 是服务端，这条连接是这台机器人对外的唯一入口。

### 1.2 分层结构

```
┌─────────────────────────────────────────────────────────────────────┐
│ ① 交互应用层      各队自行开发的前端（任务描述、状态展示、按钮等）        │
├─────────────────────────────────────────────────────────────────────┤
│ ② 编排调用层      数据算力编排            本体技能编排                │
│                   （ckpt 管理 / 在线数据）  （有限状态机 / Agent）      │
│                                                  │                    │
│                                        ╔═════════▼═════════╗          │
│                                        ║   MCP tools       ║  ← 你在这里
│                                        ╚═════════╤═════════╝          │
├───────────────────────────────────────────────────┼───────────────────┤
│ ③ 策略生成层   训练与数据工具：OpenPI · LeRobot · GR00T · PhysBrain VLA│
│                裁决器（谁在产生指令）  遥操：ArucoUMI / VR / 同构       │
│                MCP 插值器（≈0.01 Hz 指令 → 30 Hz 动作流） ← 本仓库落地  │
│                数据录制：RoboDriver                                    │
├───────────────────────────────────────────────────┼───────────────────┤
│ ④ 运动控制层   关节透传 / 末端柔顺（阻抗）+ IK（MoveIt→Pinocchio）      │
│                底盘运控 / 插值升频 100 Hz                              │
├───────────────────────────────────────────────────┼───────────────────┤
│ ⑤ 硬件抽象层   MIT：zero_torque / hold / tracking 控制器              │
│                CSP：csp_monitor / csp_hold / csp_tracking             │
│                三路相机（头 + 左右腕）/ 仿真接口（RoboTwin2.0、SAPIEN）│
└─────────────────────────────────────────────────────────────────────┘
```

图中 ③ 层的 LeRobot 属于训练与数据工具链，负责数据格式、采集与训练流程，它本身不是某一个策略模型。
OpenPI、GR00T、PhysBrain VLA 是模型或模型框架；Diffusion Policy、ACT 是可以在这一生态下训练的小型策略模型。

mermaid 版本（GitHub 会自动渲染）：

```mermaid
flowchart TB
  A["① 交互应用层<br/>各队开发的前端"] --> B["② 编排调用层<br/>数据算力编排 · 本体技能编排（Agent）"]
  B -->|"MCP tools（24 个）"| C["③ 策略生成层<br/>训练与数据工具 · 裁决器 · 遥操 · MCP 插值器"]
  C --> D["④ 运动控制层<br/>关节透传 · 柔顺+IK · 底盘 · 100 Hz 升频"]
  D --> E["⑤ 硬件抽象层<br/>MIT/CSP 控制器 · 三路相机 · 仿真接口"]
```

### 1.3 各层职责与参与范围

| 层 | 职责 | 是否需要参与 |
|---|---|---|
| ① 交互应用层 | 面向人的前端：任务描述、状态展示、操作按钮 | 需要。在 MCP 之上自行开发（网页、语音、命令行均可），我们不提供参考实现 |
| ② 编排调用层 | Agent 或状态机把任务拆成步骤，通过 MCP 调用工具（§0.4 的宿主应用与客户端在这一层） | 需要，这是主要工作 |
| ③ 策略生成层 | 训练与加载模型；裁决当前由谁产生指令；把低频指令插值为 30 Hz（服务端在这一层） | 仅通过工具间接使用，例如 `launch_policy` |
| ④ 运动控制层 | 把目标转换为电机指令：限速、逆解、柔顺、100 Hz 升频 | 不需要，但会受其限速约束 |
| ⑤ 硬件抽象层 | 电机控制器、相机驱动、仿真后端 | 不需要 |

概括地说，需要关心的是两件事：② 层下发什么指令，以及 ① 至 ⑤ 层中哪些约束会导致指令被拒绝。

### 1.4 为什么需要独立的服务进程

原因是频率不匹配。

Agent 的节奏由事件驱动：一次工具调用之后可能间隔数百毫秒到数秒，约 0.01 至 1 Hz。运控要求每 33 毫秒收到一帧目标（30 Hz），并且超过 60 毫秒没有新帧就会判定超时并原地保持（DWELL）。

如果让 Agent 直接产生这 30 Hz 的流，网络抖动和调用延迟会立刻反映为动作卡顿：日志上看是机器人一顿一顿，实际原因是没有进程按时下发目标。

因此中间放了一个常驻进程：

```
Agent ──MCP──► motion_server（常驻节点）
                  ├─ 把一个目标插值为 30 Hz 的小步序列
                  ├─ 每一拍只做不阻塞的工作（网络与规划在别处完成，结果排队等待取用）
                  ├─ 先校验目标（越界或超范围时当场拒绝，并说明原因）
                  └─ 决定这一拍的动作来自 Agent 指令还是某个学习策略
```

最后一条就是架构图中的裁决器：同一时刻只有一个来源在下发指令。因此不需要担心自己的指令和其他策略互相冲突，这由服务端统一处理。

回到 §0.1 的循环：工具调用走到“执行”这一步就返回了，返回的是目标已被接受，不是动作已完成。真正的 30 Hz 流在服务端内部继续运行。下发目标与确认到位是两件事：前者是一次工具调用，后者靠轮询 `get_status`（§3.2）。

### 1.5 术语表

| 术语 | 说明 |
|---|---|
| MCP | 模型调用工具的标准协议。这里用它将机器人能力封装为 20 个函数 |
| Tool | 可被模型调用的函数，包含名称、参数、返回值以及给模型看的说明 |
| 末端 | 手部：腕部法兰与夹爪尖。位姿由位置 (x, y, z) 与姿态（四元数）组成 |
| 关节空间、笛卡尔空间 | 前者直接给出 7 个关节角，后者给出手部位置与姿态 |
| 逆解 | 已知手部位姿反算关节角，由运控层完成 |
| 策略、VLA | 用数据训练的模型，输入画面与指令，输出动作。VLA 指 Vision-Language-Action |
| 遥操 | 人通过 VR、主从臂或标记带着机器人运动，主要用于采集数据 |
| rad、四元数 | 角度单位，1 rad 约 57 度；`qx, qy, qz, qw` 表示姿态，长度必须为 1 |

---

## 2. 连接与配置

这一节配置的是 §0.4 中的两样东西：你们的客户端（宿主应用加连接）与传输方式。服务端运行在这台 PC 上，采用 Streamable HTTP；连接所需的是你们自己设定的地址与 token。

### 2.1 网络

PC 的 IP 由各队自行设定，你们的开发机也有自己的 IP，两者必须互通。最简单的判断是执行 `ping <PC 的 IP>`。通了再往下走；不通先解决这一层，不要急着调代码。

### 2.2 使用现成客户端

Claude Desktop、Cline、Continue 一类客户端大多只支持 stdio，而这里的服务是 HTTP，中间需要一个桥接工具，常用的是 `mcp-remote`：

```json
{
  "mcpServers": {
    "prime-lite": {
      "command": "npx",
      "args": [
        "-y", "mcp-remote",
        "http://<PC 的 IP>:8765/mcp",
        "--header", "Authorization: Bearer <你们设定的 token>"
      ]
    }
  }
}
```

* Claude Desktop 写入 `claude_desktop_config.json`，Cline、Continue 写入各自配置中的 `mcpServers`；
* 部分新版客户端支持直接填写远端地址，那样不需要桥接，填 URL 与 header 即可；
* 配置完成后重启客户端，确认能列出工具。看到 `capabilities`、`get_camera_image` 等名称即表示连接成功。

接入后建议先调用 `capabilities()`，一次性确认连接状态与当前可用能力。

### 2.3 使用 Python 客户端

需要自己写 Agent 的走这条路。先执行 `pip install "mcp>=1.8"`：

```python
import asyncio, json
import httpx2                                    # mcp 2.x 的 HTTP 依赖
from mcp import ClientSession
from mcp.client.streamable_http import streamable_http_client

URL, TOKEN = "http://<PC 的 IP>:8765/mcp", "<你们设定的 token>"

async def main():
    headers = {"Authorization": f"Bearer {TOKEN}"}
    async with httpx2.AsyncClient(headers=headers, timeout=15.0) as http:
        async with streamable_http_client(URL, http_client=http) as streams:
            async with ClientSession(streams[0], streams[1]) as s:
                await s.initialize()
                print([t.name for t in (await s.list_tools()).tools])

                # 每个工具都返回 JSON 文本，json.loads 后即可使用
                caps = json.loads((await s.call_tool("capabilities", {})).content[0].text)
                print("模式:", caps["available_modes"], "frame:", caps["pose_frame"])

                await s.call_tool("arm", {"confirm": True})     # 开始接受运动指令
                await s.call_tool("move_joints_linear",
                                  {"named": {"left_elbow_pitch": 0.3}, "speed_scale": 0.2})

asyncio.run(main())
```

如果使用 mcp 1.x，工厂函数名为 `streamablehttp_client(url, headers={...})`，返回值多一个元素，其余相同。也可以直接使用 [`examples/hackathon_probe.py`](../examples/hackathon_probe.py)，该脚本兼容两个版本，且只读。

### 2.4 使用 curl 检查连接

排查连接问题时，curl 最直接：

```bash
curl -sS -X POST http://<PC 的 IP>:8765/mcp \
  -H 'Content-Type: application/json' \
  -H 'Accept: application/json, text/event-stream' \
  -H 'Authorization: Bearer <token>' \
  -d '{"jsonrpc":"2.0","id":1,"method":"initialize","params":{}}' -D -
```

结果判读：

* 返回 200 且响应头含 `Mcp-Session-Id`，说明连接正常；
* 返回 401 或 403，说明 token 不正确，这是协议层的校验；
* 连接失败或超时，检查地址、端口与网段。

如果仍然不通，按“地址与端口、token、网段”三项依次核对。

---

## 3. 工具参考

按 §0.5 的分类，这 20 个全部属于 tools，resources 与 prompts 尚未暴露。因此“读取状态”和“让机器人运动”在协议层面是同一件事：一次工具调用。

每个工具的“局限”一节请一并阅读。按 §0.4 第 2 步，那是模型判断是否可用、能否成功的依据，也常常是它拒绝指令的原因。

### 3.1 总表

| 组 | 工具 | 说明 | 备注 |
|---|---|---|---|
| 会话 | `capabilities` | 本机支持的接口、维度、frame、限速 | 建议第一个调用 |
| 会话 | `arm` | 开始接受运动指令 | 需要 `confirm=true` |
| 会话 | `disarm` | 停止接受新指令，保留会话 | 不会主动停止运动 |
| 会话 | `stop` | 停止下发、取消规划、解除 arm | 之后需重新 arm |
| 会话 | `hold` | 冻结当前输出，保持 arm | 之后可以继续下发 |
| 状态 | `get_joint_state` | 关节角度、速度、力矩，附 `age_s` | 单位 rad 与 m |
| 状态 | `get_ee_state` | 末端位姿与差分估计的速度 | 数据来自 TF |
| 状态 | `get_gripper_state` | 夹爪开度 | 抓取后用于确认 |
| 状态 | `get_status` | arming、轨迹进度、规划状态、下游状态 | 最常使用 |
| 视觉 | `get_camera_image` | 头部、左腕、右腕最新一帧 | 见 §3.2 |
| 深度 | `get_depth_image` | 头部 RealSense 一帧深度（米）+ 内参，可顺带体素降采样/内联预览；头部是 usb_cam 时返回可行动的报错文字 | 见 §3.3 |
| 深度 | `get_point_at_pixel` | 给一个 RGB 像素，返回相机坐标系三维点（深度反投影） | 只取一个点时用它，比整片点云便宜 |
| 运动 | `move_joints_linear` | 关节空间等速插值 | 最稳定，建议先用它 |
| 运动 | `move_pose_linear` | 位置直线与姿态 slerp | 仅限小范围 |
| 运动 | `move_pose_global` | MoveIt 规划后重定时 | 异步执行，适合大范围 |
| 夹爪 | `set_gripper` | 设定夹爪开度（米） | 张开与闭合都使用它 |
| 策略 | `list_policies` | 白名单、进程状态、当前 prompt | 见 §3.4 |
| 策略 | `policy_health` | 探测推理服务是否存活 | 启动后轮询 |
| 策略 | `launch_policy` | 启动一个已注册的策略服务 | 需要 `confirm=true` |
| 策略 | `stop_policy` | 停止该服务 | 会先交还控制权 |
| 策略 | `set_active_policy` | 交出或收回关节通道 | 需要 `confirm=true` |
| 策略 | `set_policy_prompt` | 下发子任务描述 | 下一个动作块生效 |

返回值只有两种形态：成功为 `{"ok": true, ...}`，被拒为 `{"ok": false, "reason": "..."}`。`reason` 是英文句子，写明原因与建议的下一步。工具不会抛出异常。

### 3.2 状态与图像

**`capabilities()`：先确认它能做什么。** 返回包含 `rate_hz`、`available_modes`（`pose` 或 `joints`）、`pose_frame`、`interfaces`（本机开启的运动接口）、`limits`、`armed`、`cameras`（三路相机状态）。

判断能否做大范围移动，看 `interfaces` 中是否包含 `pose_global`。若没有，说明规划器未启动，`move_pose_global` 会被拒绝。

**`get_status()`：确认当前在执行什么。** 常用字段如下：

```jsonc
{"ok": true, "status": {
  "armed": true, "stopped": false, "mode": "joints",
  "plan":      {"progress": 0.42, "remaining_s": 1.8},   // 当前轨迹
  "planning":  {"arm": "left", "elapsed_s": 2.1},        // 非空表示正在规划
  "last_plan_error": null,                                // 规划失败的原因
  "downstream": {"available": true, "state": "TRACKING"} // 运控层状态
}}
```

轮询该接口比猜测动作是否完成更可靠：`plan.progress` 到 1.0 表示已到位。

**`get_joint_state()` 与 `get_ee_state()`：两种视角的当前状态。** 前者返回关节量（rad 与 m），后者返回末端位姿（`world_root` 坐标系下）以及一个差分估计的速度。注意“估计”二字：它由相邻两帧 TF 相减得到，抖动明显，不宜当作标定后的传感器数据使用。

**`get_camera_image()`：获取图像。**

```jsonc
{"camera": "head",          // 也可取 all / left / right / wrist_left / wrist_right
 "max_width": 1280,        // 默认 720p 原样（不放大）；640 省上下文；0 不缩放
 "quality": 75,             // 30 至 95
 "wait_s": null,            // 不给就用 camera_wait_s(2.0 s)；超时即失败，不会给旧图
 "rotate_deg": 0,           // 腕部相机为侧装，需要摆正时填 90
 "save_path": ""}           // 可选：同时保存到磁盘
```

返回内容为文本加一张图像。文本包含 `age_s`（该帧的年龄）、原始尺寸与返回尺寸，图像直接交给模型。

* `age_s` 大于 0.5 时需要谨慎，画面可能已不是当前场景；
* `camera="all"` 一次返回三张（头、左腕、右腕）。三张不是同一时刻拍摄，相差几帧属于正常；
* 某一路没有数据时，该路会出现在 `errors` 中，不会返回黑图。

**`get_gripper_state()`：抓取后确认结果。**

```jsonc
{"ok": true,
 "travel_m": 0.047,
 "grippers": {"left": {"opening_m": 0.0123, "opening_fraction": 0.26}}}
```

`opening_m` 为单指位移，单位米。判断是否夹到物体的常用方法是在闭合动作结束后再读一次：空夹时两指会靠到接近 0，夹到物体时会停在物体宽度的一半左右。该值是位置而不是力，接触力由运控层的 `gripper_torque_limit` 限制，这里读不到。

另有一个“限速斜坡加接触即停”的版本正在评审。该版本落地后，`capabilities().tools` 中会多出 `open_gripper` 与 `close_gripper`，届时抓取优先使用 `close_gripper`。请以 `capabilities()` 的返回为准，文档可能晚于代码。

### 3.3 运动与夹爪

几条共同规则：同一时刻只保留一个目标；速度只能降低（`speed_scale` 取 0.05 至 1.0）；单条轨迹最长 30 秒；`expires_s` 到点会冻结并计数。动作到位后仍按 30 Hz 重发最后一个目标，否则下游 60 毫秒即判定超时。

**`move_joints_linear()`：最稳定的方式。**

```jsonc
{"named": {"left_shoulder_pitch": -0.3, "left_elbow_pitch": 0.6},  // 推荐按名称传入
 // 也可以 "positions": [16 个数]（顺序错误会导致碰撞，见 §3.5）
 "speed_scale": 0.3,     // 0.05 至 1.0，只能更慢
 "duration_s": null,     // 可选：最短时长
 "expires_s": null}      // 可选：到该时刻仍未走完则冻结
```

返回 `{"ok": true, "status": {...}}`。该调用不等待动作完成，进度通过 `get_status` 查看。

**`move_pose_linear()`：小范围调整。** 位置走直线、姿态做 slerp，逆解由运控完成。

```jsonc
{"arm": "left", "x": 0.32, "y": 0.02, "z": 0.19,
 "qx": 0, "qy": 0, "qz": 0, "qw": 1,   // 单位四元数
 "speed_scale": 0.2}
```

该接口有一条硬限制：目标与当前末端的距离超过 0.15 米或姿态偏差超过 0.60 弧度（约 34 度）时会被拒绝。原因是这条路径是笛卡尔直线，没有路径规划，跨度大时可能碰撞或无法到达。更远的目标请使用 `move_pose_global`。

**`move_pose_global()`：大范围移动，异步执行。**

```jsonc
{"arm": "right", "x": 0.55, "y": -0.20, "z": 0.30, "qx": 0, "qy": 0, "qz": 0, "qw": 1,
 "speed_scale": 0.5}
```

调用会立即返回 `{"ok": true, "status": {"planning": {...}}}`，之后在后台进行：

```
规划中（旧轨迹冻结，机器人保持不动）
   ├─ 成功：按限速自动下发，plan.progress 从 0 增长到 1
   ├─ 失败或超时（10 秒）：写入 get_status().last_plan_error，机器人不动
   └─ 又下发了新目标：旧请求按 request_id 丢弃
```

因此不要在调用后立即下发下一个目标，应先轮询 `get_status`。该接口只支持单臂。

**夹爪：只有一个入口。**

```jsonc
{"arm": "left", "opening_m": 0.045}   // 单位米，单指量；0 为闭合，0.047 为全开
```

`set_gripper` 只写入目标值，从下一拍开始生效（位姿模式下随下一个位姿目标一起下发），中间不做平滑，也没有接触检测。由此有两点需要注意：

* 闭合时不要一步到位。直接写 `0.0` 会让夹爪以控制器允许的最快速度撞上去。稳妥的做法是分两步：先到 `0.02`，读一次 `get_gripper_state`，再到 `0.005` 或 `0.0`；物体较薄时，停在物体宽度的一半附近即可。
* 夹持力不在这一层。它由运控的 `gripper_torque_limit`（默认 0.25 牛米）限制，这里没有力度参数。

另有一个常见误解：`opening_m` 越小并不代表夹得越紧，它只表示目标位置。

### 3.4 策略接管（进阶）

先明确预期：两天内从头训练一个 VLA 并不现实。这一量级的模型需要几十到上百小时的示教数据，覆盖多视角与多种物体，训练通常需要多块数据中心级显卡排队数小时以上，不是靠熬夜能弥补的差距。

两天内更可行的是小一号的模仿学习模型，例如 Diffusion Policy（DP）或 ACT：几十条示教、单张消费级显卡、数小时训练，配合“粗定位交给模型、最后 2 厘米用手写代码”的混合方式，是这类比赛中较常见的方案。

在决定做策略之前，建议先自评三个维度。任一维度明显不足，就不宜把两天押在上面。

| 维度 | 需要回答的问题 | 不足的表现 |
|---|---|---|
| 算力 | 有几张什么型号的卡、能独占多久、排队需要多久 | 一张卡还要与其他训练任务争用 |
| 数据 | 能采集多少条示教、同一任务的一致性如何、相机视角是否足够 | 只有十几条，且每次摆位都不同 |
| 验证时间 | 训练之外留了多少时间在真机上调试 | 训练完直接上场，没有调参与失败预案 |

如果已经有可用的 checkpoint，或者只想接入一个现成服务，工具用法如下：

* `list_policies()`：列出已注册的 checkpoint 及其状态（`stopped`、`running`、`external`）和当前 prompt；
* `launch_policy(name, confirm=true)`：启动推理进程，不等待就绪；
* `policy_health(name)`：轮询到 `ok: true` 才算启动完成；
* `set_policy_prompt("抓起红块")`：下发子任务描述，下一个动作块生效；
* `set_active_policy(name, confirm=true)`：把关节通道交给模型；`set_active_policy("")` 收回。

策略生效期间，4 个动作工具（三条运动接口与 `set_gripper`）都会被拒绝，返回信息会提示先调用 `set_active_policy('')`。这是设计如此：一条通道只允许一个写入方。`stop`、`hold`、`disarm` 始终可用。

### 3.5 单位、顺序与坐标系

| 项目 | 正确做法 |
|---|---|
| 关节顺序 | 16 维顺序为左臂 7 个、右臂 7 个、左爪、右爪（附录 A）；不确定时使用 `named` 传入 |
| 单位 | 关节用 rad，夹爪与位移用 m。夹爪使用米，不是 0 至 1 的归一化值（0 为闭合，0.047 为全开） |
| 坐标系 | 位姿均在 `world_root` 下；`qx, qy, qz, qw` 为单位四元数，需要归一化 |

速度上限（本机默认值）：线速度 0.05 米每秒，角速度 0.5 弧度每秒，关节 0.5 弧度每秒。`speed_scale` 只能在此基础上降低。

---

## 4. 常用操作示例

以下示例都是 §0.1 循环的一次具体展开：观察、决定、执行、再次观察。把这些 `call(...)` 换成由模型决定，就得到一个完整的 Agent。

示例假设已经调用过 `arm(confirm=True)`，且 `capabilities()` 中存在对应接口。

### 示例 1：只读自检

```python
caps   = call("capabilities")
status = call("get_status")
joints = call("get_joint_state")
ee     = call("get_ee_state")
img    = call("get_camera_image", camera="head", max_width=480)
```

判断标准：`age_s` 均较小（小于 0.2 秒）；`cameras` 中头部 `available` 为 true；`interfaces` 包含计划使用的接口。

### 示例 2：关节预位

```python
call("arm", confirm=True)
call("move_joints_linear",
     named={"left_shoulder_pitch": -0.2, "left_elbow_pitch": 0.5,
            "right_shoulder_pitch": -0.2, "right_elbow_pitch": 0.5},
     speed_scale=0.2)
wait_until_done()          # 轮询 get_status，直到 status.plan.progress 为 1.0
```

### 示例 3：小范围微调

```python
ee = call("get_ee_state", arm="left")["arms"]["left"]
x, y, z = ee["position"]
call("move_pose_linear", arm="left", x=x, y=y, z=z - 0.03,        # 向下 3 厘米
     qx=ee["orientation"][0], qy=ee["orientation"][1],
     qz=ee["orientation"][2], qw=ee["orientation"][3],
     speed_scale=0.15)
```

要点是使用当前位姿加小偏移，不要凭空写绝对坐标。

### 示例 4：大范围移动

```python
call("move_pose_global", arm="right", x=0.55, y=-0.2, z=0.3,
     qx=0, qy=0, qz=0, qw=1, speed_scale=0.5)
while True:
    st = call("get_status")["status"]
    if st["planning"]:          time.sleep(0.2); continue
    if st["last_plan_error"]:   raise RuntimeError(st["last_plan_error"])
    if (st["plan"] or {}).get("progress", 0) >= 1.0: break
    time.sleep(0.2)
```

### 示例 5：抓取一次

```python
call("set_gripper", arm="left", opening_m=0.045)   # 张开
call("move_pose_linear", arm="left", ...)          # 移到物体上方
call("move_pose_linear", arm="left", ...)          # 下降 2 至 3 厘米
call("set_gripper", arm="left", opening_m=0.020)   # 闭合分两步
time.sleep(0.5)
call("set_gripper", arm="left", opening_m=0.005)   # 再逼近，避免一步撞到底
time.sleep(0.5)
g = call("get_gripper_state")["grippers"]["left"]
print("当前开度:", g["opening_m"])                  # 停在物体宽度附近说明夹到
call("move_pose_linear", arm="left", ...)          # 抬起
```

分两步的原因：这一版 `set_gripper` 没有接触检测，闭合速度由运控决定。分两步可以先缩小距离，再走最后一段，减小冲击。

### 示例 6：接入学习策略

```python
call("launch_policy", name="pi05_lite", confirm=True)
while not call("policy_health", name="pi05_lite")["ok"]:
    time.sleep(2)
call("set_policy_prompt", "pick up the red block")          # 子任务描述
call("set_active_policy", name="pi05_lite", confirm=True)   # 交出关节通道
...                                                         # 观察执行情况
call("set_active_policy", "")                               # 收回控制权
call("stop_policy", name="pi05_lite")                       # 释放显存
```

---

## 5. 安全与多机隔离

### 5.1 安全边界

1. 不 arm 不动。`arm(confirm=true)` 是服务端的开关，它保证的是有人确认过，不能保证安全。
2. 服务端只做平滑，不做兜底。限幅与关节限位在运控层；MCP 这一层只负责插值、限速与超时冻结。不要把它当作安全装置。
3. 被拒是保护机制。超范围、缺少反馈、模式不匹配时，服务端会当场拒绝并说明原因，不会勉强执行。
4. 没有急停兜底。Lite 是 3D 打印样机，目前既没有物理急停按钮，也没有实现软件急停。能立刻停止它的是断电。因此速度要从小开始，人不要站在运动范围内，电源开关放在手边。
5. `stop()` 不等于停住。它停止下发、取消规划并解除 arm；下游会按自己的超时策略保持或 DWELL。

### 5.2 ROS_DOMAIN_ID 与多机隔离

每队至少一台 Lite，不是共用。但各队的机器人、PC、开发机与路由器都在同一张局域网内，而 ROS 2 默认通过 DDS 组播自动发现节点：同一网段、同一 domain 下的所有节点会互相可见。

后果是“串台”：`ros2 node list` 中出现其他队伍的节点，`ros2 topic list` 中出现其他机器人的话题。轻则日志被干扰、调试时连错对象；重则当两队使用同名话题时（例如 `/lite_move_controller/joint_target`、`/lite_move_controller/enable`、`/lite_mcp/stop`），一条指令可能被发送到其他队伍的机器人上，或者自己的 `stop` 停掉了别人正在执行的动作。这属于安全问题，不能当作小麻烦处理。

因此第一步是给每队分配唯一的 `ROS_DOMAIN_ID`，再开始写代码：

```bash
# 每个终端、每个进程都需要这个环境变量，包括启动 MCP server 的终端
export ROS_DOMAIN_ID=27          # 取 1 至 101，每队一个，在队内白板上登记
```

几条经验：

* 写进 `~/.bashrc`。否则新开终端会漏掉，表现为“有时连得上，有时连不上”；
* 同一队的设备使用同一个编号（PC 与开发机保持一致），不同队必须不同；
* 修改后重启所有 ROS 进程，包括 MCP server、运控与相机。中途改号会出现一半节点在旧 domain 的情况；
* 自检方式：`ros2 node list` 应当只显示本队的节点。出现陌生名称时，先怀疑 domain 冲突；
* `ROS_LOCALHOST_ONLY=1` 可以让节点只在本机发现，但这样开发机就连不到 PC，除非全部程序都跑在 PC 上。

### 5.3 拒绝原因的常见形式

`reason` 中出现下列内容时，基本可以判断原因：

| `reason` 中的关键词 | 含义 | 处理方式 |
|---|---|---|
| `requires confirm=true` | 未显式确认 | 补上 `confirm: true` |
| `no ... channel wired` | 本机未开启该接口 | 查看 `capabilities().available_modes` |
| `farther than 0.15 m` 或 `0.6 rad` | 触发位姿直通的小范围限制 | 改用 `move_pose_global`，或拆成两步 |
| `policy '...' drives the joint channel` | 策略正在占用通道 | 先调用 `set_active_policy("")` |
| `not answering` 或 `is not running` | 推理服务未启动 | 调用 `launch_policy` 并轮询 `policy_health` |
| `no frame` 或 `reach the node first` | 相机没有数据 | 查看 `capabilities().cameras` |
| `no state provider` | 本机未接入状态源 | 联系工程师，与你们的代码无关 |

---

## 6. 故障排查

遇到问题时，先做三件事：

1. 读 `reason`。被拒时它写明了原因与建议的下一步，这不是异常，是专门返回给模型的信息；
2. 调用 `get_status()`，确认当前在执行什么、卡在哪一步、`last_plan_error` 是什么；
3. 取一张图像。`get_camera_image` 通常比任何推测都直接。

这三步不足时，使用 ROS 2 的常规手段：`ros2 node list`、`ros2 topic list`、`ros2 topic echo`、`ros2 topic hz`，以及节点日志。仍无法定位再联系维护者，并附上这三步的结果，比只描述“它不动”更有帮助。

---

## 7. 选题建议

用 §0.1 的循环来拆题比先想题目更有效：先确定观察手段（状态还是图像）、再确定决策者（模型还是规则）、最后确定收尾与失败处理（超时怎么办、被拒怎么办）。

比较可行的方向：

1. 自然语言任务编排：把“把方块放进盒子”拆成预位、对准、夹取、抬起、放置，全过程用状态与图像闭环；
2. 基于图像的决策：用 `get_camera_image` 判断物体在左还是右、是否被遮挡，据此选择手臂；
3. 抓取策略对比：对同一物体比较一步闭合与分两步逼近的成功率，并记录每次的最终开度；
4. 安全监督器：监控 `get_status` 与图像，发现异常时调用 `hold()` 或 `stop()`。这对应设计模式中的 guardrail 或 supervisor：决策与执行分离，风险动作由监督方处理；
5. 语音或文本驱动的技能库：把常见动作封装为带校验的技能函数（预位、抓取、放置、递送），通过语言调用；
6. 策略与手写编排混合：模型负责粗定位，手写代码负责最后 2 厘米的精细对准。

不建议的方向：

* 修改运控参数、修改限幅、绕过 `arm`；
* 要求 5 厘米每秒以上的速度，或超出范围的大跨度运动；
* 让模型在无人看管时长时间连续运行；
* 追求开环的毫米级精度，应先做闭环再谈精度。

---

## 8. 延伸阅读

| 想了解 | 参考 |
|---|---|
| 24 个工具的完整参数、返回值、局限与适用场景 | [`mcp_usage.md`](mcp_usage.md) |
| 设计取舍（仲裁、异步规划、失败语义） | [`DESIGN.md`](DESIGN.md) |
| 与其他包（运控、MoveIt、策略、视觉）的关系 | 仓库根 [`README.md`](../README.md) |
| 策略层抽象，用于接入其他模型 | `dcpolicy`（`lite_abstract_policy_source`） |
| MCP 协议规范 | <https://modelcontextprotocol.io> |
| Agent 设计模式（§0 的来源） | *Agentic Design Patterns* 第 10 章，<https://github.com/evoiz/Agentic-Design-Patterns> |

---

## 附录 A：16 维关节顺序

| 序号 | 名称 | 单位 | 说明 |
|---|---|---|---|
| 1 | `left_shoulder_pitch` | rad | 左肩前抬 |
| 2 | `left_shoulder_roll` | rad | 左肩外展 |
| 3 | `left_shoulder_yaw` | rad | 左肩旋转 |
| 4 | `left_elbow_pitch` | rad | 左肘 |
| 5 | `left_wrist_yaw` | rad | 左腕偏航 |
| 6 | `left_wrist_roll` | rad | 左腕翻滚 |
| 7 | `left_wrist_pitch` | rad | 左腕俯仰 |
| 8 至 14 | `right_*` | rad | 与左侧对应 |
| 15 | `left_gripper` | m | 左夹爪单指位移（0 至 0.047） |
| 16 | `right_gripper` | m | 右夹爪单指位移（0 至 0.047） |

## 附录 B：不经过 MCP 的两条通道

* `/lite_mcp/status`：ROS 话题，JSON，2 Hz，与 `get_status()` 同源，可用 `ros2 topic echo` 查看；
* `/lite_mcp/enable`、`/lite_mcp/stop`：ROS 服务，等价于 `arm(confirm=true)` 与 `stop()`。

联系维护者时直接说明这两个名称，可以省去一半沟通成本。

---

*本文档由 Lite 事业部维护，版本 1.0（2026 年 11 月）。英文版见 [`hackathon_guide.en.md`](hackathon_guide.en.md)；PDF 交付版按线下（邮件附件）分发，可用 `scripts/render_guide_pdf.py` 本地重出。*
*如需修改，建议先 fork 后自行调整，再把结果发给维护者；不建议直接向本仓库提交。*
