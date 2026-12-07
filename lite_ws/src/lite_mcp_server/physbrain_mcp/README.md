# physbrain_mcp（本仓库内的视觉定位服务）

> 随 `lite_mcp_server` 仓库一起分发，是同一仓库里的**独立进程**，不依赖 ROS。
> 仓库级说明见 [`../README.md`](../README.md) 第 9 节；使用者文档见
> [`../docs/physbrain_guide.md`](../docs/physbrain_guide.md)。

**给 agent 用的对象定位服务**：一个常驻的 MCP 服务（Streamable HTTP + Bearer Token），
只做一件事——**指出某个特定对象在图像中的位置**。

> 怎么连、参数与返回、可抄的配方、排障表见 **[`../docs/physbrain_guide.md`](../docs/physbrain_guide.md)**。
> 本文只讲设计思路与边界。

## 1. 它解决的问题

agent 在动之前得先知道**目标在图像的哪个像素**。这件事交给 VLM 有两个工程麻烦：
模型服务是 HTTP、有冷启动、一次只吃一个请求；而坐标与图像的约定
（归一化还是像素、要不要缩放、路径能不能随便给）散落在每个客户端里。

本服务只做一件事：**把"给定对象 → 图像中的位置"收成一个契约明确的工具，
并替调用方扛住并发、坐标换算和图像沙箱。**

```
agent ──MCP(HTTP, Bearer)──► physbrain_mcp
                               ├─ pb_capabilities   能力/模型/限制/边界
                               └─ pb_locate         指出对象位置（回标注图）
                                    │
                                    └─ HTTP ──► Ollama(PhysBrain 1.5)
```

## 2. 设计决策

**① 能力面刻意只保留一件事。**
定位在这个模型上稳定：目标明确、输出短、**可复核**（回一张标注图）。
而自由描述、多目标框选、步骤规划在同样的模型上输出质量参差——它们在演示里看着能用，
现场会变成"agent 拿着看似合理但错误的输入去动"。与其交付一个会答歪的工具，
不如把边界写清楚。这是本项目最重要的一条取舍。

**② 坐标双单位，归一化与像素一起给。**
Qwen3-VL 系默认吐 0-1000 归一化，调用方几乎都要换算成像素。两边都给，
`coordinate_space` 说明判定依据（全部分量 ≤ 1000 视为归一化）。

**③ 回一张标注图，让结果可核对。**
定位是要拿坐标去动的，动错代价高。标注图让人**用眼睛复核**这次指的到底是不是那个东西，
比任何置信度数字都实在。这也是"只做稳定能力"的一部分：输出自带验证手段。

**④ 图像输入只认 base64 与沙箱内路径。**
不接受任意本地路径——否则"看图工具"等于任意文件读取。沙箱由 `image_allow_dir` 指定，
与 `lite_mcp_server` 的 `get_camera_image(save_path=...)` 天然衔接。

**⑤ 并发上限 1 + 有界排队。**
模型加视觉塔就占掉大半显存，同时两个推理会爆。闸门是 1；排队超过 `queue_wait_s`
返回 `ok:false + retry_after_s`，让 agent 按节奏重试，而不是撞超时。

**⑥ 档位不给调用方。**
模型由 `default_tier` 决定，工具面不暴露 `tier` 参数。少一个旋钮就少一类"切档导致
冷启动变慢"的现场问题。

**⑦ 工具描述即契约。**
docstring 强制三段 Purpose / Limitations / Use when，纯英文 ASCII；
`tests/test_descriptions.py` 用 AST 守，并且**断言注册的工具集合恰好是两个**——
防止以后有人顺手把不稳定能力加回来。

**⑧ 鉴权拒绝裸奔。**
非 loopback 却没配 token 时**拒绝启动**，不给"先跑起来再补安全"留默认路径。

## 3. 与其它组件的关系

| 组件 | 它是什么 | 本服务怎么用它 | 边界（不做什么） |
|---|---|---|---|
| Ollama + PhysBrain 1.5 | 模型服务 | 唯一推理后端，HTTP 调用 | 不训练、不量化、不改模型 |
| `lite_mcp_server` | 机器人的运动 MCP 服务 | 无代码依赖；共享图像文件（相机 `save_path` ↔ 本服务 `image_path`） | 不动机器人、不下发轨迹 |
| openpi / 策略子进程 | 学好的动作策略 | 无关 | 不拉起策略、不做动作解码 |
| MCP SDK（`mcp>=1.8`） | 协议实现 | `mcp_compat` 兼容 v1 `FastMCP` 与 v2 `MCPServer` | 不锁定 SDK 大版本 |

## 4. 模块

| 文件 | 作用 |
|---|---|
| `physbrain_mcp/config.py` | 一份 YAML + 环境变量覆盖；模型/并发/沙箱都在这里 |
| `physbrain_mcp/ollama_client.py` | 并发闸门、有界排队、错误翻译成可行动的话 |
| `physbrain_mcp/images.py` | 输入沙箱、等比缩放、点标注渲染 |
| `physbrain_mcp/tools.py` | 两个工具的框架无关实现（**从不抛异常**） |
| `physbrain_mcp/mcp_server.py` | 薄注册层 + 模型可见的英文 docstring |
| `physbrain_mcp/mcp_http.py` | Streamable HTTP、Bearer 白名单、免鉴权 `/healthz` |
| `physbrain_mcp/mcp_compat.py` | mcp v1/v2 兼容（含图片内容块） |
| `examples/physbrain_probe.py` | 只读探针：列工具、调 capabilities、定位一个对象 |
| `docs/physbrain_guide.md` | **参赛者使用文档** |
| `tests/` | 坐标解析、图像沙箱、鉴权守卫、能力面克制、docstring 契约 |

## 5. 快速开始

```bash
pip install -r requirements.txt
python -m physbrain_mcp -c config/physbrain.yaml --print-config   # 先看生效配置
python -m physbrain_mcp -c config/physbrain.yaml                  # 默认 127.0.0.1:8800
```

赛场跨机开放：

```bash
PHYSBRAIN_OLLAMA_URL=http://<模型机>:11434 \
PHYSBRAIN_HOST=0.0.0.0 PHYSBRAIN_PORT=8800 \
PHYSBRAIN_MCP_TOKEN=group-a,group-b \
  python -m physbrain_mcp -c config/physbrain.yaml
```

## 6. 测试

```bash
python -m pytest --noconftest -q tests/test_physbrain_*.py   # 不依赖抽象层
PHYSBRAIN_LIVE=1 PHYSBRAIN_TEST_IMAGE=/tmp/scene.jpg \
  python -m pytest --noconftest -q tests/test_physbrain_live.py                      # 可选：真实模型联调
```

## 7. 预研能力（弱能力，默认不注册）

主线只交付定位。**描述 / 多目标框选 / 步骤规划**在这个分支上以"预研能力"的身份存在：
接口做出来、边界量化掉，再决定要不要、以及以什么形态进入主线。

```bash
# 打开预研工具（默认关闭，不在主线工具面上出现）
PHYSBRAIN_PRESTUDY=1 PHYSBRAIN_MCP_TOKEN=devtoken \
  python -m physbrain_mcp -c config/physbrain.yaml
```

打开后服务注册 5 个工具：主线两个 + `pb_describe` / `pb_boxes` / `pb_plan`。
接口实现见 `physbrain_mcp/tools_extra.py`，与主线共用同一套坐标解析与图像沙箱。

### 能力边界怎么量出来的

`bench/` 用**合成图**（真值来自绘制坐标，不是人工标注）把"差多少"变成数字：

```bash
python bench/physbrain_make_synthetic.py                      # 生成 16 个尺度用例 + 2 描述场景 + 1 规划场景
python bench/physbrain_bench.py --token devtoken --out docs/physbrain_boundaries.md
```

报告落盘 [`../docs/physbrain_boundaries.md`](../docs/physbrain_boundaries.md)，明细 JSON 同名。

### 实测结论（8 GB 卡 / 2B 模型 / 640×480 合成图）

| 能力 | 指标 | 结果 | 判读 |
|---|---|---|---|
| 点定位 | 命中真值框 | 16/16 | 高对比合成图上非常稳；真实场景会退化 |
| 点定位 | 误差 | 0.3–7.7 px（中位 1.2） | **不随目标变小而单调退化**，与直觉相反 |
| 框选 | IoU | 0.857(24px) → 0.957(140px) | **目标越小框越松**，这是框选的主要误差源 |
| 描述 | 规则打分 | 8/8 | 样本太少，不能证明泛化 |
| 规划 | 规则 lint | **1/3** | 失败包括：把机器人任务写成"移动鼠标点击"、原地重复 3 轮、步数失控 |

规划这条最能说明为什么要"藏拙"：模型会自信地把机械臂任务写成**桌面 UI 操作流程**
（`Move the mouse` / `Click` / `Release the mouse button`），而文本看上去完全通顺。
因此 lint 规则里专门加了 UI 动作检测——判别器不用规则，就看不见这类失败。

## 8. 分支与保护

| 分支 | 角色 |
|---|---|
| `main` | 主干，只读；改动走 PR |
| `feat/physbrain15-mcp` | 本服务的工作分支（弱能力与边界量化也在其中） |

本仓有 `origin` 且主干受保护，改动一律走分支 + PR。

```bash
本仓主干保护已由仓库既有规则提供：`scripts/protect_main.sh`（PR-only / 1 approval /
必需检查 / 线性历史 / 禁强推禁删除，`enforce_admins`）。
分支名前缀须符合 `pr-policy`（`feat/` `fix/` `docs/` …）。
```

- `scripts/verify.sh` 提交前本地跑一遍测试（与 CI 同口径）

完整规则见 [`../docs/branching.md`](../docs/branching.md)。

## 9. 限制（先读再设计 agent）

1. **一次一个对象**：多目标请串行调用；服务端不替你批量。
2. **只给点**：不给框、不给尺寸、不给朝向、不给 mask。
3. **一次一个推理**：并发 1，靠排队与 `retry_after_s` 表达压力。
4. **不产生动作**：没有 action chunk，也不下发动机指令。
5. **不保证度量精度**：像素来自模型 grounding，不代表标定后的真实距离。
6. **缺席判断是 best-effort**：模型多数时候会回 `not found`，但也会对不存在的对象给出
   自信的坐标。标注图是唯一可靠的复核手段。
