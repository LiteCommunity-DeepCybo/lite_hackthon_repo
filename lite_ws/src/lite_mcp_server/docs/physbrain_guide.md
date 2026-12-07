# PhysBrain 1.5 MCP 使用指南（参赛者版）

这个服务只做一件事：**告诉你某个特定对象在图像里的位置**。
读完这一节就能上手，后面是细节。

---

## 0. 先看这 60 秒

```bash
# 1) 装依赖
pip install -r requirements.txt

# 2) 起服务（默认只监听本机 127.0.0.1:8800）
python -m physbrain_mcp -c config/physbrain.yaml

# 3) 另一台终端：确认活着
curl -s http://127.0.0.1:8800/healthz
# → {"ok":true,"service":"physbrain_mcp"}

# 4) 只读探针：列工具 + 指一个对象
python examples/physbrain_probe.py --url http://127.0.0.1:8800/mcp \
    --image /tmp/scene.jpg --target "the red headphones"
```

看到 `point_pixels` 和一个标注好的点，就通了。

---

## 1. 这个服务提供什么，不提供什么

**提供：对象定位。** 给一张图 + 一个对象名称，还你一个坐标（归一化与像素两套），
外加一张标出该点的图，让你能亲眼确认它指的是不是你以为的那个东西。

**不提供**（这是有意的范围限定，不是暂时缺失）：

| 不提供 | 说明 |
|---|---|
| 自由描述 / 看图问答 | 开放式回答在小模型上不稳，与其给你一个会答歪的工具，不如不给 |
| 多目标一次定位 | 一次一个对象；要多个就多调几次，参数与返回都更清楚 |
| 步骤规划 / 任务分解 | 规划是 agent 或任务侧的职责，不该混进定位服务 |
| 动作块（action chunk） | 本服务不产生末端轨迹；要动机器人请用 `lite_mcp_server` 的运动接口 |

所以你的 agent 结构应该是：**用 `lite_mcp_server` 动，用本服务定位，规划自己写。**

---

## 2. 连上它

端点固定 `http://<host>:<port>/mcp`（Streamable HTTP）。

**鉴权**：跨机开放时服务端必须配 token，请求带

```
Authorization: Bearer <你的token>
```

本机 loopback 可不配 token。`/healthz` 永远不需要 token，只回一个 `ok`。

### 2.1 方式 A：任意 MCP 客户端

```json
{
  "mcpServers": {
    "physbrain": {
      "type": "http",
      "url": "http://127.0.0.1:8800/mcp",
      "headers": { "Authorization": "Bearer <token>" }
    }
  }
}
```

### 2.2 方式 B：Python

```python
import asyncio, base64
from mcp import ClientSession
from mcp.client.streamable_http import streamablehttp_client  # mcp 1.x
# mcp 2.x: from mcp.client.streamable_http import streamable_http_client

async def main():
    async with streamablehttp_client("http://127.0.0.1:8800/mcp",
                                     headers={"Authorization": "Bearer <token>"}) as (r, w, _):
        async with ClientSession(r, w) as s:
            await s.initialize()
            out = await s.call_tool("pb_locate", {
                "target": "the red headphones",
                "image_path": "/tmp/scene.jpg",
            })
            print(out.content[0].text)   # JSON 文本；content[1] 是标注图

asyncio.run(main())
```

### 2.3 方式 C：curl（排障用）

```bash
curl -s http://127.0.0.1:8800/healthz                       # 免 token
curl -s -o /dev/null -w "%{http_code}\n" -X POST \
     http://127.0.0.1:8800/mcp -H 'content-type: application/json' -d '{}'   # → 401
```

---

## 3. 工具参考（只有两个）

### 3.1 `pb_capabilities` — 先问它能干什么

返回：当前服务的是哪个模型、是否可达、并发上限、图片沙箱目录、
以及 **`not_offered`**（明确列出不提供的能力）。

```json
{
  "ok": true,
  "capability": {"name": "locate_object", "tool": "pb_locate",
                 "outputs": ["normalised 0-1000 coordinate", "pixel coordinate", "annotated image"]},
  "model": {"name": "physbrain1.5:2b", "reachable": true, "installed": ["..."]},
  "limits": {"max_concurrent": 1, "queue_wait_s": 20, "targets_per_call": 1},
  "not_offered": {"scene_description": "...", "multi_object": "...", "step_planning": "...",
                  "action_chunks": "..."},
  "tools": ["pb_capabilities", "pb_locate"]
}
```

### 3.2 `pb_locate` — 指出对象在哪

**入参**

| 参数 | 说明 |
|---|---|
| `target` | 一个具体对象，最好带区分特征："the **red** headphones" 比 "the thing" 准得多 |
| `image_base64` | 图像（裸 base64 或 `data:image/...;base64,` URI） |
| `image_path` | 或者沙箱目录内的路径（默认 `/tmp`），与相机帧衔接用这个 |

两个图像参数**二选一**。

**返回**（两个内容块：文本 + 标注图）

```json
{
  "ok": true,
  "target": "the red headphones",
  "coordinate_space": "normalized_0_1000",
  "point_normalized": {"x": 320.0, "y": 670.0},
  "point_pixels": {"x": 205.0, "y": 322.0},
  "image": {"width": 640, "height": 480},
  "raw": "[(320, 670)]",
  "model": "physbrain1.5:2b",
  "latency_s": 0.3,
  "queue_wait_s": 0.0
}
```

**坐标约定**：模型吐 **0-1000 归一化**。本工具两套都给，`coordinate_space` 说明判定依据
（全部分量 ≤ 1000 视为归一化，否则视为像素）。像素坐标已 clamp 在图内。

**为什么还回一张图**：定位是要用坐标去动的，动错代价高。标注图让你**用眼睛复核**这一次
模型指的到底是不是那个东西——比任何置信度数字都实在。

> **关于"画里没有这个对象"**：提示词要求模型明确回 `not found`，服务会把这种情况变成
> `ok:false` + `the model reports ... is not present in this image`。
> 但这是 **best-effort**：实测三个不存在对象里有两个正确拒绝、一个仍给了自信的坐标。
> 所以"没报错"不等于"对象真的在"——**动手前看一眼标注图**。

---

## 4. 三个可以直接抄的配方

### 配方 1：先确认范围

```python
cap = json.loads((await s.call_tool("pb_capabilities", {})).content[0].text)
assert cap["model"]["reachable"], cap["model"].get("error")
assert cap["capability"]["tool"] == "pb_locate"
```

### 配方 2：定位一个对象并取坐标

```python
res = json.loads((await s.call_tool("pb_locate",
        {"target": "the black mug", "image_path": p})).content[0].text)
if res["ok"]:
    x, y = res["point_pixels"]["x"], res["point_pixels"]["y"]
else:
    print("没定位到：", res["reason"], "| 模型原话：", res.get("raw"))
```

### 配方 3：用 `lite_mcp_server` 的相机帧

```python
# 相机存到沙箱目录（默认 /tmp）
await lite.call_tool("get_camera_image", {"camera": "head", "save_path": "scene.jpg"})
# 同一张图交给定位服务
res = await s.call_tool("pb_locate", {"target": "the cup", "image_path": "/tmp/scene.jpg"})
```

---

## 5. 并发与队列

模型服务只有一张 GPU，所以并发上限默认 **1**，其余请求排队。排队超过 `queue_wait_s`
（默认 20 秒）会返回：

```json
{"ok": false, "reason": "server busy: ...", "retry_after_s": 5.0}
```

**按 `retry_after_s` 等，别立刻重试**——重试风暴只会让所有人都更慢。
一次要定位多个对象时，串行调用即可，不要并发打进来。

---

## 6. 排障速查

| 现象 | 多半是 | 怎么办 |
|---|---|---|
| `curl /healthz` 连不上 | 服务没起 / 端口不对 | 看启动日志 `bound host:port` |
| 启动即退出、提示端口被占用 | 端口已被别的服务占用 | 换端口：`--port 8815` 或 `PHYSBRAIN_PORT=8815`；用 `ss -lntp \| grep :8800` 查占用者 |
| 401 unauthorized | 没带 token / token 不符 | 加 `Authorization: Bearer ...` |
| `cannot reach the model service` | 模型地址不对或没起来 | 改 `ollama.base_url`；`curl <base_url>/api/version` |
| `model ... is not present` | 模型名不对 | `ollama list` 看真名，改 `models.*.name` |
| `no parseable coordinate` | 目标太含糊 | 加区分特征（颜色/材质/位置），或裁剪到对象附近再发 |
| `is not present in this image` | 模型认为画里没有 | 确认对象名；换一帧确实能看到它的图 |
| 对象明明不在却给了坐标 | 缺席判断是 best-effort | 看标注图复核；必要时先用别的办法确认目标存在 |
| `server busy` | 并发被占满 | 按 `retry_after_s` 等；改串行 |
| 第一次调用慢 | 模型冷启动 | 正常，之后快 |
| `image_path is outside image_allow_dir` | 沙箱限制 | 图放 `image_allow_dir`（默认 `/tmp`）或改用 `image_base64` |

---

## 7. 配置

改 `config/physbrain.yaml`，或用环境变量（优先级更高）：

| 环境变量 | 作用 |
|---|---|
| `PHYSBRAIN_CONFIG` | 配置文件路径 |
| `PHYSBRAIN_OLLAMA_URL` | 模型服务地址（赛场必改） |
| `PHYSBRAIN_MCP_TOKEN` | Bearer token，逗号分隔可给多个组 |
| `PHYSBRAIN_HOST` / `PHYSBRAIN_PORT` | 监听地址与端口 |

看生效配置：`python -m physbrain_mcp -c config/physbrain.yaml --print-config`

**跨机开放的正确姿势**：

```bash
PHYSBRAIN_HOST=0.0.0.0 PHYSBRAIN_MCP_TOKEN=group-a,group-b \
  python -m physbrain_mcp -c config/physbrain.yaml
```

非 loopback 却没配 token 时服务**直接拒绝启动**——这是故意的，别绕。

---

## 8. 为什么只有这两个工具

因为**把一个会答歪的工具交给你，比不给你工具更危险**。

定位这件事在小模型上稳定：目标明确、输出短、可复核（有标注图）。
而自由描述、多目标框选、步骤规划在同样的模型上输出质量参差——
它们在演示里看着能用，在现场会变成"agent 拿到了看似合理但错误的输入"。

所以这里的选择是：**只交付能稳定兑现的那一件事，把边界写清楚**。
你需要更宽的能力时，应该在 agent 侧组合（定位 + 自己的规则 + `lite_mcp_server` 的运动），
而不是指望一个工具把所有事都做了。
