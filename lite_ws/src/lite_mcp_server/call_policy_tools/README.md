# ② `call_policy_tools`：让 agent 选择"谁在产生动作"

① 负责把一条指令变成 30 Hz 的下发流；② 负责决定这条流的写者是谁。两者都通过抽象层的
`ActionSource` 接入同一条 `ControlLoop`，切换时**仲裁器换槽**，下游始终只有一个写者。

## 工具面

| 工具 | 需要 confirm | 作用 |
| --- | --- | --- |
| `list_policies()` | - | 白名单 + 进程状态（stopped/running/external）+ 当前 prompt + 谁在生效 |
| `policy_health(name)` | - | 探测 `http://host:port/healthz`，返回 ok / latency_s / managed |
| `launch_policy(name)` | ✅ | 用白名单里的 argv 拉起子进程（`uv run scripts/serve_policy.py policy:checkpoint ...`） |
| `stop_policy(name)` | - | 停掉本节点拉起的进程；若它是当前生效的策略，**先交还关节通道**再停 |
| `set_active_policy(name)` | ✅ | 把关节通道交给该策略；`name=""` 交还给 agent 运动工具 |
| `set_policy_prompt(prompt, name="")` | - | 下发子任务描述，`""` = 当前生效的策略 |

策略生效期间，① 的 `move_joints_linear` / `move_pose_linear` / `move_pose_global` /
`set_gripper` 全部返回 `{"ok": false, "reason": ...}` 并提示用 `set_active_policy('')`
交还；`stop` / `hold` / `disarm` 永远可用（安全动作不受策略状态影响）。

## prompt 通道

openpi 把指令放在观测里（`obs["prompt"]`），所以 prompt 是**请求态**而不是启动态：

```
set_policy_prompt("stack the two blocks")
   → PromptBook（线程安全，MCP 线程写 / 30 Hz tick 线程读）
   → PolicyActionSource._refill() 调用 feed(prompt=...)
   → obs_builder(prompt=...) 组出 {"state", "images", "prompt"} → websocket 推理
```

限制：新 prompt 在**下一次动作块请求**时生效，不会打断已在执行的块（最多一个 chunk 的延迟）。
prompt 按策略名分开存；给未激活的策略设 prompt 只是先记下，切换过去时自动带上。

## 装配：还缺的两块

`feed.py` 把"造观测"和"发请求"拆开，二者都由部署侧补：

```python
from call_policy_tools.feed import OpenPIFeed, register_feed

def build_pi05_feed(runtime):
    def obs_builder(prompt=""):
        state = runtime.state_provider.joint_state()     # 16 维 SI
        if state is None or state.age_s > 0.2:
            return None                                  # 观测不全就不发
        return {"state": state.values, "images": {...}, "prompt": prompt}

    def infer(obs):                                      # websocket + msgpack
        return client.infer(obs)["actions"]               # (H, 16) SI

    return OpenPIFeed(infer, obs_builder, policy_name="pi05")

register_feed("pi05", build_pi05_feed)
```

登记后 `set_active_policy("pi05")` 才会接受它；没登记的只会被 `launch_policy` 拉起、不能接管。

## 为什么这样切

* **白名单而非路径**：`launch_policy` 只能执行注册表里拼出来的 argv，agent 无法指定任意命令或
  任意 checkpoint 路径（否则 MCP 就成了远程 shell）。
* **单写者**：策略和 agent 不并行发布，避免下游收到两个 30 Hz 源打架。
* **启动 ≠ 就绪**：`launch_policy` 立刻返回，等 `policy_health` 变 ok 再 `set_active_policy`。
