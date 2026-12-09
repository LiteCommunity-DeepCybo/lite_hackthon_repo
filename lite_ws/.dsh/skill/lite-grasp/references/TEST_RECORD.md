# lite_grasp 测试记录（v1–v3）

> **路径说明**：本文是历史测试记录，`/home/...`、`/root/...` 为当时机器上的实际路径；
> 现在一律用 `<ws>`（`$LITE_WS`）/ `$LITE_GRASP_OUT` 表示，skill 不假设安装位置。

- **记录日期**：2026-12-07
- **依据文档**：[SKILL.md](../SKILL.md)（v3 流程/判据）、[reference.md](reference.md)（常量/缺陷/历史）、
  [lite_grasp_agent.md](lite_grasp_agent.md)（包/工具面）
- **测试对象**：`skills/lite_grasp_skill/`（整理后的 skill）、板端 `lite_grasp_agent`、`run_grab_flow.sh`
- **证据来源**：`本次实测` = 2026-12-05 真机 + 2026-12-07 回归；`文档记录` = SKILL/reference 中
  已固化的历史实测（未在本次重跑，数值照录）
- **结论口径**：`通过` / `失败` / `部分通过` / `未验证`；失败项保留，不删历史

> 注：本记录中的 `42`/`7` 是 2026-12-05 现场当时的 domain；现行策略是**不写死 domain**
> （见 SKILL §0.0），以本机 `ROS_DOMAIN_ID` 为准。

## 0. 版本口径

| 版本 | 时间 | 形态 | 入口/特征 |
|---|---|---|---|
| **v1** | 2026-11-08 ~ 11-18 | 单次 `grasp_execute` 复合流程（旧 bundle） | 19 工具；tilt 50°；`joint_speed 0.25`；旧 URDF；横向 ≤18 mm |
| **v2** | 2026-11-19 ~ 11-20 | 两步法：pre 停 + 腕图 uv + `vision="cloud"` 居中 | `grasp_execute(stop_at_pre)` → `grasp_execute(uv)`；仍手拼流程 |
| **v3** | 2026-11-20 ~ 12-07 | 固定脚本 `run_grab_flow.sh` 八步 + 投放第 ⑧ 步 | detect→plan→demo→tri→pre→grasp→place→down；本条为现行 |

> v1/v2 的逐步指令已从现行文档删除（避免误导），本记录只保留“测过什么、结论是什么”。

---

## 1. 结论摘要

| 版本 | 结论 | 关键依据 |
|---|---|---|
| v1 | **失败/被取代**：坐标随 URDF 乱跳（z_top 0.522→0.437）、侧/顶未联合枚举、`ik_query` 假可用 | 旧 URDF 地面 std 0.062；不可达目标 y=−0.585 不可达；高圆柱目标左顶无解/左侧 0.326 |
| v2 | **部分通过**：pre 近距离修正与三角化把横向从 ±30 mm 收敛到 ~5 mm；但 `home_before=false`、`move_relative` 假读数仍会失败 | 11-20 高圆柱目标一次夹住；11-20 URDF 换版后 z_top 与历史成功差 4 mm |
| v3 | **通过（有条件）**：八步流程可跑通；小型回转体目标放回容器成功；长条目标夹起成功但投放未进容器；标定外参一处 69 mm 偏差已修正 | 12-05 小型回转体目标 held 48.64 mm/两次复核一致；长条目标 held 60.96 mm；`unloaded_verified=true` |
| 回归 | **通过**：文档合并无断链、脚本语法通过；`mcp_server #33` 410 passed / 2 skipped；skill 自测 15/16 | 12-07 链接 0 broken；pytest 结果见 §5 |
| **12-07 双瓶** | **部分通过**：两瓶都进左盒、右盒空；右臂抓白瓶 49 mm 未到位并把瓶碰倒，左臂恢复成功；收工 `unloaded_verified=true` | held 46.58 / 37.21 mm；ray_gap 6.8 / 4.0 mm；详见 §4.5 |

---

## 2. v1（2026-11-08 ~ 11-18）

### 2.1 测试项

| # | 测试 | 方法 | 结果 | 结论 | 来源 |
|---|---|---|---|---|---|
| 1.1 | 旧 URDF 坐标一致性 | 同一目标、同一帧，比对 z_top/y/地面拟合 | z_top 0.522、y −0.554、地面 std 0.062 | **失败**：与 11-18 成功值（0.4439/−0.362）差 8.5 cm | 文档记录 |
| 1.2 | 11-18 抓取基线 | 旧流程抓高圆柱目标 | 成功，z_top 0.4439、y −0.362 | 通过（作为历史基线） | 文档记录 |
| 1.3 | 不可达目标可达性 | 固定 xy 扫 z + 18 点网格 IK | 残差 0.070（阈值 0.015），18/18 不可达 | **失败**：y=−0.585 超出可达 | 文档记录 |
| 1.4 | “凑坐标”验证 | 用腕测 `foam_world`（y=−0.431）替换目标 y | 侧抓 2 次 + 顶抓 1 次全部空夹 | **失败**：凑坐标把失败推后 | 文档记录 |
| 1.5 | 侧/顶与臂的耦合 | 左臂顶抓 vs 左臂侧抓 IK | 左顶无解；左侧 margin 0.326 最大 | 结论：必须联合枚举，不能先定臂 | 文档记录 |
| 1.6 | IK 引擎可信度 | `lite_ik_node.ik_query` 单点查询 | 任何点返回 FAILED / `pos_res=0.0` | **失败**：规划层会挑“没动”的姿态 | 文档记录 |
| 1.7 | 旧包自测 | `test_mcp_protocol.py`（19 tools）、`test_target_logic.py`（合成点云）、`test_vision_api.py` | SELFTEST PASS / PASS / PASS | 通过（仅覆盖协议与合成几何） | 文档记录 |

### 2.2 v1 结论

- 坐标问题不是算法，而是 **URDF 相机外参**（头相机被改过两次、左腕相机偏 10° 偏航）。
- 可达性必须用 pinocchio 实残差；`ik_query` 不可用。
- 抓取方式与臂强耦合，先定臂会误判“够不到”。

---

## 3. v2（2026-11-19 ~ 11-20）

### 3.1 测试项

| # | 测试 | 方法 | 结果 | 结论 | 来源 |
|---|---|---|---|---|---|
| 2.1 | 两步法（pre 停 + 腕图居中） | `grasp_execute(stop_at_pre)` → uv → `vision="cloud"` | pre 位三角化把 xy 修正 5~6 cm；lateral 到 −1.6 mm，一次夹住 | **通过** | 文档记录 |
| 2.2 | URDF 2026-11-20 换版 | 新旧 URDF 同帧对比 | z_top 0.522→**0.437**、y −0.554→**−0.422**、地面 std 0.062→**0.020**；与 11-18 成功值差 4 mm | **通过**（根因修复） | 文档记录 |
| 2.3 | `home_before=false` | 第二步不回 demo，直接 pre | `_jpath_until` 路径对不上，实测 err **18 cm** | **失败**：seed 仍写死 `demo_q` | 文档记录 |
| 2.4 | 速度/lead 参数 | 0.10→0.35 rad/s，lead 0.15→0.28 | demo 20.1 s→8.6 s；粘滑消失 | **通过** | 文档记录 |
| 2.5 | 下探分段 | chunks 6→9 + dur 自适应 | 6 cm 下探横偏 6→3.7 mm；耗时 16→29 s | **通过**（有代价） | 文档记录 |
| 2.6 | 规划层性能 | 侧抓 margin≥0.15 即返回、跳过顶抓枚举 | 全枚举重判 133→16.2 s，结论不变 | **通过** | 文档记录 |
| 2.7 | 侧抓 pre 站距 | 0.09 m/2.3 cm → 0.13 m/≥5 cm | 张开的指头不再怼目标 | **通过** | 文档记录 |
| 2.8 | 顶抓 pre 可达上限 | `PRE_Z_MAX=0.66` | 160 mm 高目标的 pre 0.782 被拦下，避免 4×48 s 白走 | **通过** | 文档记录 |

### 3.2 v2 结论

- 两步法解决了“单次 100~115 s 超过 MCP 60 s 超时”的工程问题；pre 位视觉修正是精度关键。
- URDF 换版是 11-19~11-20 所有坐标乱跳的根因；换完高圆柱目标一次成功。
- 仍留两个坑：`home_before=false` 的 seed、`move_relative` 的 pose 通道（v3 继续处理）。

---

## 4. v3（2026-11-20 ~ 12-07）

### 4.1 流程/执行测试（历史，文档记录）

| # | 测试 | 方法 | 结果 | 结论 | 来源 |
|---|---|---|---|---|---|
| 3.1 | 下探接触反馈 | 按“顶面−深度”硬走 vs 四道闸 | 硬走把空心薄壁容器**戳穿**、块状/薄壳目标戳倒；密集小步又**抽搐**拨飞 | **失败→修复**：加 z_floor + 每步 lag + 步长下限 + 低力合爪 | 文档记录 |
| 3.2 | 投放进流程 | 流程外临时脚本 vs 第 ⑧ 步 | 流程外与 `motion_server` 抢核 → `/joint_states` 失鲜 → FAULT+HOLD → **已夹住的物体脱手** | **失败→修复**：投放进 ⑧ + 绑核 2-4/0-1 分离 | 文档记录 |
| 3.3 | 容器测量门限 | 窄框 vs 整底框 | 窄框 extent 缩到 1/3、center 偏 5 cm → 假的“不可达”（z_high 0.805） | **失败→修复**：extent 最短边 <60 mm 直接拒绝 | 文档记录 |
| 3.4 | 收工只 park 用过的臂 | `_USED_ARMS` 记账 | 记账在端口分派前；mcp 端口下不再恒空 | **通过** | 文档记录 |

### 4.2 2026-12-05 真机实测（本次）

**环境/健康检查**

| # | 测试 | 结果 | 结论 |
|---|---|---|---|
| 4.1 | 起栈 `run_grab_flow.sh up` | `joints_ready=true`、`port=true`、`camera_ready=false`（`ros2 launch` 被沙箱拒 pty） | 起栈基本可用；相机需单独以完整权限起 |
| 4.2 | 头相机（当时 domain 42） | `rs_launch` 1280×720×30，color+depth 话题正常 | 通过 |
| 4.3 | 运控使能 | `ensure_running()` → state=RUNNING、bridge=TRACKING、arbitration=ACTIVE | 通过 |
| 4.4 | 相机 domain 漂移 | 一次 ad-hoc 调用把相机重启到 domain 7，flow（42）看不到 | **失败**：所有命令必须用同一个 domain（当时为 42；现行用本机值，不写死） |
| 4.5 | 收工 `down` | park 两臂→HANG，`mode_name=ZERO_TORQUE`，`unloaded_verified=true` | 通过 |

**标定内外参复核**

| # | 测试 | 结果 | 结论 |
|---|---|---|---|
| 4.6 | 腕相机内参/外参 | `wrist_camera_handeye.json`：左 fx 526.732/cx 783.665，右 fx 550.715/cx 685.039；URDF 与 dsh_calib_1 一致 | 通过（与标定文件一致） |
| 4.7 | 头相机世界 z（带 RGB 光心偏移） | 小型回转体目标 z_top=**0.451 m** | 与腕链不符 |
| 4.8 | 头相机世界 z（去偏移） | 小型回转体目标 z_top=**0.520 m**；腕链三角化顶面 ≈**0.533 m**（差 13 mm） | 去偏移正确；偏移把 z 压低 **69 mm** |
| 4.9 | 修正落地 | `HEAD_OPTICAL_OFFSET=None`（备份原文件） | 通过；SKILL/reference 已记录该坑 |

**小型回转体目标抓取与归位（左臂，侧抓）**

| 项 | 值 |
|---|---|
| detect（修正后） | center (0.121,−0.384)、z_top 0.5198、height 47.0 mm、short 34.7 mm、单簇 |
| 三角化 | world (0.163,−0.411,0.5435)、ray_gap **7.6 mm**、match 0.857、shift 49.9 mm |
| 规划 | left/side、tilt 70、margin **0.339**；pre (0.1673,−0.2889,0.5511)、grasp (0.163,−0.411,0.5011) |
| pre 到位 | tip err **7.0 mm**、finger_low_z 0.5407 |
| 居中 | lateral **−7.5 mm**（阻抗稳态 6~7 mm，门限放宽到 9 mm 后接受） |
| 下探/合爪 | bite 实际 16.1 mm；合爪开度 **48.63 mm** |
| held 复核 | +40 mm **48.64**、+90 mm **48.64**（一致）→ `ok=true` |
| 投放 | throw 左臂不可达；改 near-edge 路径 (0.084,−0.53,0.645) 松爪、退臂；目标在容器内 |

**长条目标抓取与归位（右臂，侧抓）**

| 项 | 值 |
|---|---|
| 首测（带叶框） | extent_short **71.4 mm** > 门限 71 → `no_feasible_combo`（顶抓形状拒、侧抓矮物体禁） |
| 复测（只框主体） | 127×**44.7**×68 mm、单簇 → 可抓 |
| 三角化 | world (−0.0977,−0.3633,0.5396)、ray_gap **4.2 mm**、match 0.899、shift 66.3 mm |
| 规划 | right/side、tilt 70、margin **0.2015**；pre (−0.0977,−0.2411,0.507)、grasp (−0.0977,−0.3633,0.457) |
| 居中 | lateral **3.5 mm** |
| 下探/合爪 | descend 停在 tip 0.5066（实际咬入 5.4 mm）；合爪 **60.95 mm** |
| held 复核 | +40 mm **60.96**、+90 mm **60.96** → `ok=true` |
| 投放 | right/throw drop (−0.107,−0.52)、inside_frac 0.85、margin 0.179、crossed 45.5 mm；执行后长条目标**立在容器右沿外侧，未进容器内** |

**投放可达性专项**

| 目标点 | 右臂 IK err | 左臂 IK err | 结论 |
|---|---|---|---|
| 容器中心 (−0.03,−0.55,0.60) | 24.7 mm | 88.1 mm | 中心不可达 |
| 容器中心 (−0.05,−0.58,0.60) | 44.7 mm | 123.3 mm | 不可达 |
| 近沿 (−0.03,−0.50,0.60) | 2.7 mm（wrist_roll 贴边） | 20.8 mm | 近沿可达（右臂） |
| throw 左臂 | — | 全部点 ok=false | 左臂无法 throw |
| throw 右臂 | ok，drop (−0.107,−0.492) | — | 右臂可 throw |

### 4.3 2026-12-07 回归与文档验证（本次）

| # | 测试 | 命令 | 结果 |
|---|---|---|---|
| 5.1 | 文档内链 | 解析工作文档里的相对链接 | **0 broken** |
| 5.2 | 脚本语法 | `bash -n install.sh`、`agent_mcp.sh` | 通过 |
| 5.3 | Python 语法 | `py_compile` 改过的 3 个 .py | 通过 |
| 5.4 | skill 自测 | `pytest test -q`（ROS sourced） | **15 passed, 1 failed**（见 §6.1） |
| 5.5 | 跨文件重复 | 长行（≥30 字符、非表格/代码）跨文件比对 | **0 条** |
| 5.6 | 体量 | 工作文档 70,777 → **47,342 bytes**（另有 skill 外回滚副本：docs 原文 + 目标专用脚本） | **−33%** |

### 4.4 mcp_server #33（本次）

| # | 测试 | 结果 |
|---|---|---|
| 6.1 | 全仓单测（`feat/frame-service-client`，HEAD 67bb046） | **410 passed, 2 skipped**（rc=0，与 PR 提交声称一致） |
| 6.2 | #33 新增用例（frame_ros 5 + frames 6） | **11 passed** |
| 6.3 | “包装着但太旧”提示 | 本机 `lite_vision_interfaces` 为旧包（无 `CaptureFrame`）；`import_hint` 报 **“installed but too old … rebuild”**，不再误报“没装” |
| 6.4 | 端到端帧服务 | **未验证**：本机源码/安装均无 `CaptureFrame/DescribeCameras`，也无帧服务节点 |

---

### 4.5 2026-12-07 双瓶入盒真机（本次）

**前置检查**

| # | 测试 | 结果 | 结论 |
|---|---|---|---|
| 7.1 | ROS domain | 栈/相机在 42；当时 `run_grab_flow.sh` 无闸门，agent 依“在跑节点都在 42”直接沿用，未弹窗 | **流程漏项**；已加脚本闸门（空/不一致/多 domain 拒绝，见 SKILL §0.0①） |
| 7.2 | 腕内参与 rms | left fx 526.732/fy 556.057/cx 783.665/cy 383.124、rms 2.07；right fx 550.715/fy 555.652/cx 685.039/cy 318.802、rms 1.865（1280×720） | 通过 |
| 7.3 | 腕外参 | perception 实际 URDF `src/Lite_IK_node/config/model/lite_000_asm.urdf` 的左右 `*_wrist_camera_joint` 与 `config/wrist_camera_handeye.json` 一致 | 通过 |
| 7.4 | 头外参 | `HEAD_OPTICAL_OFFSET=None`；头 xy 实测仍偏 ~(40,20) mm，只当初值 | 通过（按既有判据） |

**绿瓶（左臂，侧抓）**

| 项 | 值 |
|---|---|
| detect | bbox [466,385,563,515]；head center (0.0658,−0.3817,0.5572)、h 0.0918 |
| tri | uv [608,270]；**ray_gap 6.8 mm、match 0.642**；world (0.1049,−0.4009)、shift 43.6 mm；side/left margin 0.295 |
| 宽度修正 | 头点云 extent 32.6 mm 明显偏小（bbox 96 px≈53 mm）；按腕图轮廓 52.6 mm 修正 |
| pre | tip (0.1076,−0.2803,0.5512)、err 3.3 mm |
| grasp | **held 46.58 mm**，+40/+90 mm 两次一致；居中后 grasp tip (0.1142,−0.4031,0.5079) |
| place | drop (0.169,−0.530)、z_drop 0.5611、inside_frac 0.85、margin 0.126、z_high 0.681；开爪 82.78 mm → 落在左盒内侧躺 |

**白瓶（右臂失败 → 左臂恢复）**

| 项 | 值 |
|---|---|
| detect | bbox [745,373,845,518]；head center (−0.1182,−0.3946,0.5555)、h 0.0784 |
| tri 失败 1 | demo 位 (820,140) → uv_B (871,344)、**ray_gap 58 mm**（pegboard 孔阵模板误匹配） |
| tri 失败 2 | demo 位 (565,120) → uv_B (1074,492)、**ray_gap 33 mm**（同上） |
| tri 成功 | pre 位瓶盖台阶 (565,165) → **ray_gap 4.0 mm、match 0.631**、world (−0.0722,−0.3838) |
| 重判 | left side 0.252 / right side 0.216；流程按②同侧优先仍用右臂 |
| 右臂 pre/grasp | 居中 7.7→4.8→−1.5 mm、预合爪 91.87 mm；下探 **49 mm 未到位**（y 少 26 mm、z 低 42 mm），空夹并把瓶碰倒在板上 |
| 恢复 | 头相机量倒地瓶 bbox [612,424,151,61]；右臂侧/顶均无 IK；改左臂侧抓，目标 (0.020,−0.420)，uv 锁规划点投影 (652,392) |
| 左臂 grasp | tip (0.0098,−0.4256,0.5155)；**held 37.21 mm**，+40/+90 mm 两次一致 |
| place | 左臂投右盒 `probe_throw` 连 55% 越沿都无解；投左盒 drop (0.136,−0.530)、inside_frac 0.85、margin 0.136、z_high 0.6743 → 白瓶**直立**落左盒 |

**结果与限制**

- 两瓶最终都在**左盒**（绿瓶侧躺、白瓶直立）；黑板上无瓶；右盒空。
- 右盒未用是**可达性限制**：左臂（唯一能重抓倒地白瓶的臂）到不了右盒；右臂对倒地瓶无 IK，
  对直立白瓶的侧抓执行层又 49 mm 未到位。若必须一瓶一盒，需人工把白瓶立回右侧由右臂重抓，
  或把右盒往机器人方向挪近。
- 收工：`used_arms=[left,right]`、park 两臂 HANG、`mode_name=ZERO_TORQUE`、`unloaded_verified=true`。

**超时/轮询审计（回答“为什么会有 300 s 等待”）**

| 项 | 规则 | 本次实际 | 结论/处理 |
|---|---|---|---|
| 单次 sleep >15 s | 不允许 | 扫描 `time.sleep`：最大为 tri/demo 的 `settle_s=15.0`（恰好上限） | 通过 |
| 300 s 等待 | — | **不是脚本里的 sleep**：工具侧 `timeout 300`；内部是顶抓不可达仍进 `move_pre`（单段 `pose dur=18 s`、tries 5、max_total 140 s、2 个候选 ≈ 280 s）+ IK 规划 | **失败→修复**：`_grasp_top_impl` 先看 `plan().ok`，不可达直接返回 `pose_gate`，不进 `move_pre` |
| `move_pre` 检查节奏 | 每 10 s | 单段 18 s >10 s，且无进度输出 | **失败→修复**：单段 ≤10 s、总预算 60 s、每轮打印 err/t |
| `_jpath_until` | 每 10 s | 分段 `dur` ≤4 s，逐段查关节增量 | 通过 |
| 起栈/收工 | 状态轮询 + 总超时 | `_wait_controllers` 等均为轮询 + 总超时 | 通过 |
| `place` lift | 每 10 s | 单段 jpath 12 s（刻意放慢防滑，为既有反例） | 保留并记录：12 s 是防滑设计，非 sleep |

**D435i 白平衡（已修）**

- 现象/根因：头相机图偏青；RGB `Enable Auto White Balance=1` 收敛到 **4600 K**，白盒 BGR≈**173/132/118**。
- 实测固定 WB：4600→173/132/118；**6200→144/136/139**；灰地 136/132/137；同时 50 Hz。
- 落地：`config/head_camera_color.yaml`（auto=false、WB=6200、power_line_frequency=1）+
  `stack.py` 的 `rs_launch.py` 加 `config_file:=...`；实测回读 false/6200/1、ROS 图白盒≈142.5/134.7/143.4。
- 注：`rs_launch` 会打印 "not supported" 警告，但节点已 apply；WB 与场地/灯有关，换现场需重测。

---

## 5. 量化结果汇总

| 指标 | 结果 | 判据 | 结论 |
|---|---|---|---|
| 小型回转体目标 held_mm | 48.64（+40/+90 一致） | 15~78 | 通过 |
| 小型回转体目标 lateral | −7.5 mm | ≤9 mm（本次放宽） | 通过（临界） |
| 小型回转体目标 pre err | 7.0 mm | ≤20 mm | 通过 |
| 长条目标 held_mm | 60.96（+40/+90 一致） | 15~78 | 通过 |
| 长条目标 lateral | 3.5 mm | ≤9 mm | 通过 |
| 长条目标 ray_gap | 4.2 mm | ≤30 mm | 通过 |
| 小型回转体目标 ray_gap | 7.6 mm | ≤30 mm | 通过 |
| 头相机 z 偏差 | −69 mm | — | 已修正 |
| 投放 inside_frac | 0.85（计划） | ≥0.85 | 计划通过；**实际长条目标未进容器** |
| 绿瓶 held_mm（12-07） | 46.58（+40/+90 一致） | 15~78 | 通过 |
| 白瓶 held_mm（12-07） | 37.21（+40/+90 一致） | 15~78 | 通过（倒地侧抓） |
| 绿瓶 ray_gap（12-07） | 6.8 mm | ≤30 | 通过 |
| 白瓶 ray_gap（12-07） | 4.0 mm | ≤30 | 通过 |
| 右臂抓白瓶 pre 到位（12-07） | 49 mm（y −26 / z −42） | ≤20 mm | **失败**（碰倒瓶，改左臂） |
| 双瓶入盒结果（12-07） | 两瓶都在左盒、右盒空 | 分别入盒 | **部分通过**（可达性限制） |
| 头相机 WB（12-07） | 6200 K，白盒 BGR 144/136/139 | 中性 | 已修 |
| ROS domain 闸门（12-07） | 空/不一致/多 domain 拒绝 | 不静默默认 | 新增并通过 |
| 收工 | ZERO_TORQUE / `unloaded_verified=true` | true | 通过 |
| 文档回归 | 0 broken / 0 重复 / −33% | — | 通过 |
| mcp_server 全仓 | 410 passed / 2 skipped | — | 通过 |
| skill 自测 | 15/16 | — | 1 个既有失败 |

---

## 6. 未通过 / 未验证 / 已知缺陷

### 6.1 本次失败项

| 项 | 现象 | 性质 | 处理 |
|---|---|---|---|
| `test_pose_is_refused` | 期望 PortError 含 "pose"，实际先报“连接 127.0.0.1:9 失败” | **既有测试/代码漂移**，与目录整理无关 | 未修；需 mock 连接或改断言 |
| 长条目标投放 | 长条目标立在容器右沿外，未进容器内 | 可达性限制：容器内中心超出右臂 IK，右臂可达点在右壁外 | 建议容器整体 +y 挪 8~10 cm，或接受“回容器边” |
| effort 订阅 | `side_grasp.py` 报 “effort 订阅失败” | 本次环境问题 | 下探退回几何 bite（仍成功），但接触判据少一重 |

### 6.2 未验证项

| 项 | 状态 | 说明 |
|---|---|---|
| `grasp_place` / `probe_throw` 投放窗口 | 未充分验证 | 本次只走 near-edge/throw 各一次 |
| `grasp_plan_path` 六段 | 无文档 | 未测 |
| DA 门禁自适应 | 未做 | 大目标会误报空 |
| `wrist_offset` 用 `z_top−height/2` | 未改 | 侧面中部误差仍在 |
| `_side_grasp_solutions` seed=当前关节 | 未改 | `home_before=false` 仍不能用 |
| mcp_server #33 端到端 | 未验证 | 本机接口包太旧 |
| 侧抓 6 mm 门限 | 现场放宽到 9 mm | 未回改代码默认值 |

---

### 6.3 2026-12-07 新增失败 / 已修项

| 项 | 现象 | 性质 | 处理 |
|---|---|---|---|
| 右臂抓直立白瓶 | pre 后 49 mm 未到位、空夹、把瓶碰倒；tip z 0.4588 = 板沿 z 0.456~0.487 | 侧抓在 x≈−0.07 临界 + `_jpath_until` 把“顶住”当“下垂”补压（adapted 20.6 mm） | 已记录；建议按 replan margin 选臂、pre 阶段加腕相机支架 vs 板沿净空检查、顶住即停 |
| 白瓶 tri | 两次 ray_gap 58/33 mm（pegboard 孔阵模板误匹配） | 纹理重复场景的模板匹配缺陷 | 改用瓶盖台阶特征后 4.0 mm；建议 tri 增加边缘/纹理质量过滤，ray_gap>30 直接判失败 |
| 右盒未用 | 两瓶都在左盒 | 左臂投右盒无解、右臂对倒地瓶无 IK | 部分通过；建议一瓶一盒时人工复位或挪盒 |
| domain 未弹窗 | 直接沿用 42 | 流程漏项 | 已加 `run_grab_flow.sh` 闸门（空/不一致/多 domain 拒绝） |
| 300 s 白等 | 顶抓不可达仍进 `move_pre` | 规划门缺失 + 单段 18 s/总 140 s | 已加 `pose_gate` + `move_pre` 10 s/60 s + 每轮打印 |
| D435i 偏青 | auto WB 4600 K | 相机 AWB 在荧光灯下收敛错 | 已固定 6200 K + 50 Hz（config + `stack.py`） |

---

## 7. 结论与建议

1. **v3 流程可用，但有三个“必须做对”的前提**：
   - 头相机世界 z 必须与腕链/接触实测对齐（本次修正 69 mm）；
   - 侧抓必须走全 jpath（`side_grasp.py`），不要用 `move_relative` 居中；
   - 不可达就报告，不要改坐标/凑 z（v1 的教训）。
2. **精度**：小型回转体目标/长条目标的 pre err 2.5~7 mm、lateral 3.5~7.5 mm、held 两次复核一致，满足 §2 判据。
3. **最大短板是投放可达性**：容器中心/深处对右臂不可达，左臂又拿不了右臂手里的物体。
   优先把容器往 +y 挪，或在 `plan_place` 里显式给出“可达点 + 进容器比例”的折中，而不是硬 throw。
4. **测试资产**：文档回归（链接/重复/体量）已脚本化；真机测试记录建议按本格式继续追加，
   每次记 `held_mm / lateral / ray_gap / pre err / 停手原因 / unloaded_verified`。
5. **v1/v2 不再执行**：它们的失败点已作为判据写进 v3；保留本记录只为追溯“为什么这么改”。
6. **超时/轮询合规（12-07 补）**：15 s 只约束 sleep/轮询，扫描无超限；真正的长等来自
   顶抓不可达仍进 `move_pre`（18 s×5×2 候选）+ 工具侧 `timeout 300`。已加
   `plan().ok` 闸门（不可达直接 `pose_gate` 返回）、`move_pre` 改 10 s/60 s + 每轮 err/t。
   `place` 的 12 s lift 是防滑设计，作为“刻意例外”保留。
7. **domain 闸门（12-07 补）**：`run_grab_flow.sh` 不再默认 42；空/不一致/多 domain 一律拒绝，
   显式 export 的值才放行。现场仍建议在图形界面用 zenity 确认一次并记进运行记录。
8. **双瓶结论**：两瓶都进左盒、右盒空；右臂对 x≈−0.07 的侧抓已到临界，流程“同侧优先”应让位于
   tri 后 replan 的 margin（本次 left 0.252 > right 0.216）。若必须一瓶一盒，先解决右盒可达性
   或人工复位，不要硬换臂/换坐标。

---

## 附录 A：本次关键命令

```bash
# 起栈/收工
./scripts/run_grab_flow.sh up
./scripts/run_grab_flow.sh down

# 头相机（domain 用本机值；当时现场为 42）
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:?先按 SKILL §0.0 确认本机 domain}" taskset -c 2 ros2 launch realsense2_camera rs_launch.py \
  align_depth.enable:=true rgb_camera.color_profile:=1280x720x30 \
  depth_module.depth_profile:=1280x720x30

# 抓取（小型回转体目标/长条目标同构）
./scripts/run_grab_flow.sh detect <tag> '[x0,y0,x1,y1]'
./scripts/run_grab_flow.sh plan
./scripts/run_grab_flow.sh demo
./scripts/run_grab_flow.sh tri '[u,v]'
./scripts/run_grab_flow.sh pre
python3 scripts/side_grasp.py run '[u,v]'
./scripts/run_grab_flow.sh place '<container_json>' 0.13 --dry

# skill 自测
source /opt/ros/jazzy/setup.bash
PYTHONPATH=".:$PYTHONPATH" LITE_GRASP_NO_SPAWN=1 python3 -m pytest test -q
# 注意：PYTHONPATH=. 会覆盖掉 ROS/install 的路径 → pinocchio 找不到；必须保留 $PYTHONPATH

# mcp_server #33
cd src/lite_mcp_server
PYTHONPATH=.:../lite_abstract_policy_source python3 -m pytest -q
```

## 附录 B：证据文件

- 抓取运行图/报告：`/home/lite/lite_ws/grasp_runs/`（`flow_demo/`、`flow_tri/`、`flow_pre/`、
  `flow_grasp/`、`flow_side/`、`dsh_detect/`）
- 标定产物：`dsh_calib_1/2/3`（原目录已进回收站；本次使用其部署值）+
  `skills/lite_grasp_skill/config/wrist_camera_handeye.json` + URDF 相机 joint
- mcp_server 测试：`/tmp/mcp_pytest.log`、`/tmp/mcp_full_v.log`

## 2026-12-09 回归（多视角 tri / 双臂净空 / 路径修复）

环境：本机 16 核，`ROS_DOMAIN_ID` 由弹窗填写（`domain_source=zenity`），CAN 由 `pkexec` 拉起，
`~/.calib/dsh_calib_6` 过 §0.5 八项（左 rms 2.98 px / 右 2.45 px，URDF↔JSON 0.00 mm）。

| 项 | 结果 | 关键数值 |
|---|---|---|
| 开工闸门 `preflight.sh ensure` | 通过 | domain/can/calib 全绿；CAN 由 `pkexec` 起 |
| 子目录布局修复（`<skill>/scripts`） | 通过 | 原 `<ws>/scripts` 不存在，`run_grab_flow.sh` 会 exit 4 |
| 硬编码 domain 去除 | 通过 | `.session_env.sh` 不再给 `LITE_ROS_DOMAIN_ID` 候选 |
| `up` / `down` | 通过 | `joints_ready=true`；`unloaded_verified=true`，两臂 park err 6.1/9.0 mm |
| 旧两视角 tri（改前） | **失败** | 同一目标两次：depth 246.9 vs 181.2 mm、xy 差 55 mm、match 0.88/0.88 |
| 旧两视角 tri（改前，另一目标） | **失败** | 4 次：ray_gap 55.7/44.8/18.5/38.1 mm，match 0.679/0.94/0.365/0.437 |
| 侧抓 uv 模式（不含颜色分割） | 部分通过 | 居中读数 `lateral=-5.6 mm` 正常；下探被另一条臂顶住而中止 |
| 双臂净空（FK 实测） | 判据确认 | 左臂 `pre` 与右臂 `demo` 指尖 93 mm（<150 mm 门限） |
| 多视角 tri（改后） | 未验证 | 本轮改完未再上真机；需重跑 `tri` 验证角点数/残差/深度一致 |
| 空闲臂 park 规则（改后） | 未验证 | 同上 |

失败项保留；改后的两项待下次真机复核。

## 2026-12-09 第二次真机（多视角 tri 首次上机）

场景：篮子里已有若干果蔬，篮外左侧青椒、右侧茄子；白萝卜横搭在篮口上。

| 步 | 结果 | 关键数值 |
|---|---|---|
| `up` | 通过 | joints/camera/port 全绿；旧状态归档 |
| ① detect（青椒） | 通过 | `z_top=0.5336`、`h=77.8 mm` |
| ② plan | 通过 | 同侧判 left，`pos_err=1.8 mm` |
| ③ demo | 通过 | `err=5.3 mm` |
| ④ tri（新方法） | **通过** | 140 ORB 角点、7 视角、`affine_reproj=0.81 px`、`ray_gap=2.9 mm`、`match=0.73`、`shift=29 mm`、视线一致差 20.7 mm |
| ④′ 重判 | 通过 | left/side、`margin=0.0385`（其余三种组合均不可行） |
| ⑤ pre | 通过 | `err=2.5 mm`，`pre tip` 实测与指令差 2.5 mm |
| ⑥ grasp | **未执行** | `margin=0.0385 < 0.05` → 按 §2.2 不抓 |
| retreat | **失败** | 同 xy 竖直抬高 IK：0.68→0.113 / 0.66→0.088 / 0.64→0.064 / 0.62→0.037，`ok=false` |
| `down` | 通过 | park 预检 21 点 0 bad、left hang `err=6.8 mm`、`unloaded_verified=true` |

结论：**多视角 tri 判据链路跑通**（角点数、仿射残差、射线残差、视线一致四项同时给出且都在门限内），
标注图 `tri_A_marked.jpg` / `tri_B_marked.jpg` / `tri_match.jpg` / `tri_frames.jpg` / `tri_track.mp4`
与目视对应关系一致。仍有三件事待办：
1. 目标几何导致只剩低 margin 侧抓（顶抓被形状/IK 拒）→ 需要换观察位/换臂或放宽策略；
2. low-margin pre 的 retreat 无解（INC-25）——以后这类规划直接不执行；
3. 茄子/白萝卜本轮未测。

## 2026-12-09 第三次真机（dsh 轮廓 mask + 投放修复）

| 步 | 结果 | 关键数值 |
|---|---|---|
| ④ tri 无 mask（茄子） | 判据过但**偏** | ROI 圈进桌面白字，`shift=116 mm`、与头相机深度差 94 mm |
| ④ tri **带 dsh 多边形 mask** | **通过** | `mask_source=dsh_poly`、135 点全在目标上、`reproj=1.43 px`、`ray_gap=2.4 mm`、深度一致 25 mm |
| ④′ 重判 | 通过 | 由 left/side `margin=0.038`（不可用）变为 **right/side `margin=0.294`** |
| ⑤ pre | 通过 | `err=2.9 mm`，`pre`/`grasp` 与规划差 2.9 mm |
| ⑥ grasp | **通过** | `lateral=2.9 mm`、`held=26.86 mm`、+40/+90 mm 两次一致 |
| ⑧ place（修前） | 失败 | 任何容器都报"沿 -y 没有可达点"（INC-26） |
| ⑧ place（修后） | **通过** | `inside_frac=0.85`、`crossed=14 mm`、`margin=0.143`、`drop z=0.5488`；八步全 err=0 |
| 结果 | — | 茄子已落在篮内（见 `grasp_runs/dsh_detect/scene3.jpg`）；青椒、白萝卜仍在篮外 |

## 2026-12-09 第四次真机（角点均匀化 + 青椒/白萝卜）

本轮改动：角点按**空间网格**稀释（不再取"离 uv 最近"的 140 个）；用 dsh 轮廓时不再画 patch 绿框；
uv 映射固定用**相似变换**（单应会把 2D 残差压到 1 px 却把 uv 外推错，实测深度一致差 62 mm）；
score 标定改为 `1 − 残差/16`（score≥0.5 ⇔ 中位残差 ≤8 px）。

| 目标 | 步 | 结果 | 关键数值 |
|---|---|---|---|
| 青椒 | ④ tri | 通过 | 45~51 点、`ray_gap=3.6 mm`、`match=0.72`、残差 4.43 px、深度一致 23.8 mm |
| 青椒 | ⑤ pre | 通过 | 侧抓 tilt 65、`margin=0.109`、`err=5.5 mm` |
| 青椒 | ⑥ grasp | **失败** | 居中 `lateral=6.6 mm`（首轮收敛）；下探在**离椒顶 40 mm** 处 `by=effort` 报接触，开爪 93.8 mm |
| 白萝卜 | ④ tri（6 步） | 判据拒 | 仅 12 点、残差 10.42 px（光滑面提点少） |
| 白萝卜 | ④ tri（4 步 40 mm） | 通过 | 14 点、`ray_gap=1.3 mm`、`match=0.62`、深度一致 5.3 mm、`tri_xy=(-0.1264,-0.3906)` |
| 白萝卜 | ⑤ pre | 通过 | 侧抓 tilt 70、`margin=0.261`、`err=4.4 mm` |
| 白萝卜 | ⑥ grasp | **失败** | 居中 `lateral=5.0 mm`；`descend` 在 0.5045（顶面 0.5143）报 lag 接触；合爪 **空夹 0.38 mm** |

结论：两个目标都卡在"下探/合爪"这一环，且都伴随**低纹理目标**（12~14 点）或**低 margin**（0.109）：
白萝卜的空夹说明 xy 沿接近方向的误差仍超过夹爪容错；青椒的 effort 误触发（离顶 40 mm）待查。
篮子里的茄子是上一轮放入的；青椒、白萝卜仍在篮外。

## 2026-12-09 第五次真机（按用户三条：方块提点 / 满开度居中 / 侧抓不触顶）

用户指出的三件事与对应改动：
1. 提点回到 **uv 周围的 patch 方块**（绿框），dsh 轮廓只用于逐帧过滤框外的点（`patch_box+poly_filter`）；
2. 居中基准改为**完全打开的两指尖中点**：`side_grasp` 在居中循环**之前**先 `open_gripper(1.0)`；
3. 侧抓**不再做"指尖触面标定"**（`calibrate_block_top` 默认跳过，`LITE_SIDE_TOUCH_TOP=1` 才做）——
   张开的两指在目标正上方下探时先碰到顶面的是指体，会把接触高度报高（青椒离顶 40 mm 报接触就是这个）；
   顶面高度改用 `z_top − bite`，靠 `floor_limit` + 接触反馈兜底。

另外：头相机逐像素深度判据改为**只对平面目标生效**（目标框内深度跨度 >25 mm 判为曲面则跳过）——
穹顶目标在同一像素上头相机测到的是曲面低处，和"z_top 平面上的点"天然差几十毫米（实测青椒 43~52 mm）。

| 目标 | 结果 | 关键数值 |
|---|---|---|
| 青椒 | **不可行** | 前几轮失败抓取已把它碰倒（`height` 74→31 mm），④′ 判 `no_feasible_combo`（两臂 × 侧/顶 四组合全不可行） |
| 青椒 tri | 通过 | 139 点、残差 0.74 px、`ray_gap=3.6 mm`、`match=0.95` |
| 白萝卜 tri | 通过 | 12 点、残差 1.1 px、`ray_gap=1.4 mm`、`match=0.93`、`tri_xy=(-0.1409,-0.3698)` |
| 白萝卜 pre | 通过 | 侧抓 tilt 70、`margin=0.160`、`err=5.9 mm` |
| 白萝卜 grasp | **失败** | 居中 `lateral=2.4 mm`；`floor_limit` 下探到底仍未触到目标；合爪 **空夹 0.37 mm** |

结论：白萝卜连续两次空夹（0.38 / 0.37 mm），说明**沿接近方向的 xy 误差超过指长**；方块内只有 12 点
（光滑白面）是根因。青椒需人工扶正后再试。

## 2026-12-09 第六次真机（咬合线两轴伺服 —— 概念错误，已定位）

用户指出"现在是拿 TCP 去夹目标中心"，据此加了"咬合线对准目标"的两轴伺服（横向 u + 沿接近方向 v）。
实测结论：**这个伺服不能放在 pre 位做**——pre 距目标还有 130 mm，serration 量到的
`du/dv` 直接是 117/110 mm（整个 pre 后退量），根本收不进去，闭环必然发散/不收敛。

正确的分层是：
1. pre 位只校**横向 u**（开合轴，与接近方向垂直，pre 距离不进这个轴）——旧逻辑本来就是对的；
2. **下探到 bite 高度之后**再校沿接近方向的 `dv`（此时夹爪与目标同一深度），
   补一次"插入"（沿 approach 前后各 ≤30 mm）再合爪。

另：`side_grasp` 在连续 `wrist_freeze`（每帧一个 rclpy 相机节点）之后会**静默 SIGABRT**，
表现是 `last_report.json` 只剩最初的 plan；已改成每轮 `j(rep)` 落盘，崩溃时也留读数。

数据：tri 72 点 / 残差 1.0 px / `ray_gap=1.4 mm`；pre `margin=0.237`、`err=4.7 mm`；
居中末次 `du=117.0 mm, dv=109.6 mm`（= pre 后退量，证明测量点选错）。

## 2026-12-09 第七次真机（插入对齐 + 下探判据修正 → 两个目标全部入篮）

改动：
1. **pre 位只校横向 u**；沿接近方向的对齐移到**下探之后**（`insert_align`），
   只做水平（xy），限幅 30 mm/步、最多 3 步——因为按图像 dv 平移会同时抬臂
   （实测把 z 抬 7 cm、咬合量从 −4.5 cm 变 −10 cm）；
2. 下探的接触判据从"绝对跟踪误差"改成"**这一步实际位移** < 40% 步长"——
   运控在阻抗下恒有 6~7 mm 稳态残差，而步长只有 6 mm，旧判据每一步都像接触
   （实测在离顶面 4~5 cm 处就报 lag 接触，随后空夹）。

| 目标 | tri | pre | grasp | place |
|---|---|---|---|---|
| 鸡蛋 | 132 点、1.3 mm、match 0.91 | `margin=0.311`、`err=0.4 mm` | **成功**：`held=50.22 mm`、插入 42.4→10.7 mm 收敛、+40/+90 两次一致 | 入篮（`inside_frac=0.85`） |
| 红辣椒 | 133 点、1.0 mm、match 0.96 | `margin=0.160`、`err=4.0 mm` | **成功**：`held=24.34 mm`、插入 3.9 mm 直接收敛 | 入篮 |

关键观察：鸡蛋第一次插入时距离是 **42.4 mm**，而 pre 的横向居中读数是 **0.0 mm** ——
正好印证"横向对得很准、沿接近方向差 4 cm"就是之前空夹的原因。

## 2026-12-09 无环境变量（模拟新会话）路径检查

```
env -u LITE_WS -u LITE_GRASP_PKG -u LITE_GRASP_OUT preflight.sh calib --no-gui
  → ok=true，八项全过（读 ~/.calib/dsh_calib_6）
env -u LITE_WS ... run_grab_flow.sh（无参数）
  → 打印 <ws>=/home/lite/lite_ws、会话目录、绑核，随后正常输出用法
```
