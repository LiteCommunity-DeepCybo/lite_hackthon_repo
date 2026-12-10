---
name: lite-grasp
description: Lite 双臂机械臂的桌面物体抓取与归位流程（识别→选臂→三角化→pre→抓取→投放→收工）。
whenToUse: 用户提到抓取、夹取、放回、归位、码放、桌面物体、机械臂、lite_grasp、grasp、place、run_grab_flow、侧抓、顶抓、可达性、no_feasible_combo、投放、抓取流程时加载。
---

# lite_grasp 抓取技能（流程）

**本文件只写执行流程与判据。事故复盘、证据、历史根因见 [INCIDENTS.md](references/INCIDENTS.md)，默认不读。**
文档与现场代码冲突时：**停下**，在对话里贴出冲突点（命令 + 输出），等用户裁决后再动；
**不得自行选一边继续**（历史教训见 INCIDENTS INC-10/INC-15）。

## 0.-0 路径约定

| 记号 | 含义 | 来源 |
|---|---|---|
| `<ws>` | 抓取工作区根 | `LITE_WS`，默认脚本所在工作区 |
| `<skill>` | 本 skill 根目录 | `LITE_GRASP_PKG` 的上一级 |
| `<out>` | 运行产物根 | `LITE_GRASP_OUT`，默认 `<ws>/grasp_runs` |

命令/路径一律用这三个记号或环境变量，**不写死家目录、不假设安装位置**。
`<skill>/scripts/preflight.py` 与 `run_grab_flow.sh` 在**没有任何 `LITE_*` 变量**时也要自洽：
skill 根 = 脚本上一级，`<ws>` = 从 skill 根向上找含 `src/`+`install/` 的目录（环境变量优先，
见 INCIDENTS INC-27）。
运行路径由 `lite_grasp_agent/paths.py` 收敛（2026-12-08）：`URDF`/`MESH_DIR`/`OUT`/`.grab_state.json`/
`last_*.json` 都从它推导；优先级 `环境变量 > 从包位置向上找含 src/+scripts/ 的目录 > 板端历史默认`。
`scripts/` 下的一次性诊断脚本仍按板端布局写死 `/root/...`，它们**不是** skill 运行路径。

**腕相机设备不写死、标定结果不入库**：
- 设备由 `LITE_WRIST_LEFT/RIGHT` 或 `~/.calib/cameras.json` 的
  `{"wrist": {"left": "<by-path>", "right": "<by-path>"}}` 指定；没配置时 `wrist_device()`
  报错并列出当前 by-path。左右归属用“只动一条臂、看哪台相机整幅画面在动”判定。
- 标定文件（内参 + 配套外参）是**每台机器自己的结果**：读 `LITE_HANDEYE_JSON`，
  默认 `<skill>/config/wrist_camera_handeye.json`（已 gitignore，不入库）；缺文件时
  腕相机函数报 `CalibMissing`，按 §0.-1 先标定。

**腕相机归属交给 dsh 现场判定**（首次开机、换 USB 口、换线都做一次）：
`scripts/identify_cameras.py` 只负责“列设备 / 抓帧 / 比差异 / 写映射”，动哪条臂由 dsh 决定：

```
python3 scripts/identify_cameras.py list                  # 候选 by-path + 设备名
python3 scripts/identify_cameras.py snap before
#   dsh 动左臂（只转腕 0.2~0.3 rad），等 2~3 s
python3 scripts/identify_cameras.py snap after
python3 scripts/identify_cameras.py diff before after     # 变化最大 = 左臂上的相机
#   另一条臂重复 snap/diff
python3 scripts/identify_cameras.py write --left <dev> --right <dev>   # 写 ~/.calib/cameras.json
```

判据：相机在夹爪上 ⇒ 动哪条臂，只有该臂的相机整幅画面在变（另一台只会因看到该臂而
小幅变化）。**不要按 video 序号或旧端口猜**；写完后 `grab_wrist()` 直接生效。

## 0.-1 开工闸门（硬性，先于一切命令，含 `up`/`detect`）

**第一个动作**永远是：`<skill>/scripts/preflight.sh ensure`
（`run_grab_flow.sh` 已内置同一道闸门；session 开始时仍要单独跑一次并把输出贴进对话）。

1. **domain 必须由用户确认**：
   - 只读 `ROS_DOMAIN_ID`（用户显式 export）→ 直接用并打印；
   - 为空 → **弹 zenity** 由用户填写。`.session_env.sh` / `LITE_ROS_DOMAIN_ID` / 脚本默认值
     **都只是候选值，不是确认**；
   - 无 GUI/无 zenity → 打印同样提示并**拒绝启动**，不得默认继续；
   - **dsh 会话禁止用 `ensure --domain N` 绕过确认**：该参数默认被拒绝，只有同时设置
     `LITE_PREFLIGHT_AUTOMATION=1`（CI/自动化）才生效。合法 `domain_source` 只有
     `env:ROS_DOMAIN_ID`（用户自己 export）和 `zenity`（用户填的）；`domain_source=cli` = 违规。
   - 结果写 `<out>/preflight.json`（`confirmed_by` / `boot_id` / `at`）。
2. **标定必须过标定 skill §0.5 八项**：`ensure` 逐项检查；任一条不过 → 弹窗问“是否先标定？”
   - 是 → 载入 `lite-camera-calibration`，按 `calib_env_check → calib_capture → calib_solve/verify →
     calib_apply` 做，完成后**重跑** `ensure`；
   - 否 → 结束本次抓取。不允许用占位内参/旧外参硬抓。
   - 唯一例外：用户在对话里**明确要求**“就用现有内参”才可 `ensure --keep-existing`。
3. **CAN**：`can0/can1` 存在、`UP`、1 Mbps。`ensure` 每次都查，没 UP 自动拉起
   （`sudo -n`，否则 `pkexec`）；拉不起来 → **exit 6，不启动**。
4. 退出码：preflight 缺失/本次开机无记录/domain 不一致/标定未过 → exit 4；需要先标定 → exit 5；
   CAN 拉不起来 → exit 6（`down` 例外）。

**违规即停**：没确认 domain 就 `up`；CAN 没就绪继续；标定不过只写备注继续；`ok=false` 后不
`retreat`；收到 `gate_refused` 后换命令绕过；拿头相机 `center_world` 当世界真值或加固定偏置。

## 0.1 收工

- 本次动过臂或起过栈 → **回复用户前必须 `down`**；判据 **`unloaded_verified=true`**；
  不要用 `home(hang=true)` 代替。
- 只 park 用过的臂（`_USED_ARMS` 落盘）；ZERO_TORQUE 两条臂都发。
- 起栈时 `grab_flow.py up` 会把上一轮的 `last_*.json`、`.used_arms`、`.grab_state.json`
  归档到 `<out>/session_archive/<时间戳>/`（2026-12-08 起），避免旧文件被当成本轮读数。

## 0.2 等待与运动计时

1. 单次 `sleep` ≤15 s；更长的拆成“轮询状态”。
2. 运动每 10 s 查一次：关节到位/误差/`/joint_states` 新鲜度/控制器状态。
3. 时长按关节增量估：`dur ≈ max(|Δq|)/0.35 + 余量`，不写死常量。
4. 先规划后动臂：`plan()`/`_side_grasp_solutions()` 判不可达直接返回，绝不进 `move_pre` 重试。

## 0.3 运动通道

- 只走 `goto`/`jpath`（内部 `cartesian_line` 分段）。
- **不要用 `pose`/`move_relative` 做横向修正或小位移**：本机侧抓构型下返回 `ok=true` 但一步没走
  （reference §4 #1 / INCIDENTS INC-01）。
- 已知代码偏差（已修 2026-12-08）：居中闭环已改走 jpath；不收敛时按 §6 **停手报
  `lateral` 序列**，不要临场换测量/换执行器/改代码；是否改用 `side_grasp.py` 由用户裁决。

## 0.4 收手即退（硬性；失败与成功都适用）

**任何收手**——`grasp`/`pre`/`place`/`place_block` 判 `ok=false`、投放成功后的收臂、
`retreat`、`down` 前的脱离——都必须按**三步、顺序不许换**：

1. **先竖直抬高**：同 xy 退到 `SAFE_TRAVEL_Z=0.68`，实测 tip z 校验；
   当前 xy 够不到 0.68 时，从 0.68 **每 2 cm 往下试**（到 max(当前z+3cm, 0.55)）；
2. **再同高水平移开**：z 不变、只沿 +y 后撤 100 mm（`_clear_back`；退不开依次试 60/30 mm）；
3. **最后才收手 / 回 demo**：这时才允许 `goto demo` / `home`。

- **禁止末端一边横移一边下降**：抓取/投放/下探的每一段只能是“纯竖直”或“纯水平”
  （`move_above`/`lower`/`hover_above`/`descend_bite` 各自轴向），不许把横向修正塞进下降段，
  也不许在下降中同时合爪。
- 竖直抬高失败 → 停，禁止 goto/home/水平移动，下一步只能 retreat/down；
  水平移开失败 → 停在安全高度，同样禁止 goto/home，等人工处理。
- 校验不过 → 停；禁止从低位直接 `demo`/`home`；禁止拿 `home(hang=true)` 代替 retreat。
- 复核点：报告里必须有 `clear`（实测 `tip` + `dz_mm`），`dz_mm` 必须是 0 量级（纯水平）。

## 0.5 绑核

`cpu_layout.py` 按本机拓扑自适应分 control/motion/camera/flow 四类核，**不写死核号**；
显式 `LITE_CTRL_TASKSET` / `LITE_MOTION_TASKSET` / `LITE_CAM_CPU` / `LITE_TASKSET` 优先。
报告里带上 `绑核[...]` 行。

## 0.6 坐标系权威（不许串用）

| 来源 | 只负责 | 不许 |
|---|---|---|
| 关节读数 + FK | 位置/姿态真值；`pre`/`grasp`/`place` 落点 | — |
| **腕链**（FK + 手眼外参） | **xy 的唯一来源**（④ tri 两射线相交） | — |
| 头相机 | ① detect 的初值 + 目标 `z_top` | 当世界真值、当判据、纠正/否定 tri |

1. 头相机 `center_world` 是**粗初值**（实测偏 5~6 cm）：禁止用它判 tri、判手眼、跳过 ④、加固定偏置。
2. 头/腕冲突**以 tri 为准**，但照样按 §2.6 门限：过了进 ⑤；不过就重拍/`retreat`/`down`。
3. 两相机投影差**不能**当标定好坏判据；判标定只认标定 skill §5 + preflight #1–#7。
4. 不许用“几何常识”（FK 距离、板面、近端/远端）推翻 tri；真有矛盾 → 写报告、收手、交用户。

## 1. 唯一入口与标准流程

唯一入口：`<skill>/scripts/run_grab_flow.sh <步骤>`（source ROS、设 `PYTHONPATH`、绑核）→
`scripts/grab_flow.py`。不要手敲 `python3 -c` 拼流程，不要改步骤顺序。
状态：`<ws>/.grab_state.json`；每轮从 ① detect 重建。

**用途**：本 skill 是抓取/放置**原语包**：抓起来、放进容器、放到另一物体上、测量目标点。
用户拿它做什么由用户决定；流程只约束安全判据，不限制任务组合。
`place`（容器）与 `place_block`（摞到另一物体上）都是正式投放原语；

**流程闸门**：`grab_flow.py` 用 `.grab_state.json` 的 `flow` 记录每步判据，下一步入口检查；
不在白名单 → `gate_refused` + 退出码 **7**。只按返回的 `next_allowed` 走，不得绕。

- 合法链：`up → detect → plan → demo → tri → pre → grasp → place|place_block → detect …`
- `up`/`down`/`retreat`/`da` 永远允许（安全/只读）。
- 任何一步 `ok=false` → 只允许 `retreat`/`down`；`detect`、`tri` 例外，可原地重拍。
- `tri` 门限（`ray_gap≤20 mm` 且 `match≥0.5`）由代码判；不过时**不覆盖 target**，`pre` 直接拒绝。
- `pre` 还要求 `tri_ok`（`tri`）、`xy_source=="triangulate"`、`pre.err≤20 mm`。
- 轨迹：`<out>/flow_trace.jsonl`，一步一行，机器写。

| 步 | phase | 命令 | 做什么 / 判据（不过怎么办） |
|---|---|---|---|
| ⓪ | preflight | `preflight.sh ensure` | domain + §0.5 + CAN；exit 4/5/6 不启动 |
| ① | detect | `detect <tag>` → 看图 → `detect <tag> '[x0,y0,x1,y1]'` | 冻结帧、框内反投影、拟合桌面；`ok` 且单簇；xy 只当初值 |
| ② | plan | `plan` | 只选臂（同侧优先、比 pre IK），**不判侧/顶** |
| ③ | demo | `demo` | 只动选中臂到观察位；`converged` 或 `err<0.08 & stable<0.015` |
| ④ | tri | `tri '[u,v]' 60 [--patch N] [--steps N]` | 双视角水平 60 mm 求交，**只覆盖 xy**；`ray_gap≤20 mm` 且 `match≥0.5`；z 用头相机 |
| ⑤ | pre | `pre` | 用校正后 target 到 pre；`err≤20 mm`，且 `tri_ok`、`xy_source=triangulate` |
| ⑥⑦ | grasp | `grasp '[u,v]'` | 修正 → 带接触下探 → 合爪 → 抬升验证；`|lateral|≤4 mm`、`held∈(15,78)`、+40/+90 mm 一致 |
| ⑧ | place | `place '[x0,y0,x1,y1]' [ext_y] [rim_z] --dry` → 去掉 `--dry` | 先量容器（框太小直接拒绝）→ throw；`inside_frac≥0.85`、`margin≥0.1`、`z_high≤0.66` |
| ⑧' | place_block | `place_block '{"x":..,"y":..}' <下层顶面z> [--hover 0.05]` | 接触下探→低力松爪→抬起；base xy 必须来自腕链测量，z_base 用头相机/实测 |
| ⑨ | down | `down` | 只 park 用过的臂；`unloaded_verified=true` |

**辅助工具（不在流程链里，由 dsh 判断是否调用；标准链 ①~⑨ 中不出现第三视角）**

- `scripts/third_view_measure.py <arm> '<u,v>' <z_plane>`：用**不参与抓取的那条臂**的腕相机
  测一个像素点的世界坐标；只冻结图像，不动机器人。用于交叉核对测量、观察投放落点。
- `grab_flow.py place_block ... --hover-only`：抬到安全高度并移到目标上方**就停**（不下降、
  不合/松爪），给第三视角测量用；它**不写流程状态**，也不改变正常投放的判据。
- 这两个都是可选手段：dsh 判断需要时才调，不得因此跳过 §2.2~§2.6 的任何判据。

**每步一条命令**；动臂前对话里要有一行自报：步骤编号 + 过了哪道闸门 + 目标来自哪帧/哪个文件。
任何一步 `ok=false`：停，用报告里的量化字段（err/ray_gap/match_score/lateral/held_mm）报告，
**不要改坐标/换坐标系去凑**。`no_feasible_combo` 是终点：报告卡在哪一轴、差多少 mm。

## 2. 判据

### 2.1 可达性（只用 pinocchio）

```python
q, ep, _ = kin.ik(p_target, R_target, seed, iters=400)
ep <= max_pos_err          # 侧抓 0.015 / 顶抓 0.03
_sat_joints(kin, q) == []  # 无贴边关节（必查）
m = min(kin.margin(q_pre), kin.margin(q_grasp))   # 仅用于排序
```

`Kin.ik()` 把关节裁到 `[qmin+pad, qmax-pad]`，`margin` 恒 ≥0.02；真信号是“贴 pad 边界”。
**IK 可达 ≠ 实际可达**：最终判据落到 `pre.err_m`、`grasp_check`、`held_mm`。

### 2.2 方式与臂

- 抓取方式（顶/侧）与臂强耦合，必须联合枚举 `(left|right) × (top|side)`；② 只定臂，
  侧/顶在 ④ 用校正后的 xy 再判。
- 侧抓 `margin <0.10` 建议不抓；`<0.05` 不抓（实测必失控，INCIDENTS INC-03）。
  `margin<0.05` 还意味着 pre 位姿贴在工作空间边界上：从那里 **retreat 的竖直抬高可能无解**，
  只能 `down` 收工（INC-25）——所以宁可先不抓。
- 矮物体（`height<15 mm`）禁用侧抓（手指会在箱面高度横插）。
- 侧抓 pre 沿 approach 退 13 cm、且比 grasp 高 ≥5 cm。
- **pre 可达性进判据**：`PRE_Z_MAX=0.66`；顶抓 pre 在 `z_top+dz`（`dz=max(0.10, h+0.05)`）。
- 倾角：顶抓 `(0,20,30,40)`；侧抓 45~70。不要用侧抓角度做顶抓。
- 调 `grasp_plan`/`grasp_execute` 不传 `tilt_deg`（让规划器自选）。
- **双臂净空（2026-12-09，INCIDENTS INC-24）**：选臂/选组合时把**另一条臂 park 到 hang 的
  占位点**当障碍，候选 `pre`/`grasp` 与它 <150 mm 直接否掉；**对侧抓取**（目标 x 与选中臂异号，
  死区 ±20 mm）前，先把空闲臂 park 到 hang 再动选中臂。空闲臂停在 demo（工作区中部）时，
  对侧 `pre` 可能与它只差几厘米。

### 2.3 下探（四道闸）

1. **不设 z 先验，停手只认腕/臂反馈**（2026-12-09 用户裁决，`floor_limit` 已删除）。
   头相机台面高度实测会飘 3~4 cm（同一张桌子今天读到 0.5206 / 0.5286 / 0.530 / 0.5565）；
   拿它当 floor 的后果是“悬在目标上方就合法停手 → 合爪空夹”（茄子、辣椒各一次）。
   现在只留 `RUNAWAY_Z`（默认 0.46，`LITE_RUNAWAY_Z` 可覆盖）作为“力矩和停滞判据全挂时
   别一路走到底”的**防跑飞线**；出现 `by="runaway_limit"` 一律按**失败**处理、不闭爪。
2. **过程反馈（主判据）**：pitch 关节力矩抬头（Δeff > 0.40 N·m）**且**这一小步实测没跟上
   （< step×0.6）⇒ 判接触。步长 4 mm。
3. **过程反馈（兜底）**：实测 z 相对上一步 < step×0.3，连续 3 步 ⇒ 判停滞接触。
4. **用实测推进**：每一步以实测 z 为基准再往下走，阻抗 6~8 mm 的稳态残差不累积。
5. **合爪力要小**：力阈值是紧急兜底；开度贴在“物体宽+小间隙”。

顺序：**开爪并回读（最大开度）** → hover → **在 hover 高度做水平插入对齐**（`insert_align`，
把咬合线送到腕相机测到的 P_WORLD；2026-12-09 前它在下探之后做，会因为手指已贴桌面而“蹭桌/推走目标”）
→ 竖直下探（4 mm/步，接触即停 + 回退 5 mm）→ **接触后只合爪、不再横移** → 抬升验证。
`descend_check` 必须能读到“插进多少”和停手原因（`effort` / `lag` / `runaway_limit`）。
**接触那一刻的实测 tip z 就是真实台面/物体高度**，写进报告（可作为下一次的先验，但不得当判据）。
2026-12-09 实测：辣椒（h≈25 mm）在 tip 0.5336 接触（指垫 0.5173）→ 合爪 24.99 mm；
茄子（h≈49 mm）在 tip 0.5384 → 39.75 mm；两者都被同一个头相机 z_table 坑过。

### 2.4 居中、开爪、夹住判据

- 侧抓居中符号：`lateral_mm` 是目标在开口轴上的投影（正=目标在该轴正向），沿 **`+lm`** 移动夹爪。
- 夹爪中轴像素 ≠ 爪体包围盒中心：瞄两指尖所在那条线（`u_aim/v_aim`）。
- **夹爪本体必须排除出目标检测，且不许假设它的颜色**：夹爪零件颜色/材质与目标可能同色
  （黄色爪壳 vs 黄色方块、粉色爪体 vs 粉色物体都会撞），**禁止**用固定 HSV 区间或“画面下部”
  这类经验规则当排除条件。做法固定为：
  1. 居中前先冻结一帧腕图，**由 dsh 看图圈出夹爪本体**（bbox/多边形），并确认目标不在该框内；
  2. 代码只在该框**之外**检测目标（`detect_block(..., exclude=<dsh 给的框>)`）；
  3. 拿不到 dsh 的框时，才退回 `gripper_center_px` 的粉色包围盒兜底，并在报告里写明
     `exclude_source=finger_px`（兜底命中风险自负，居中读数异常先查这一条）。
- 目标与夹爪同色时，`lateral_mm` 出现“整块画面量级”的跳变（成百上千 mm）＝ 检测框落在夹爪上，
  必须换排除框重测；**不许**把它当收敛问题去调增益/门限。
- **不做预闭爪**（2026-12-08 用户要求）：全程保持**最大开度**，直到接触下探到位后才闭爪。
- **开爪时机**：每次新的 `grasp` 必须**重新发开爪并回读实际开度**（不能只信 `state()` 缓存，
  也不能用“≥60 mm 视为已开”）；回读 ≥ 物体宽+6 mm（最多 78 mm）才允许下探，不足则重开一次，
  仍不足就停。**不做预闭爪**；pre 阶段除开爪外不动夹爪；
  合爪在接触下探到位之后；投放/放置松爪用 `open_gripper(0.95)`。
- `held` 不能只看 `contact_mm`：空夹≈0.4 mm、擦边≈7 mm、夹住≈物体宽度；开度兜底
  `15<held_mm<78`，抬升 +40/+90 mm 两次一致。
- 夹持确认以夹爪反馈为准：`held=true` 且 `grip_hold.stable=true` 可不用视觉确认；
  负/含糊（`held=false`、开度差>5 mm、`contact_mm=null`）必须补腕图区分“空夹”vs“托着走”。
- 抓完就投，不要中途长时间分析（细长/光滑物体会缓慢滑移）。
- 指尖离台面 ≥12 mm；`grasp_bite`：h>60 mm→55 mm，否则 `0.45·h` 并受底面/台面两个上限约束。

### 2.5 投放

- 像素框覆盖整块内底；`extent` 最短边 <60 mm 会 warning，重新框。框太小会把 extent 缩到 1/3、
  center 偏 5 cm，沿 −y 探到盒外 → 假的“投放不可达”。
- `place(mode="throw")` 按“越过盒内前壁比例”选点；`inside_frac≥0.85`、`margin≥0.1`、
  `z_high≤0.66`（`_best_z_high` 从 `z_drop+0.12` 起算，实测可能到 0.669 —— 超出部分靠 IK
  验证兜住）；**先 `--dry`**。任一条不满足 = 不可执行，重新框/换臂/报告并停。
- 探针 `ik_at`/`lowest_z` 的选解规则见 INCIDENTS INC-26（先挑可行解、自下而上找落点）。
- 松手后先抬手（`place_lift_safe` 到 `SAFE_TRAVEL_Z`）→ 沿 +y 后撤 100 mm（`place_retreat`）→
  最后才 `goto demo`。禁止松手后直接回 demo。
- `grasp_place`/`probe_throw` 窗口未充分验证；`containers`/`in_any_container` 规则存在。

### 2.6 三角化（tri）：多视角特征，只求 xy

**只校正 xy**：z 一律用头相机 `z_top`；下探靠 `z_floor` + 接触反馈兜底。
深度误差 `ΔZ≈Z²/(f·B)`；总基线 60 mm 在 Z=0.30–0.45 m 约 2.8–6.4 mm/px。

做法（2026-12-09 起，替代旧的两视角灰度模板相关，见 INCIDENTS INC-23）：

0. **目标范围由 dsh 定**：`tri ... --mask '[[u,v],…]'` 给目标轮廓多边形（或 bbox 两个角点）。
   只在轮廓内提点、并把轮廓按每帧的仿射变换搬过去，剔掉落在轮廓外的点。
   没给 `--mask` 才退回 `--patch` 方块 —— 方块必然会圈进桌面，桌面角点会把仿射变换带偏
   （`mask_source` 会写明用的是 `dsh_poly` 还是 `patch_box`）。
1. 在目标范围内提**角点**：ORB（`fastThreshold≈6`），不足 12 个退 Shi-Tomasi
   （`goodFeaturesToTrack`，最多 140 点、`minDistance≈6`）；少于 8 点直接不过。
2. 沿相机 x 轴分 `steps`（默认 6，`--steps N` 可调）小步移动，**每步抓一帧**（一小段"视频"）；
   逐步用 **KLT 光流 + 前向-后向校验**（≤1 px）跟踪同一批角点，跟踪剩 <8 点即中止。
3. 用角点拟合 A→第 k 帧的**相似/仿射变换**（LMEDS），把 dsh 的 uv 投到第 k 帧；变换的
   中位重投影残差转成分数 `match_score`（`1 − 残差/3`）。
4. 所有视角按 FK 实测位姿发出射线，**最小二乘求交**；`ray_gap_mm` = 交点到各射线的最大距离。

门限（不过不进 pre，也不覆盖 target）：
- `ray_gap ≤ 20 mm`、`match_score ≥ 0.5`；
- **角点数 ≥ 8**；
- **视线方向一致**：把**头相机 xy** 与**三角化 xy** 都放到头相机 `z_top` 平面上，各算"到腕
  相机光心的距离"，两者之差 `depth_check_mm` ≤ `LITE_TRI_DEPTH_TOL_MM`（默认 35 mm）。
  只比距离不比 xy（头相机偏差多为横向，横向误差不改变这个距离）；**tri 自己的 z 不参与**
  （头/腕 z 有 30~45 mm 系统差，见 INC-18）。

其它：
- 位移只走 `jpath`/`goto`（禁止 `move_relative`）；基线用 FK 实测值，不用命令值。
- 目标离画面边缘 <60 px 时总基线降到 40 mm。
- `patch` 现在是**提角点的 ROI 边长**：自动值 `patch ≈ 1.25 × ext·fx/d`（钳 24–140 px），
  `--patch N` 是 operator 旋钮。ROI 内角点 <8 个就是目标太素/太远，换点位或加大 `--patch`。
- **换目标复用历史图**：换目标时，若当前 session 的历史 `demo`/`tri` 图里能看到新目标，
  直接用历史图的 uv 做三角化（`tri` 用历史 demo 的 uv + 一次基准移动），
  不为了新目标再动臂；历史图里看不到，才允许动臂再三角化一次。
- 存档：`<out>/flow_tri/tri_A_marked.jpg`（角点+uv）、`tri_B_marked.jpg`（跟踪后角点+投影 uv）、
  `tri_match.jpg`（左右并排）、`tri_frames.jpg`、`tri_track.mp4`（整段）。
- 位移每步 ~10 mm × 6 步，帧间尺度/透视差比"一步 60 mm"小得多；`--steps` 越大越稳、越慢。

## 3. 铁律

1. 先规划、后动臂；只动选中的臂。
2. ② 只定臂，侧/顶在 ④ 之后用校正 xy 判。
3. 三角化夹在 demo 之后、pre 之前；xy 只认 tri，z 只用头相机。
4. 整臂镜像不可用于换观察位；demo 必须退到桌沿之后（tip y ≥ −0.25）。
5. 矮物体（<15 mm）禁用侧抓；顶抓不可行就报告并停。
6. 指尖离台面 ≥12 mm；全程最大开度（不做预闭爪）。
7. 运动只走关节通道；不要用 `pose`/`move_relative` 做横向修正。
8. 下探必须带接触反馈（§2.3）。
9. 绑核走 `cpu_layout.py`，不写死核号。
10. `gate_refused`（退出码 7）是终点：只按 `next_allowed` 走。
11. 任何收手（失败或投放成功）都是“竖直抬高 → 同高水平移开 → 才 demo/home”；失败后下一条只能是 `retreat`；收工只 park 用过的臂。
12. 头相机只给初值/z；腕链只给 xy；不许串用、不许加固定偏置。

## 4. demo（观察位）

```python
LEFT_QDEMO = [0.28, -1.0514,  0.0925,  -1.8148,  0.489, 0.412, -0.375]
QDEMO      = [0.28,  1.051438, -0.092537, 1.814817, -0.261, 0.362, 0.675]
```

实测 FK：左 tip [0.138,−0.310,0.554]、cam z 0.660、光轴 −0.66、落点 (0.004,−0.450)、margin 0.286；
右 tip [−0.107,−0.289,0.547]、cam z 0.656、margin 0.111。
改 demo/肩肘后**必须重跑 HANG→demo 插值路径净空检查**（逐点 FK，统计禁区采样最低指尖 z）。

## 5. 冷启动

0. `<skill>/scripts/preflight.sh ensure`（§0.-1）：domain 确认 + 标定检查；不通过不启动。
1. 读本文 + [reference.md](references/reference.md) 的常量/缺陷；不要照旧 v2 流程。
2. `.grab_state.json` 每轮从 ① detect 重建；`up` 会自动归档上一轮的 `last_*.json`（§0.1）。
3. 起栈：`./scripts/run_grab_flow.sh up`；`ok=false` 先查控制器（`hold_controller`/`tracking_controller`），
   看不到 → `kill -9` 残留 `ros2_control_node` 再 up。
4. 冒烟：不带参数跑 `./scripts/run_grab_flow.sh`，应打印用法。
5. 抓取：`detect → plan → demo → tri → pre → grasp → place → down`，每步一条命令；
   只需 dsh 给两次 uv（demo 位、pre 位）。
6. 任何一步 `ok=false`：停，量化字段报告，不要凑。
7. 收工：`down`，判据 `unloaded_verified=true`；带物直接卸力、不放回。
8. MCP 工具显示 Not connected 时用脚本即可（同一套库代码）。

## 6. 失败速查

| 现象 | 先查 | 处理 |
|---|---|---|
| `no_feasible_combo` | IK 残差/饱和、pre z、形状尺寸 | 报告量化依据；建议目标 +y 8~10 cm；不要换坐标系凑 |
| `pre` 不收敛/err 大 | 运控 DWELL/FAULT、`ensure_running()` | 重试；不行回 demo 重来 |
| 居中不收敛 | 相对位姿原语假读数（已删除） | **停手**，报 `lateral` 序列；换执行器需用户裁决 |
| 夹空/`held_mm` 小 | 开爪、下探深度、横向偏差 | 按 §2.3/§2.4 调，不要硬压 |
| 下探碰到就停 | 停手原因（`z_floor`/`feedback_lag`） | 报“比预期矮/被挡住”，不继续压 |
| `unloaded_verified=false` | 桥 `get_status`、mode_name | 如实说明；必要时重发 `relax("zero")` |
| 抓取/投放失败后 | 下一条是不是 `retreat` | 竖直退到 `SAFE_TRAVEL_Z` 校验后才回 demo |
| 栈起不来 | 控制器加载、残留 `ros2_control_node`、端口 | 清理后重试 |
| 看不到相机/关节 | `ROS_DOMAIN_ID` 是否与在跑节点一致 | 用本机 domain；弹窗确认，不要写死 |
| 标定检查不通过 | 缺文件/占位内参/外参不一致/过期 | 按 §0.-1 先标定或停 |
| 发了不动/目标被覆盖 | 是否同时起了 motion_service + motion_server | `switch_motion_port.sh` 只留一个 |

## 7. 已知偏差（文档 vs 代码，待修）

| # | 偏差 | 影响 / 规避 |
|---|---|---|
| D1 | ~~`tri` 的 CLI 默认基线 120 mm~~ **已修 2026-12-08：默认 60 mm**（与 §2.6 一致） | 旧备份/旧脚本里仍写 120 的，显式传 `60` |
| D2 | ~~`grasp` 居中闭环仍用 `move_relative`~~ **已修 2026-12-08**：改用 jpath/`_jpath_move` | 不收敛时停手报告，不要临场改 |
| D3 | ~~`place_block` 不在流程内~~ **已启用 2026-12-08**：作为正式原语，`flow_gate` 放行 | 投放仍按 §2.5/§2.6 的安全判据 |
| D4 | 头相机 `z_top` 与腕链三角化 z 实测可差 30–45 mm（2026-12-08） | 抓取 z 仍按本文用头相机；差值写报告，先做标定 skill §5 复核再动 |

## 8. 文档地图

- **本文**：执行流程与判据。
- **[INCIDENTS.md](references/INCIDENTS.md)**：事故复盘、证据、根因（默认不读；排查时按编号查）。
- **[reference.md](references/reference.md)**：常量、内部机制、工具速查、已知缺陷、历史、运维。
- **[lite_grasp_agent.md](references/lite_grasp_agent.md)**：包目录、分层职责、接口、MCP 工具面。
- **标定数据判据**：`<ws>/.dsh/skills/lite-camera-calibration/SKILL.md` §0.5。
- 现场脚本：`<skill>/scripts/run_grab_flow.sh`（唯一入口）、`grab_flow.py`、`side_grasp.py`（诊断备用）、
  `switch_motion_port.sh`、`effort_sensor.py`。
