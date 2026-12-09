# lite_grasp 参考手册（常量 / 机制 / 工具 / 缺陷 / 历史 / 运维）

查阅层：流程与判据看 [SKILL.md](../SKILL.md)。数值与代码冲突时**以代码/实测为准**。

## 1. 关键常量

| 常量/机制 | 值 | 含义 |
|---|---|---|
| `PRE_DZ` | 0.10 m | pre 位 = z_top + 0.10（侧抓按物体高度自动加大） |
| `FINGER_TIP_DROP` | 0.0073 m | **不可信**：只覆盖指骨网格、不含张开的指体；不要用它反推指尖高度 |
| `grasp_bite` | h>60 mm→55 mm；否则 `0.45·h` | 抓取深度；矮物体受“不吃到物体底面以下”“指骨不压台面”两个上限约束 |
| 夹爪 u | `u=1.0 ≈ 94 mm` | 由 u 算毫米 ×94；**不是** 83 mm 开口 |
| `max_pos_err` | 侧 0.015 / 顶 0.03 | IK 残差阈值 |
| `held` | `15 < held_mm < 78` | 空夹 ~0.4 mm、擦边 ~7 mm、夹住=物体宽度 |
| preclose | **已删除（2026-12-08）**：全程最大开度，不做预闭爪 | 旧“+25 mm/边”已过时 |
| 侧抓 pre 后退 | **0.13 m**，且高 ≥5 cm | 原来 0.09/2.3 cm 会怼到目标 |
| 侧抓 `margin` 门限 | **建议 ≥0.10**（代码仍 0.02） | <0.05 实测必失控 |
| `PRE_Z_MAX` | 0.66 m | 实测臂能稳定到的最高 tip z |
| `SAFE_TRAVEL_Z` | 0.68 m | 关节空间 `goto demo` 前必须抬到；**投放松手后先抬到它、再沿 +y 后撤 100 mm，最后才 goto demo**（2026-12-07，`place_lift_safe` → `place_retreat`） |
| 矮物体 | height < 40 mm | 禁用侧抓 |
| 指尖离台面 | ≥12 mm | `grasp_bite(table_clear=0.012)` |
| `joint_speed_rad_s` | **0.35**（原 0.10） | 0.10 太慢→低速粘滑、一卡一卡 |
| `max_command_lead_rad` | **0.28**（原 0.15） | 必须与速度一起放宽，否则目标超前被削平 |
| 下探分段 | `chunks=9`，段内 dur 自适应，段间 0.01 s | 6 cm 下探横偏 6 mm→3.7 mm |
| `LITE_GRASP_OUT` | 默认 `<ws>/grasp_runs`（代码里是 `/root/grasp_runs`，板端软链） | 图/JSON 输出根目录 |
| 相机 | 头 D435i 1280×720；腕 UVC 1280×720 | 腕按 **USB 拓扑 by-path** 绑定 |
| 运动下发 | 旧 `motion_service` TCP 5599/50 Hz；新 `motion_server` MCP 8765/30 Hz | 两者**绝不能同时活** |
| `ROS_DOMAIN_ID` | **不写死** | 用本机已设置值；未设置/与在跑节点不一致时弹窗确认（SKILL §0.0） |

## 2. 内部机制

- **关节通道**：`goto`/`jpath`（内部 `cartesian_line` 分段）。`_jpath_until(kin, R, arm, q_tgt, p_tgt, chunks=…)`
  的**第 4 参是目标关节**；传“当前关节”会让臂每轮被拉回原位（表现为“通道失效”）。正确：
  `q_ik = Kin.ik(p_tgt, R, q_now)[0]` 再 `_jpath_until(kin, R, arm, q_ik, p_tgt, chunks=…)`；
  `rounds=1` 可禁掉“补压”（深插时会把物体顶走）。
- **`adapted_m`**：每段补偿量；阻抗稳态下垂导致关节路径差 15~25 mm，靠它补。
- **`_retreat_up`**：失败分支必调，先竖直抬起再走后续路径，否则会横着扫过桌面。
- **夹爪**：不在 `joint_target` 里；`move_controller` 只消费臂关节，夹爪由 `gripper_node`
  执行（`/gripper/command`，`position=[u]` 0..1）。`旧 gripper_mm = opening_m × 2 × 1000`。
  闭爪力阈值是**紧急兜底**：调高=放开兜底、夹得更死，空心薄壁容器会被夹烂。
- **相机**：头 `/camera/camera/{color,aligned_depth_to_color}/image_raw` + `camera_info`；
  腕直接 V4L2 by-path，**不要写死 `/dev/videoN`**。本机现行 `1.1` 左、`1.2` 右、`1.3` D435i；
  X5 旧记录 1.2 左/1.4 右——以现场 by-path 为准。
- **感知 ROI**：`grasp_target` 的 ROI/bbox 按 **640×480 基准**：`x_rgb=2·x_roi`、`y_rgb=2·y_roi−120`；
  返回的 `bbox_px` 才是 1280×720。bbox 宁可略松，但长条物体要框**主体**：把叶子/邻物算进去会虚增长短边
  （12-07 长条目标带附属物框短边 71.4 mm > 门限 71 被误判不可抓；只框主体 44.7 mm 可抓）。

## 3. 工具速查

**常用**：`grasp_target`（source=dsh，两步在环、同 tag 复用帧）、`grasp_execute`
（prefer/arm/stop_at_pre/vision/uv）、`grasp_plan`（不传 tilt 让规划器自选）、`grasp_place`（先 `--dry`）、
`grasp_stack_up/down`（收工看 `unloaded_verified`）、`grasp_service_start`、`grasp_home`、
`grasp_gripper`、`grasp_env`/`grasp_stack_status`（bridge 必须 TRACKING）。

工具总数 **33**；`LITE_GRASP_HIDE_MOTION=1` 时 **29**。其中 4 个运动原语
（`grasp_move_pose`/`grasp_move_relative`/`grasp_move_joint`/`grasp_gripper`）默认保留但标
`[已迁移]`；dsh 挂载见 `profiles/robot-web/cordis.patch.yml` 的 `mcp-lite-motion` 注释块，
**要和 `LITE_GRASP_HIDE_MOTION` 一起启用**。skill 内部已改 `pipeline._jpath_move()`（jpath）；
MCP 端口下 `pose` 被拒时会退化成 `Kin.ik + goto`。

**备用/不推荐**：`grasp_servo_dino`/`grasp_triangulate`/`grasp_contact`（无标定兜底链，±30 mm，
DINO 平台锁定）；`grasp_servo_look`/`grasp_servo_move`（配合 servo_dino）。

**不要用**：`grasp_wrist_refine`（依赖外参平移，误差最大）；`lite_ik_node` 的 `ik_query`
（对任何点 FAILED/`pos_res=0.0`）；`detect_blob_wrist`/`detect_foam_head`（旧灰色目标专用阈值）；
`center_lateral_cloud`（内部循环 + `timeout=None`，会挂死）；`grasp_move_pose`/`grasp_move_relative`
做横向修正（pose 通道小位移不兑现）。

## 4. 已知限制与缺陷

| # | 项 | 状态 | 说明 / 规避 |
|---|---|---|---|
| 1 | **pose 通道小位移不兑现** | 已实测，未修 | 侧抓构型下 `move_relative([0.008,0,0])` 返回 `ok=true, err=0.00808`（一步没走），8 s 后 tip 只动 0.1 mm。`grasp(vision="cloud")` 居中读数全假 → 复现 `9→23 mm 不收敛`。**运动走关节通道**；要抓用 `side_grasp.py`（全 jpath）。 |
| 2 | **`_jpath_until` 第 4 参是 `q_tgt`** | 极易误用 | 传当前关节→臂每轮被拉回原关节。见 §2。 |
| 3 | **`FINGER_TIP_DROP` 不可信** | 有缺陷 | 只覆盖指骨网格、不覆盖张开的指体；按它反推深度会让指尖多走几厘米——11-23 把空心薄壁容器**戳穿**、把块状/薄壳目标**戳倒**。深度以 `z_table` + 过程反馈定。 |
| 4 | **DA 门禁采样区写死** | 有缺陷 | `depth_check` 固定取画面中心偏下，大目标采不到 → 误报 `empty?`（高目标已夹 47 mm 仍报空）。按目标尺寸自适应未做。 |
| 5 | **`wrist_offset` 的 `z_plane`** | 已知误差源 | 像素射线与 `z=z_top` 水平面求交，但 uv 指向目标侧面中部；目标高 144 mm 时差 7.5 cm → `lateral` 偏 8 cm、多轮不收敛。应改用 `z_top−height/2`（未改）。 |
| 6 | **`_side_grasp_solutions` seed 写死 `demo_q`** | 有缺陷 | `home_before=false` 时路径对不上（err 18 cm）；要真省 demo 需把 seed 改成当前关节。 |
| 7 | **侧抓推着块状目标走** | 未修 | 计划 grasp y=−0.4314、实测 tip y=−0.4447（多走 13 mm），`depth_check` 报 `empty?`。机制：指尖比 tip 探出先碰侧后缘；`_jpath_until` 把“被顶住”当“下垂”补压；视觉首轮 `lateral=108 mm` 误测执行了 97 mm 横移扫撞邻物。修法：单轮横移限幅 ≤30 mm、横移前抬到最高障碍+余量、接触时 `rounds=1`、grasp 点按指尖前伸量后移。 |
| 8 | **头相机 RGB 光心偏移** | 12-05 现场修正 | 12-05 按 CAD 给 `HEAD_OPTICAL_OFFSET=(-32.5,+57.3,+44.4) mm`，实测把世界 z 压低 **69 mm**：同一小型回转体目标腕链三角化顶面 ≈0.533 m、加偏移头相机 0.451 m、去偏 0.520 m。已置 `None`（只用 URDF joint）。**头部件改动后必须用腕链三角化复核世界 z。** 2026-12-07 该偏移被并行改动恢复过一次，当天用 verify（头相机场点投到腕图）复核：加偏移 107–170 px、去偏 15–32 px，遂再次置 `None`，并把 `~/.calib/head_calibration.json` 标 `applied_in_pipeline=false`。 |
| 9 | **侧抓居中 6 mm 门限收不进** | 12-05 现场 | 左臂 pre 构型阻抗稳态残差 ≈6~7 mm，6 mm 门限 7 轮恒 −7.5 mm；小型回转体目标容错 ±8.5 mm，`side_grasp.py` 门限放宽到 9 mm。别把门限当测量精度。 |
| 10 | **投放窗口** | 未充分验证 | `grasp_place`/`probe_throw` 基本没走；`containers`/`in_any_container` 规则存在（目标落在容器 footprint 内会被拒）。 |
| 11 | **`grasp_plan_path` 分段表** | 有工具无说明 | approach/descend/lift/transfer/lower/retreat 六段，没使用文档。 |
| 12 | **`selftest.py`** | 未纳流程 | 改容器/投放/连续性逻辑后应跑。 |
| 13 | **`lite_calib` 边界** | 未说明 | 两套独立 MCP 服务；`calib_*` 只做标定，不参与抓取判定。 |

## 5. 历史与根因

### 5.1 URDF 与相机外参时间线

**2026-11-20 换 URDF 是“坐标乱跳”的总根源**，新旧只差 2 个 joint，但都是相机：

```
head_camera_joint      旧: 0.0342, -0.1596, 1.0381   新: 0.0000035, -0.1035, 1.0000
                          (x −3.4cm, y +5.6cm, z −3.8cm, pitch +1.8°)
left_wrist_camera_joint 旧: 11-18 标定值              新: 原厂值
```

同一目标、同一帧：

| | 旧 URDF | 新 URDF | 11-18 成功那次 |
|---|---|---|---|
| `z_top` | 0.522 | **0.437** | 0.4439 |
| `y` | −0.554 | **−0.422** | −0.362 |
| 地面拟合 z 标准差 | 0.062 | **0.020** | — |

新 URDF 的 z_top 与历史成功值只差 4 mm，旧版差 8.5 cm；换完即成功。备份
`lite_000_asm.urdf.bak.20261120_before_new`；`install/` 是指向 src 的符号链接。

**头相机外参被改过两次（不是原厂值）**：

```
11-08 ~ 11-16 17:28   -0.0000019, -0.1083, 1.0100 / -2.3562,  0,      3.1416   ← 原厂
11-16 17:50           -0.0000019, -0.1083, 1.0100 / -2.4032, -0.0305, 3.1423   ← 改 rpy
11-16 18:43           0.0342,    -0.1596, 1.0381 / -2.4032, -0.0305, 3.1423   ← 改 xyz
```

原厂值在 `<ws>/夹爪/lite_description/lite_000_asm.urdf`（11-17 16:04，未动过；历史路径，安装位置可变），重标头相机
用这份作基线。这也解释头相机 z 一直偏（±200 mm 量级）和 IMU 9.66° 差异；标准流程不依赖其绝对精度
（只影响 `grasp_target` 报的 z）。

**12-04 标定**：`dsh_calib_1`（eye-in-hand，15 s/位姿，YUV 1280×720）把腕外参/内参写入 URDF +
`wrist_camera_handeye.json`；`dsh_calib_2`（world）给出头 world `[0.0136,−0.0629,1.0111]`、
重复性 2 mm、与当时 URDF 差 29.1 mm，**只存档未写入**。

**12-05**：`dsh_calib_3` 用 D435i 深度+IMU 判定 CAD joint + RGB 光心并写入。12-07 现场用腕链三角化
复核发现该偏移把世界 z 压低 69 mm（§4 #8），已把 `HEAD_OPTICAL_OFFSET` 置 `None`。
**结论：头相机世界 z 以腕链三角化/接触实测为准。**

### 5.2 规划层三个修正

1. **换 IK 引擎**：`plan()` 原用 `lite_ik_node.ik_query`，对任何点返回 `pos_res=0.0`，排序最靠前 →
   系统挑中“IK 没动”的姿态；改用 pinocchio `Kin.ik` 才有真残差。
2. **补饱和检测**：`Kin.ik()` 把关节裁到 `qmin+pad`，`margin` 恒 ≥pad、判据永远通过；真信号是
   “关节贴边”（`_sat_joints`）。
3. **联合枚举 (臂×方式)**：高圆柱目标左臂顶抓无解，但左臂侧抓余量 0.326 最大；只看顶抓会误判“够不到”。

### 5.3 执行层三个闭环

| 闭环 | 误差从 → 到 |
|---|---|
| pre 位近距离视觉修正 | 横向 ±30 mm → **~5 mm** |
| 侧抓居中符号（`+lm`） | 之前反了会躲开 51 mm、空夹；改对后一次夹住 64.77 mm |
| `held` 开度兜底 | 之前夹住（48.86 mm）却判空夹松手 |

判据链：`IK 残差 ep/饱和 → pre.err_m → lateral_mm → finger_below_top_mm → held_mm`。

### 5.4 2026-11-20 已落地、别回退

| 改动 | 原因 |
|---|---|
| `left_wrist_camera_joint` 换标定值 | 原厂偏 10° 偏航，横向 83→38 mm |
| `plan()` 多 seed | 换观察位后单一 seed 漏解 |
| 侧抓倾角扫 45~70 | 原来只扫 (0,20,30,40)，漏掉可行区 |
| 顶抓多开口轴 | 点云轴向噪声 10°+ 会把腕顶到限位 |
| `center_lateral_cloud(iters=1, timeout=10)` | 原来 iters=3+timeout=None，第 1 轮永久挂死 |
| 侧抓“世界点只解一次”+单调保护 | 避免 eye-in-hand 自洽盲走 |
| `lateral_from_edges` | 可选测量基准，不做平面求交 |
| 收工 `park()` 走观察位路线 | 旧 demo tip 卡桌沿，反向走已验证净空路线 |
| `PRE_Z_MAX=0.66` | 顶抓 pre 0.782 时 IK 过、实际走不到，白耗 ~190 s/轮 |
| 0.10→0.35 + lead 0.15→0.28 | 0.10 低速粘滑；两者必须一起改 |
| 下探 6→9 段 + dur 自适应 | 6 cm 下探横偏 6→3.7 mm；代价 16→29 s |
| 规划性能：侧抓 margin≥0.15 即返回 | 全枚举重判 133→16.2 s，结论不变 |
| 三角化基线沿相机水平 x 轴 | 固定世界 +x 时右臂视差极小、深度不可靠 |
| 三角化基线 60 mm → 120–150 mm（2026-12-07）→ **改回 60 mm**（2026-12-08 用户裁定） | 120 mm 时基线平移让腕相机同时后退 ~50 mm、目标在 B 帧缩小 ~20%，模板匹配无尺度不变性 → 漂（实测 120 mm：match 0.747 / ray_gap 66.5 mm；60 mm：0.876 / 11.3 mm）。tri 只求 xy，长基线的深度收益用不上。见 SKILL §2.6 |
| **去掉三角化的竖直 40 mm 基线**（2026-12-07） | demo 位在 B 上再抬 40 mm 实测 IK 不可达（残差 0.061，现场 `move_err C=0.0457`）；竖直分量估出的 z 也不可信（`Δz=−30 mm`、散 850 mm）。tri 只校正 xy，z 一律用头相机 `z_top`；下探靠 §2.3 `z_floor`+接触反馈 |

### 5.5 事故教训（只留会再犯的）

- **11-19 不可达目标**：y=−0.585 不可达，把腕测 y 替换进去“凑”→ 侧 2 次 + 顶 1 次全空夹。不可达就报告。
- **11-23 戳穿薄壁容器**：按“顶面−深度”硬走 + `FINGER_TIP_DROP` 反推，指尖多走几厘米；改密集小步又抽搐。
  → 下探四道闸。
- **11-23 投放流程外**：与 `motion_server` 抢核 → `/joint_states` 失鲜 → FAULT+HOLD → 物体脱手。
  → 投放进第 ⑧ 步 + 绑核分离。
- **12-05 小型回转体目标居中不收敛**：`9→23 mm` 假读数；换 `side_grasp.py`（jpath）一次成功。
- **12-08 拿头相机当真相否 tri（并加固定偏置顶替）**：tri 门限已过（`ray_gap 11.3 mm`、`match 0.876`），
  却被「tri 的 y 与头相机差 13.8 cm」「A 射线深度 349 vs 249 mm」推翻，改走头相机 xy + `+0.053 m`。
  两处都错：① 头相机 xy 本就偏 5~6 cm，不能当判据（同日手眼重标的
  `delta_head=[75.5,−0.0,65.6] mm`，**y 分量≈0**，说明两链只在 x/z 差 10 cm）；② 那个 249 mm 的
  FK 距离也是用头相机位置算的，属循环论证。正解：门限过了就进 ⑤；真怀疑手眼 → 走标定 skill。

## 6. 运维

### 6.0 ROS domain：不写死

- 用**本机已经设置**的 `ROS_DOMAIN_ID`；不要用 7/42 之类的默认值。
- 为空、有多个候选、或与在跑节点/相机不一致时，用
  `zenity --entry --title "ROS domain" --text "本机 ROS_DOMAIN_ID：" --entry-text="$ROS_DOMAIN_ID"`
  让用户确认，再 `export` 到本次会话；无 GUI 时打印提示并要求显式给出值。
- 抓取 skill 与标定 skill 必须在**同一个** domain；抓取前的完整检查见 SKILL §0.0。
- **现状**：`run_grab_flow.sh` / `agent_mcp.sh` 仍带默认值（本轮只改文档，待脚本接入）。

### 6.1 两个写者

`motion_service`（5599/50 Hz）与 `motion_server`（8765/30 Hz）写同一组话题；同时活时旧服务持续发
“保持当前”盖掉新目标（`目标已切换（Δmax=0.000 rad）`，指令 60 mm 只走 0.2 mm）。用
`scripts/switch_motion_port.sh {status|to-mcp|to-legacy|verify}` 只留一个。

### 6.2 停旧 ≠ 卸力

只 kill `motion_service`：运控 200 ms 后进 DWELL，`bridge_mode` 仍 TRACKING（保持、不抽搐）。
真卸力只有 `stack.down()`/`grasp_home(hang=true)` 发 ZERO_TORQUE；`stack.down()` 有
`_park_via_mcp` 兜底。

### 6.3 工具面拆分

| 层 | 服务 | 工具 |
|---|---|---|
| 运动原语 | `lite_mcp_server` | `move_joints_linear`/`move_pose_linear`/`move_pose_global`/`set_gripper`/`get_*`/`get_camera_image` |
| 技能 | `lite_grasp` | `grasp_*` |
| 标定 | `lite_calib` | `calib_*` |

### 6.4 核分配（自适应，不写死核号，2026-12-07）

`lite_grasp_agent/cpu_layout.py` 只读拓扑，按机器分配四类角色（互不重叠）：

| 角色 | 谁用 | 选核规则 |
|---|---|---|
| control | bringup / lite_move_controller / lite_bridge | 快核、避开 CPU 0；`ros2-shield` 是真隔离器时交给它 |
| motion | motion_service / motion_server | 另一个快核 |
| camera | RealSense | 慢核（E），避开 control |
| flow | run_grab_flow / IK / 识别 | 剩余慢核，最多 4 核 |

- 核池 = cgroup `cpuset.cpus.effective` ∩ 当前 `sched_getaffinity`（尊重隔离核与手动 taskset）；
- 快慢档依次看 `topology/core_type`（intel_core/intel_atom）→ `cpu_capacity` →
  `cpufreq/cpuinfo_max_freq`；低于最快档 60% 的算 LP 核，尽量不用；
- 核数不够自动退化共享（2 核：control=1、其余=0；1 核：全部=该核）；
- 覆盖（显式优先，程序不覆盖）：`LITE_CTRL_TASKSET` / `LITE_MOTION_TASKSET` /
  `LITE_CAM_CPU` / `LITE_TASKSET`；`LITE_CPU_RESERVED=5-7` 强制留核。

示例（16 核 Core Ultra 9 285H，`ros2-shield` 为空壳）：
`control=1(taskset) motion=2 camera=6 flow=7,8,9,10`。

**注意**：`taskset` 只是亲和力，不是硬隔离；硬隔离要 root 做 cpuset + RT。
`ros2-shield` 为真隔离器时 control 交给它、不叠加 taskset（会 cpuset 冲突）。

教训：motion_server 原占 0-3、计算也绑 0-4 → 投放前 IK 枚举把 30 Hz 流和 `/joint_states`
一起饿死 → FAULT+HOLD → 已夹住的物体脱手。四者必须互不重叠。

### 6.5 mcp 模式要自己 enable 运控

`lite_mcp_server` 不负责 enable 运控（它的 arm 只是自己的门）。旧 motion_service 启动时会做
clear_fault+enable+TRACKING，换端口后没人做 → 运控停在 STANDBY/ZERO_TORQUE。`stack.up()` 在 mcp
模式会调 `relax("enable")`，判据 `mode_name=TRACKING 且 arbitration=ACTIVE`。

### 6.6 深度相机工具

前置：① 装 `lite_vision_interfaces`（来自 `lite_vision_ros2`）；② 用
`ros2 launch lite_realsense realsense_head.launch.py depth_profile:=1280x720x30`
（默认 640x480x30 在这台 D435i 直接 `Depth stream start failure`）；③ `motion_server` 传
`-p head_camera:=realsense`。坑：相机不能双起（lite_realsense 与 bringup 的 realsense2_camera 抢设备）；
编译 `lite_vision_interfaces` 的 `No module named 'em'` 用
`--cmake-args -DPython3_EXECUTABLE=/usr/bin/python3`；日志先报 failure 再重试成功是常态，**看话题是否真在推**。
旧版接口（无 `CaptureFrame/DescribeCameras`）应报“installed but too old → rebuild”，不是“not installed”。

### 6.7 抽搐/卸力分层

| 现象 | 执行者 | 诱因 |
|---|---|---|
| 抽搐（一卡一卡） | L1 运控（段长/阻抗）+ L0 驱动 | ① 分段 jpath 起停 ② CPU/中断争用 ③ `wait_converge` 50 ms 轮询放大负载 |
| 真卸力 | 桥 `set_mode(0)=ZERO_TORQUE` | 只有 `stack.down()`/`grasp_home(hang=true)` 发 |
| 假卸力（臂软） | 桥 `HOLD(1)` | 运控因 `/joint_states` 失鲜进 FAULT 后降级 |
| 发了不动 | 目标被覆盖 | 两个写者并存 |

`motion_server` 工具集里没有发桥模式的路径，所以“卸力”不可能来自 MCP 层。

### 6.8 DINO 资产

`lite_grasp_agent/dino/`：`x5_dino_rtsp`、`.cpp`、`build.sh`、`x5_realtime.yaml`、`runtime/*.so`、
权重 53 MB、头文件。路径可用 `LITE_DINO_DIR/BIN/CFG` 覆盖。`servo_dino(target_uv=[u,v])` 按当前识别
目标动态重锁 query；改 cpp 后 `bash dino/build.sh`。

## 7. 旧 v1/v2 包文档里仍成立的结论

> 原 v1/v2 包 README 已移出本 skill（不随 skill 分发）；这里只留仍成立的结论。
> **旧数值（19 工具、tilt 50°、joint_speed 0.25、lateral ≤18 mm、can1/can2）已过时，不要再用。**

1. **唯一发布者 + 永不断流**：关节模式目标一变就重起 Hermite（段长下限 120 ms）；0.1 rad 阶跃
   70 ms 走完、峰值 1.59 rad/s ⇒ 抽搐；停流 >200 ms 进 DWELL。动作必须走连续目标流。
2. **接近角不要太大**：60° 时 pre 横向偏置 30~37 mm，横移命令 32 mm 只走 11 mm（已到工作空间边），
   “一根手指怼着目标”把它推走；50° 时能对中到 −0.2 mm。v3 由规划器在侧 45~70/顶 0~40 里选。
3. **检测通用**：平面拟合 → 高出平面聚类 → 中心/z_top/高度/长边/短边/开口轴/footprint →
   过滤（footprint>0.10 m²、高度>0.30 m）→ 按策略挑。颜色只作筛选。
4. **语义分层**：L1 几何 / L2 形状 / L3 语义（可外包多模态 API，失败软回退，不阻塞运控）；
   关节状态、目标、指令**不出板**。
5. **接口合规**：只走项目 API；不写 SocketCAN、不直接下发 MIT 帧、不绕过 `lite_bridge`。
