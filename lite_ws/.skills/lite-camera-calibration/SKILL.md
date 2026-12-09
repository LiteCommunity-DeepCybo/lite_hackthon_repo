---
name: lite-camera-calibration
description: Lite 双臂机器人腕部 USB 相机与头部 RealSense 的标定流程（eye-in-hand 手眼 + 头部/手部相机 world 标定）。
whenToUse: 用户提到标定、重标定、手眼标定、handeye、腕相机外参、头相机外参、相机内参、world 标定、标定板、ChArUco、aruco、外参不准、calibration 时加载。
---

# Lite 双臂相机标定（流程）

本文件只写**流程与判据**。任何具体机器人的标定数值、关节位姿都**不写进 skill**：
结果只落在本次的 `~/.calib/dsh_calib_x/` 与部署文件里；**标定数据不得放工作区或其它目录**。

## 0. 铁律（不可协商，任何模型不得擅自更改）

1. **位姿变化后停留 15 s 再拍照。** 机械臂到位后仍有微动/抖动，15 s 是固定口径，
   不许为省时间改成 0.5~3 s。若位姿与上一张完全相同，按铁律 7 处理（确认后直接拍）。
2. **每次标定结束（eye-in-hand 或 world）必须：回 demo 位姿 → 按铁律 9 平滑放到
   HANG 低位 → 停栈 → 归档到 `~/.calib`。** 不允许标定结束后把双臂留在最后一个标定位姿，也不允许
   从 demo 直接卸力。
3. **skill 中不记录具体机器人的标定数据或固定位姿。** 外参/内参/板参数/关节角
   一律从当次的 `~/.calib/dsh_calib_x/` 或部署文件读取，不写死在本 skill 里。
4. **WSL 与纯 Linux 的区别：标定统一用 1280×720 的 YUV 数据**（MJPG 仅在真实
   USB2 链路回退）。**每次标定在 `~/.calib` 下新建一个 `dsh_calib_x` 文件夹，每个位姿的照片都保存。**
5. **world 标定需要标定板的不同位姿**：用弹出窗口逐位姿告诉用户怎么移动板，
   用户点“确定”后继续采集；**不要因为换位姿就结束对话/让用户再喊一次继续**。
6. **每次标定（eye-in-hand 或 world）生成一个文件夹**，保存本次**所有图片**和
   **最终标定结果**（`final_extrinsics.json` / `world_calib_summary.json`）。
7. **world 标定先选定一个初始位姿。** 若本次位姿与上一张**相同**，用户确认后
   **直接拍照**，不再等 15 s；只有位姿**变了**才等 15 s（铁律 1 只约束“动过”）。
8. **world 标定至少 10 组。** 每个位姿必须**同时**有 `head` / `left` / `right`
   三路照片；缺一路不算一组，补拍。
9. **收尾必须“慢而丝滑”**：demo → `RETRACT` 中转 → `HANG` 低位（`jpath` 平滑），
   确认到位后再 disable / ZERO_TORQUE，最后停栈。**禁止从 demo 直接卸力**。
10. **所有标定数据只存 `~/.calib`，不得放工作区或其它目录。** 每次标定结束执行
    `scripts/calib_store.py snapshot`；二次标定前，旧 `~/.calib/current` 和同名运行
    目录自动改名 `.bak.<时间戳>`。`~/.calib` 以外的标定数据一律视为临时/历史。

## 0.5 本机标定数据检查（标定前 / 被抓取 skill 调用）

**目的**：两个 skill 在动手前先回答同一个问题——**本机是否已有可用的相机内外参**。
本检查只读，不动臂、不写标定结果；抓取 skill 在每次抓取前调用同一套判据。

### 0.5.1 数据位置

| 数据 | 位置 | 说明 |
|---|---|---|
| 腕相机内参/外参 | `<grasp skill>/config/wrist_camera_handeye.json` | 左右各一份：fx/fy/cx/cy/D + translation/rpy |
| 腕相机外参（权威） | URDF `left/right_wrist_camera_joint` | `perception` 的 FK 用这份；必须与 JSON 一致 |
| 头相机外参（安装） | URDF `head_camera_joint` + `perception.HEAD_OPTICAL_OFFSET` | 偏移非 None 时必须已用腕链/深度+IMU 复核 |
| 标定存档 | `~/.calib/dsh_calib_<N>/final_extrinsics.json`、`world_calib_summary.json` | 本次标定的来源与时间 |
| 跨次索引 | `~/.calib/INDEX.md` | 哪次标定、改了什么文件 |

### 0.5.2 判据

| # | 检查 | 通过条件 |
|---|---|---|
| 1 | 文件存在且 JSON 可解析 | 是 |
| 2 | 左右臂 fx/fy/cx/cy 有限；分辨率 1280×720；D 长度 ≥5 | 是 |
| 3 | 不是占位内参（fx≈530、cx≈639.5 视为未标定） | 否 |
| 4 | 内参 rms ≤3 px（§5 判据） | 是 |
| 5 | URDF 两个 wrist camera joint 存在；与 JSON 平移差 ≤5 mm、旋转差 ≤2° | 是 |
| 6 | `head_camera_joint` 存在；`HEAD_OPTICAL_OFFSET` 与 `~/.calib/head_calibration.json` 的裁定一致：**抓取管线按抓取 skill reference §4 #8 用 `None`**；若设成非 None，必须有 `reviewed: true`、未被标 `applied_in_pipeline=false`，且腕链同板投影残差 ≤50 mm；头部件被移动/更换则必须重新校验 | 是 |
| 7 | 标定存档与 INDEX 存在；标定时间晚于最后一次相机/URDF 改动 | 是 |
| 8 | 交叉复核：同一已知点，腕链三角化世界 z 与头相机 z 差 ≤20 mm（推荐；12-05 曾出现 69 mm 偏差） | 是 |

> 任何一项不通过都按“未标定/不可用”处理，**不允许**用占位内参或旧外参继续抓取。

> **可执行实现（2026-12-07，两个 skill 共用同一套判据）**
> `<ws>/scripts/preflight.sh calib`（或 `ensure`）逐条跑 #1–#7，#8 只报 `ok=null`（人工项）。
> 抓取入口 `run_grab_flow.sh` 启动时强制调用它；标定侧 `scripts/env.sh` 用同一套路径。
> 默认路径（全部可用环境变量覆盖）：
> - 手眼 `${LITE_GRASP_PKG:-<ws>/.dsh/skills/lite-grasp}/config/wrist_camera_handeye.json`
> - URDF `${LITE_WS}/src/Lite_IK_node/config/model/lite_000_asm.urdf`
> - 存档 `${LITE_CALIB_ROOT:-$HOME/.calib}/dsh_calib_*/final_extrinsics.json`（`LITE_CALIB_ARCHIVE` 可指定）
> - 索引 `${LITE_CALIB_ROOT:-$HOME/.calib}/INDEX.md`
>
> **存档/索引缺失 = 不通过**：抓取侧弹窗问“是否先按标定 skill 标定？”
> （是 → 交接本 skill 标定并归档到 `~/.calib`，完成后重跑 preflight；否 → 结束），
> **不允许“写个备注就继续”**。
> 路径错位已修：抓取 skill 旧文档按 `<ws>/dsh_calib_*`、`<ws>/calib_results/INDEX.md` 找，
> 而本 skill 只写 `~/.calib`（铁律 10）——**这就是“上一轮说标定没问题、这一轮找不到存档”的根因**。

### 0.5.3 判定与弹窗

- 全部通过：记录 `source`（文件/标定目录）、`mtime`、rms、`ROS_DOMAIN_ID`，允许继续。
- 缺失/占位/不一致/过期：**停下**，弹窗询问：
  `zenity --question --title "标定数据检查" --text "本机没有可用的相机内外参（原因：…）。是否现在运行标定 skill？"`
  - 选“是” → **载入本 skill 的标定流程**（`calib_env_check → calib_capture → calib_solve /
    calib_verify → calib_apply`），完成后重跑 `scripts/preflight.sh ensure`；
    抓取侧入口会以 `exit 5` + `next=lite-camera-calibration` 交接，不自己往下走。
  - 选“否” → 结束；抓取 skill 不得继续。
  - 无 GUI：`preflight.sh` 打印同样提示并以 `exit 5` 停下，等用户显式回复 yes/no。
- 只有头相机不通过：弹窗询问是否做深度+IMU / world 复核；不要静默使用。
- **无图形界面**（无 DISPLAY / 无 zenity）：打印同样的提示，要求用户显式回复 `yes`/`no`，**不得默认继续**。
- **标定 skill 自己被调用时**：若检查通过，弹窗确认“已有可用标定（来源/时间），是否仍要重标定？”；
  用户不确认就停，避免无谓重标。检查不通过则直接进入标定流程（这就是“先标定”的落点）。

### 0.5.4 与抓取 skill 的约定

- 抓取 skill 的 `SKILL.md §0.0` 引用本节作为**唯一判据**；两边不各写一套阈值。
- 检查结果（通过/不通过、原因、时间）写入本次运行记录；抓取失败时可回溯“是不是标定问题”。

### 0.5.5 标定后必须刷新 preflight 记录 + 参考系怎么用（2026-12-08）

- **`preflight.sh ensure` 在同一开机内复用缓存**：`cmd_ensure` 先走 `reuse_ok()`，命中就直接
  返回旧记录；`--fresh` 只对 `domain` 子命令生效，**对 `ensure` 不生效**。所以标定 / 改 URDF 之后，
  `$LITE_GRASP_OUT/preflight.json` 里可能仍是旧内参和旧存档路径。
  **做法**：`mv $LITE_GRASP_OUT/preflight.json $LITE_GRASP_OUT/preflight.json.bak.<时间戳>`，
  再跑一次 `scripts/preflight.sh ensure`，并确认记录里的**内参 fx/cx、标定存档路径、
  "存档晚于 URDF"** 三项都是新的（2026-12-08 实测：不刷新时会一直显示旧值）。
- **头↔腕的投影差不是标定判据**：`calib_verify` 报的 100 px 量级由头相机主导——同一批图，
  new / urdf / json 三套外参的 median 完全相同（12-08：都是 107.8 px）。判好坏只认 §5 自洽判据；
  头相机 x 偏 5~6 cm 是抓取流程的既有前提（见抓取 skill §0.7）。
- 只有"**标定档案自身矛盾**"（例如 `wrist_camera_handeye.json` 的 `verify_head_projection_px`
  与 `final_extrinsics.json` 的 `verify_vs_head` 对不上）才值得报给用户，
  **不要**据此自己改外参。

## 1. 工作台：WSL 还是纯 Linux

| 项 | WSL2 + USB/IP | 纯 Linux（当前） |
|---|---|---|
| 腕相机取图 | YUYV 在 USB/IP 上取不到帧 → 必须 MJPG | **YUV 1280×720×30 正常**，MJPG 仅回退 |
| CAN | 需 usbipd 转发，易掉线 | `can0`/`can1` 直连，root 拉起 |
| 机器人栈 | 跑在板端，ssh root@… | 本机 lite 用户直接跑 |
| 文件写入 | 板端 `${LITE_WS}`（历史默认 `/root/lite_ws`） | 本机 `<ws>`（`/root/lite_ws` 只是软链） |

**两种环境共同点：1280×720、15 s/位姿、`~/.calib/dsh_calib_x`、每个位姿留照片。**

## 2. 环境自检（不动臂）

```bash
source /opt/ros/jazzy/setup.bash
source <ws>/install/setup.bash
# ROS_DOMAIN_ID：不写死；用本机已设置的值（echo $ROS_DOMAIN_ID）。
# 为空时弹窗确认（--fresh 不沿用缓存），再把返回值 export 到本次会话。
if [ -z "${ROS_DOMAIN_ID:-}" ]; then
  ROS_DOMAIN_ID="$(bash <ws>/scripts/preflight.sh domain --fresh)"
fi
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-<未设置>}"
bash <skill>/scripts/env.sh          # 本机自检：CAN / 相机 / 板模型 / 外参文件 / 栈
```

- CAN（纯 Linux，root）：`ip link set canX up type can bitrate <驱动配置的波特率>`；
  用 `ros2 run lite_driver robstride_discover --iface canX` 确认每条臂的电机 id。
- 相机身份：**不要写死 `/dev/videoN`**。用 `/dev/v4l/by-path`，并按“只动一条臂，
  看哪台相机整幅画面在动”判定左右。
- 头相机：`ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true
  rgb_camera.color_profile:=1280x720x30 depth_module.depth_profile:=1280x720x30`。

- **domain 不写死**：本机已设置就沿用；未设置/与在跑节点不一致时用
  `zenity --entry --title "ROS domain" --text "本机 ROS_DOMAIN_ID：" --entry-text="$ROS_DOMAIN_ID"`
  让用户确认，再 `export` 到本次会话。不要用 7/42 之类的默认值，也不要在用户不知情时改 domain。
  所有 `ros2` / 相机 / 运控命令必须在同一个 domain 下执行。

> **现状**：`scripts/agent_mcp.sh` 已改为调用 `preflight.sh domain --fresh`，**没有 7/42 默认**；
> `world_calib.py` / `head_depth_imu.py` 在 import ROS 前也会先解析 domain，未设置时弹窗
> （`--fresh` = 即使本次开机确认过，也重新让用户确认）。

## 3. 标定板

板模型从 `board.json` 读取，**不要假设板参数**。`kind` / `layout` / 角点几何的
数学见 [reference.md §2](references/reference.md#2-板模型的数学)；换板/新板必须用
**残差 + 深度闭合**确认模型：

- 头相机 PnP 重投影残差应到亚像素（>3 px 说明拓扑/行交错/角点顺序错）；
- 板中心 PnP 的 z 与对齐深度逐点差应 < 5 mm（尺度/深度偏差）。

## 4. 取图（YUV，1280×720）

```python
cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)          # dev 用 by-path
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
cap.set(cv2.CAP_PROP_FPS, 30)
img = None
for _ in range(8):                                 # 丢前几帧
    ok, f = cap.read()
    if ok: img = f
cap.release()
```

- 只用 YUV 做标定；只有在真实 USB2 带宽不足时才用 MJPG（`LITE_CAM_FOURCC=MJPG`）。

- 每次标定在 `~/.calib` 下新建目录：`dsh_calib_<下一个整数>/`；**每个位姿存
  `head_XX.jpg` / `left_XX.jpg` / `right_XX.jpg`**，不要只存“最后一帧”覆盖。
- 总目录结构见 §8。

## 5. eye-in-hand 手眼标定

1. 臂回 demo（`goto`），头相机看板，记录板的世界位姿作为独立参考。
2. 每臂 16 个姿态（1 个基位 + 12 个单关节 ±delta + 3 个联动），姿态表由
   `lite_calib_agent.core.poses()` / 当次配置生成，**不在 skill 里写死**。
3. 每个姿态：`goto`（到位容差按当次配置）→ **停 15 s** → YUV 取图 → 检板 →
   存该位姿照片 → 记录关节值（务必在拍图之后紧接着读）。
4. 位姿不足（markers 太少/覆盖太差）自动跳过；有效视角少于 6 个重采。
5. 解内参（焦距自由或固定 fx 两种口径都要跑一遍做对比，选内参 RMS 与板散布都
   合理的那套）、每视角 PnP（平面板用 IPPE）、5 种手眼算法交叉检验。
6. 用头相机做独立投影验证；**不用头相机投影去“精修”手眼**（会把头相机误差吸进
   外参）。

判据（通用，不针对某台机器人）：板模型重投影 < 1.5 px；内参 RMS < 3 px；单臂板
位置散布中位 < 20 mm；TSAI/PARK/HORAUD 平移互差 < 3 mm；两臂反算的板世界位置
互差 < 50 mm。

## 6. world 标定（头部相机 + 手部相机）

目的：用**手部相机（FK + 手眼外参）作为世界参考**，标定头部相机的 world 位姿，
并用多块板位姿给出不确定度。不需要动机器人，只需要移动标定板。

### 6.1 原理

同一块板同时被头相机和腕相机看到，用腕链（FK + X）反算头相机 world 位姿；板的
世界位姿在公式中抵消，所以**板怎么摆都不需要已知**。公式、平均方式与双解说明见
[reference.md §5](references/reference.md#5-world-方程头相机--腕相机)。操作上：每个板位姿给一个
`T_world_head`，多组看散布，左右臂互校。

### 6.2 采集（弹出窗口逐位姿）

**开始前先把双臂放到观察位（demo）**：world 标定同样要求腕相机看得到板，HANG 位腕相机
朝下/朝外，三路里两路是废片。参考实现 `world_calib.py` 已在 main() 里先
`home(hang=False)` 再采第一个位姿。

对 i = 1..N（**N≥10**，覆盖平移/俯仰/偏航/距离；每个位姿三路都要有）：

1. 弹窗写清“这次把板怎么动”（例：向左平移、右转 20°、上沿抬起 15°…），
   用户摆好并离开画面后点“确定”。**若位姿与上一张相同**，用户确认后直接拍
   （不用等 15 s）；位姿变了才等 15 s。
2. 然后同时拍头相机 + 左腕 + 右腕，存
   `head_XX.jpg` / `left_XX.jpg` / `right_XX.jpg`。每个位姿三路必须齐全。
3. 三台相机都要检到足够的共同 marker。**腕相机没看全时先自己调臂**（腕相机装在臂上，
   调臂比让用户挪板快）：在 `core.poses()` 的候选姿态里挑 marker 最多的，不动板、不动
   头相机；选定后按铁律停 15 s 再拍**用于标定的那张**，并**重读关节值**再算 FK。
   只有**头相机**没看全、或调臂后仍不足，才弹窗请用户微调板；**不中断会话**。
4. 逐位姿落盘 `world_calib.json`（增量写，崩了也不丢）。

弹出窗口用桌面对话框（`zenity` 等），一个位姿一个窗；用户不点确定就阻塞等待，
**不要结束对话**。参考实现：`<skill>/scripts/world_calib.py`
（`LITE_WORLD_OUT=~/.calib/dsh_calib_N`，需要 `lite_calib_agent` 与 `lite_grasp_agent` 在
`PYTHONPATH`，腕相机设备用 `LITE_WRIST_LEFT/RIGHT` 指到 by-path）。

### 6.3 输出与判据

- 每个位姿的 `T_world_head_i`（左右臂各一）；
- 平均值、平移 std、旋转 std；
- 与 URDF `head_camera_joint` 的差（用来判断头相机安装外参是否需要复核）；
- 头/左/右三条链各自反算的板世界位置，两两差。

判据：多块板位姿的 `T_world_head` 平移 std 应为毫米级；三链板位置差应在几十 mm
内。**门限**：三链板位置最大互差 > 120 mm 的位姿直接剔除/重拍——正对板时平面
PnP 有双解，重投影都很小，但会算出一个完全错误的深度；把板稍微倾斜即可避开。
若与 URDF 差很大（如数十 mm），先记录、复核安装/光心，**不要**用 world 标定结果
去反向修改手眼外参。

`head_camera_joint` 是否落盘由用户明确确认；默认只输出结果文件。头部安装真值优先
用 §6.4 的深度 + IMU 校验，不要用 world 标定结果直接改头部。

### 6.4 D435i 深度 + IMU 校验（头部安装的独立基准）

**何时做（已并入收尾流程）**：每次标定（手眼和/或 world）结束、停栈之前**必做一次**，
作为 §7 收尾的**第 1 步**（此时栈还在、头相机可用）；结果写本次运行目录的
`head_depth_imu.json`（+`head_check.jpg`）。做完这项**才**做 RViz 可视化（§7 末步）。
若臂已下垂/相机已停，本项要单独起 realsense 再跑——所以顺序上放在收尾最前面，别拖到最后。

头部 `head_camera_joint` 是**机械安装量**；`head_camera_link` 对应 CAD 的**支架/外壳**，
不是 D435i 镜头本体。镜头在支架内腔里，是单独的 RGB 光心坐标系（约几十 mm 偏移），
**不要因为“link 和镜头看起来差几十毫米”去改 CAD joint**。

用腕手眼反算头部 world 位姿会把腕链的尺度/角度误差放大到头部（可能达到厘米级、
数度级）。头部安装真值要用**不经过腕手眼**的两个独立量：**深度看地面** + **IMU 看重力**。

采集（先弹窗问用户，再拍）：

1. 头相机 RealSense 开 `align_depth`，静止、等 15 s；
2. 取一帧 color + aligned depth + K；同时取 3~5 s **accel**（`sensor_msgs/Imu`，
   best-effort QoS；IMU 的 IIO `scan_elements` 常需 root/udev，否则 `Permission denied`）。
   本机 realsense **不开 accel**，脚本回退到内核 IIO sysfs；注意 **IIO 原始轴不是相机系**：
   实测 X/Z 与相机光学系反向（等价于绕 Y 转 180°），必须乘 `diag(-1,1,-1)` 再比，
   否则会算出 `angle(accel, 地面法向) ≈ 110°`、误判成“头相机装歪”。
3. 深度拟合地面：RANSAC + SVD，阈值 **自适应** `max(8 mm, 1.2% × 中位距离)`；
   得单位法向 `n_cam` 和相机到平面的垂直距离 `h = |d|`（= 相机离地高度）。

判据：

- `angle(accel, n_cam) < 2°`：地面与重力一致，地面水平；否则地面本身倾斜，
  只能用 accel 当重力基准，不能拿地面法向判姿态；
- 对每个头部位姿候选（当前 URDF / CAD 机械 joint + D435i RGB 光心），算
  `up_cam = R_world→cam^T · [0,0,1]`，与实测 accel 比；**夹角最小的候选胜出**，
  合格线 < 2°；
- 高度：候选光心的 world z + 地面 world z 应等于 `h`（差 < 20 mm），且
  `world_root` 离地高度要物理合理（不能只有 2 cm）；
- 第三重（推荐）：把板放在已知高度的台面上，板中心 world z − 地面 world z 应等于
  实测板面离地高度（差 < 1 cm）；旧位姿通常会差几厘米。

落盘：

- 胜出的候选 = CAD `head_camera_joint` + D435i **RGB 光心**偏移（RGB 不是 depth
  origin，也不在支架窗口中心；偏移由 D435i 机械图 + 支架内腔几何算出，写在代码/
  配置里，**不写死在本文件**）；
- 改 URDF / `head_extrinsics` 前必须用户确认；改前备份；改后用地面/IMU 再复核一次。

参考实现：`<skill>/scripts/head_depth_imu.py`（含拍照确认窗）。accel 优先读
`/camera/camera/accel/sample`；本机 realsense **不开 accel/gyro**（HID/IIO 会卡住取流），
脚本自动回退到**内核 IIO sysfs**（`/sys/bus/iio/devices/iio:device*/in_accel_*`，
普通用户可读，不需要 root/udev）。

## 7. 每次标定结束（铁律 2）

```text
1) §6.4 深度 + IMU 复核：python3 <skill>/scripts/head_depth_imu.py
     --out ~/.calib/dsh_calib_N/head_depth_imu.json    （先弹窗确认再拍）
   —— 栈还在、头相机可用时**先做**；弹出 RViz 之前必须已经有这一项结果
2) 双臂 goto demo（平滑 jpath，不当阶跃）
3) RETRACT 中转位姿（慢速 jpath，离线验证过的安全段）
4) HANG 低位（慢速 jpath）——不是直接卸力
5) 确认两臂都到位（误差在阈值内）
6) disable → ZERO_TORQUE（hang）
7) 停栈：motion_service / move_controller / bringup / realsense
8) 归档：python3 scripts/calib_store.py snapshot --run ~/.calib/dsh_calib_N
   （旧 ~/.calib/current 自动改 current.bak.<时间戳>）
9) 可视化（最后一步）：ros2 launch <skill>/scripts/show_frames.launch.py
   （弹出 RViz，显示当前 URDF 全部 link/joint 坐标系 + head_camera_optical_frame；
    栈已停，joint_states 用零位，只用于看坐标轴；用户关闭窗口后结束）
```

- **顺序不可颠倒**：`§6.4 深度+IMU 复核`（第 1 步）→ 放臂/卸力/停栈 → 归档 → **RViz（最后）**。
  §6.4 需要头相机在跑，而第 7 步会把 realsense 杀掉，所以复核必须在停栈之前做完；
  RViz 永远放在最后一步。
- **禁止** demo → 直接 `hang`/卸力：那会让双臂自己砸下来（本轮踩过）。
- 中转/HANG 位姿取自抓取 skill 的 `grasp_skill.config`（`RETRACT_Q` / `HANG`），
  不写进本 skill；参考实现 `<skill>/scripts/park_and_stop.py`。
- 不得把双臂留在最后一个标定位姿；停栈前确认 `hang` 返回 ok。

## 8. 产物目录（每次标定，统一存 `~/.calib`）

```
~/.calib/
  dsh_calib_<N>/              # 每次标定一个目录
    head_00.jpg  left_00.jpg  right_00.jpg   # 每个位姿三路照片
    ...
    result.json        # 手眼：每视角 obj/ipts/q
    solved.json        # 手眼：换算法/扫 fx
    world_calib.json          # world：每个板位姿的 T_world_head / 三链板位置
    world_calib_summary.json  # world 最终结果（平均/散布/与 URDF 差）
    head_depth_imu.json       # 头部深度+IMU 校验（地面/重力/候选角度）
    head_check.jpg            # 该校验拍的那帧 color（地面在画面内）
    final_extrinsics.json     # 手眼最终结果（应用值 + 内参 + 来源）
    log.txt                   # 本次运行日志
  current/                    # 最近一次已部署快照（deployed/ + run/）
  current.bak.<时间戳>/        # 二次标定前的旧快照
  INDEX.md                    # 跨次索引
  head_calibration.json       # 头部安装/光心标定 + reviewed 标记
  board.json                  # 板模型副本
  raw/                        # MCP 手眼原始观测
```

> `~/.calib` 是标定数据的唯一正式位置；工作区 / `$LITE_GRASP_OUT` 下的旧数据只算历史。

### 8.1 标定后实际写到的文件

| 文件（相对 `<ws>`） | 内容 | 谁用 |
|---|---|---|
| `src/Lite_IK_node/config/model/lite_000_asm.urdf` | `left/right_wrist_camera_joint`；`head_camera_joint` **仅在 §6.4 深度+IMU 校验通过且用户确认后**写 | `Kin` / 抓取感知 |
| `src/lite_motor_controller/lite_description/urdf/lite.urdf.xacro` | 与 URDF 同值的相机外参（TF / `robot_description`） | bringup / RViz |
| `skills/lite_grasp_skill/config/wrist_camera_handeye.json` | 腕相机内参 `K/D`、外参 `translation/rpy`、板散布 | `perception.wrist_K()` 等 |
| `<同一文件>.bak.<时间戳>` | 写前自动备份（URDF / JSON 都有） | 回滚 |
| `~/.calib/dsh_calib_<N>/final_extrinsics.json` | 本次手眼最终应用值 + 内参 + 来源 | 归档/复核 |
| `~/.calib/dsh_calib_<N>/world_calib_summary.json` | world 最终结果（平均/散布/与 URDF 差）；**是否写头相机由用户确认** | 归档/复核 |
| `~/.calib/dsh_calib_<N>/head_depth_imu.json` | §6.4 头部安装校验（地面法向/高度、accel、候选夹角、地面 world z）；**收尾第 1 步必做，做完才 RViz** | preflight #6 / 复核 |
| `~/.calib/current/` | 最近一次“已部署”快照（deployed/ + run/）；二次标定前自动变 `current.bak.<时间戳>` | 回滚/复核 |
| `~/.calib/head_calibration.json` | 头部 CAD joint + RGB 光心 + 三重验证 + `reviewed: true` | preflight #6 / 复核 |

- 头相机 world 结果默认**只存档**；写 `head_camera_joint` 必须用户明确同意。
- 每次标定的文件索引写在该 `~/.calib/dsh_calib_<N>/README.md`；跨次索引在
  `~/.calib/INDEX.md`。
- 不要把具体数值抄回 skill；这里只记录**文件位置和用途**。

## 9. 常见问题

| 现象 | 先查 |
|---|---|
| YUYV 打不开/无帧 | 是否真的走 USB2；换 by-path；确认没有别的进程占用 |
| 板 PnP 残差大 | 板模型（行交错/角点顺序/尺寸）用残差挑，不要假设 |
| 手眼板散布大 | 位姿激励不够、PNP 退化、拍图与关节读数时差（15 s!） |
| 头/手链板位置差 >120 mm | 平面 PnP 双解（板太正对相机）；让板倾斜一点重拍 |
| 头相机连续取图拿到旧帧 | `HeadCam` 的 color/depth 是回调缓存；取图前清空字段并多 spin 几拍 |
| 头/手链板位置差大 | 头相机安装外参/光心；先用 world 标定量化，别直接改手眼 |
| IMU 读不到 / Permission denied | `scan_elements` 要 root；`head_depth_imu.py` 会在 ROS accel 话题没有时自动改读 `/sys/bus/iio/devices/iio:device*/in_accel_*`（普通用户可读，本机默认路径） |
| accel 收不到数据 | 订阅 QoS 必须是 best-effort（sensor data），不能用 reliable |
| 地面 RANSAC 挑到小平面 | 阈值要随距离自适应（1.2%，下限 8 mm），先筛最大平面 |
| 运控 FAULT | 关节在 URDF 限位外；先收回到限位内再接管 |
| 标定后臂停在奇怪位姿 | 违反铁律 2；补做 demo→hang→停栈 |
| 起栈后相机/关节看不到 | 先查 `ROS_DOMAIN_ID` 是否与在跑节点一致（本机值，不要写死） |
| 抓取 skill 报“没有标定数据” | 按 §0.5 检查；弹窗确认是否先标定，不要用占位内参继续 |

## 10. 相关代码

- 手眼/内参/world：`../lite_calib_agent/`（`core.py` / `capture.py` / `verify.py`）
- 脚本：`scripts/`（`env.sh` / `world_calib.py` / `head_depth_imu.py` / `calib_store.py` / `show_frames.launch.py` / `park_and_stop.py` / MCP 入口）
- 包文档：`references/lite_calib_agent.md`
- 板模型/运动学：`<ws>/.dsh/skills/lite-grasp`（包名仍是 `lite_grasp_agent`；`calib.py` / `perception.py`）
- 历史数值与旧版流程：`~/.calib/*.bak.*`（**不在 skill 内**）
- 抓取 skill 的前置检查：`<ws>/.dsh/skills/lite-grasp/SKILL.md`（§0.-1 引用本文件 §0.5 的判据）
