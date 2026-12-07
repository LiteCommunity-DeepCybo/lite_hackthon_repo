---
name: lite-camera-calibration
description: Lite 双臂机器人腕部 USB 相机与头部 RealSense 的标定流程（eye-in-hand 手眼 + 头部/手部相机 world 标定）。原生 Linux 与 WSL 两种工作台、1280×720 YUV 取图、每位姿停 15 s、每次标定新建 dsh_calib_x 并保存每个位姿照片、标定结束回 demo/放臂/停栈。Use when 用户提到 标定、重标定、手眼标定、handeye、腕相机外参、头相机外参、相机内参、world 标定、标定板、ChArUco、aruco、外参不准、calibration。
---

# Lite 双臂相机标定（流程）

本文件只写**流程与判据**。任何具体机器人的标定数值、关节位姿都**不写进 skill**：
结果只落在本次的 `dsh_calib_x/` 与部署文件里。

## 0. 铁律（不可协商，任何模型不得擅自更改）

1. **位姿变化后停留 15 s 再拍照。** 机械臂到位后仍有微动/抖动，15 s 是固定口径，
   不许为省时间改成 0.5~3 s。若位姿与上一张完全相同，按铁律 7 处理（确认后直接拍）。
2. **每次标定结束（eye-in-hand 或 world）必须：回 demo 位姿 → 按铁律 9 平滑放到
   HANG 低位 → 停栈。** 不允许标定结束后把双臂留在最后一个标定位姿，也不允许
   从 demo 直接卸力。
3. **skill 中不记录具体机器人的标定数据或固定位姿。** 外参/内参/板参数/关节角
   一律从当次的 `dsh_calib_x/` 或部署文件读取，不写死在本 skill 里。
4. **WSL 与纯 Linux 的区别：标定统一用 1280×720 的 YUV 数据**（MJPG 仅在真实
   USB2 链路回退）。**每次标定新建一个 `dsh_calib_x` 文件夹，每个位姿的照片都保存。**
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

## 1. 工作台：WSL 还是纯 Linux

| 项 | WSL2 + USB/IP | 纯 Linux（当前） |
|---|---|---|
| 腕相机取图 | YUYV 在 USB/IP 上取不到帧 → 必须 MJPG | **YUV 1280×720×30 正常**，MJPG 仅回退 |
| CAN | 需 usbipd 转发，易掉线 | `can0`/`can1` 直连，root 拉起 |
| 机器人栈 | 跑在板端，ssh root@… | 本机 lite 用户直接跑 |
| 文件写入 | 板端 `/root/...` | 本机工作区 + `/root` 软链 |

**两种环境共同点：1280×720、15 s/位姿、`dsh_calib_x`、每个位姿留照片。**

## 2. 环境自检（不动臂）

```bash
source /opt/ros/jazzy/setup.bash
source <ws>/install/setup.bash
export ROS_DOMAIN_ID=7
bash <skill>/scripts/env.sh          # 本机自检：CAN / 相机 / 板模型 / 外参文件 / 栈
```

- CAN（纯 Linux，root）：`ip link set canX up type can bitrate <驱动配置的波特率>`；
  用 `ros2 run lite_driver robstride_discover --iface canX` 确认每条臂的电机 id。
- 相机身份：**不要写死 `/dev/videoN`**。用 `/dev/v4l/by-path`，并按“只动一条臂，
  看哪台相机整幅画面在动”判定左右。
- 头相机：`ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true
  rgb_camera.color_profile:=1280x720x30 depth_module.depth_profile:=1280x720x30`。

## 3. 标定板

板模型从 `board.json` 读取，**不要假设板参数**。`kind` / `layout` / 角点几何的
数学见 [reference.md §2](reference.md#2-板模型的数学)；换板/新板必须用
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
- 每次标定新建目录：`dsh_calib_<下一个整数>/`；**每个位姿存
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
[reference.md §5](reference.md#5-world-方程头相机--腕相机)。操作上：每个板位姿给一个
`T_world_head`，多组看散布，左右臂互校。

### 6.2 采集（弹出窗口逐位姿）

对 i = 1..N（**N≥10**，覆盖平移/俯仰/偏航/距离；每个位姿三路都要有）：

1. 弹窗写清“这次把板怎么动”（例：向左平移、右转 20°、上沿抬起 15°…），
   用户摆好并离开画面后点“确定”。**若位姿与上一张相同**，用户确认后直接拍
   （不用等 15 s）；位姿变了才等 15 s。
2. 然后同时拍头相机 + 左腕 + 右腕，存
   `head_XX.jpg` / `left_XX.jpg` / `right_XX.jpg`。每个位姿三路必须齐全。
3. 三台相机都要检到足够的共同 marker；缺一路就弹窗提示“这个位姿有相机没看全，
   请微调后重拍”，**不中断会话**。
4. 逐位姿落盘 `world_calib.json`（增量写，崩了也不丢）。

弹出窗口用桌面对话框（`zenity` 等），一个位姿一个窗；用户不点确定就阻塞等待，
**不要结束对话**。参考实现：`<skill>/scripts/world_calib.py`
（`LITE_WORLD_OUT=<ws>/dsh_calib_N`，需要 `lite_calib_agent` 与 `lite_grasp_agent` 在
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

`head_camera_joint` 是否落盘由用户明确确认；默认只输出结果文件，不改 URDF。

## 7. 每次标定结束（铁律 2）

```text
1) 双臂 goto demo（平滑 jpath，不当阶跃）
2) RETRACT 中转位姿（慢速 jpath，离线验证过的安全段）
3) HANG 低位（慢速 jpath）——不是直接卸力
4) 确认两臂都到位（误差在阈值内）
5) disable → ZERO_TORQUE（hang）
6) 停栈：motion_service / move_controller / bringup / realsense
```

- **禁止** demo → 直接 `hang`/卸力：那会让双臂自己砸下来（本轮踩过）。
- 中转/HANG 位姿取自抓取 skill 的 `grasp_skill.config`（`RETRACT_Q` / `HANG`），
  不写进本 skill；参考实现 `<skill>/scripts/park_and_stop.py`。
- 不得把双臂留在最后一个标定位姿；停栈前确认 `hang` 返回 ok。

## 8. 产物目录（每次标定）

```
<ws>/dsh_calib_<N>/
  head_00.jpg  left_00.jpg  right_00.jpg     # 每个位姿三路照片
  ...
  result.json        # 手眼：每视角 obj/ipts/q
  solved.json        # 手眼：换算法/扫 fx
  world_calib.json          # world：每个板位姿的 T_world_head / 三链板位置
  world_calib_summary.json  # world 最终结果（平均/散布/与 URDF 差）
  final_extrinsics.json     # 手眼最终结果（应用值 + 内参 + 来源）
  log.txt                   # 本次运行日志
```

### 8.1 标定后实际写到的文件

| 文件（相对 `<ws>`） | 内容 | 谁用 |
|---|---|---|
| `src/Lite_IK_node/config/model/lite_000_asm.urdf` | `left/right_wrist_camera_joint` 的 xyz/rpy；world 结果默认**不**写 `head_camera_joint` | `Kin` / 抓取感知 |
| `src/lite_motor_controller/lite_description/urdf/lite.urdf.xacro` | 与 URDF 同值的相机外参（TF / `robot_description`） | bringup / RViz |
| `skills/lite_grasp_agent/config/wrist_camera_handeye.json` | 腕相机内参 `K/D`、外参 `translation/rpy`、板散布 | `perception.wrist_K()` 等 |
| `<同一文件>.bak.<时间戳>` | 写前自动备份（URDF / JSON 都有） | 回滚 |
| `dsh_calib_<N>/final_extrinsics.json` | 本次手眼最终应用值 + 内参 + 来源 | 归档/复核 |
| `dsh_calib_<N>/world_calib_summary.json` | world 最终结果（平均/散布/与 URDF 差）；**是否写头相机由用户确认** | 归档/复核 |

- 头相机 world 结果默认**只存档**；写 `head_camera_joint` 必须用户明确同意。
- 每次标定的文件索引写在该 `dsh_calib_<N>/README.md`；跨次索引在
  `<ws>/calib_results/INDEX.md`。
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
| 运控 FAULT | 关节在 URDF 限位外；先收回到限位内再接管 |
| 标定后臂停在奇怪位姿 | 违反铁律 2；补做 demo→hang→停栈 |

## 10. 相关代码

- 手眼/内参/world：`../lite_calib_agent/`（`core.py` / `capture.py` / `verify.py`）
- 脚本：`../scripts/`（`env.sh` / `world_calib.py` / `park_and_stop.py` / RViz / MCP 入口）
- 包文档：`lite_calib_agent.md`
- 板模型/运动学：`../../lite_grasp_agent`（`calib.py` / `perception.py`）
- 历史数值与旧版流程：`<ws>/calib_results/archive_*/`（**不在 skill 内**）
