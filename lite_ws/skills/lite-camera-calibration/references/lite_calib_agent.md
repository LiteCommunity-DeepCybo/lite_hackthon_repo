# lite_calib_agent — 腕相机内参 + 手眼外参标定（MCP）

> 本文是包文档；代码在 `../lite_calib_agent/`，流程见 `../SKILL.md`，公式见 `reference.md`。

> **2026-12-04 本机口径（原生 Linux）**
> - 腕相机走 **YUYV 1280x720x30**（`core.grab` 默认；`LITE_CAM_FOURCC=MJPG` 可回退）。
> - 标定板参数**从 `board.json` 读**（kind/layout/尺寸），不写死；换板先用
>   重投影残差 + 对齐深度闭合确认模型。
> - `SOLVEPNP_IPPE` 用于平面板 PnP；`make_params()` 默认不做 SUBPIX（本机板更准）。
> - `verify.py` 的 `rpy_to_R` 改为一参调用；`apply.py` 的 `<origin>` 兼容 `rpy` 在前。
> - 具体标定结果只落在当次 `~/.calib/dsh_calib_x/` 与部署文件；skill 文档不记录数值。


把原先只能在板子上 ssh 手跑的标定脚本（`handeye_v2.py` / `fx_sweep.py` / `verify_he.py`）
收成一个 **MCP 服务**，dsh 里直接当工具调：机器人自己控臂、自己采图、自己解。

与**电机侧关节标定**（`lite_calibration/config/calibration.yaml` 的 id/direction/homing_offset）无关。

## 工具

| 工具 | 动臂 | 作用 |
|---|---|---|
| `calib_env_check` | 否 | 板模型 / URDF（含 `head_camera_joint`）/ 现用外参 / 两只腕相机设备 / 运动服务 / pinocchio |
| `calib_capture` | **是** | 每臂 16 姿态：goto → 采 1280×720 → 检测 diamond 板 → 解内参（K/D/rms）→ 5 算法手眼 → 复位 |
| `calib_solve` | 否 | 用 `result.json` 里的观测换算法 / 固定 fx / 扫 fx，出 `solved.json` |
| `calib_verify` | **是（回已采姿态）** | 头相机当独立基准：世界点投到腕相机，比 new / urdf / json 三套外参 |
| `calib_apply` | 否 | 写回 URDF `*_wrist_camera_joint` + `wrist_camera_handeye.json`；默认 dry-run |

## 典型流程

```
calib_env_check
  → calib_capture(arms=["left","right"], confirm_motion=true)   # 15~20 min
  → calib_solve(sweep=true)                                     # 不动臂，看板散布/头机差
  → calib_verify(confirm_motion=true)                           # 看 new 是否 ≤ urdf/json
  → calib_apply()                    # dry-run 看现值→新值
  → calib_apply(confirm_apply=true)  # 真写（自动备份 *.bak.<时间戳>）
  → 重启运控/IK 后才生效
```

## 设计要点

- **一次采集，反复求解**：`result.json` 存每视角的板坐标、像素、关节值；换算法/扫 fx 不再动机器人。
- **判据不靠"训练 rms 越小越好"**：看单臂内板位置散布（自洽）、左右臂一致性、与头相机的差。
- **fx 口径**：最终收敛值是 fx=fy=530、主点取像素中心 (639.5, 359.5)、5 参数畸变；`calib_solve(fx=530)` 即同口径。
- **不许做的事**（沿用 SKILL 规则）：不改 `head_camera_joint`；不用最小二乘"精修"外参；不做全局优化。
- **安全闸**：会动臂的工具都要求 `confirm_motion=true`；写盘要 `confirm_apply=true`；
  本服务不 spawn `motion_service`，只复用已在跑的 5599。

## 文件

```
../lite_calib_agent/core.py        板模型/姿态表/取图/栈状态/头相机板位姿/手眼数学
../lite_calib_agent/env.py         calib_env_check
../lite_calib_agent/capture.py     calib_capture
../lite_calib_agent/solve.py       calib_solve
../lite_calib_agent/verify.py      calib_verify
../lite_calib_agent/apply.py       calib_apply（URDF/json 补丁 + 备份）
../lite_calib_agent/mcp_server.py  stdio JSON-RPC（与 lite_grasp_agent 同一套分帧/握手）
../scripts/agent_mcp.sh            板端 MCP 入口（source ROS，绑 CPU 0-4）
../scripts/install.sh              本地安装 + 自检
test/test_mcp_protocol.py       协议自检（无需 ROS/相机/机械臂）
```

## 环境变量

| 变量 | 默认 | 说明 |
|---|---|---|
| `LITE_CALIB_ROOT` | `~/.calib` | 标定数据根目录；所有运行/快照只放这里 |
| `LITE_CALIB_OUT` | `~/.calib/raw` | result/solved/图 落盘目录 |
| `LITE_CALIB_BOARD` | `~/.calib/board.json` | 板模型 |
| `LITE_CALIB_JSON` | `${LITE_GRASP_PKG}/config/wrist_camera_handeye.json` | 现用外参文件（部署路径）；工作区开发时为 `<skill>/config/wrist_camera_handeye.json` |
| `ROS_DOMAIN_ID` | **不写死** | 用本机已设置值；未设置/与在跑节点不一致时弹窗确认（SKILL §2） |

依赖 `lite_grasp_agent`（板模型 `calib.Board`、运动学 `perception.Kin`、运动服务客户端 `pipeline.call`），
所以 `PYTHONPATH` 必须同时有本 skill 根目录（`lite_calib_agent` 的上一级）与抓取包 `${LITE_GRASP_PKG}`。
