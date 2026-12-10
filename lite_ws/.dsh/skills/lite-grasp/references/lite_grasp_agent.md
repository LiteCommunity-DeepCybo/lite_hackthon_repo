# lite_grasp_agent 包与工具面

`lite_grasp_agent` 是 `lite-grasp` skill 的板端 Python 包：**工具面 + 领域知识 + 固定流程编排**，
不含 LLM/目标分解。流程与判据见 [SKILL.md](../SKILL.md)；常量/缺陷/运维见 [reference.md](reference.md)。

## 1. 目录

```
lite_grasp_skill/
├── README.md / SKILL.md / references/   导航、执行入口与文档
├── lite_grasp_agent/               Python 包（perception/targets/planner/pipeline/stack...）
│   ├── motion_service.py           旧运动服务（TCP 5599 / 50 Hz 唯一发布者）
│   ├── motion_port.py              新 MCP 端口适配（8765；pose→jpath、close 接触语义）
│   ├── perception.py / targets.py / planner.py / pipeline.py
│   ├── cpu_layout.py（绑核自适应，SKILL §0.6）
│   ├── mcp_server.py / stack.py / agent.py / tools.json
│   └── dsh_vision.py / cloud_vision.py / overlay.py / dino_tracker.py / calib.py / selftest.py
├── config/                         运控参数 + 相机调参模板（**不含标定结果**）
├── scripts/                        入口 run_grab_flow.sh、grab_flow.py、side_grasp.py、
│                                   agent_mcp.sh、install.sh、legacy/bundle（旧 up/down/run_once）
└── test/                           纯函数/协议自测
```

腕相机外参以 **URDF** 的 `left/right_wrist_camera_joint` 为准，标定文件
（`LITE_HANDEYE_JSON`，默认 `config/wrist_camera_handeye.json`）提供内参与配套外参；
换机器/重标定后两者必须一致。标定文件是**每台机器自己的结果**，不入库。

## 2. 分层与职责

全部代码跑在板端。本包只做“感知 + 规划 + 策略 + 编排”；运控/桥/驱动是项目 API。

| 事情 | 谁的代码 |
|---|---|
| 找目标、世界坐标、开口轴 | 本包 `perception.py` / `targets.py` |
| 选姿态、pre 高度、下探步长 | 本包 `planner.py` / `pipeline.py` |
| 能不能夹、闭爪门限、误锁拒判 | 本包 `pipeline.py` |
| Hermite 插值/节拍、逆解、重力摩擦前馈、阻抗 Kp/Kd、四道限幅 | 项目 `lite_move_controller` |
| 模式仲裁（ZERO_TORQUE/HOLD/TRACKING）、数据源授权 | 项目 `lite_bridge` |
| 电机帧与 CAN | 项目 `lite_driver` |
| 夹持力 | 项目夹爪阻抗 + `gripper_node` |

## 3. 接口（除此之外不碰）

| 用途 | 接口 | 方向 |
|---|---|---|
| 下发目标 | `/lite_move_controller/task_target`（`TARGET_JOINTS`/`TARGET_POSE`） | 发布 |
| 关节/夹爪反馈 | `/joint_states` | 订阅 |
| 夹爪指令 | `/gripper/command`（0~1） | 发布 |
| 使能/失能/清故障 | `/lite_move_controller/{enable,disable,clear_fault}` | 调用 |
| 授权/模式 | `/lite_bridge/{set_active_source,set_mode}` | 调用 |
| 状态 | `/lite_move_controller/get_status`、`/lite_bridge/get_status` | 调用 |
| 头相机 | `/camera/camera/{color/image_raw,aligned_depth_to_color/image_raw,color/camera_info}` | 订阅 |
| 腕相机 | V4L2 by-path 设备（env/`~/.calib/cameras.json` 指定），外参走 URDF + FK | 直连 |

## 4. MCP 工具面

总数 **33**；`LITE_GRASP_HIDE_MOTION=1` 时 **29**（隐藏 4 个已迁移运动原语）。

| 类别 | 工具 |
|---|---|
| 栈/状态 | `grasp_stack_up/down/status`、`grasp_env`、`grasp_service_start` |
| 感知 | `grasp_target`、`grasp_classify`、`grasp_measure_wrist`、`grasp_triangulate`、`grasp_measure_*` |
| 规划 | `grasp_plan`、`grasp_reach`、`grasp_plan_path` |
| 执行 | `grasp_execute`、`grasp_descend`、`grasp_contact`、`grasp_center`、`grasp_place` |
| 夹爪/回位 | `grasp_gripper`、`grasp_home` |
| 运动原语（已迁移） | `grasp_move_pose`、`grasp_move_relative`、`grasp_move_joint` |
| 自检/诊断 | `grasp_diagnose_motion`、`grasp_finger_geometry` |
| 兜底（不推荐） | `grasp_servo_dino`、`grasp_servo_look`、`grasp_servo_move` |

细节/禁用项见 [reference.md §3](reference.md#3-工具速查)。

## 5. 起停与调用

> **启动前置**：先按 [SKILL §0.0](../SKILL.md) 确认 ROS domain（用本机 `ROS_DOMAIN_ID`，不写死）
> 并检查标定数据（标定 skill §0.5）；入口脚本不应设置固定 domain。

正式入口是现场脚本（source ROS、设 `PYTHONPATH`、绑核后调 `grab_flow.py`）：

```bash
./scripts/run_grab_flow.sh up|detect|plan|demo|tri|pre|grasp|place|down
```

直接调用库（等价能力）：

```python
import lite_grasp_agent.pipeline as P
P.ensure_running()
P.detect_target_dsh(img_dir=..., tag=..., bbox=...)
P.pick_arm_for_demo(target)
P.refine_target_by_tri(target, uv, arm=...)
P.grasp(target, img_dir=..., prefer=..., arm=..., stop_at_pre=True)
P.grasp(target, img_dir=..., prefer=..., arm=..., vision="cloud", uv_hint=uv)
P.place(container, arm=..., mode="throw", obj_extent_y=..., rim_z=...)
P.home(hang=False, arms=(arm,))
import lite_grasp_agent.stack as S; S.down(arms=P.used_arms())
```

旧 bundle 脚本 `up.sh`/`down.sh`/`svc.sh`/`cam.sh`/`run_once.sh` 已移到
`scripts/legacy/bundle/`（被 `stack.py`/`run_grab_flow.sh` 取代）；
`agent_mcp.sh`/`install.sh` 在 `scripts/`（部署入口；安装目录由 `install.sh` 的
`LITE_GRASP_PKG` / 目标参数决定，默认是板端的 `${LITE_GRASP_PKG}/scripts`，不是固定家目录）。

## 6. 路径与环境变量（2026-12-08）

`lite_grasp_agent/paths.py` 是唯一的路径推导入口，**不假设安装位置**：
优先级 = 环境变量 > 从包位置向上找同时含 `src/` 与 `scripts/` 的目录 > 板端历史默认（`/root/lite_ws` 软链）。

| 变量 | 作用 | 默认 |
|---|---|---|
| `LITE_WS` | 工作区根（`src/`、`scripts/`、`.grab_state.json`） | 就地推导 |
| `LITE_GRASP_PKG` | 本包根（`lite_grasp_agent` 的上一级） | 入口脚本推导 |
| `LITE_GRASP_OUT` | 图/JSON 输出根 | `<ws>/grasp_runs` |
| `LITE_FLOW_STATE` | `.grab_state.json` | `<ws>/.grab_state.json` |
| `LITE_URDF` | 机器人 URDF | `<ws>/src/Lite_IK_node/config/model/lite_000_asm.urdf` |
| `LITE_WRIST_INTR_DIR` | 腕内参缓存目录 | `<out>/handeye_v2` |
| `LITE_CLOUD_DIR` | 点云落盘目录 | `<out>/cloud` |

以下模块已改用 `paths`：`perception` / `motion_service` / `stack` / `pipeline` / `mcp_server` /
`calib` / `cloud_vision` / `scripts/grab_flow.py`；入口 shell 脚本从自身位置推 `WS`/`PKG`。

## 7. 自测

```bash
cd lite_grasp_skill
PYTHONPATH=. python3 -m pytest test -q
```

覆盖 MCP 协议、运动端口、目标检测/选择/形状、工具拆分、臂记账、视觉 API 回退；不需要 ROS/相机。
改容器/投放/连续性逻辑后先跑自测再上真机。
