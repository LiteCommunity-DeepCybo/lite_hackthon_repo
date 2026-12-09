# lite-camera-calibration（单目录：SKILL.md + 参考 + 包 + 脚本）

Lite 双臂机器人的相机标定技能：腕部 USB 相机 eye-in-hand 手眼 + 头部 RealSense world 标定。
本目录既是**标定包**，也是 **DSH 技能包**：`SKILL.md` 在包根目录，`references/` 放参考文档，
`scripts/` 放现场脚本，`install.sh` 负责安装到 DSH 的工程级技能目录（默认直接复制）。

```
lite-camera-calibration/
├── SKILL.md                  技能入口（DSH 必需：包根目录的 SKILL.md）
├── README.md                 本文件：目录导航
├── install.sh                安装到 <ws>/.dsh/skills/lite-camera-calibration（复制/软链/卸载）
├── references/
│   ├── reference.md          公式与坐标约定（不含具体机器人数值）
│   ├── lite_calib_agent.md   包文档（工具表、环境变量、文件说明）
│   └── archive/              历史 .bak 文档
├── lite_calib_agent/         MCP 包（core/capture/solve/verify/apply/env/mcp_server）
├── scripts/
│   ├── env.sh                本机环境自检
│   ├── world_calib.py        world 标定（弹窗多位姿）
│   ├── head_depth_imu.py     §6.4 头部安装校验（深度地面 + IMU 重力；收尾第 1 步）
│   ├── park_and_stop.py      收尾：demo→RETRACT→HANG→卸力→停栈
│   ├── pose_publisher.py     RViz 关节位姿
│   ├── robot_viz.launch.py   RViz 全关节/全坐标系
│   ├── all_frames.rviz       RViz 配置
│   ├── agent_mcp.sh          MCP stdio 入口
│   └── install.sh            安装到 `$LITE_CALIB_PKG`（部署用，和根目录的 DSH 安装不同）
└── test/
    └── test_mcp_protocol.py  MCP 协议自检（无需 ROS）
```

## DSH 技能格式与安装

DSH 的文件系统 skill provider 只认 `<根>/<name>/SKILL.md` 或 `<根>/<name>.md`，
且不会递归查找 `**/SKILL.md`。本包已把 `SKILL.md` 放在包根，其余文档放 `references/`。

```bash
./install.sh              # 默认：直接复制到 <ws>/.dsh/skills/lite-camera-calibration
./install.sh --link       # 用软链代替复制（跟随源码）
./install.sh --agents     # 改用 <ws>/.agents/skills/lite-camera-calibration
./install.sh --user       # 改用 ~/.dsh/skills/lite-camera-calibration
./install.sh --uninstall  # 移除安装
```

## 快速入口

- **先检查本机是否已有可用内外参**：`SKILL.md §0.5`（只读；缺失/过期会弹窗确认是否先标定）。
- 按流程标定：读 `SKILL.md`（含 15 s、`~/.calib/dsh_calib_x`、≥10 组、收尾/归档等铁律）。
- **收尾顺序（§7）**：§6.4 深度+IMU 复核 → demo → RETRACT → HANG → 卸力 → 停栈 → 归档 → **RViz 最后**。
  §6.4 必须赶在停栈前（要头相机），`head_depth_imu.json` 落在本次运行目录；做完它才弹 RViz。
- 查公式/坐标：`references/reference.md`。
- 包/工具/环境变量：`references/lite_calib_agent.md`。
- 代码导入：`PYTHONPATH=<本目录> python3 -c "import lite_calib_agent"`。

## 标定结果

结果不在本 skill 内：见 `~/.calib/dsh_calib_<N>/`、`~/.calib/current/` 与 `~/.calib/INDEX.md`；
二次标定旧数据自动 `.bak`；部署文件是 URDF / xacro / `wrist_camera_handeye.json`。
`SKILL.md §0.5` 用这些文件判断“本机是否已标定”，抓取 skill 也引用同一判据。
