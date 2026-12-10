# lite-grasp（抓取技能：SKILL.md + 参考文档 + 包 + 脚本）

Lite 双臂机械臂的桌面物体抓取与归位技能：识别 → 选臂 → 三角化 → pre → 抓取 → 投放 → 收工。
本目录既是**板端 Python 包**，也是 **DSH 技能包**：`SKILL.md` 在包根目录，`references/` 放
参考文档，`scripts/` 放入口脚本，`install.sh` 负责安装到 DSH 的工程级技能目录。

```
lite_grasp_skill/
├── SKILL.md                  技能入口（DSH 必需：包根目录的 SKILL.md）
├── README.md                 本文件（导航）
├── install.sh                安装到 <ws>/.dsh/skills/lite-grasp（软链/复制/卸载）
├── references/
│   ├── INCIDENTS.md          事故复盘/证据/根因（默认不读，按编号查）
│   ├── reference.md          常量/内部机制/工具/已知缺陷/历史/运维
│   ├── lite_grasp_agent.md   包与工具面：目录、分层、接口、MCP 工具
│   ├── TEST_RECORD.md        测试记录（v1–v3：测了什么、结论、证据）
│   ├── MANIFEST.md           本备份的来源/校验/恢复
│   └── archive/              历史 .bak 文档（只作回溯）
├── lite_grasp_agent/         板端 Python 包（perception/targets/planner/pipeline/stack...）
├── config/                   运控参数 + 腕相机内参/手眼外参
├── scripts/                  随包脚本快照（现场入口在 <ws>/scripts，见 SKILL §1）
└── test/                     纯函数/协议自测（不需要 ROS/相机）
```

## DSH 技能格式（为什么是现在这个结构）

DSH 的文件系统 skill provider 只认两种形态：

- 目录包：`<根>/<name>/SKILL.md`
- 单文件：`<根>/<name>.md`

扫描根包括 `<工程>/.dsh/skills`、`<工程>/.agents/skills`、`~/.dsh/skills` 等；
**不会**递归查找 `**/SKILL.md`。所以本包把 `SKILL.md` 放在包根目录，其余文档放 `references/`。
`install.sh` 把本包以 `<工程>/.dsh/skills/lite-grasp` 的形式挂进扫描根，DSH 启动/刷新时会
从 `SKILL.md` 的 frontmatter 读出 `name` / `description`，正文只在任务匹配时加载一次。

```bash
./install.sh              # 软链到 <元包目录>/.dsh/skills/lite-grasp（默认，跟随源码更新）
./install.sh --agents     # 改用 <工程>/.agents/skills/lite-grasp（跨 agent 通用根）
./install.sh --user       # 改用 ~/.dsh/skills/lite-grasp（只影响当前用户）
./install.sh --copy       # 复制而非软链（脱离源码目录时用）
./install.sh --uninstall  # 移除安装
```

## 快速入口

- **开抓前**：第一个动作跑 `scripts/preflight.sh ensure`（[SKILL §0.-1](SKILL.md)）：
  domain 必须由用户确认（无显式环境变量就弹窗；`LITE_ROS_DOMAIN_ID` 只是候选），
  标定数据按标定 skill §0.5 逐项检查，**CAN 总线（can0/can1, 1 Mbps）必须 UP**
  （没 UP 会自动 `sudo -n`/`pkexec` 拉起，拉不起来 exit 6）；**不过就不启动**。
  只查/拉 CAN：`scripts/can_up.sh`。
- **要执行抓取**：读 [SKILL.md](SKILL.md)，入口是
  `<ws>/scripts/run_grab_flow.sh`（`up/detect/plan/demo/tri/pre/grasp/place/down`）。
- **要查历史/事故**：读 [references/INCIDENTS.md](references/INCIDENTS.md)（默认不加载，按编号查）。
- **要查常量/踩坑**：读 [references/reference.md](references/reference.md)。
- **要改包/接工具**：读 [references/lite_grasp_agent.md](references/lite_grasp_agent.md)。
- **要恢复备份**：读 [references/MANIFEST.md](references/MANIFEST.md)。

## 关键约定（先记住六条）

1. 本次对话动过臂（或起过栈），**结束前必须收工**（`run_grab_flow.sh down`），
   判据 `unloaded_verified=true`。
2. **运动只走关节通道**（`goto`/`jpath`），不要用 `pose`/`move_relative` 做横向修正。
3. **不可达（`no_feasible_combo`）是终点**：报告量化依据，不要改坐标/换坐标系去凑。
4. **ROS domain 不写死**：用本机已设置的 `ROS_DOMAIN_ID`；未设置/冲突时弹窗确认。
   抓取前按 §0.-1 检查标定数据；没有可用数据先标定，不要用占位内参硬抓。
5. **绑核不写死**：`cpu_layout.py` 按本机拓扑自适应分配 control/motion/camera/flow
   （SKILL §0.5），显式 `LITE_*` 环境变量优先。
6. **原语可组合**：`place`（容器）、`place_block`（摞到另一物体上）
   都是正式原语；流程只约束安全判据，不限制任务组合。

## 标定与配置

- 腕相机外参以 URDF 的 `left/right_wrist_camera_joint` 为准；内参与配套外参在
  **标定文件**（`LITE_HANDEYE_JSON`，默认 `config/wrist_camera_handeye.json`）。
  这类文件是**每台机器自己的标定结果，不入库**（`.gitignore` 已忽略）；本仓库只带代码与模板。
- 腕相机设备也不写死：`LITE_WRIST_LEFT/RIGHT`，或 `~/.calib/cameras.json` 的
  `{"wrist": {"left": "<by-path>", "right": "<by-path>"}}`。
  首次/换口用 `scripts/identify_cameras.py` 由 dsh 现场判定（list → snap → 移臂 →
  snap → diff → write），判据是“动哪条臂只有该臂的相机整幅画面在变”。
- 头相机外参在 URDF 的 `head_camera_joint`；**头部件改动后必须用腕链三角化复核世界 z**
  （见 [reference.md §4](references/reference.md#4-已知限制与缺陷) #8）。
- 标定流程见 `<ws>/.dsh/skills/lite-camera-calibration/SKILL.md`；`calib_*` 与抓取是两套独立服务。
- **本机是否已标定**由标定 skill 的 §0.5 判断（抓取 skill §0.-1 引用同一套）；缺失/过期会弹窗确认是否先标定。

## 自测

命令与覆盖范围见 [references/lite_grasp_agent.md §6](references/lite_grasp_agent.md#6-自测)。
