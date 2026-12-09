# Lite Community 双臂开发包 — 交付仓库

本仓库是 **Lite Community 双臂开发包**的交付仓库（delivery repository），面向
Ubuntu 24.04 x86-64 + ROS 2 Jazzy。

## 这是什么

- **可构建的交付快照**：`lite_ws/src/` 下 16 个 ROS 2 包原样保留（含预编译库与网格），
  `tools/` 下是安装/自检/构建/清理脚本。
- 每个版本是**一条提交的展平快照**：不含开发历史、不含 submodule。
- **随包携带 `third_party/pinocchio-4.0.0`**：预编译库链接的是 `libpinocchio_*.so.4.0.0`，
  而 ROS Jazzy 源当前提供 4.1.0。少了这 34 MB，用户机器上会 `exit code 127`、
  三个控制器全部加载失败。交付内容是自包含的，不依赖降级系统包。
- 版本与各组件的对应关系见 [`delivery.json`](./delivery.json)。
- 系统依赖与未随包交付的内容见 [`DEPENDENCIES.md`](./DEPENDENCIES.md)。

## 快速开始

```bash
git clone https://github.com/LiteCommunity-DeepCybo/lite-community.git
cd lite-community
sha256sum -c SHA256SUMS --quiet     # 938 项，含 third_party
./tools/install_deps.sh             # 校验 + rosdep + 系统工具
./tools/check_deps.sh               # 依赖自检
./tools/build.sh                    # colcon build + pinocchio 兼容层
./tools/check_build.sh              # 构建结果自检
./tools/select_domain.sh            # 只需一次：选本组 DDS 域号
source tools/env.sh                 # 之后每个新终端都只要这一句
```

详细使用说明见 [`README.md`](./README.md)。

## 版本

| 版本 | 日期 | 说明 |
|------|------|------|
| v0.1.0-rc22 | 2026-12-09 | `install_env.sh` 合并进 `select_domain.sh`：跑一次即写 `domain.env` + `~/.bashrc`（`--no-env` / `--remove-env` 可调）；删除 `install_env.sh` |
| v0.1.0-rc21 | 2026-12-09 | 回退 rc20 的仓库根 `.dsh/skills` 软链：根目录不需要；skill 只放 `lite_ws/.dsh/skills/`（隐藏目录，`ls` 要加 `-a`）；`install-dsh.sh --skills-dir` 按需复制 |
| v0.1.0-rc20 | 2026-12-09 | 恢复仓库根 `.dsh/skills`：作为指向 `lite_ws/.dsh/skills` 的软链随包分发（DSH 项目级路径，解包即识别；内容仍只存一份）；`install-dsh.sh` 缺软链时会补建 |
| v0.1.0-rc19 | 2026-12-09 | 系统源/ROS 源/dsh 源写死中科大：`install_deps.sh` 自动备份并写入 `ubuntu.sources`（`--preflight` 只读）；删除 `set_apt_source.sh` 与手动换源步骤；`install-dsh.sh` 默认中科大 node/npm（不可用时回退）；README 精简 |
| v0.1.0-rc18 | 2026-12-09 | 删除系统源自动测速（`switch_apt_source.sh`）；改为固定中科大源：新增 `tools/set_apt_source.sh`（备份 `ubuntu.sources.bak` 后写入固定内容），`install_deps.sh` 不再改动系统源 |
| v0.1.0-rc17 | 2026-12-09 | 修复 `lite_controller` 在**全新解包**时构建失败：`install(DIRECTORY config launch ...)` 遇到空/不存在的 `launch/` 会报 `file INSTALL cannot find .../launch`；改为 `OPTIONAL` |
| v0.1.0-rc16 | 2026-12-09 | skill 放 `lite_ws/.dsh/skills/`（随包）；`install-dsh.sh` 默认不再向仓库根复制，`--skills-dir` 按需复制；其余同 rc12 的系统源测速 / install_env |
| v0.1.0-rc10 | 2026-12-09 | 修正 `install-dsh.sh` 的 skill 安装路径：改为 DSH 真正读取的 `<仓库根>/.dsh/skills`（之前误装到 `lite_ws/skills`，DSH 不识别）；标签/清单同步 |
| v0.1.0-rc9 | 2026-12-09 | 来自 `move_dsh_update_1209` 分支：`lite_move_controller` 整包替换（tf2 目标适配器回归、新夹爪接口）；标定更新为 12-09 实机版；`install-dsh.sh` 增加标定/抓取 skill 安装（`lite_ws/skills/`）；新增 `cleanup_ros_processes.sh --all`、`wait_stack_ready.sh`；内置标定 skill 目录移除 |
| v0.1.0-rc8 | 2026-12-07 | 结构变更：ROS 工作区移入 `lite_ws/`；新增 6 个包（mcp_server / moveit2 / vision×4），共 16 个包 |
| v0.1.0-rc7 | 2026-12-04 | 来自 `lite_motor_controller-feat-lite-description-20261204` 分支：新增相机/腕部/指爪 flex 网格，修复 `world_root` 底座（RViz 中架子消失） |
| v0.1.0-rc6 | 2026-12-04 | `install_deps.sh --preflight` 只读预检；新增相机栈与 MoveIt 组件依赖；附带 `tools/install-dsh.sh` 并在 README 加 dsh 附录 |
| v0.1.0-rc5 | 2026-12-03 | 统一「下一步」提示（install_deps / check_build）；`can_up.sh apply` 输出精简 |
| v0.1.0-rc4 | 2026-12-03 | `install_deps.sh` 支持 `--install-ros`：新机器缺 ROS 2 Jazzy 时给出指引或直接安装 |
| v0.1.0-rc3 | 2026-12-03 | 依赖脚本增加 `ros-jazzy-realsense2-camera`；加入 CI 完整性校验 |
| v0.1.0-rc2 | 2026-12-02 | 首个交付快照：10 个 ROS 2 包 + pinocchio 4.0.0 兼容层 |

## 完整性自查

```bash
sha256sum -c SHA256SUMS --quiet         # 全量复核（938 项）
./tools/gen_sha256sums.sh -c            # 同上的封装，带汇总输出
```

清单覆盖 `README.md`、`version.json`、`DELIVERY.md`、`delivery.json`、`DEPENDENCIES.md`、
`lite_ws/src/`、`third_party/`、`tools/`；不覆盖 `lite_ws/build/`、`lite_ws/install/`、`lite_ws/log/`、`lite_ws/roslog/`、
`tools/domain.env`（每台机器本地生成）。

每次 push / PR 由 `.github/workflows/verify.yml` 自动跑两件事：`sha256sum -c SHA256SUMS`，
以及「仓库里的普通文件是否都在清单里」（漏跑 `gen_sha256sums.sh` 会被拦下）。

## 许可与使用范围

本仓库源码的使用受随附 [`LICENSE`](./LICENSE)（Apache-2.0）与交付合同约束。请勿再分发。
