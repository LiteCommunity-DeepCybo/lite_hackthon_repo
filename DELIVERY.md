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
| v1.0.3 | 2026-12-10 | `install-dsh.sh` 首次 npm 失败不再打 `[FAIL]`，改为 `[WARN] 将回退`；三次尝试统一用同一 registry，最终失败给出明确原因与日志路径 |
| v1.0.2 | 2026-12-10 | 中科大不可达时自动回退 阿里云 → 清华 → 官方 |
| v1.0.1 | 2026-12-10 | 中科大源写入后立即验证，失败回退原源 + 诊断 |
| v1.0.0 | 2026-12-09 | 首个正式版 |

> 历史版本（rc2–rc22）的 Release 与 tag 已下架；需要回溯时用 `git log` / `git show <commit>`，代码都在 `main` 历史里。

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