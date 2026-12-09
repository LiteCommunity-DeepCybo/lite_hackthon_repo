# 抓取技能包「事故后重建」备份（2026-11-30）

> **路径说明**：本文是历史快照，里面的 `/home/...`、`/root/...` 都是**当时那台机器**上的实际路径。
> skill 不假设安装位置；操作时一律用 `<ws>`（= `$LITE_WS`）/ `<skill>`（= `$LITE_GRASP_PKG` 的上一级）/ `$LITE_GRASP_OUT`。

## 这份是什么

原来的 `lite_grasp_skill_20261127_1745.tar.gz`（512 871 B，101 文件）**已经丢失**：

- `/userdata/lite_ws` 于 **2026-11-30 13:44** 被整个重建（目录创建时间 13:44:48，
  13:55–14:07 写入 build/install/log，约 400 MB），工作区里的 AGENTS.md / scripts/ / 归档全没了；
- 对 `/dev/mmcblk0p16`（/userdata，ext4）做过 **18 GB 原始扫描**（按 gzip 成员头 +
  解出的 `lite_grasp_agent/` 字样判定），只命中两份 11-23 老备份
  （`/userdata/backup/` 里那两份，仍在），**没有**本归档的任何片段；
- `debugfs lsdel` 无输出（ext4 删除会清空 extent 树），其它挂载点（/mnt/data、/mnt/ssd、
  /log、/ota、/root、/tmp）均无副本。

结论：**文件本身不可恢复**；本包是按现存来源重建的，逐项标注来源与保真度。

## 内容与来源

| 路径 | 来源 | 保真度 |
|---|---|---|
| `lite_grasp_agent/` | `/root/lite_grasp_agent`（未被重建波及，文件 mtime 仍为 **11-27 15:44**） | **精确**：11-27 当天曾与归档逐字节 diff 比对一致；本包内 `pipeline.py`（183 145 B，含 `_note_arm` 先读后写修复）、`stack.py`（36 614 B，含 `HIGH_ARM_Z_MM` 几何兜底与 `up()` 清账）、`test/test_used_arms.py`（2 157 B）及 `.bak.1127_usedarms` / `.bak.1127_downhigh` 均在 |
| `AGENTS.md` | `/userdata/backup/AGENTS.md` 的同源 11-23 快照（47 719 B，md5 `8e9654d62176ac06711b43ad1671375d`） | **推定一致**：11-27 会话载入的正文与该文件逐条对照（§0 收工铁律、§9.1、§11.5、§12.3/12.5/12.6/12.7、`LITE_GRASP_HIDE_MOTION`）全部命中 |
| `scripts/run_grab_flow.sh` | 按 11-27 会话里读到的全文**重建**（S100 版：`/userdata/lite_ws`、taskset 3,4、`ROS_DOMAIN_ID=42`（旧版；现行不写死 domain，见 SKILL §0.0）、`LITE_MOTION_PORT=mcp`、`LITE_DA_PROBE=0`），md5 `8a4c7c48efbd346a3db309c51f8e3898` | **重建**（2026-11-30 修正：首版误用 11-23 X5 版覆盖，已换回并重打包） |
| `scripts/*.py`（30 个） | `/userdata/x5back/root/lite_ws/scripts`（11-23 版） | **旧版**：`grab_flow.py` 是 11-23 的（无 `_T0` 计时、无 S100 微调）；`probe_px.py`、`ros_enable.py`（11-27 新增）**缺失** |
| `MANIFEST.md` | 本文件（重写） | — |
| `S100_PORT_NOTES.md` | — | **丢失** |

## 与丢失归档的差异（清单）

- 少：`S100_PORT_NOTES.md`；`scripts/probe_px.py`、`scripts/ros_enable.py`；
  11-27 版的 `scripts/grab_flow.py`（16:32 版，含 `_T0`/`flow_timings`）与 11-27 版其它脚本；
  原 `MANIFEST.md`（其正文已在本会话记录里，可再抄）。
- 多：无（没有塞入任何新生成的文件）。

## 校验

```bash
sha256sum -c lite_grasp_skill_20261130_recovered.tar.gz.sha256
tar tzf lite_grasp_skill_20261130_recovered.tar.gz | wc -l
```

## 恢复

```bash
mkdir -p /opt/backup && tar -xzf lite_grasp_skill_20261130_recovered.tar.gz -C /opt/backup
export LITE_GRASP_PKG=/opt/backup/lite_grasp_agent      # 默认路径仍是 /root/lite_grasp_agent
# 工作区（lite_ws）需按现场重建；本包不含 src/build/install
```

## 教训

备份**不要再写进 `/userdata/lite_ws`** —— 工作区一重建就跟着没了。放 `/mnt/data`
（196 G，当前只用 12 G）或 `/userdata/backup`，并保留 `.sha256` 与 `ls -l` 记录。

## 2026-12-07 目录整理（文档合并时）

| 旧路径 | 新路径 |
|---|---|
| `AGENTS.md` | `SKILL.md`（执行流程/判据）；原文已移出本 skill（`/home/lite/lite_ws/.lite_grasp_offskill_20261207/docs_archive/`） |
| `lite_grasp_agent/README.md` | `references/lite_grasp_agent.md`（包/工具面）；原文已移出本 skill（`/home/lite/lite_ws/.lite_grasp_offskill_20261207/docs_archive/`） |
| `lite_grasp_agent/test/` | `test/`（skill 根） |
| `lite_grasp_agent/scripts/{up,down,svc,cam,run_once}.sh` | `scripts/legacy/bundle/` |
| `scripts/side_grasp.py.bak.1123_144141` | 已移出本 skill（`/home/lite/lite_ws/.lite_grasp_offskill_20261207/`） |
| `boat_flow2.py` / `place_boat.py` / `place_on_block.py` / `measure_boxes.py` / `probe_place.py` / `release_box.py` | 已移出本 skill（目标专用脚本，`/home/lite/lite_ws/.lite_grasp_offskill_20261207/target_specific_scripts/`） |

本文件中的 `test/test_used_arms.py` 等历史路径描述，按上表对应到新位置。

## 2026-12-07 二次整理（扁平化）

- 去掉 bundle 层级：`lite_grasp_agent/lite_grasp_agent/` → `lite_grasp_agent/`（Python 包本体）；
- `lite_grasp_agent/config/` → `config/`；`lite_grasp_agent/scripts/` → `scripts/`（与现场脚本合并）；
- `skills/lite_grasp_agent` 软链删除；运行时用 `LITE_GRASP_PKG=<skill 根>`；
- `test/` 在 skill 根；自测命令 `PYTHONPATH=. pytest test -q`。
