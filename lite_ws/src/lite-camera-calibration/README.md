# lite-camera-calibration（单目录：文档 + 包 + 脚本）

原来的 `lite-camera-calibration`（流程文档）与 `lite_calib_agent_bundle`（MCP 包）
已合并到这一个目录；`lite_calib_agent/` 的代码文件内容未改，只调整了目录和路径。

```
lite-camera-calibration/
  README.md                 本文件：目录导航
  docs/
    SKILL.md                流程/铁律（agent 执行入口）
    reference.md            公式与坐标约定（不含具体机器人数值）
    lite_calib_agent.md     包文档（工具表、环境变量、文件说明）
  lite_calib_agent/         MCP 包（core/capture/solve/verify/apply/env/mcp_server）
  scripts/
    env.sh                  本机环境自检
    world_calib.py          world 标定（弹窗多位姿）
    park_and_stop.py        收尾：demo→RETRACT→HANG→卸力→停栈
    pose_publisher.py       RViz 关节位姿
    robot_viz.launch.py     RViz 全关节/全坐标系
    all_frames.rviz         RViz 配置
    agent_mcp.sh            MCP stdio 入口
    install.sh              安装到板端 /root/lite_calib_agent
  test/
    test_mcp_protocol.py    MCP 协议自检（无需 ROS）
```

## 快速入口

- 按流程标定：读 `docs/SKILL.md`（含 15 s、dsh_calib_x、≥10 组、收尾等铁律）。
- 查公式/坐标：`docs/reference.md`。
- 包/工具/环境变量：`docs/lite_calib_agent.md`。
- 代码导入：`PYTHONPATH=<本目录> python3 -c "import lite_calib_agent"`。

## 标定结果

结果不在本 skill 内：见 `<ws>/dsh_calib_<N>/` 与 `<ws>/calib_results/INDEX.md`；
部署文件是 URDF / xacro / `wrist_camera_handeye.json`。
