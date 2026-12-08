# lite_packet

按 `lite_motor_ctrl` 原包结构组织的交付树。**只把 `lite_driver` / `lite_controller`
做成预编译动态库**（源码/头文件已移除），其余包保持源码。

## 包形态

| 包 | 形态 |
|---|---|
| `lite_driver` | **二进制包**：`lib/liblite_driver.so` + 工具 + 插件 XML |
| `lite_controller` | **二进制包**：`lib/liblite_controller.so` + 插件 XML |
| `lite_bridge` | 源码 |
| `lite_bringup` | 源码（launch/YAML） |
| `lite_calibration` | 源码（Python） |
| `lite_description` | 源码（URDF/xacro/mesh） |
| `robstride_msgs` | 源码（ROS 接口包） |

## 构建 / 启动

与原先一致：

```bash
cd /data/lite_packet
source /opt/ros/jazzy/setup.bash
source /data/lite_motor_ws/install/setup.bash
colcon build
source install/setup.bash

ros2 launch lite_bringup lite_bringup.launch.py
```

`lite_driver` / `lite_controller` 的 CMake 只做安装，不编译源码；因此构建更快，
但插件 ABI 绑定当前 ROS 2 Jazzy + 编译器环境，跨发行版需重新编译。

## 注意

- 二进制包没有 `include/`、`src/`、`test/`；下游不能再链接它们的头文件。
- 这不是加密：.so 仍可被反汇编；只是不随包提供源码，避免直接阅读/修改。
- 其余包（bridge/bringup/calibration/description/msgs）仍按源码参与 `colcon build`。

## 已验证

- `colcon build`：7 个包全部构建成功。
- 真实硬件路径 `ros2 launch lite_bringup lite_bringup.launch.py use_fake_hardware:=false start_rviz:=false`：
  `controller_manager` 从二进制包成功加载 `lite_driver/LiteDriverSystem`（随后因本机没有 `can0/can1` 在打开 SocketCAN 处失败，属预期）。
- `ros2 pkg executables lite_driver` 能看到 4 个工具；`ros2 launch ... --show-args` 正常解析。
- `colcon test`：`90 tests, 0 errors, 0 failures`（二进制包不带测试；源码包测试通过）。
