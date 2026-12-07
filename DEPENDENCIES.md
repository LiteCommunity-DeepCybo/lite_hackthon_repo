# 依赖说明（DEPENDENCIES）

本交付包**自包含**预编译库与其运行时兼容层；下面这些系统依赖由脚本安装，不随包交付。

## 目标环境

| 项 | 值 |
|---|---|
| 操作系统 | Ubuntu 24.04 x86-64 |
| ROS 2 | Jazzy（`/opt/ros/jazzy`） |
| Python | 系统 `python3` 3.12（`cpython-312-x86_64-linux-gnu`，不要用 conda） |
| 工具链 | g++ 13 / cmake 3.28 |

## 前置：ROS 2 Jazzy

本包**要求机器上已有 ROS 2 Jazzy**（`/opt/ros/jazzy`）。新机器上没有时，`install_deps.sh`
会打印手动安装命令，也可以让它代劳：

```bash
./tools/install_deps.sh --install-ros   # 加源 + 装 ros-jazzy-desktop/ros-dev-tools + rosdep init/update
```

- 仅 **Ubuntu 24.04 noble** 有 Jazzy 二进制包；其它发行版需源码编译 ROS。
- 默认用 TUNA 镜像（`https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu`），可用
  `ROS_MIRROR=https://packages.ros.org/ros2/ubuntu` 覆盖。
- 机器上已有 Jazzy 时，这个开关什么也不做。

## 装配方式

```bash
./tools/install_deps.sh --preflight   # 只读：报告缺哪些包、下载体积、源
./tools/install_deps.sh               # 校验 SHA256SUMS + rosdep install + 系统工具
```

`install_deps.sh` 做四件事：`sha256sum -c SHA256SUMS`、载入 Jazzy、`rosdep install --from-paths lite_ws/src --ignore-src -r -y`、`apt-get install build-essential cmake git iproute2 can-utils`。

## rosdep 解析出的 apt 包（44 个 ROS 包）

```
ros-jazzy-ament-cmake ros-jazzy-ament-cmake-gtest ros-jazzy-ament-flake8
ros-jazzy-ament-index-cpp ros-jazzy-ament-lint-auto ros-jazzy-ament-lint-common
ros-jazzy-ament-pep257 ros-jazzy-builtin-interfaces ros-jazzy-controller-interface
ros-jazzy-controller-manager ros-jazzy-controller-manager-msgs
ros-jazzy-forward-command-controller ros-jazzy-geometry-msgs
ros-jazzy-hardware-interface ros-jazzy-joint-state-broadcaster
ros-jazzy-joint-state-publisher ros-jazzy-joint-state-publisher-gui
ros-jazzy-joint-trajectory-controller ros-jazzy-kdl-parser ros-jazzy-launch
ros-jazzy-launch-ros ros-jazzy-moveit-core ros-jazzy-moveit-kinematics
ros-jazzy-moveit-msgs ros-jazzy-orocos-kdl-vendor ros-jazzy-pick-ik
ros-jazzy-pinocchio ros-jazzy-pluginlib ros-jazzy-rclcpp
ros-jazzy-rclcpp-lifecycle ros-jazzy-rclpy ros-jazzy-realtime-tools
ros-jazzy-robot-state-publisher ros-jazzy-rosidl-default-generators
ros-jazzy-rosidl-default-runtime ros-jazzy-rviz2 ros-jazzy-sensor-msgs
ros-jazzy-srdfdom ros-jazzy-std-msgs ros-jazzy-std-srvs ros-jazzy-tf2-msgs
ros-jazzy-urdf ros-jazzy-visualization-msgs ros-jazzy-xacro
```

## 非 ROS 系统包（6 个，来自 rosdep）

```
libeigen3-dev libcurl4-openssl-dev libyaml-cpp-dev python3-pytest python3-yaml zlib1g-dev
```

## 脚本额外补的包（rosdep 不覆盖）

```
# 编译链与 CAN
build-essential cmake git iproute2 can-utils
# RealSense / 相机
ros-jazzy-realsense2-camera ros-jazzy-camera-info-manager
ros-jazzy-image-transport-plugins v4l-utils ffmpeg python3-pydantic
# MoveIt 组件
ros-jazzy-moveit-planners ros-jazzy-moveit-ros-move-group
ros-jazzy-moveit-simple-controller-manager ros-jazzy-moveit-configs-utils
ros-jazzy-moveit-ros-visualization ros-jazzy-moveit-setup-assistant
```

`can-utils`（`candump`/`cansend`）只用于排查总线；`iproute2` 用于配置 CAN 口。
相机栈与 MoveIt 组件都没有任何 `package.xml` 声明，rosdep 解析不到，必须由
`install_deps.sh` 显式安装。

## pinocchio：为什么随包带 4.0.0

预编译库（`liblite_controller.so`、`libmove_controller_node_runtime.so`）链接的是
`libpinocchio_default.so.4.0.0` / `libpinocchio_parsers.so.4.0.0`，而 ROS Jazzy 源里的
`ros-jazzy-pinocchio` 已经是 4.1.0（SONAME `.so.4.1.0`），两者不兼容。

因此本包携带：

| 项 | 值 |
|---|---|
| 路径 | `third_party/pinocchio-4.0.0/`（deb 解包结果，34 MB，747 个文件） |
| 来源 | `ros-jazzy-pinocchio` 4.0.0-2noble.20260604.104112 |
| 快照源 | `http://snapshots.ros.org/jazzy/2026-06-18/ubuntu/` |
| 生效方式 | `./tools/setup_pinocchio_compat.sh` 把 SONAME 软链进 `install/<包>/lib` |
| 校验 | 已纳入 `SHA256SUMS`（`third_party/` 全部 747 项） |

> 本包**不**要求降级系统 `ros-jazzy-pinocchio`，也不修改任何环境变量。

## 未随包交付的内容

| 路径 | 原因 |
|---|---|
| `lite_ws/build/` `lite_ws/install/` `lite_ws/log/` `lite_ws/roslog/` | colcon 与运行期产物，每台机器本地生成 |
| `tools/domain.env` | 本机 DDS 组号，由 `./tools/select_domain.sh` 生成 |

包内没有任何 submodule，也没有指向仓库外的构建依赖。
