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
- 已有 Jazzy 时，`--install-ros` 可补装 rosdep、初始化数据库，并在安装失败时重新验证软件源后重试一次。自检逐项检查项目所需的 ROS 组件，无需另装 `desktop` 元包。
- 默认保留可用的 Ubuntu 源。指定 `UBUNTU_MIRROR` 后优先验证该地址，失败后按中科大、阿里云、清华、官方的顺序回退。索引更新必须成功，且能从仓库查到 `pick_ik` 所需的 `librange-v3-dev`。
- 新装 ROS 时默认用中科大，若切换到内置 Ubuntu 镜像则使用配套的 ROS 源。`ROS_MIRROR` 可覆盖此选择。已有 Jazzy 时保留现有 ROS 源。

例如，指定 Ubuntu 和 ROS 官方源运行安装脚本

```bash
UBUNTU_MIRROR=https://archive.ubuntu.com/ubuntu/ \
ROS_MIRROR=http://packages.ros.org/ros2/ubuntu \
./tools/install_deps.sh --install-ros
```

## 装配方式

```bash
./tools/install_deps.sh --preflight   # 只读：报告缺哪些包、下载体积、源
./tools/install_deps.sh               # 校验 SHA256SUMS + rosdep install + 系统工具
```

脚本先校验 SHA256SUMS 和软件源，再载入 Jazzy，执行 `rosdep install --from-paths lite_ws/src --ignore-src -y`，最后补齐工具、相机和 MoveIt 组件。遇到无法解析的依赖会报错退出。

## rosdep 解析出的部分 ROS 包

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

## 部分非 ROS 系统包（来自 rosdep）

```
libeigen3-dev libcurl4-openssl-dev libyaml-cpp-dev python3-pytest python3-yaml zlib1g-dev
```

## 脚本显式安装的包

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
部分相机栈与 MoveIt 组件也在 `package.xml` 中声明。完整的显式安装清单见 `tools/install_deps.sh` 中的 `EXTRA_PKGS`。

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
