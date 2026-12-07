# usb_cam / Lite Vision ROS2

This workspace packages the ROS 2 `usb_cam` driver and adds TeamLite-DeepCybo camera-selection and viewing tools for three USB cameras.

## 中文

### 概述

默认工作流面向三路相机：

- 左手手眼相机
- 右手手眼相机
- 头部相机

当前默认配置以 16:9 为主：

- 采集分辨率：`1280x720`
- 默认帧率：`30 FPS`
- 采集模式：`raw_mjpeg`
- 发布方式：只发 `image_raw/compressed`

### 构建

下面以 Jazzy 为例：

```bash
cd ~/Desktop/cam_ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select usb_cam
source install/setup.bash
```

### 单相机启动

```bash
ros2 launch usb_cam camera.launch.py
```

默认单相机配置在 `config/params_1.yaml`。如需改设备地址，优先修改：

- `config/params_1.yaml`
- `config/params_2.yaml`（示例）

建议优先使用稳定路径：

```bash
ls -l /dev/v4l/by-id/
```

### 三相机选择

```bash
ros2 run usb_cam camera_selector.py --ros-args \
  --params-file install/usb_cam/share/usb_cam/config/camera_selection.yaml
```

脚本会按 `/dev/video*` 顺序扫描真正的 capture 节点，并跳过 metadata 节点。每次拉起 probe 相机后，先看实时画面，再在命令行输入：

```text
L  左手手眼相机
R  右手手眼相机
H  头部相机
N  跳过当前相机
Q  退出
```

无效输入会被拒绝并要求重新输入。

默认命名空间在 `config/camera_selection.yaml` 里配置：

- `wrist_left_namespace`
- `wrist_right_namespace`
- `head_namespace`
- `probe_namespace`

### 查看图像

单路查看压缩图像：

```bash
ros2 run usb_cam show_compressed_image.py --ros-args \
  -p topic:=/deepcybo/lite/camera/head/image_raw/compressed
```

三路普通窗口：

```bash
ros2 launch usb_cam camera_view.launch.py
```

三屏全屏布局：

```bash
ros2 launch usb_cam camera_view.launch.py fullscreen:=true
```

全屏模式下：

- 右手手眼相机顺时针旋转 90 度，放在右侧竖屏
- 左手手眼相机顺时针旋转 90 度，放在左侧竖屏
- 头部相机放在中间横屏
- 保持原图长宽比，不拉伸，必要时补黑边

全屏布局参数在 `config/camera_view.yaml` 中配置。显示器位置变化时，先看：

```bash
xrandr --listmonitors
```

然后修改：

- `screen_x`
- `screen_y`
- `screen_width`
- `screen_height`
- `rotate_clockwise_90`

### 头部相机升级为 RealSense D435i（深度/点云）

头部从 usb_cam 换成 Intel RealSense D435i 时，腕部两路仍是 usb_cam，头部彩色由 RealSense
驱动提供，另外新增**按需触发**的深度/点云服务（不做持续推流）：

```bash
sudo apt install ros-jazzy-realsense2-camera
colcon build --packages-select lite_vision_interfaces lite_realsense
source install/setup.bash
ros2 launch lite_realsense realsense_head.launch.py

ros2 service call /lite_vision/depth/capture lite_vision_interfaces/srv/CaptureDepth \
  "{timeout_s: 2.0, save_png: true, save_preview: true}"
ros2 service call /lite_vision/points/capture lite_vision_interfaces/srv/CapturePoints \
  "{timeout_s: 2.0, voxel_m: 0.01, save_pcd: true}"
```

原因：D435i 的点云话题约 5 MB/帧，30 Hz 就是 ~150 MB/s；服务式"触发即取"只在你需要的那一
刻取一帧。详见 [`../lite_realsense/README.md`](../lite_realsense/README.md)。

### 关键配置文件

- `config/params_1.yaml`：三相机默认采集配置，当前为 `1280x720`
- `config/params_2.yaml`：第二套示例配置，也已同步到 `1280x720`
- `config/camera_selection.yaml`：三相机命名空间、扫描与清理策略
- `config/camera_view.yaml`：三屏显示布局参数
- `config/camera_info.yaml`：当前只是 `1280x720` 占位，几何标定若要可信请重新标定

### 常见问题

相机被占用时：

```bash
pkill -f usb_cam_node_exe
fuser -v /dev/video3
```

查看设备格式：

```bash
v4l2-ctl -d /dev/video3 --list-formats-ext
```

压缩话题默认不要直接交给 `rqt_image_view` 当作普通 `Image` 订阅；请使用 `show_compressed_image.py`，或者先改成 raw 输出再看。

### 上游驱动说明

本包仍是 V4L USB 相机驱动，核心节点是 `usb_cam_node_exe`。设备实际支持的格式可通过启动节点日志或下面命令查看：

```bash
v4l2-ctl -d /dev/video3 --list-formats-ext
```

驱动支持 `read`、`mmap`、`userptr` 三类 IO method，当前默认使用 `mmap`。`pixel_format` 可在参数文件中配置；传入不支持的格式时，节点会打印可用格式列表。

测试：

```bash
colcon build --packages-select usb_cam
colcon test --packages-select usb_cam
```

### 第三方说明与许可

`src/usb_cam-main` 继承自 ROS `usb_cam`：

- 上游仓库：`https://github.com/ros-drivers/usb_cam`
- 上游许可：BSD 2-Clause
- 保留的文件：`LICENSE`、`AUTHORS.md`、`src/LICENSE`
- 代码头部的原始版权声明保持不变

本工作区的 TeamLite-DeepCybo 修改主要包括：

- 三相机交互选择
- 压缩图像查看器
- 三屏全屏布局
- 16:9 分辨率调整
- 配套说明文档

---

## English

### Overview

This workspace packages the ROS 2 `usb_cam` driver and adds TeamLite-DeepCybo camera-selection and viewing tools for three USB cameras:

- left wrist eye camera
- right wrist eye camera
- head camera

The default setup is tuned for 16:9 usage:

- capture resolution: `1280x720`
- default frame rate: `30 FPS`
- capture mode: `raw_mjpeg`
- publication mode: `image_raw/compressed` only

### Build

Example for Jazzy:

```bash
cd ~/Desktop/cam_ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select usb_cam
source install/setup.bash
```

### Single camera

```bash
ros2 launch usb_cam camera.launch.py
```

The default single-camera settings live in `config/params_1.yaml`. If you need to change the device path, edit:

- `config/params_1.yaml`
- `config/params_2.yaml` (example)

Prefer stable device paths when possible:

```bash
ls -l /dev/v4l/by-id/
```

### Three-camera selector

```bash
ros2 run usb_cam camera_selector.py --ros-args \
  --params-file install/usb_cam/share/usb_cam/config/camera_selection.yaml
```

The selector scans `/dev/video*` in numeric order, skips metadata-only nodes, and opens a live probe preview for each real capture device. After each preview appears, type one of:

```text
L  left wrist eye camera
R  right wrist eye camera
H  head camera
N  skip this camera
Q  quit
```

Invalid input is rejected and must be entered again.

Default namespaces are configured in `config/camera_selection.yaml`:

- `wrist_left_namespace`
- `wrist_right_namespace`
- `head_namespace`
- `probe_namespace`

### Viewing images

Single compressed viewer:

```bash
ros2 run usb_cam show_compressed_image.py --ros-args \
  -p topic:=/deepcybo/lite/camera/head/image_raw/compressed
```

Three normal windows:

```bash
ros2 launch usb_cam camera_view.launch.py
```

Three-screen fullscreen layout:

```bash
ros2 launch usb_cam camera_view.launch.py fullscreen:=true
```

In fullscreen mode:

- the right wrist eye camera is rotated 90 degrees clockwise on the right portrait monitor
- the left wrist eye camera is rotated 90 degrees clockwise on the left portrait monitor
- the head camera is shown on the center landscape monitor
- the original aspect ratio is preserved, with letterboxing if needed

Fullscreen placement is configured in `config/camera_view.yaml`. If the monitor layout changes, check:

```bash
xrandr --listmonitors
```

Then adjust:

- `screen_x`
- `screen_y`
- `screen_width`
- `screen_height`
- `rotate_clockwise_90`

### Key config files

- `config/params_1.yaml`: default three-camera capture config, currently `1280x720`
- `config/params_2.yaml`: secondary example config, also updated to `1280x720`
- `config/camera_selection.yaml`: namespaces, scan behavior, and stale-device cleanup
- `config/camera_view.yaml`: three-screen viewer layout
- `config/camera_info.yaml`: currently a `1280x720` placeholder; recalibrate if you need trustworthy geometry

### Troubleshooting

If a camera is busy:

```bash
pkill -f usb_cam_node_exe
fuser -v /dev/video3
```

Inspect supported formats:

```bash
v4l2-ctl -d /dev/video3 --list-formats-ext
```

Do not feed a transport-specific compressed topic directly to `rqt_image_view` as if it were a plain `Image`. Use `show_compressed_image.py`, or switch to raw output first.

### Upstream Driver Notes

This package remains a V4L USB camera driver. The core executable is `usb_cam_node_exe`. Inspect the formats supported by a device through node startup logs or:

```bash
v4l2-ctl -d /dev/video3 --list-formats-ext
```

The driver supports `read`, `mmap`, and `userptr` IO methods; this workspace defaults to `mmap`. The `pixel_format` can be configured in the parameter YAML. If an unsupported format is passed, the node prints the available driver formats.

Tests:

```bash
colcon build --packages-select usb_cam
colcon test --packages-select usb_cam
```

### Third-party notices and license

`src/usb_cam-main` is derived from the ROS `usb_cam` package:

- Upstream repository: `https://github.com/ros-drivers/usb_cam`
- Upstream license: BSD 2-Clause
- Retained files: `LICENSE`, `AUTHORS.md`, and `src/LICENSE`
- Original source copyright headers are kept intact

TeamLite-DeepCybo changes in this workspace focus on:

- three-camera interactive selection
- a compressed-image viewer
- a three-screen fullscreen layout
- 16:9 resolution tuning
- local usage documentation
