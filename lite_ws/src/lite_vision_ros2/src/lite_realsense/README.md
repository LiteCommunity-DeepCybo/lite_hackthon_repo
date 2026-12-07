# lite_realsense — 头部相机升级为 RealSense D435i（一次性深度/点云）

本包把"头部相机从 usb_cam 换成 Intel RealSense D435i"这件事补齐：**彩色图照旧**走原来
的压缩话题链路，**深度与点云按需触发**，不做持续推流。

## 为什么是"服务"而不是"话题"

D435i 的 `/camera/depth/color/points` 约 `640x480x16B ≈ 5 MB/帧`，30 Hz 就是 ~150 MB/s。
机器人侧真正需要的只是"决策那一刻的一张深度图/一帧点云"，所以本包提供两个**服务**：

| 服务 | 类型 | 作用 |
|---|---|---|
| `/lite_vision/depth/capture` | `lite_vision_interfaces/CaptureDepth` | 取一帧深度：统计 + 16 位 PNG + 彩色化预览 |
| `/lite_vision/points/capture` | `lite_vision_interfaces/CapturePoints` | 取一帧点云：反投影/下采样 + PCD + 包围盒/质心 |
| `/lite_vision/pixel/point` | `lite_vision_interfaces/PixelToPoint` | 一个彩色像素 → 相机坐标系三维点（含置信度与标记图） |

服务实现是"**收到请求才临时订阅，拿到一帧立刻销毁订阅**"，因此空闲时本节点不占用带宽。
点云默认由**对齐深度 + 内参反投影**得到，所以不需要打开 `pointcloud.enable`（那会持续推流）；
如果上游已有点云话题，把 `points_topic` 指过去即可直接取一帧 `PointCloud2`。

## 构建

```bash
cd <ws>            # 本仓库根
source /opt/ros/jazzy/setup.bash
sudo apt install ros-jazzy-realsense2-camera      # 驱动不在本仓库内
colcon build --packages-select lite_vision_interfaces lite_realsense
source install/setup.bash
```

## 启动

```bash
# 头部换 RealSense：驱动 + 深度服务一起起（默认对齐深度、不推点云）
ros2 launch lite_realsense realsense_head.launch.py
# 驱动已经在别处起好了：
ros2 launch lite_realsense realsense_head.launch.py start_realsense:=false
# 上游自己开了点云话题，直接取它：
ros2 launch lite_realsense realsense_head.launch.py points_topic:=/camera/depth/color/points
```

## 调用

```bash
ros2 service call /lite_vision/depth/capture lite_vision_interfaces/srv/CaptureDepth \
  "{timeout_s: 2.0, save_png: true, save_preview: true}"

ros2 service call /lite_vision/points/capture lite_vision_interfaces/srv/CapturePoints \
  "{timeout_s: 2.0, voxel_m: 0.01, max_points: 200000, save_pcd: true}"
```

深度响应示例（假数据：1.2 m 墙 + 0.6 m 方块）：

```
ok=True message='640x480 16UC1 median=1.200m valid=98% waited=0.09s'
min_m=0.6 max_m=1.2 mean_m=1.16 median_m=1.2 valid_ratio=0.979
png_path=~/.cache/lite_vision/depth/20261120_182457_depth.png
preview_path=~/.cache/lite_vision/depth/20261120_182457_depth_preview.png
```

点云响应示例：

```
ok=True message='2864/300800 点 voxel=0.02m frame=camera_color_optical_frame'
min_x=-0.63 max_x=0.63 min_y=-0.47 max_y=0.47 min_z=0.60 max_z=1.20
centroid=(-0.013, -0.009, 1.190)  pcd_path=.../20261120_182618_points.pcd
```

失败时 `ok=False` 且 `message` 直接给可行动原因，例如：

- `2.0s 内没等到深度帧（topic=...）；当前图里没有任何 depth/point 话题（驱动没起来？）`
- `没等到相机内参（topic=...）：反投影需要它。也可以把 points_topic 指向驱动的点云话题`

### 单像素 → 三维点

```bash
ros2 service call /lite_vision/pixel/point lite_vision_interfaces/srv/PixelToPoint \
  "{u: 135, v: 275, window_px: 3, search_radius_px: 8, save_marker: true}"
```

真实返回（本机 D435i，PNG 上该像素为 720 mm）：

```
ok=True frame_id=camera_color_optical_frame
depth_m=0.549  xyz=(-0.176, +0.020, +0.549)  valid_pixels=9  spread_m=0.0031
marker_path=/root/.cache/lite_vision/depth/20261120_192441_pixel_135_275.png
```

口径：坐标在**深度图 header 的 frame**（`camera_color_optical_frame`，因为深度已 align 到彩色），
`x` 向右、`y` 向下、`z` 沿光轴向前，单位米。`window_px` 取邻域中值抗散斑；像素没有回波时
`search_radius_px` 会就近找一个有效像素并在 `used_u/used_v` 里如实回显；`spread_m` 是邻域内
深度的标准差，越大越可能踩在物体边缘。

> 传感器原理：D435i 是**主动红外双目立体**（两颗红外相机 + 红外点阵投射器，深度在相机内
> ASIC 上算），不是 ToF、也不是传统结构光。所以玻璃/镜面/纯黑/阳光直射**测不到**是物理限制；
> 可靠量程约 0.3–3 m，更近的读数会返回但应视为可疑。

## 与三路 usb_cam 的关系

| 角色 | 原来 | 升级后 |
|---|---|---|
| 头部 | `/deepcybo/lite/camera/head/image_raw/compressed`（usb_cam） | 彩色仍是 RealSense 的 `/camera/color/...`（用 `image_transport` 压缩），**另加**深度与点云服务 |
| 左右腕 | usb_cam 压缩流 | 不变 |

`camera_selector` 仍负责三路 usb_cam（腕部 + 可选的头部 usb_cam）。头部换成 RealSense 后，
把 `head_namespace` 那一路留空即可，头部彩色由 RealSense 驱动提供。

## 参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `depth_topic` | `/camera/aligned_depth_to_color/image_raw` | 对齐到彩色之后的深度（与 RGB 同视场） |
| `depth_info_topic` | `/camera/aligned_depth_to_color/camera_info` | 反投影用的内参 |
| `points_topic` | 空 | 空 = 自己反投影；非空 = 取一帧该 `PointCloud2` |
| `depth_service` / `points_service` | `/lite_vision/depth/capture` / `/lite_vision/points/capture` | 服务名 |
| `timeout_s` | 2.0 | 等首帧上限（请求里的 `timeout_s` 优先） |
| `save_dir` | `~/.cache/lite_vision/depth` | PNG/PCD 落盘目录 |
| `depth_scale_m` | 0.001 | 16UC1 以毫米存储 |
| `min_range_m` / `max_range_m` | 0.05 / 3.0 | 有效量程（用于统计与反投影过滤） |
| `default_voxel_m` / `default_max_points` | 0.01 / 200000 | 点云下采样默认值 |

## 话题前缀（实测踩到的坑）

realsense-ros **4.5x** 的话题是 `/<camera_namespace>/<camera_name>/...`，两个参数默认都是
`camera`，所以真实话题是：

```
/camera/camera/aligned_depth_to_color/image_raw
/camera/camera/aligned_depth_to_color/camera_info
```

4.3/4.4 是 `/camera/...` 布局。本仓库的 launch 与 config 已按 4.5x 的实际布局对齐，
换驱动版本时改 `camera_namespace` / `camera_name` 与两个 `*_topic` 参数即可。
选错话题时服务的超时信息会把当前图里所有 depth/point 话题列出来，照着填就行。

## 实现要点（踩过的坑）

* **必须多线程执行器**：服务回调里要等订阅回调；单线程会自锁。节点把服务放 Reentrant 组、
  临时订阅放另一个组，`main` 用 `MultiThreadedExecutor`。
* **Jazzy 的 `Executor.spin()` 不再接 node**：要 `executor.add_node(node)` 再 `executor.spin()`。
* **ROS 消息里的 `k` / `data` / `fields` 可能是 numpy 数组**：不能写 `value or default`，
  否则 `ValueError: truth value of an array ... is ambiguous`（有回归测试守着）。
* **零依赖 PNG**：机器人环境不一定有 Pillow/OpenCV，16 位灰度与 8 位彩色预览用
  `zlib + struct` 直接写 PNG。

## 测试

```bash
cd src/lite_realsense && python3 -m pytest        # 纯逻辑：深度数学/PNG/一次性取帧/服务字段契约
```

`test_service_contract.py` 用 AST 交叉检查 `.srv` 字段与节点里的 `response.*` 赋值，
加了字段却忘了填会直接红。
