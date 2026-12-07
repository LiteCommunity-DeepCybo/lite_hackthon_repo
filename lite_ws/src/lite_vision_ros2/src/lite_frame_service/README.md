# lite_frame_service

**一次性单帧视觉服务**：给 agent（经 MCP）按需取 720p RGB。它是**纯消费者**——不打开任何
设备，只订阅采集侧（`usb_cam` / RealSense）已经在发布的压缩图像话题，缓存最新一帧。

## 为什么是这个设计

部署从 ARM 板换到笔记本 + 扩展坞后，带宽成了约束（`lite_vision_ros2#6`）：USB2.0 下 720p YUV
出不了流，必须 MJPEG。

原来的想法是"服务自己开设备、抓一帧就关"，真机测下来有两个问题：

1. **和数采抢设备**：VLA 数采要 30 Hz 持续拉流，同一个 `/dev/videoN` 不能被两个进程 STREAMON；
2. **冷启动太贵**：S100 上 `STREAMON` ≈1.5 s，为了把单帧压到 32 ms 又得"保流"，于是回到
   "服务也在持续推流"，带宽没省下来。

于是分工改成：**采集归采集，服务只管缓存最新一帧。**

* 三路 720p MJPEG 以 **10 Hz（Agent 默认）/ 15 Hz / 30 Hz（数采）** 拉流的带宽分别是
  约 6 / 9 / 18 MB/s（≈48 / 72 / 144 Mbps），USB2.0 实测约 280 Mbps 够用；
* 帧率属于**采集侧**，按用途两份 params：`params_vla.yaml`（数采 30 Hz）、
  `params_agent.yaml`（Agent 读图 10 Hz）；本服务不参与，所以两者能同时跑；
* 头部 D435i 与腕部 webcam 走**同一套**代码路径。RealSense 的特判只留在 `lite_realsense`
  的**深度**服务里（深度图是 MCP 一系列功能的支撑），RGB 发布是共用逻辑——头部将来换成
  USB2.0 webcam 时只改配置里的 topic。

## 服务

| 服务 | 类型 | 作用 |
|---|---|---|
| `/lite_vision/frame/capture` | `lite_vision_interfaces/srv/CaptureFrame` | 取一帧：`camera` ∈ `head` / `wrist_left`（别名 `left`）/ `wrist_right`（别名 `right`）；回 JPEG 字节 + 宽高/时间戳 |
| `/lite_vision/cameras` | `lite_vision_interfaces/srv/DescribeCameras` | 三路各自是否可用、fps、帧龄、分辨率（不抓图），`cameras_json` 供 MCP 的 `capabilities().cameras` |

## 关键行为

* **不碰设备**：没有 `open`/`STREAMON`/`STREAMOFF`，因此不会 EBUSY，也不会有冷启动；
* **只要最新一帧**：订阅回调只覆盖一个槽位（不排队、不积压）。缓存帧龄 `<= fresh_age_s`
  就直接返回；否则最多等 `timeout_s` 等到一帧更新的；**等不到就如实失败**，绝不拿旧图充数
  （旧图会被 agent 当成"现在"）；
* **不解码**：JPEG 字节原样返回（`encoding: "jpeg"`），分辨率从 SOF 段头读，不依赖 cv2/PIL；
* **失败可行动**：区分"话题没有发布者"（相机节点没起）和"有发布者但停流/掉速"（扩展坞带宽），
  报错里直接给出下一步该看什么；
* **QoS**：用 `SensorDataQoS`（best-effort）订阅，与 Reliable 发布者也兼容。

## 跑起来

```bash
# 1) 先起采集侧（三路 720p MJPEG；Agent 场景用 10 Hz）
ros2 launch lite_vision_ros2 camera_selector.launch.py camera_params_file:=params_agent.yaml

# 2) 编译并起服务（不需要停采集）
colcon build --packages-select lite_vision_interfaces lite_frame_service
ros2 launch lite_frame_service frame_server.launch.py

# 3) 自测
ros2 service call /lite_vision/cameras lite_vision_interfaces/srv/DescribeCameras "{}"
ros2 service call /lite_vision/frame/capture lite_vision_interfaces/srv/CaptureFrame \
  "{camera: wrist_left, timeout_s: 2.0}"
```

话题不通时先看：

```bash
ros2 topic list | grep image_raw/compressed     # 有没有这三路
ros2 topic hz /deepcybo/lite/camera/wrist_left/image_raw/compressed
```

## 配置

见 `config/frame_service.yaml`：

```yaml
cameras: |
  {"head":        {"topic": "/deepcybo/lite/camera/head/image_raw/compressed"},
   "wrist_left":  {"topic": "/deepcybo/lite/camera/wrist_left/image_raw/compressed"},
   "wrist_right": {"topic": "/deepcybo/lite/camera/wrist_right/image_raw/compressed"}}
```

外层 `timeout_s` / `fresh_age_s` / `stale_after_s` 见 yaml 注释。帧率**不在这里配**。

## 与 MCP 的关系

`lite_mcp_server` 的 `get_camera_image` 是本服务的客户端（MCP PR #33）。两侧契约以
`lite_vision_interfaces` 的两个 srv 为准；改字段要同步改 MCP 的传输层。

## 测试

```bash
python3 -m pytest test        # 纯逻辑，无需 ROS、无需相机
```

* `test_config.py` —— 默认三路 / topic 简写与回退 / 别名 / 未知相机拒绝 / 非法时序参数；
* `test_cache.py` —— 空缓存、够新立即返回、够旧时等新帧、超时如实失败、空消息忽略、
  帧率估算、帧龄判定、分辨率回填、header stamp 缺失；
* `test_jpeg.py` —— SOF0/SOF2 尺寸、跳过 APP0、不把 DHT 当 SOF、坏长度不空转。

## 已知坑（`usb_cam` 侧，别再踩）

* 相机必须出 **MJPG**（`pixel_format: raw_mjpeg`）且 **`publish_raw: false`**，否则 USB2.0 下
  720p 无法出流、带宽翻倍；
* 拿到的 MJPEG 帧尾部可能有 1–7 个 `0x00` 填充，完整性判断要按**最后一个** `FFD9` 截断；
* 采集节点与本服务是**两个进程**：采集重启时本服务的订阅会自动重新匹配（话题名不变），
  但缓存里那帧会变旧——`DescribeCameras` 的 `age_s` 会立刻反映出来。
