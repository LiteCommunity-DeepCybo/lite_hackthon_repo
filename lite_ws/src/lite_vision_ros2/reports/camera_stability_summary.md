# Camera Stability Summary / 相机稳定性测试总结

Date / 日期: 2026-06-07

## Report Summary / 汇报摘要

- 中文：`USB 2.0 Camera: HD USB Camera` 已完成一次 `640x480@30fps` 的 ROS2 图像发布稳定性测试，测试时长为 30 分钟。
- English: The `USB 2.0 Camera: HD USB Camera` completed a 30-minute ROS2 image publishing stability test at `640x480@30fps`.

- 中文：在 30 分钟测试中，订阅端共接收到 `52871` 帧图像，平均接收帧率为 `29.372 Hz`。
- English: During the 30-minute test, the subscriber received `52871` image frames at an average rate of `29.372 Hz`.

- 中文：测试过程中没有出现超过 `150 ms` 的长间隔；观测到的最大帧间隔为 `81.3 ms`。
- English: No frame interval exceeded `150 ms`; the maximum observed frame interval was `81.3 ms`.

- 中文：测试期间设备路径始终有效，设备状态为 `ok`。
- English: The device path remained valid throughout the test, with device status reported as `ok`.

- 中文：`4K Camera / YLX-251031-K` 在重插后可以成功拉起 ROS2 图像发布，短测帧率约为 `29.3 Hz`。但在 30 分钟监控测试中，相机在约 `1058s` 后断连，之后设备路径变为 `missing`，后续不再收到图像帧。
- English: After replugging, the `4K Camera / YLX-251031-K` could successfully start ROS2 image publishing, with a short-test rate of about `29.3 Hz`. However, during the 30-minute monitoring test, the camera disconnected at approximately `1058s`; after that, the device path became `missing` and no further image frames were received.

- 中文：该次断连发生时人为触碰了 Type-C 线缆，因此故障更可能与 Type-C 线缆/接口机械接触稳定性有关，而不是 ROS2 图像发布逻辑本身。
- English: The disconnection occurred when the Type-C cable was touched, so the failure is more likely related to the mechanical stability of the Type-C cable/connector rather than the ROS2 image publishing logic itself.

- 中文：从硬件结构看，USB2 相机底部固定在蓝色 PCB 上，板上标记 `FHD1080P USBFHC01M`，并通过简单的 4Pin-to-USB 连接到计算机。结合实测结果，这一路相机的连接结构更简单、机械接触风险更低，因此更适合作为当前机器人采集方案。
- English: From the hardware structure, the USB2 camera is fixed on a blue PCB marked `FHD1080P USBFHC01M` and connects to the computer through a simple 4Pin-to-USB cable. Combined with the test result, this path has a simpler connection structure and lower mechanical contact risk, making it more suitable for the current robot data collection setup.

## Reliability Conclusion / 可靠性结论

中文：基于当前测试结果，`USB 2.0 Camera: HD USB Camera` 是更可靠的机器人数据采集相机。它完成了 30 分钟 `640x480@30fps` ROS2 图像发布测试，期间没有出现超过 `150 ms` 的长间隔，也没有发生设备丢失。相比之下，`4K Camera / YLX-251031-K` 虽然能够在短时间内以约 `29.3 Hz` 发布图像，但在 30 分钟测试中发生 Type-C 连接扰动后的 USB/V4L2 设备丢失，因此当前机械连接稳定性不足，不建议在未固定线缆/更换线缆前作为稳定采集相机。

English: Based on the current test results, the `USB 2.0 Camera: HD USB Camera` is the more reliable option for robot data collection. It completed the 30-minute `640x480@30fps` ROS2 image publishing test without any frame gap over `150 ms` and without device loss. In contrast, the `4K Camera / YLX-251031-K` could publish images at about `29.3 Hz` for a short period, but it lost its USB/V4L2 device after a Type-C cable disturbance during the 30-minute test. Therefore, its current mechanical connection stability is insufficient, and it should not be used as the stable acquisition camera until the cable/connector is secured or replaced.

## Hardware Robustness Analysis / 硬件鲁棒性分析

中文：没有找到 `FHD1080P USBFHC01M` 这块板子的可靠公开规格书，因此以下判断基于相机外观结构、USB 连接方式和本次测试结果。

English: No reliable public datasheet was found for the `FHD1080P USBFHC01M` board, so the following judgment is based on the visible hardware structure, USB connection type, and the test results.

- 中文：USB2 相机使用蓝色 PCB 固定相机模组，并通过 4Pin-to-USB 连接到计算机。这类结构通常只有 USB2 的电源、地线和一对差分数据线，连接链路简单。
- English: The USB2 camera uses a blue PCB to hold the camera module and connects to the computer through a 4Pin-to-USB cable. This type of structure usually carries USB2 power, ground, and one differential data pair, so the connection path is simple.

- 中文：4K/YLX 相机使用 Type-C 接口。Type-C 接口触点更多，插头方向、接触压力和线缆晃动都会影响实际接触状态。本次断连正好发生在触碰 Type-C 线缆时，说明机械扰动是主要风险。
- English: The 4K/YLX camera uses a Type-C connector. Type-C has more contacts, and plug orientation, contact pressure, and cable movement can affect the actual connection state. In this test, the disconnection happened when the Type-C cable was touched, which points to mechanical disturbance as the main risk.

- 中文：USB2 相机在目标工况 `640x480@30fps` 下完成 30 分钟测试，设备路径始终为 `ok`，无长间隔；这说明它在当前机器人采集目标下已经表现出更好的实测稳定性。
- English: The USB2 camera completed the 30-minute test at the target condition of `640x480@30fps`, with device status always `ok` and no long frame gaps. This shows better measured stability for the current robot data collection target.

- 中文：因此，当前建议优先使用 USB2 相机作为机器人数据采集相机。4K/YLX 相机如需继续使用，应先更换短而高质量的 Type-C 数据线，并对接口做线缆固定和应力释放，再重新跑 30 分钟以上稳定性测试。
- English: Therefore, the current recommendation is to prioritize the USB2 camera for robot data collection. If the 4K/YLX camera needs to be used, replace it with a short, high-quality Type-C data cable, mechanically secure the connector with strain relief, and rerun a stability test of at least 30 minutes.

## USB 2.0 Camera / USB 2.0 相机

- Device / 设备: `USB 2.0 Camera: HD USB Camera`
- Stable path / 稳定设备路径: `/dev/v4l/by-id/usb-HD_Camera_Manufacturer_USB_2.0_Camera-video-index0`
- ROS node / ROS 节点: `/usb2_640/usb2_camera_640`
- Topic monitored / 监控话题: `/usb2_640/image_raw`
- Mode / 模式: `640x480`, `30fps`, `yuyv2rgb`, `publish_raw=true`
- Test duration / 测试时长: `1800.0s`
- Total frames received / 接收总帧数: `52871`
- Average receive rate / 平均接收帧率: `29.372 Hz`
- Average frame interval / 平均帧间隔: `0.0340s`
- Max frame interval / 最大帧间隔: `0.0813s`
- Gaps over `0.150s` / 超过 `0.150s` 的长间隔次数: `0`
- Device status during test / 测试期间设备状态: `ok`

中文结论：USB 2.0 相机通过了 30 分钟 `640x480@30fps` ROS2 图像发布稳定性测试，未观察到超过 `150 ms` 的长间隔。

English conclusion: The USB 2.0 Camera passed the 30-minute `640x480@30fps` ROS2 image publishing stability test, with no observed frame gap over `150 ms`.

## 4K Camera / YLX-251031-K

- Device / 设备: `4K Camera`
- USB ID / USB ID: `1bcf:d108`
- Manufacturer / 厂商信息: `YLX-251031-K`
- Stable path / 稳定设备路径: `/dev/v4l/by-id/usb-YLX-251031-K_4K_Camera_01.00.00-video-index0`
- ROS node / ROS 节点: `/ylx_640/ylx_camera_640`
- Topic monitored / 监控话题: `/ylx_640/image_raw/compressed`
- Mode / 模式: `640x480`, `30fps`, `raw_mjpeg`, `publish_raw=false`
- Short test receive rate / 短测接收帧率: about `29.3 Hz` / 约 `29.3 Hz`
- Monitoring duration / 监控时长: `1800.1s`
- Total frames received / 接收总帧数: `31020`
- Overall average receive rate / 全程平均接收帧率: `17.233 Hz`
- Stable publishing phase / 稳定发布阶段: approximately first `1058s` / 约前 `1058s`
- Stable phase receive rate / 稳定阶段接收帧率: about `29.3 Hz` / 约 `29.3 Hz`
- Average frame interval while frames were received / 接收到帧期间的平均帧间隔: `0.0341s`
- Max frame interval while frames were received / 接收到帧期间的最大帧间隔: `0.0687s`
- Gaps over `0.150s` among received frames / 已接收帧之间超过 `0.150s` 的长间隔次数: `0`
- Device status after disconnect / 断连后的设备状态: `missing:/dev/v4l/by-id/usb-YLX-251031-K_4K_Camera_01.00.00-video-index0`
- Final no-frame duration / 测试结束前无图像时长: about `742s` / 约 `742s`

30-minute monitoring observations / 30 分钟监控现象:

- 中文：从 `elapsed=60s` 到 `elapsed=1020s`，相机持续发布图像，窗口帧率基本保持在 `29.29-29.35 Hz`，设备状态为 `ok`。
- English: From `elapsed=60s` to `elapsed=1020s`, the camera continuously published images, with the window rate staying around `29.29-29.35 Hz` and device status reported as `ok`.

- 中文：在 `elapsed=1080.5s` 的报告中，窗口帧数下降到 `1107`，窗口帧率降至 `18.434 Hz`，`last_msg_age=22.274s`，同时设备路径变为 `missing`。由此估算最后一帧出现在约 `1058s`。
- English: At the `elapsed=1080.5s` report, the window message count dropped to `1107`, the window rate dropped to `18.434 Hz`, `last_msg_age=22.274s`, and the device path became `missing`. This indicates that the last received frame was at approximately `1058s`.

- 中文：从 `elapsed=1140.5s` 到测试结束，窗口帧数一直为 `0`，设备路径持续为 `missing`。
- English: From `elapsed=1140.5s` until the end of the test, the window message count remained `0`, and the device path stayed `missing`.

- 中文：用户确认断连发生时触碰了 Type-C 线缆，因此该次失败更可能由 Type-C 线缆或接口机械接触不稳定触发。
- English: The user confirmed that the Type-C cable was touched when the disconnection occurred, so this failure was most likely triggered by mechanical instability of the Type-C cable or connector.

Earlier kernel log evidence for this camera showed repeated USB/UVC failures / 此前内核日志显示该相机存在重复 USB/UVC 异常，包括:

- `USB disconnect`
- `can't set config #1, error -71`
- `Failed to resubmit video URB (-19)`

中文结论：`4K Camera / YLX-251031-K` 能够在 `640x480@30fps` 下成功发布 ROS2 压缩图像，且断连前接收帧率约为 `29.3 Hz`。但是该相机未通过 30 分钟稳定性测试：测试约 `1058s` 后发生 USB/V4L2 设备丢失，之后不再收到图像。结合断连时触碰 Type-C 线缆这一事实，当前主要风险是 Type-C 线缆/接口机械接触稳定性不足。建议更换短而高质量的数据线，并对 Type-C 接头做应力释放和机械固定后重新测试。

English conclusion: The `4K Camera / YLX-251031-K` can successfully publish ROS2 compressed images at `640x480@30fps`, and its receive rate before disconnection was about `29.3 Hz`. However, it did not pass the 30-minute stability test: after approximately `1058s`, the USB/V4L2 device disappeared and no further images were received. Considering that the Type-C cable was touched when the disconnection occurred, the main current risk is insufficient mechanical stability of the Type-C cable/connector. It is recommended to replace the cable with a short, high-quality data cable, add strain relief and mechanical fixation for the Type-C connector, and then rerun the stability test.
