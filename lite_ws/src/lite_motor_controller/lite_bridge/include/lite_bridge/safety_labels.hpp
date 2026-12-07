// Copyright (c) 2026
// Licensed under the Apache License, Version 2.0
//
// SafetyStatus 的 flags / level → 人类可读文本。
//
// ===========================================================================
// 为什么这份"翻译"必须在**桥**这边做
// ===========================================================================
//
// 驱动侧刻意留空 `SafetyStatus.message`（拼字符串是非实时操作，不能放进
// 100 Hz 的 read() 路径，见 lite_driver_system.cpp 的 `msg.message.clear()`），
// 而桥过去**只打 message** —— 于是降级日志长这样：
//
//     安全状态降级至 level=2（lite_driver/can0）：
//
// 冒号后面什么都没有。历史日志里 356 次降级**没有一条**带原因，操作员的
// 反馈就是"为什么会无缘无故降级"。而真正的原因（`flags`）本来就随消息
// 一起发过来了 —— 只是从来没人解它。
//
// 所以在这里（非实时路径，每秒最多几次）把它解成名字。
//
// ⚠️ 本头文件**刻意不依赖 ROS**，以便脱离 ROS 环境直接单测
//    （与本包其余测试一致，见 test/test_safety_labels.cpp）。
//    代价是位值要在这里重复一份 —— bridge_node.cpp 用 static_assert 与
//    robstride_msgs 的定义逐个对齐，任何一侧改动都会**编译失败**，
//    不会静默把原因译错。

#pragma once

#include <cstdint>
#include <string>

namespace lite_bridge::safety_labels
{

// --- 等级 ---------------------------------------------------------------
inline constexpr std::uint8_t kLevelOk = 0;        // 一切正常
inline constexpr std::uint8_t kLevelWarning = 1;   // 降级，但命令仍被接受
inline constexpr std::uint8_t kLevelFault = 2;     // 命令不再保证；建议降级
inline constexpr std::uint8_t kLevelCritical = 3;  // 需立即故障回退

// --- 标志位（值与 robstride_msgs/msg/SafetyStatus.msg 一致）--------------
inline constexpr std::uint32_t kFlagBusOff = 1;            // CAN 链路 bus-off
inline constexpr std::uint32_t kFlagRxTimeout = 2;         // 电机状态超期未更新
inline constexpr std::uint32_t kFlagTxQueueOverrun = 4;    // 发送队列满
inline constexpr std::uint32_t kFlagMotorFault = 8;        // 电机固件报故障
inline constexpr std::uint32_t kFlagTemperatureLimit = 16; // 电机过温
inline constexpr std::uint32_t kFlagInvalidFrame = 32;     // 无法解码的帧
inline constexpr std::uint32_t kFlagServoDrop = 65536;     // 掉出伺服态（能读不能控）
inline constexpr std::uint32_t kFlagPositionClamped = 131072;  // 位置指令被量程钳位
inline constexpr std::uint32_t kFlagEstop = 262144;        // 粘性急停生效中

/// 解码 flags，例如 "MOTOR_FAULT|TEMPERATURE_LIMIT"。
///
/// ⚠️ `flags == 0` 但 level != OK 是**合法**的（例如 ESTOP 独立于 level），
/// 所以这时要显式说出来，而不是返回空串让日志又变成冒号后一片空白。
inline std::string describe_flags(std::uint32_t flags)
{
  if (flags == 0) {return "（flags=0 —— 该等级与标志位无关，见发布方说明）";}

  struct Entry
  {
    std::uint32_t bit;
    const char * name;
  };
  static const Entry kEntries[] = {
    {kFlagBusOff, "BUS_OFF"},
    {kFlagRxTimeout, "RX_TIMEOUT"},
    {kFlagTxQueueOverrun, "TX_QUEUE_OVERRUN"},
    {kFlagMotorFault, "MOTOR_FAULT"},
    {kFlagTemperatureLimit, "TEMPERATURE_LIMIT"},
    {kFlagInvalidFrame, "INVALID_FRAME"},
    {kFlagServoDrop, "SERVO_DROP"},
    {kFlagPositionClamped, "POSITION_CLAMPED"},
    {kFlagEstop, "ESTOP"},
  };

  std::string out;
  std::uint32_t known = 0;
  for (const auto & e : kEntries) {
    if ((flags & e.bit) == 0) {continue;}
    known |= e.bit;
    if (!out.empty()) {out += "|";}
    out += e.name;
  }
  // 未知位不能吞掉：宁可报出来让上层知道"有新标志没被这个版本认识"。
  const std::uint32_t unknown = flags & ~known;
  if (unknown != 0) {
    if (!out.empty()) {out += "|";}
    static const char kHex[] = "0123456789ABCDEF";
    std::string hex;
    bool started = false;
    for (int shift = 28; shift >= 0; shift -= 4) {
      const auto nibble = static_cast<std::uint32_t>((unknown >> shift) & 0xF);
      if (!started && nibble == 0) {continue;}   // 跳过前导 0
      started = true;
      hex += kHex[nibble];
    }
    out += "UNKNOWN(0x" + hex + ")";
  }
  return out;
}

/// 解码 level，例如 "FAULT(2)"。未知值带原数，不猜。
inline std::string describe_level(std::uint8_t level)
{
  const char * name = "UNKNOWN";
  switch (level) {
    case kLevelOk: name = "OK"; break;
    case kLevelWarning: name = "WARNING"; break;
    case kLevelFault: name = "FAULT"; break;
    case kLevelCritical: name = "CRITICAL"; break;
    default: break;
  }
  return std::string(name) + "(" + std::to_string(level) + ")";
}

}  // namespace lite_bridge::safety_labels
