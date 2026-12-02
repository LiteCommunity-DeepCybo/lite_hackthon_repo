// Copyright (c) 2026
// safety_labels 单元测试 —— SafetyStatus 的 flags/level → 可读原因
//
// ===========================================================================
// 为什么值得单测
// ===========================================================================
// 这份解码存在的唯一理由，是把「安全状态降级至 level=2（lite_driver/can0）：」
// 这种**没有原因**的日志变成可读的原因。历史日志里 356 次降级没有一条带原因。
//
// 位值在 safety_labels.hpp 里为了脱离 ROS 而重复了一份，bridge_node.cpp 用
// static_assert 与 robstride_msgs 对齐；这里则钉住**解码语义**（哪位是哪个名字、
// 组合怎么拼、未知位不能被吞掉）—— 译错的位值会给出一个**看似合理但错误**的
// 原因，比没有原因更危险。
//
// 不依赖 ROS（与 test_source_arbiter / test_command_normalizer 同风格）。
#include <cstdint>
#include <cstdio>
#include <string>

#include "lite_bridge/safety_labels.hpp"

using namespace lite_bridge::safety_labels;

static int g_checks = 0;
static int g_failures = 0;

#define CHECK(cond) do { \
    ++g_checks; \
    if (!(cond)) { \
      ++g_failures; \
      std::printf("  [FAIL] %s:%d  %s\n", __FILE__, __LINE__, #cond); \
    } \
} while (0)

#define CHECK_EQ_STR(a, b) do { \
    ++g_checks; \
    const std::string _a = (a); const std::string _b = (b); \
    if (_a != _b) { \
      ++g_failures; \
      std::printf("  [FAIL] %s:%d  \"%s\" != \"%s\"\n", \
                  __FILE__, __LINE__, _a.c_str(), _b.c_str()); \
    } \
} while (0)

static bool contains(const std::string & hay, const char * needle)
{
  return hay.find(needle) != std::string::npos;
}

// --- level ------------------------------------------------------------------
static void test_levels()
{
  std::printf("level 解码\n");
  CHECK_EQ_STR(describe_level(0), "OK(0)");
  CHECK_EQ_STR(describe_level(1), "WARNING(1)");
  CHECK_EQ_STR(describe_level(2), "FAULT(2)");
  CHECK_EQ_STR(describe_level(3), "CRITICAL(3)");
  // 未知等级不能猜 —— 必须带上原数
  CHECK_EQ_STR(describe_level(9), "UNKNOWN(9)");
}

// --- flags：逐位 -------------------------------------------------------------
static void test_each_flag()
{
  std::printf("逐位解码\n");
  CHECK_EQ_STR(describe_flags(kFlagBusOff), "BUS_OFF");
  CHECK_EQ_STR(describe_flags(kFlagRxTimeout), "RX_TIMEOUT");
  CHECK_EQ_STR(describe_flags(kFlagTxQueueOverrun), "TX_QUEUE_OVERRUN");
  CHECK_EQ_STR(describe_flags(kFlagMotorFault), "MOTOR_FAULT");
  CHECK_EQ_STR(describe_flags(kFlagTemperatureLimit), "TEMPERATURE_LIMIT");
  CHECK_EQ_STR(describe_flags(kFlagInvalidFrame), "INVALID_FRAME");
  CHECK_EQ_STR(describe_flags(kFlagServoDrop), "SERVO_DROP");
  CHECK_EQ_STR(describe_flags(kFlagPositionClamped), "POSITION_CLAMPED");
  CHECK_EQ_STR(describe_flags(kFlagEstop), "ESTOP");
}

// ⚠️ 这三条位值必须与 SafetyStatus.msg 一致 —— 实测故障就是这几个。
//    bridge_node.cpp 有 static_assert 对齐消息定义；这里再钉一次数值本身，
//    防止有人"顺手改一下"把原因指错。
static void test_flag_values_match_msg()
{
  std::printf("位值与 .msg 一致\n");
  CHECK(kFlagBusOff == 1);
  CHECK(kFlagRxTimeout == 2);
  CHECK(kFlagTxQueueOverrun == 4);
  CHECK(kFlagMotorFault == 8);
  CHECK(kFlagTemperatureLimit == 16);
  CHECK(kFlagInvalidFrame == 32);
  CHECK(kFlagServoDrop == 65536);
  CHECK(kFlagPositionClamped == 131072);
  CHECK(kFlagEstop == 262144);
  CHECK(kLevelOk == 0 && kLevelWarning == 1 && kLevelFault == 2 && kLevelCritical == 3);
}

// --- flags：组合 / 零 / 未知 -------------------------------------------------
static void test_combinations()
{
  std::printf("组合、零、未知位\n");
  // 实测那条降级最可能的原因组合
  CHECK_EQ_STR(describe_flags(kFlagMotorFault | kFlagTemperatureLimit),
               "MOTOR_FAULT|TEMPERATURE_LIMIT");
  CHECK_EQ_STR(describe_flags(kFlagRxTimeout | kFlagMotorFault),
               "RX_TIMEOUT|MOTOR_FAULT");

  // ⚠️ flags=0 但 level != OK 是**合法**的（ESTOP 独立于 level）。
  //    这时绝不能返回空串 —— 那会让日志又变成"冒号后一片空白"。
  const std::string zero = describe_flags(0);
  CHECK(!zero.empty());
  CHECK(contains(zero, "flags=0"));

  // 未知位不能被吞掉，也不能掩盖已知位
  const std::string unk = describe_flags(kFlagMotorFault | (1u << 22));
  CHECK(contains(unk, "MOTOR_FAULT"));   // 已知位必须保留
  CHECK(contains(unk, "UNKNOWN"));       // 未知位必须显式标出

  // 只有未知位时也要有输出
  CHECK(contains(describe_flags(1u << 22), "UNKNOWN"));
}

int main()
{
  test_levels();
  test_each_flag();
  test_flag_values_match_msg();
  test_combinations();

  std::printf("\n%d 项检查，%d 项失败\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
