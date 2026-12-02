// Copyright (c) 2026
// CommandNormalizer 单元测试 —— 各源语义 → 统一表示
//
// 重点验证三类最容易造成事故的输入：
//   ① "错位"   —— 数组长度与关节名数量不一致
//   ② "字段缺失" —— CSP 无 position / MIT 位置力矩都不给
//   ③ "覆盖不全" —— 只给一部分关节（含"只给一个"）
//
// ③ 是本版新增的**强制**规则：未列出的关节会被下游填 0，而 CSP 的 position
//    是**绝对目标**，0 就等于"命令电机奔向零点"。实测踩过：源只命令
//    left_wrist_yaw，未列出的 left_elbow_pitch 被填 0 后从 +0.1167 走到
//    +0.0002。因此归一化器必须**整帧拒绝**，而不是猜。

#include <cstdio>
#include <limits>
#include <string>
#include <vector>

#include "lite_bridge/command_normalizer.hpp"

using namespace lite_bridge;

static int g_checks = 0;
static int g_failures = 0;

#define CHECK(cond) do { \
    ++g_checks; \
    if (!(cond)) { \
      ++g_failures; \
      std::printf("  [FAIL] %s:%d  %s\n", __FILE__, __LINE__, #cond); \
    } \
} while (0)

#define CHECK_EQ(a, b) do { \
    ++g_checks; \
    if (!((a) == (b))) { \
      ++g_failures; \
      std::printf("  [FAIL] %s:%d  %s == %s\n", __FILE__, __LINE__, #a, #b); \
    } \
} while (0)

#define CHECK_NEAR(a, b, tol) do { \
    ++g_checks; \
    const double _d = (a) - (b); \
    if (!(_d < (tol) && _d > -(tol))) { \
      ++g_failures; \
      std::printf("  [FAIL] %s:%d  %s ≈ %s (got %g want %g)\n", \
        __FILE__, __LINE__, #a, #b, static_cast<double>(a), static_cast<double>(b)); \
    } \
} while (0)

#define TEST_CASE(name) std::printf("- %s\n", name)

// canonical 关节集（顺序即 canonical 下标 0/1/2）。
// ⚠️ 新规则要求**每条命令都必须覆盖这三个**，因此除"故意覆盖不全"的
//    反例测试外，所有正例都必须列全。
static const std::vector<std::string> kAll3 = {
  "left_shoulder_pitch", "left_elbow_pitch", "right_shoulder_pitch"};

static CommandNormalizer makeNorm()
{
  return CommandNormalizer(kAll3);
}

// 构造一条**覆盖全部 3 个关节**的 position 命令。
//   target_joint 指定"真正关心的那个关节"（放到 canonical 对应下标），
//   其余关节填 `fill`（正例里取值无所谓，只要覆盖全）。
static RawCommand fullPosCmd(const std::string & target_joint, double target,
                             double fill = 0.0)
{
  RawCommand c;
  c.joint_names = kAll3;
  c.position.assign(kAll3.size(), fill);
  for (std::size_t i = 0; i < kAll3.size(); ++i) {
    if (kAll3[i] == target_joint) { c.position[i] = target; }
  }
  c.has_position_field = true;
  return c;
}

// ---------------------------------------------------------------------------
static void testBasicCspCommand()
{
  TEST_CASE("CSP：正确映射到 canonical 下标（顺序按 canonical，不按命令顺序）");
  {
    auto n = makeNorm();
    RawCommand c;
    // 故意打乱顺序：命令顺序是 elbow / right_shoulder / left_shoulder
    c.joint_names = {"left_elbow_pitch", "right_shoulder_pitch", "left_shoulder_pitch"};
    c.position = {1.5, 0.25, -0.5};
    c.has_position_field = true;
    c.mode = 0;   // CSP

    JointTargetSet out;
    const auto r = n.normalize(c, out);
    CHECK(r.ok);
    CHECK_EQ(r.matched, 3u);
    CHECK_EQ(r.unknown, 0u);
    CHECK(out.has_position);
    // 值必须落到 canonical 下标上，绝不能按命令里的顺序
    CHECK_NEAR(out.position[0], -0.5, 1e-9);   // left_shoulder_pitch
    CHECK_NEAR(out.position[1], 1.5, 1e-9);    // left_elbow_pitch
    CHECK_NEAR(out.position[2], 0.25, 1e-9);   // right_shoulder_pitch
    CHECK(out.touched[0]);
    CHECK(out.touched[1]);
    CHECK(out.touched[2]);
  }
}

static void testPartialJointsRejected()
{
  TEST_CASE("★ 只给一个关节 → 整帧拒绝（防止未列出的关节被填 0 奔向零点）");
  {
    auto n = makeNorm();
    RawCommand c;
    c.joint_names = {"right_shoulder_pitch"};
    c.position = {0.25};
    c.has_position_field = true;
    c.mode = 0;

    JointTargetSet out;
    const auto r = n.normalize(c, out);
    CHECK(!r.ok);
    CHECK(r.error.find("1/3") != std::string::npos);
    // 错误信息必须点名缺了谁，操作员才知道要补什么
    CHECK(r.error.find("left_shoulder_pitch") != std::string::npos);
    CHECK(r.error.find("left_elbow_pitch") != std::string::npos);
    // 必须给出可执行的补救办法，而不是只报错
    CHECK(r.error.find("joint_states") != std::string::npos);
  }

  TEST_CASE("★ 只给两个关节（缺一个）→ 拒绝，并列出缺失的那一个");
  {
    auto n = makeNorm();
    RawCommand c;
    c.joint_names = {"left_shoulder_pitch", "right_shoulder_pitch"};
    c.position = {0.1, 0.2};
    c.has_position_field = true;
    c.mode = 0;

    JointTargetSet out;
    const auto r = n.normalize(c, out);
    CHECK(!r.ok);
    CHECK(r.error.find("2/3") != std::string::npos);
    CHECK(r.error.find("left_elbow_pitch") != std::string::npos);
    // 已覆盖的关节不该出现在 missing 列表里
    CHECK(r.error.find("left_shoulder_pitch") == std::string::npos);
  }

  TEST_CASE("★ 重复列同一关节不能绕过完整性校验");
  {
    auto n = makeNorm();
    // 只覆盖 2 个 canonical（left_shoulder 出现两次凑数）
    RawCommand c;
    c.joint_names = {"left_shoulder_pitch", "left_shoulder_pitch", "left_elbow_pitch"};
    c.position = {0.1, 0.2, 0.3};
    c.has_position_field = true;
    c.mode = 0;

    JointTargetSet out;
    const auto r = n.normalize(c, out);
    CHECK(!r.ok);                       // touched 只有 2 个
    CHECK(r.error.find("2/3") != std::string::npos);
    CHECK(r.error.find("right_shoulder_pitch") != std::string::npos);
  }

  TEST_CASE("重复列同一关节 + 覆盖全 → 允许（touched 去重，不误拒）");
  {
    auto n = makeNorm();
    RawCommand c;
    c.joint_names = {
      "left_shoulder_pitch", "left_shoulder_pitch",
      "left_elbow_pitch", "right_shoulder_pitch"};
    c.position = {0.1, 0.9, 0.3, 0.4};
    c.has_position_field = true;
    c.mode = 0;

    JointTargetSet out;
    const auto r = n.normalize(c, out);
    CHECK(r.ok);
    CHECK_EQ(r.matched, 4u);            // matched 重复计数
    // 后写的值覆盖先写的（同一下标）
    CHECK_NEAR(out.position[0], 0.9, 1e-9);
    CHECK_NEAR(out.position[1], 0.3, 1e-9);
    CHECK_NEAR(out.position[2], 0.4, 1e-9);
  }

  TEST_CASE("MIT 模式同样禁止部分关节下发");
  {
    auto n = makeNorm();
    RawCommand c;
    c.joint_names = {"left_elbow_pitch"};
    c.effort = {2.0};
    c.has_effort_field = true;
    c.mode = 1;   // MIT

    JointTargetSet out;
    const auto r = n.normalize(c, out);
    CHECK(!r.ok);
    CHECK(r.error.find("1/3") != std::string::npos);
  }
}

static void testLengthMismatchRejected()
{
  TEST_CASE("★ 长度不匹配必须拒绝（错位会把目标写到别的关节上）");
  {
    auto n = makeNorm();
    RawCommand c;
    c.joint_names = {"left_elbow_pitch", "left_shoulder_pitch"};
    c.position = {1.5};            // 只有 1 个，但关节有 2 个
    c.has_position_field = true;
    c.mode = 0;

    JointTargetSet out;
    const auto r = n.normalize(c, out);
    CHECK(!r.ok);
    // 长度检查在覆盖检查之前，所以这里报的必须是"长度"而不是"覆盖"
    CHECK(r.error.find("长度") != std::string::npos);
  }
}

static void testUnknownJointsPartial()
{
  TEST_CASE("未知关节名：部分未知算警告，全部未知算失败");
  {
    auto n = makeNorm();
    RawCommand c;
    // 覆盖全 3 个 canonical，外加 1 个未知 —— 未知不影响覆盖判定
    c.joint_names = {"left_shoulder_pitch", "left_elbow_pitch",
                     "right_shoulder_pitch", "nonexistent_joint"};
    c.position = {1.0, 2.0, 3.0, 4.0};
    c.has_position_field = true;
    c.mode = 0;

    JointTargetSet out;
    auto r = n.normalize(c, out);
    CHECK(r.ok);                       // 部分未知不失败
    CHECK_EQ(r.matched, 3u);
    CHECK_EQ(r.unknown, 1u);
    CHECK(!r.warnings.empty());

    // 未知关节名本身**不**填充 touched，因此"全未知"必然同时触发覆盖不足；
    // 但 matched==0 的检查在前，报的应是"没有任何关节能匹配"。
    RawCommand c2;
    c2.joint_names = {"bogus_a", "bogus_b"};
    c2.position = {1.0, 2.0};
    c2.has_position_field = true;
    c2.mode = 0;
    JointTargetSet out2;
    const auto r2 = n.normalize(c2, out2);
    CHECK(!r2.ok);
    CHECK(r2.error.find("没有任何关节能匹配") != std::string::npos);
  }
}

static void testNanRejected()
{
  TEST_CASE("★ 非有限值必须拒绝（NaN 编码后是任意定点数 = 失控）");
  {
    auto n = makeNorm();
    RawCommand c = fullPosCmd("left_elbow_pitch",
                              std::numeric_limits<double>::quiet_NaN());
    c.mode = 0;

    JointTargetSet out;
    const auto r = n.normalize(c, out);
    CHECK(!r.ok);
    CHECK(r.error.find("非有限") != std::string::npos);
    CHECK(r.error.find("left_elbow_pitch") != std::string::npos);

    // 无穷大同样拒绝
    RawCommand c2 = fullPosCmd("left_elbow_pitch",
                               std::numeric_limits<double>::infinity());
    c2.mode = 0;
    JointTargetSet out2;
    CHECK(!n.normalize(c2, out2).ok);
  }
}

static void testCspRejectsEffort()
{
  TEST_CASE("★ CSP 下给 effort/kp/kd 必须告警（协议不支持，会被静默忽略）");
  {
    auto n = makeNorm();
    RawCommand c = fullPosCmd("left_elbow_pitch", 0.5);
    c.effort = {0.0, 10.0, 0.0};
    c.kp = {0.0, 50.0, 0.0};
    c.kd = {0.0, 2.0, 0.0};
    c.has_effort_field = true;
    c.has_gain_field = true;
    c.mode = 0;   // CSP

    JointTargetSet out;
    const auto r = n.normalize(c, out);
    CHECK(r.ok);
    // 必须有告警，否则操作员以为力矩生效了
    CHECK(r.warnings.size() >= 2);
    // 且这些字段不得被写入（避免下游误用）
    CHECK(!out.has_effort);
    CHECK(!out.has_gain);
    CHECK_NEAR(out.effort[1], 0.0, 1e-9);
    CHECK_NEAR(out.kp[1], 0.0, 1e-9);
  }

  TEST_CASE("CSP 下 kp/kd 全为 0 时不告警（无可忽略的内容）");
  {
    auto n = makeNorm();
    RawCommand c = fullPosCmd("left_elbow_pitch", 0.5);
    c.kp = {0.0, 0.0, 0.0};
    c.kd = {0.0, 0.0, 0.0};
    c.has_gain_field = true;
    c.mode = 0;

    JointTargetSet out;
    const auto r = n.normalize(c, out);
    CHECK(r.ok);
    CHECK(r.warnings.empty());
  }
}

static void testCspRequiresPosition()
{
  TEST_CASE("★ CSP 必须提供 position（位置是唯一指令入口）");
  {
    auto n = makeNorm();
    RawCommand c;
    c.joint_names = kAll3;
    c.effort = {0.0, 5.0, 0.0};
    c.has_effort_field = true;
    c.mode = 0;   // CSP

    JointTargetSet out;
    const auto r = n.normalize(c, out);
    CHECK(!r.ok);
    CHECK(r.error.find("必须提供 position") != std::string::npos);
  }
}

static void testMitFullCommand()
{
  TEST_CASE("MIT：五个字段全部映射");
  {
    auto n = makeNorm();
    RawCommand c;
    c.joint_names = kAll3;
    c.position = {0.0, 1.0, 0.0};
    c.velocity = {0.0, 0.5, 0.0};
    c.effort = {0.0, 3.0, 0.0};
    c.kp = {0.0, 20.0, 0.0};
    c.kd = {0.0, 2.0, 0.0};
    c.has_position_field = true;
    c.has_velocity_field = true;
    c.has_effort_field = true;
    c.has_gain_field = true;
    c.mode = 1;   // MIT

    JointTargetSet out;
    const auto r = n.normalize(c, out);
    CHECK(r.ok);
    CHECK(out.has_position);
    CHECK(out.has_velocity);
    CHECK(out.has_effort);
    CHECK(out.has_gain);
    CHECK_NEAR(out.position[1], 1.0, 1e-9);
    CHECK_NEAR(out.velocity[1], 0.5, 1e-9);
    CHECK_NEAR(out.effort[1], 3.0, 1e-9);
    CHECK_NEAR(out.kp[1], 20.0, 1e-9);
    CHECK_NEAR(out.kd[1], 2.0, 1e-9);
  }

  TEST_CASE("MIT 纯力矩：只给 effort（零刚度力控）");
  {
    auto n = makeNorm();
    RawCommand c;
    c.joint_names = kAll3;
    c.effort = {0.0, 2.5, 0.0};
    c.has_effort_field = true;
    c.mode = 1;

    JointTargetSet out;
    const auto r = n.normalize(c, out);
    CHECK(r.ok);
    CHECK(out.has_effort);
    CHECK(!out.has_position);   // 未提供 —— 下游不得当成 0 使用
  }

  TEST_CASE("MIT 两个字段都不给 → 拒绝");
  {
    auto n = makeNorm();
    RawCommand c;
    c.joint_names = kAll3;
    c.velocity = {0.0, 1.0, 0.0};
    c.has_velocity_field = true;
    c.mode = 1;

    JointTargetSet out;
    const auto r = n.normalize(c, out);
    CHECK(!r.ok);
    CHECK(r.error.find("至少要提供") != std::string::npos);
  }
}

static void testEmptyJoints()
{
  TEST_CASE("空关节列表 → 拒绝");
  {
    auto n = makeNorm();
    RawCommand c;
    c.mode = 0;
    JointTargetSet out;
    const auto r = n.normalize(c, out);
    CHECK(!r.ok);
    CHECK(r.error.find("未指定任何关节") != std::string::npos);
  }
}

// ---------------------------------------------------------------------------
int main()
{
  std::printf("=== CommandNormalizer 单元测试 ===\n\n");

  testBasicCspCommand();
  testPartialJointsRejected();
  testLengthMismatchRejected();
  testUnknownJointsPartial();
  testNanRejected();
  testCspRejectsEffort();
  testCspRequiresPosition();
  testMitFullCommand();
  testEmptyJoints();

  std::printf("\n=== 结果 ===\n");
  std::printf("断言总数: %d\n", g_checks);
  std::printf("失败数  : %d\n", g_failures);
  if (g_failures == 0) {
    std::printf("状态    : ✅ 全部通过\n");
    return 0;
  }
  std::printf("状态    : ❌ 存在失败\n");
  return 1;
}
