// Copyright (c) 2026
// mode_table 单元测试 —— 模式表与迁移守卫
//
// ===========================================================================
// 为什么这组测试重要
// ===========================================================================
//
// 迁移规则出错的表现是"机械臂意外动了"。现行两条规则：
//
//   1. **跨协议一律拒绝** —— MIT 与 CSP 是协议级差异（MIT 帧 ↔ 写 loc_ref），
//      换协议要停机重走进入序列，不能靠运行期切控制器糊过去。
//   2. **组内自由切换** —— MIT 组 0/1/2 任意互切，CSP 组 5/6/7 任意互切。
//      旧的"TRACKING 只能从 HOLD 进"限制已按需求移除。
//
// 这两条都必须被测试守住。
//
// ⚠️ 本文件从 `lite_controller/test/test_mode_transitions.cpp` **迁移**而来
//    （mode_manager 已被 lite_bridge 吸收）。除命名空间与头文件外，断言语义
//    逐条保留 —— 它是"吸收"这个动作的安全保证。另新增协议轴（本次引入）。
//
// 不依赖 ROS（与 test_source_arbiter / test_command_normalizer 同风格）。
#include <cstdint>
#include <cstdio>
#include <string>

#include "lite_bridge/mode_table.hpp"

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

#define CHECK_EQ_STR(a, b) do { \
    ++g_checks; \
    const std::string _a = (a); const std::string _b = (b); \
    if (_a != _b) { \
      ++g_failures; \
      std::printf("  [FAIL] %s:%d  \"%s\" != \"%s\"\n", \
                  __FILE__, __LINE__, _a.c_str(), _b.c_str()); \
    } \
} while (0)

#define CHECK_STREQ(a, b) do { \
    ++g_checks; \
    const std::string _a = (a); const std::string _b = (b); \
    if (_a != _b) { \
      ++g_failures; \
      std::printf("  [FAIL] %s:%d  \"%s\" != \"%s\"\n", \
                  __FILE__, __LINE__, _a.c_str(), _b.c_str()); \
    } \
} while (0)

namespace
{
// 全部 6 个模式（不含预留的 8）。
constexpr Mode kAll[] = {
  Mode::ZeroTorque, Mode::Hold, Mode::Tracking,
  Mode::CspMonitor, Mode::CspHold, Mode::CspTracking,
};
}  // namespace

// ---------------------------------------------------------------------------
// 模式元数据
// ---------------------------------------------------------------------------

static void test_meta()
{
  // 取值必须与 SetMode.srv 的常量一致
  CHECK(static_cast<std::uint8_t>(Mode::ZeroTorque) == 0);
  CHECK(static_cast<std::uint8_t>(Mode::Hold) == 1);
  CHECK(static_cast<std::uint8_t>(Mode::Tracking) == 2);
  CHECK(static_cast<std::uint8_t>(Mode::CspMonitor) == 5);
  CHECK(static_cast<std::uint8_t>(Mode::CspHold) == 6);
  CHECK(static_cast<std::uint8_t>(Mode::CspTracking) == 7);

  CHECK_STREQ(modeName(Mode::ZeroTorque), "ZERO_TORQUE");
  CHECK_STREQ(modeName(Mode::Hold), "HOLD");
  CHECK_STREQ(modeName(Mode::Tracking), "TRACKING");
  CHECK_STREQ(modeName(Mode::CspMonitor), "CSP_MONITOR");
  CHECK_STREQ(modeName(Mode::CspHold), "CSP_HOLD");
  CHECK_STREQ(modeName(Mode::CspTracking), "CSP_TRACKING");

  // ⚠️ 控制器名必须与 lite_bringup/config/controllers_{mit,csp}.yaml
  //    及 lite_controller_plugin.xml 一致 —— 不一致会让 switch_controller
  //    因"控制器未加载"而失败。
  CHECK_STREQ(modeControllerName(Mode::ZeroTorque), "zero_torque_controller");
  CHECK_STREQ(modeControllerName(Mode::Hold), "hold_controller");
  CHECK_STREQ(modeControllerName(Mode::Tracking), "tracking_controller");
  CHECK_STREQ(modeControllerName(Mode::CspMonitor), "csp_monitor_controller");
  CHECK_STREQ(modeControllerName(Mode::CspHold), "csp_hold_controller");
  CHECK_STREQ(modeControllerName(Mode::CspTracking), "csp_tracking_controller");

  // 每个模式都要有非空描述（get_status 会展示它）
  for (auto m : kAll) {
    CHECK(std::string(modeDesc(m)).size() > 0);
  }

  // 组归属
  CHECK(modeGroup(Mode::ZeroTorque) == ModeGroup::Mit);
  CHECK(modeGroup(Mode::Hold) == ModeGroup::Mit);
  CHECK(modeGroup(Mode::Tracking) == ModeGroup::Mit);
  CHECK(modeGroup(Mode::CspMonitor) == ModeGroup::Csp);
  CHECK(modeGroup(Mode::CspHold) == ModeGroup::Csp);
  CHECK(modeGroup(Mode::CspTracking) == ModeGroup::Csp);
  CHECK_STREQ(modeGroupName(Mode::ZeroTorque), "mit");
  CHECK_STREQ(modeGroupName(Mode::CspMonitor), "csp");
  CHECK_STREQ(modeGroupNameOf(ModeGroup::Mit), "mit");
  CHECK_STREQ(modeGroupNameOf(ModeGroup::Csp), "csp");
}

// ---------------------------------------------------------------------------
// 协议轴（本次引入）
// ---------------------------------------------------------------------------

static void test_protocol_axis()
{
  CHECK_STREQ(protocolName(Protocol::Mit), "mit");
  CHECK_STREQ(protocolName(Protocol::Csp), "csp");

  CHECK(protocolGroup(Protocol::Mit) == ModeGroup::Mit);
  CHECK(protocolGroup(Protocol::Csp) == ModeGroup::Csp);
  CHECK(groupProtocol(ModeGroup::Mit) == Protocol::Mit);
  CHECK(groupProtocol(ModeGroup::Csp) == Protocol::Csp);
  // 往返一致
  CHECK(protocolGroup(groupProtocol(ModeGroup::Csp)) == ModeGroup::Csp);

  // ⚠️ 自相矛盾的请求必须被识别（protocol=csp 配 mode=2 等）
  CHECK(modeBelongsTo(Protocol::Mit, Mode::ZeroTorque));
  CHECK(modeBelongsTo(Protocol::Mit, Mode::Tracking));
  CHECK(!modeBelongsTo(Protocol::Mit, Mode::CspMonitor));
  CHECK(modeBelongsTo(Protocol::Csp, Mode::CspHold));
  CHECK(!modeBelongsTo(Protocol::Csp, Mode::Tracking));

  // 穷举：每个模式恰好属于一个组
  for (auto m : kAll) {
    const bool mit_ok = modeBelongsTo(Protocol::Mit, m);
    const bool csp_ok = modeBelongsTo(Protocol::Csp, m);
    CHECK(mit_ok != csp_ok);
  }

  // standby / 降级的落点。MIT 从 ZeroTorque 改为 Hold（纯阻尼限速下沉），
  // 因为"自由落体"在降级场景下比"限速下沉"更危险。
  CHECK(safeModeOf(ModeGroup::Csp) == Mode::CspMonitor);
  CHECK(safeModeOf(ModeGroup::Mit) == Mode::Hold);
  // 安全档必须是"组内任何时候都能进"
  for (auto m : kAll) {
    CHECK(canTransition(m, safeModeOf(modeGroup(m))));
  }

  // Y-A：跨协议被拒时要如实告知怎么重启
  // 只给 control_mode 即可（controller:= 留空自动跟随）
  CHECK_STREQ(requiredLaunchArgs(Protocol::Csp), "control_mode:=csp");
  CHECK_STREQ(requiredLaunchArgs(Protocol::Mit), "control_mode:=mit");

  // 只有 TRACKING 接受上层指令
  for (auto m : kAll) {
    const bool expect = (m == Mode::Tracking || m == Mode::CspTracking);
    CHECK(modeAcceptsCommands(m) == expect);
  }

  // 模式号合法性
  for (std::uint8_t raw = 0; raw <= 9; ++raw) {
    const bool expect = (raw == 0 || raw == 1 || raw == 2 ||
      raw == 5 || raw == 6 || raw == 7);
    CHECK(isValidMode(raw) == expect);
  }
  CHECK(!isValidMode(8));     // 预留，必须判非法
  CHECK(!isValidMode(3));
  CHECK(!isValidMode(4));
  CHECK(!isValidMode(255));

  Mode out = Mode::ZeroTorque;
  CHECK(modeFromNumber(7, out));
  CHECK(out == Mode::CspTracking);
  CHECK(!modeFromNumber(8, out));
}

// ---------------------------------------------------------------------------
// ⚠️⚠️ 跨组：一律拒绝
// ---------------------------------------------------------------------------

static void test_cross_group()
{
  for (auto from : kAll) {
    for (auto to : kAll) {
      if (modeGroup(from) == modeGroup(to)) {continue;}
      CHECK(!canTransition(from, to));
    }
  }

  // ⚠️ 特别钉住："切到安全模式"也不能跨组。
  //    CSP_MONITOR 在组内是安全方向，但从 MIT 组切过去仍是协议级切换 ——
  //    必须拒绝，否则 MIT 控制器与 CSP 监视器会混用同一批接口。
  CHECK(!canTransition(Mode::ZeroTorque, Mode::CspMonitor));
  CHECK(!canTransition(Mode::Hold, Mode::CspMonitor));
  CHECK(!canTransition(Mode::Tracking, Mode::CspMonitor));
  CHECK(!canTransition(Mode::CspMonitor, Mode::ZeroTorque));
  CHECK(!canTransition(Mode::CspHold, Mode::Hold));
}

// ---------------------------------------------------------------------------
// 组内切换（自由）
// ---------------------------------------------------------------------------

static void test_intra_group()
{
  // 现行策略：**组内自由切换**。穷举 3×3，MIT 组内全部允许。
  for (auto from : {Mode::ZeroTorque, Mode::Hold, Mode::Tracking}) {
    for (auto to : {Mode::ZeroTorque, Mode::Hold, Mode::Tracking}) {
      CHECK(canTransition(from, to));
    }
  }
  // ⚠️ 特别钉住：松劲态可直接切跟踪（不再要求先经 HOLD）。
  CHECK(canTransition(Mode::ZeroTorque, Mode::Tracking));
  CHECK(canTransition(Mode::Tracking, Mode::ZeroTorque));

  // CSP 组同构：5/6/7 任意互切。
  for (auto from : {Mode::CspMonitor, Mode::CspHold, Mode::CspTracking}) {
    for (auto to : {Mode::CspMonitor, Mode::CspHold, Mode::CspTracking}) {
      CHECK(canTransition(from, to));
    }
  }
  CHECK(canTransition(Mode::CspMonitor, Mode::CspTracking));
  CHECK(canTransition(Mode::CspTracking, Mode::CspMonitor));

  // 自迁移恒允许
  for (auto m : kAll) {
    CHECK(canTransition(m, m));
  }
}

// ---------------------------------------------------------------------------
// 全组合穷举 —— 把矩阵钉死
// ---------------------------------------------------------------------------

static void test_exhaustive()
{
  //            to:  ZERO  HOLD  TRACK | CSPMON CSPHOLD CSPTRK
  //  from ZERO       T     T     T    |   F      F       F
  //  from HOLD       T     T     T    |   F      F       F
  //  from TRACK      T     T     T    |   F      F       F
  //  from CSPMON     F     F     F    |   T      T       T
  //  from CSPHOLD    F     F     F    |   T      T       T
  //  from CSPTRK     F     F     F    |   T      T       T
  struct Case
  {
    Mode from;
    Mode to;
    bool expected;
  };
  const Case cases[] = {
    // MIT 组内部：全部允许（组内自由切换）
    {Mode::ZeroTorque, Mode::ZeroTorque, true},
    {Mode::ZeroTorque, Mode::Hold, true},
    {Mode::ZeroTorque, Mode::Tracking, true},
    {Mode::Hold, Mode::ZeroTorque, true},
    {Mode::Hold, Mode::Hold, true},
    {Mode::Hold, Mode::Tracking, true},
    {Mode::Tracking, Mode::ZeroTorque, true},
    {Mode::Tracking, Mode::Hold, true},
    {Mode::Tracking, Mode::Tracking, true},
    // CSP 组内部：全部允许（组内自由切换）
    {Mode::CspMonitor, Mode::CspMonitor, true},
    {Mode::CspMonitor, Mode::CspHold, true},
    {Mode::CspMonitor, Mode::CspTracking, true},
    {Mode::CspHold, Mode::CspMonitor, true},
    {Mode::CspHold, Mode::CspHold, true},
    {Mode::CspHold, Mode::CspTracking, true},
    {Mode::CspTracking, Mode::CspMonitor, true},
    {Mode::CspTracking, Mode::CspHold, true},
    {Mode::CspTracking, Mode::CspTracking, true},
    // 跨组：全 false（代表；完整组合由 test_cross_group 覆盖）
    {Mode::ZeroTorque, Mode::CspMonitor, false},
    {Mode::ZeroTorque, Mode::CspHold, false},
    {Mode::ZeroTorque, Mode::CspTracking, false},
    {Mode::Tracking, Mode::CspTracking, false},
    {Mode::CspMonitor, Mode::ZeroTorque, false},
    {Mode::CspMonitor, Mode::Tracking, false},
    {Mode::CspTracking, Mode::Hold, false},
  };

  for (const auto & c : cases) {
    ++g_checks;
    if (canTransition(c.from, c.to) != c.expected) {
      ++g_failures;
      std::printf("  [FAIL] %s → %s 期望 %s\n",
        modeName(c.from), modeName(c.to), c.expected ? "允许" : "拒绝");
    }
  }
}

int main()
{
  test_meta();
  test_protocol_axis();
  test_cross_group();
  test_intra_group();
  test_exhaustive();

  std::printf("\n%d 项检查，%d 项失败\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
