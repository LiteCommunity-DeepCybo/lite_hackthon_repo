// Copyright (c) 2026
// SourceArbiter 单元测试 —— 纯逻辑，无需 ROS、无需 sleep
//
// 这些测试是**安全回归基线**：仲裁器决定了"谁在指挥机器人"，
// 它的每一条不变量都必须被显式验证。

#include <cstdio>
#include <string>
#include <vector>

#include "lite_bridge/source_arbiter.hpp"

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

#define TEST_CASE(name) std::printf("- %s\n", name)

// 构造一个三源仲裁器：teleop(低) / moveit(中) / llm(高，独占)
static SourceArbiter makeThreeSource()
{
  std::vector<SourceSpec> specs;
  specs.push_back({"teleop", 10, false, 500});
  specs.push_back({"moveit", 20, false, 500});
  specs.push_back({"llm", 30, true, 500});
  return SourceArbiter(specs);
}

// ---------------------------------------------------------------------------
static void testInitialState()
{
  TEST_CASE("初始状态：无源、IDLE、不授权任何命令");
  {
    auto a = makeThreeSource();
    CHECK_EQ(a.size(), 3u);
    CHECK(a.state() == MuxState::IDLE);
    CHECK_EQ(a.activeIndex(), -1);
    CHECK(a.activeSource().empty());

    const auto r = a.tick(1000);
    CHECK(r.state == MuxState::IDLE);
    CHECK_EQ(r.active_index, -1);
    CHECK(!r.changed);
    // 不变量 I4：无活跃源时任何命令都不得被转发
    CHECK(!a.allowsCommand("teleop"));
  }
}

static void testSingleSource()
{
  TEST_CASE("单源：收到命令后成为 ACTIVE 并被授权");
  {
    auto a = makeThreeSource();
    CHECK(a.reportCommand("teleop", 1000));
    const auto r = a.tick(1000);
    CHECK(r.state == MuxState::ACTIVE);
    CHECK_EQ(r.active_source, std::string("teleop"));
    CHECK(r.changed);
    CHECK(a.allowsCommand("teleop"));
    // 不变量 I1/I4：其他源不得被授权
    CHECK(!a.allowsCommand("moveit"));
    CHECK(!a.allowsCommand("llm"));
  }
}

static void testUnknownSourceRejected()
{
  TEST_CASE("未知源：reportCommand 返回 false 并计数");
  {
    auto a = makeThreeSource();
    CHECK(!a.reportCommand("bogus", 1000));
    CHECK_EQ(a.lastRejectCount(), 1);
    CHECK(a.lastRejectReason().find("未知数据源") != std::string::npos);

    const auto r = a.tick(1000);
    CHECK(r.state == MuxState::IDLE);   // 未知源不能让自己变活跃
    CHECK_EQ(r.active_index, -1);
  }
}

static void testPriorityArbitration()
{
  TEST_CASE("优先级：无活跃源时选优先级最高的新鲜源");
  {
    auto a = makeThreeSource();
    a.reportCommand("teleop", 1000);   // prio 10
    a.reportCommand("moveit", 1000);   // prio 20
    const auto r = a.tick(1000);
    CHECK_EQ(r.active_source, std::string("moveit"));
  }
}

static void testIncumbentKeepsControl()
{
  TEST_CASE("★ 已活跃源保持控制（低优先级源持续发命令不能抢走）");
  {
    auto a = makeThreeSource();
    a.reportCommand("moveit", 1000);
    CHECK_EQ(a.tick(1000).active_source, std::string("moveit"));

    // teleop（低优先级、非独占）持续发命令 —— 不应抢走控制权
    a.reportCommand("teleop", 1010);
    const auto r = a.tick(1010);
    CHECK_EQ(r.active_source, std::string("moveit"));
    CHECK(!r.changed);
  }
}

static void testExclusivePreemption()
{
  TEST_CASE("★ 独占源抢占（高优先级 + exclusive）");
  {
    auto a = makeThreeSource();
    a.reportCommand("teleop", 1000);
    CHECK_EQ(a.tick(1000).active_source, std::string("teleop"));

    // llm 是 priority 30 + exclusive —— 应抢占
    a.reportCommand("llm", 1010);
    const auto r = a.tick(1010);
    CHECK(r.changed);
    CHECK_EQ(r.active_source, std::string("llm"));
    CHECK(a.allowsCommand("llm"));
    // 不变量 I1：抢占后原活跃源必须立即失去授权
    CHECK(!a.allowsCommand("teleop"));
  }

  TEST_CASE("低优先级独占源不能抢占更高优先级的活跃源");
  {
    std::vector<SourceSpec> specs;
    specs.push_back({"low", 50, true, 500});    // exclusive 但优先级高
    specs.push_back({"high", 10, false, 500});
    auto a = SourceArbiter(specs);

    a.reportCommand("low", 1000);
    CHECK_EQ(a.tick(1000).active_source, std::string("low"));

    // high 优先级更低，即使发命令也不能抢
    a.reportCommand("high", 1010);
    CHECK_EQ(a.tick(1010).active_source, std::string("low"));
  }
}

static void testTimeoutHandover()
{
  TEST_CASE("★ 超时移交：活跃源超时后控制权交给次高优先级");
  {
    auto a = makeThreeSource();
    a.reportCommand("llm", 1000);       // prio 30
    a.reportCommand("moveit", 1000);    // prio 20
    CHECK_EQ(a.tick(1000).active_source, std::string("llm"));

    // llm 超时（timeout 500ms），moveit 持续刷新
    a.reportCommand("moveit", 1600);
    const auto r = a.tick(1600);        // llm 已 600ms 无命令
    CHECK(r.changed);
    CHECK_EQ(r.active_source, std::string("moveit"));
    CHECK(a.allowsCommand("moveit"));
    CHECK(!a.allowsCommand("llm"));
  }

  TEST_CASE("★ 全部超时 → SAFE_HOLD，且不再授权任何源");
  {
    auto a = makeThreeSource();
    a.reportCommand("teleop", 1000);
    CHECK_EQ(a.tick(1000).active_source, std::string("teleop"));

    // 1600ms 时 teleop 已超时（500ms 窗口），无其他源
    const auto r = a.tick(1600);
    CHECK(r.state == MuxState::SAFE_HOLD);
    CHECK_EQ(r.active_index, -1);
    CHECK(r.changed);
    CHECK(!a.allowsCommand("teleop"));   // 不变量 I3：超时即失去授权
  }

  TEST_CASE("边界：恰好等于 timeout 时仍算新鲜（未超时）");
  {
    auto a = makeThreeSource();
    a.reportCommand("teleop", 1000);
    CHECK(a.tick(1000).state == MuxState::ACTIVE);
    // timeout_ms = 500；1500 时 msSince == 500，不 > 500 → 仍新鲜
    CHECK(a.tick(1500).state == MuxState::ACTIVE);
    // 1501 时 501 > 500 → 超时
    CHECK(a.tick(1501).state == MuxState::SAFE_HOLD);
  }
}

static void testManualOverride()
{
  TEST_CASE("★ 手动锁定：只有锁定的源能被授权");
  {
    auto a = makeThreeSource();
    a.reportCommand("llm", 1000);      // 优先级最高
    a.reportCommand("teleop", 1000);
    a.setManualOverride("teleop");

    const auto r = a.tick(1000);
    CHECK_EQ(r.active_source, std::string("teleop"));   // 锁定压过优先级
    CHECK(!a.allowsCommand("llm"));
  }

  TEST_CASE("★ 锁定源超时 → SAFE_HOLD，不自动让给其他源");
  {
    auto a = makeThreeSource();
    a.reportCommand("teleop", 1000);
    a.reportCommand("moveit", 1500);   // moveit 有数据
    a.setManualOverride("teleop");
    CHECK_EQ(a.tick(1000).active_source, std::string("teleop"));

    // teleop 超时；moveit 仍新鲜 —— 但操作员锁定了 teleop，
    // 显式意图不应被自动推翻，故进 SAFE_HOLD 而不是让给 moveit
    a.reportCommand("moveit", 1600);
    const auto r = a.tick(1600);
    CHECK(r.state == MuxState::SAFE_HOLD);
    CHECK_EQ(r.active_index, -1);
    CHECK(!a.allowsCommand("moveit"));
  }

  TEST_CASE("解除锁定后回到自动仲裁");
  {
    auto a = makeThreeSource();
    a.reportCommand("teleop", 1000);
    a.reportCommand("moveit", 1000);
    a.setManualOverride("teleop");
    CHECK_EQ(a.tick(1000).active_source, std::string("teleop"));

    a.setManualOverride("");
    const auto r = a.tick(1000);
    CHECK_EQ(r.active_source, std::string("moveit"));   // 优先级更高
  }

  TEST_CASE("锁定不存在的源 → SAFE_HOLD，不静默忽略");
  {
    auto a = makeThreeSource();
    a.reportCommand("moveit", 1000);
    a.setManualOverride("nonexistent");
    const auto r = a.tick(1000);
    CHECK(r.state == MuxState::SAFE_HOLD);
    CHECK_EQ(r.active_index, -1);
  }
}

static void testFault()
{
  TEST_CASE("★ 故障：冻结所有源，需显式清除");
  {
    auto a = makeThreeSource();
    a.reportCommand("teleop", 1000);
    CHECK_EQ(a.tick(1000).active_source, std::string("teleop"));

    a.setFault("驱动报故障");
    const auto r = a.tick(1010);
    CHECK(r.state == MuxState::FAULT);
    CHECK_EQ(r.active_index, -1);
    CHECK(!a.allowsCommand("teleop"));

    // 故障期间即使持续收到命令也不恢复
    a.reportCommand("teleop", 1020);
    CHECK(a.tick(1020).state == MuxState::FAULT);

    // 显式清除后恢复仲裁
    a.clearFault();
    const auto r2 = a.tick(1030);
    CHECK(r2.state != MuxState::FAULT);
    CHECK_EQ(r2.active_source, std::string("teleop"));
  }
}

static void testInvariantAtMostOneActive()
{
  TEST_CASE("★ 不变量 I1：任意 tick 后至多一个 ACTIVE");
  {
    auto a = makeThreeSource();
    // 三个源同时发命令
    a.reportCommand("teleop", 1000);
    a.reportCommand("moveit", 1000);
    a.reportCommand("llm", 1000);
    a.tick(1000);

    int active = 0;
    for (const auto & rt : a.sources()) {
      if (rt.state == SourceState::ACTIVE) { ++active; }
    }
    CHECK_EQ(active, 1);
  }

  TEST_CASE("★ 不变量 I1：连续多 tick 保持唯一 ACTIVE");
  {
    auto a = makeThreeSource();
    for (std::int64_t t = 0; t < 2000; t += 10) {
      a.reportCommand("teleop", t);
      a.reportCommand("moveit", t);
      a.tick(t);
      int active = 0;
      for (const auto & rt : a.sources()) {
        if (rt.state == SourceState::ACTIVE) { ++active; }
      }
      if (active != 1) {
        ++g_checks;
        ++g_failures;
        std::printf("  [FAIL] t=%ld 时 ACTIVE 数 = %d（应为 1）\n",
                    static_cast<long>(t), active);
        break;
      }
    }
    ++g_checks;   // 循环正常走完
  }
}

static void testDeterminism()
{
  TEST_CASE("★ 确定性：同优先级同时到达时按注册顺序（不抖动）");
  {
    std::vector<SourceSpec> specs;
    specs.push_back({"a", 10, false, 500});
    specs.push_back({"b", 10, false, 500});   // 同优先级
    auto ar = SourceArbiter(specs);

    ar.reportCommand("a", 1000);
    ar.reportCommand("b", 1000);
    const auto r1 = ar.tick(1000);
    CHECK_EQ(r1.active_source, std::string("a"));   // 先注册者胜

    // 反复 tick 不应抖动
    for (int i = 0; i < 10; ++i) {
      ar.reportCommand("a", 1000 + i);
      ar.reportCommand("b", 1000 + i);
      const auto r = ar.tick(1000 + i);
      CHECK_EQ(r.active_source, std::string("a"));
    }
  }
}

static void testCounters()
{
  TEST_CASE("计数：accepted / rejected 如实累计");
  {
    auto a = makeThreeSource();
    a.reportCommand("teleop", 1000);
    a.tick(1000);
    // 一次 tick 授予 teleop → accepted +1
    CHECK_EQ(a.sources()[0].accepted, 1u);

    a.tick(1010);   // 保持活跃 → accepted 再 +1
    CHECK_EQ(a.sources()[0].accepted, 2u);

    CHECK(!a.reportCommand("bogus", 1010));
    CHECK_EQ(a.lastRejectCount(), 1);
  }
}

// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
// 干预模式：Lock / Handover / Preempt（本次新增）
//
// ⚠️ 为什么这组测试重要：HANDOVER 与 LOCK 只差"源失效时怎么办"，
//    在代码里就一个分支。而这个差别决定"操作员松手后机械臂是软掉还是
//    自动交还给上一层"—— 弄反了是安全事故。
// ---------------------------------------------------------------------------
static void testOverrideModes()
{
  TEST_CASE("HANDOVER：源新鲜时持有控制权（压过更高优先级独占源）");
  {
    auto a = makeThreeSource();
    a.reportCommand("teleop", 0);
    auto r = a.tick(0);
    CHECK_EQ(r.active_source, std::string("teleop"));

    a.setOverride("teleop", OverrideMode::Handover);
    r = a.tick(0);
    CHECK_EQ(r.active_source, std::string("teleop"));
    CHECK_EQ(std::string(overrideModeName(a.overrideMode())), std::string("HANDOVER"));

    // ⚠️ 即使 llm（优先级 30 + 独占）在抢，干预期间也不换人
    a.reportCommand("llm", 0);
    r = a.tick(0);
    CHECK_EQ(r.active_source, std::string("teleop"));
  }

  TEST_CASE("HANDOVER：源超时 → 回自动仲裁，而不是 SAFE_HOLD");
  {
    auto a = makeThreeSource();
    a.reportCommand("teleop", 0);
    a.tick(0);
    a.setOverride("teleop", OverrideMode::Handover);

    a.reportCommand("moveit", 100);          // moveit 一直在发
    auto r = a.tick(600);                    // teleop 超时（timeout=500）

    CHECK_EQ(a.manualOverride(), std::string(""));      // 干预已放弃
    CHECK_EQ(std::string(muxStateName(r.state)), std::string("ACTIVE"));
    CHECK_EQ(r.active_source, std::string("moveit"));   // ★ 自动还给了 moveit
  }

  TEST_CASE("LOCK：源超时 → SAFE_HOLD（不让给别人）");
  {
    auto a = makeThreeSource();
    a.reportCommand("teleop", 0);
    a.tick(0);
    a.setOverride("teleop", OverrideMode::Lock);

    a.reportCommand("moveit", 100);          // 它在发，但锁着不给
    auto r = a.tick(600);

    CHECK_EQ(std::string(muxStateName(r.state)), std::string("SAFE_HOLD"));
    CHECK_EQ(r.active_source, std::string(""));
    CHECK_EQ(a.manualOverride(), std::string("teleop"));  // 锁还在
  }

  TEST_CASE("PREEMPT：窗口内像 LOCK，到期后自动解除");
  {
    auto a = makeThreeSource();
    a.reportCommand("teleop", 0);
    a.tick(0);
    a.setOverride("teleop", OverrideMode::Lock, /*until_ms=*/1000);
    CHECK_EQ(a.overrideUntilMs(), static_cast<std::int64_t>(1000));

    a.reportCommand("teleop", 500);
    auto r = a.tick(500);
    CHECK_EQ(r.active_source, std::string("teleop"));    // 窗口内
    CHECK_EQ(std::string(overrideModeName(a.overrideMode())), std::string("LOCK"));

    a.reportCommand("moveit", 1050);
    r = a.tick(1050);                                    // now >= until → 解除
    CHECK_EQ(std::string(overrideModeName(a.overrideMode())), std::string("NONE"));
    CHECK_EQ(a.manualOverride(), std::string(""));
    CHECK_EQ(r.active_source, std::string("moveit"));
  }

  TEST_CASE("clearOverride：解锁后不优待现任者（更高优先级能抢回）");
  {
    auto a = makeThreeSource();
    a.reportCommand("teleop", 0);
    a.tick(0);
    CHECK_EQ(a.activeSource(), std::string("teleop"));

    a.setOverride("teleop", OverrideMode::Lock);
    a.reportCommand("moveit", 0);
    a.tick(0);
    CHECK_EQ(a.activeSource(), std::string("teleop"));   // 锁着

    a.clearOverride();
    auto r = a.tick(0);
    CHECK_EQ(r.active_source, std::string("moveit"));    // ★ 抢回来了
  }

  TEST_CASE("setManualOverride 兼容：等价于 LOCK / AUTO");
  {
    auto a = makeThreeSource();
    a.reportCommand("teleop", 0);
    a.tick(0);
    a.setManualOverride("teleop");
    CHECK_EQ(std::string(overrideModeName(a.overrideMode())), std::string("LOCK"));
    CHECK(a.hasOverride());
    a.setManualOverride("");
    CHECK_EQ(std::string(overrideModeName(a.overrideMode())), std::string("NONE"));
    CHECK(!a.hasOverride());
  }

  TEST_CASE("HANDOVER：目标源从未发过命令 → 立刻回退（不 SAFE_HOLD）");
  {
    auto a = makeThreeSource();
    a.reportCommand("moveit", 0);
    a.tick(0);
    a.setOverride("teleop", OverrideMode::Handover);   // teleop 从未发过
    auto r = a.tick(0);
    CHECK_EQ(std::string(muxStateName(r.state)), std::string("ACTIVE"));
    CHECK_EQ(r.active_source, std::string("moveit"));  // ★ 回到 moveit
    CHECK(!a.hasOverride());
  }
}

int main()
{
  std::printf("=== SourceArbiter 单元测试 ===\n\n");

  testInitialState();
  testSingleSource();
  testUnknownSourceRejected();
  testPriorityArbitration();
  testIncumbentKeepsControl();
  testExclusivePreemption();
  testTimeoutHandover();
  testManualOverride();
  testOverrideModes();
  testFault();
  testInvariantAtMostOneActive();
  testDeterminism();
  testCounters();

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
