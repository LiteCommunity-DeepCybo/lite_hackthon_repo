// Copyright (c) 2026
// SourceArbiter —— 多数据源仲裁器（纯逻辑，不依赖 ROS/时间）
//
// ===========================================================================
// 为什么需要它
// ===========================================================================
//
// 上游有多个数据源都要控制同一台机器人：遥操作、MoveIt、大模型、回放。
// 若它们各自直接写电机目标，会出现**两个源同时写同一关节**的情况 ——
// 这是这类系统最危险的状态（目标互相打架，电机在两套意图之间抖振），
// 而且事后无法回答"刚才是谁让它动的"。
//
// 本类把"当前听谁的"收敛成一个**唯一**的决策点：
//
//   所有源 → [仲裁器] → 唯一活跃源 → 状态机 → 驱动 → 电机
//
// 核心不变量（必须始终成立）：
//   I1. 任一时刻**至多一个**源处于 ACTIVE —— 杜绝目标打架。
//   I2. 降级（放弃控制）总是允许；升级（取得控制）需要显式授权。
//   I3. 活跃源超时必须自动让出 —— 防止源崩溃后机器人停在最后目标上。
//   I4. 未授权源的命令被**丢弃并计数**，绝不静默转发。
//
// ===========================================================================
// 为什么是纯逻辑类（不碰 ROS、不取时间）
// ===========================================================================
//
// 仲裁是安全关键逻辑，必须能**穷举测试**。若它内部调用
// rclcpp::Clock::now()，测试就得靠 sleep 来制造超时，既慢又不稳定。
// 因此本类所有时间都是**调用方传入的毫秒时间戳**（单调时钟），
// ROS 节点只是把它和 rclcpp 接起来。见 test/test_source_arbiter.cpp。

#ifndef LITE_MOTION_MUX__SOURCE_ARBITER_HPP_
#define LITE_MOTION_MUX__SOURCE_ARBITER_HPP_

#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

namespace lite_bridge
{

/// 单个数据源的仲裁状态。
enum class SourceState : std::uint8_t
{
  IDLE = 0,        ///< 尚未收到过命令，或在超时窗口外
  ACTIVE = 1,      ///< 当前被授权，其命令会被转发
  SUSPENDED = 2,   ///< 被更高优先级的源抢占
  TIMEOUT = 3,     ///< 曾是 ACTIVE，但超时未再收到命令
};

inline const char * sourceStateName(SourceState s)
{
  switch (s) {
    case SourceState::IDLE: return "IDLE";
    case SourceState::ACTIVE: return "ACTIVE";
    case SourceState::SUSPENDED: return "SUSPENDED";
    case SourceState::TIMEOUT: return "TIMEOUT";
  }
  return "UNKNOWN";
}

/// 仲裁器的整体状态。
enum class MuxState : std::uint8_t
{
  IDLE = 0,        ///< 无任何源在发命令
  ACTIVE = 1,      ///< 有唯一活跃源
  PREEMPTING = 2,  ///< 正在切换源/协议
  SAFE_HOLD = 3,   ///< 活跃源超时，进入安全保持
  FAULT = 4,       ///< 驱动报故障或内部错误
};

inline const char * muxStateName(MuxState s)
{
  switch (s) {
    case MuxState::IDLE: return "IDLE";
    case MuxState::ACTIVE: return "ACTIVE";
    case MuxState::PREEMPTING: return "PREEMPTING";
    case MuxState::SAFE_HOLD: return "SAFE_HOLD";
    case MuxState::FAULT: return "FAULT";
  }
  return "UNKNOWN";
}

/// 操作员对控制权的**干预方式**（决定"受干预的源失效时怎么办"）。
///
///   None     自动仲裁（无干预）
///   Lock     **硬锁**：受干预的源超时/无数据 → SAFE_HOLD（不让给别人）。
///            语义是"我说了算，它不行就停"—— 操作员显式指定的意图
///            不应被自动推翻。
///   Handover **移交**：受干预的源超时/无数据 → **放弃干预，回自动仲裁**。
///            语义是"先让它试试，它不行就按老规矩来"。
///
/// ⚠️ 为什么必须区分这两者：只有 Lock 时，"让 teleop 接管一下"就变成了
///    "操作员一松手机械臂就进 SAFE_HOLD（软掉）"—— 而那通常不是他要的。
///    他要的是"teleop 一动就归 teleop，一停就还给 moveit"。
enum class OverrideMode : std::uint8_t
{
  None = 0,
  Lock = 1,
  Handover = 2,
};

inline const char * overrideModeName(OverrideMode m)
{
  switch (m) {
    case OverrideMode::None:     return "NONE";
    case OverrideMode::Lock:     return "LOCK";
    case OverrideMode::Handover: return "HANDOVER";
  }
  return "UNKNOWN";
}

/// 源注册描述。由启动配置（YAML / 参数）填充。
struct SourceSpec
{
  std::string name;              ///< 源标识，必须与 MotionCommand.source 一致
  std::uint8_t priority{0};      ///< 数值大者优先
  bool exclusive{false};         ///< 抢占后是否独占（true = 其他源一律静默）
  std::int64_t timeout_ms{500};  ///< 多久无命令算失活
};

/// 一个源的运行时状态。
struct SourceRuntime
{
  SourceSpec spec;
  SourceState state{SourceState::IDLE};
  std::int64_t last_cmd_ms{-1};   ///< 上次收到命令的单调毫秒；-1 = 从未
  std::uint64_t accepted{0};      ///< 累计被接受的命令数
  std::uint64_t rejected{0};      ///< 累计被丢弃的命令数

  /// 距上次命令的毫秒数；从未收到返回 -1
  std::int64_t msSince(std::int64_t now_ms) const
  {
    if (last_cmd_ms < 0) { return -1; }
    return now_ms - last_cmd_ms;
  }

  bool timedOut(std::int64_t now_ms) const
  {
    if (last_cmd_ms < 0) { return false; }   // 从未收到 → 不算超时（是 IDLE）
    return msSince(now_ms) > spec.timeout_ms;
  }
};

/// 一次 tick 的仲裁结果 —— 调用方据此决定是否转发命令。
struct ArbitrationResult
{
  MuxState state{MuxState::IDLE};
  int active_index{-1};      ///< 活跃源下标；-1 = 无
  std::string active_source;
  bool changed{false};       ///< 本次 tick 是否发生了控制权变更
  std::string reason;        ///< 变更/拒绝原因（人类可读）
};

/// 多源仲裁器。
///
/// 用法（每个控制周期调一次）：
///   arbiter.reportCommand("teleop", now_ms);      // 收到命令时
///   auto r = arbiter.tick(now_ms);                // 每周期
///   if (r.active_source == cmd.source) { 转发; }  // 只有活跃源能转发
class SourceArbiter
{
public:
  explicit SourceArbiter(std::vector<SourceSpec> sources)
  {
    for (const auto & s : sources) {
      runtime_.push_back(SourceRuntime{s, SourceState::IDLE, -1, 0, 0});
    }
  }

  /// 注册的源数量
  std::size_t size() const { return runtime_.size(); }

  const std::vector<SourceRuntime> & sources() const { return runtime_; }

  MuxState state() const { return state_; }

  std::string activeSource() const
  {
    if (active_index_ < 0) { return std::string(); }
    return runtime_[static_cast<std::size_t>(active_index_)].spec.name;
  }

  int activeIndex() const { return active_index_; }

  std::int64_t lastRejectCount() const { return rejected_total_; }
  const std::string & lastRejectReason() const { return last_reject_reason_; }

  /// 按名字查下标；不存在返回 -1
  int indexOf(const std::string & name) const
  {
    for (std::size_t i = 0; i < runtime_.size(); ++i) {
      if (runtime_[i].spec.name == name) { return static_cast<int>(i); }
    }
    return -1;
  }

  /// 兼容入口：等价于 `setOverride(name, Lock)`（空串 = 解除）。
  ///
  /// 新代码请用 `setOverride()` —— 它多一个 Handover 模式与到期时间。
  void setManualOverride(const std::string & name)
  {
    setOverride(name, name.empty() ? OverrideMode::None : OverrideMode::Lock, -1);
  }

  /// 设置/解除手动干预（`/lite_bridge/set_source` 的落点）。
  ///
  ///   name 为空 或 mode==None → 解除干预，回自动仲裁
  ///   mode == Lock            → 硬锁：源失效 → SAFE_HOLD
  ///   mode == Handover        → 移交：源失效 → 回自动仲裁
  ///   until_ms >= 0           → 到期（now_ms >= until_ms）自动解除（Preempt）
  ///
  /// ⚠️ 无论哪种模式，**本次 tick 一旦生效就不会中途换人**：
  ///    受干预的源只要新鲜就一直持有控制权，不受优先级影响。
  void setOverride(const std::string & name, OverrideMode mode,
    std::int64_t until_ms = -1)
  {
    if (name.empty() || mode == OverrideMode::None) {
      clearOverride();
      return;
    }
    manual_override_ = name;
    override_mode_ = mode;
    override_until_ms_ = until_ms;
  }

  void clearOverride()
  {
    const bool was = (override_mode_ != OverrideMode::None) ||
      !manual_override_.empty();
    manual_override_.clear();
    override_mode_ = OverrideMode::None;
    override_until_ms_ = -1;
    // ⚠️ 解除干预时必须放弃"现任者保持控制"的优待。
    //
    //    否则会出现：操作员锁定低优先级的 teleop → 再解锁 →
    //    teleop 因为"已经是现任"而继续霸占控制权，moveit（更高优先级）
    //    反而抢不回来。这违背"解除 = 回到自动仲裁"的语义。
    //
    //    置位让下一次 tick() 重新走完整的优先级仲裁。
    if (was) {force_rearbitrate_ = true;}
  }

  const std::string & manualOverride() const { return manual_override_; }

  OverrideMode overrideMode() const { return override_mode_; }

  /// 干预的到期时刻（单调 ms）；-1 = 不限时。
  std::int64_t overrideUntilMs() const { return override_until_ms_; }

  /// 是否处于"受干预"状态（Lock / Handover 且指定了源）。
  bool hasOverride() const
  {
    return override_mode_ != OverrideMode::None && !manual_override_.empty();
  }

  /// 收到一条命令。**不做授权判断**，只记录时间戳与计数。
  ///
  /// 授权判断在 tick()/允许转发() 里做 —— 因为"这条命令是否合法"取决于
  /// 当前活跃源，而那要等 tick 算完。调用方拿到 ArbitrationResult 后，
  /// 用 allowsCommand() 复核再决定是否转发。
  ///
  /// @return true = 源名已注册（命令被记账）；false = 未知源（丢弃并计数）
  bool reportCommand(const std::string & source, std::int64_t now_ms)
  {
    const int idx = indexOf(source);
    if (idx < 0) {
      ++rejected_total_;
      last_reject_reason_ = "未知数据源 '" + source + "'，命令被丢弃";
      return false;
    }
    auto & rt = runtime_[static_cast<std::size_t>(idx)];
    rt.last_cmd_ms = now_ms;
    return true;
  }

  /// 本条命令是否允许被转发。
  ///
  /// ⚠️ 必须在 tick() **之后**调用，或至少保证 active_index_ 是最新的。
  ///    这是不变量 I4 的落点：非活跃源的命令绝不转发。
  bool allowsCommand(const std::string & source) const
  {
    if (active_index_ < 0) { return false; }
    return runtime_[static_cast<std::size_t>(active_index_)].spec.name == source;
  }

  /// 记录一次"命令虽被授权但转发失败"（如驱动拒绝），用于诊断。
  void noteRejected(const std::string & reason)
  {
    ++rejected_total_;
    last_reject_reason_ = reason;
  }

  /// 标记驱动/仲裁器故障 —— 直接进入 FAULT，冻结所有源。
  void setFault(const std::string & reason)
  {
    state_ = MuxState::FAULT;
    for (auto & rt : runtime_) {
      if (rt.state == SourceState::ACTIVE) { rt.state = SourceState::SUSPENDED; }
    }
    active_index_ = -1;
    ++rejected_total_;
    last_reject_reason_ = reason;
  }

  /// 清除故障，回到 IDLE（需操作员显式调用）。
  void clearFault()
  {
    if (state_ == MuxState::FAULT) {
      state_ = MuxState::IDLE;
      last_reject_reason_.clear();
    }
  }

  /// 每个控制周期调用一次：重算控制权。
  ///
  /// 规则（按顺序）：
  ///   0) FAULT → 不授权任何源（需 clearFault）
  ///   1) 手动锁定 → 只有锁定的源能被授权；它超时则进 SAFE_HOLD
  ///   2) 当前活跃源仍新鲜 → 保持（除非有**更高优先级且独占**的源在抢）
  ///   3) 否则选"新鲜源中优先级最高"的那个
  ///   4) 没有新鲜源 → SAFE_HOLD（若曾有活跃源）或 IDLE
  ArbitrationResult tick(std::int64_t now_ms)
  {
    ArbitrationResult res;
    const std::string prev_source = activeSource();
    const int prev_index = active_index_;

    if (state_ == MuxState::FAULT) {
      res.state = MuxState::FAULT;
      res.active_index = -1;
      res.changed = (prev_index >= 0);
      res.reason = last_reject_reason_;
      return res;
    }

    // 先刷新各源的超时状态（用于诊断与实际授权判断）
    for (auto & rt : runtime_) {
      if (rt.state == SourceState::ACTIVE && rt.timedOut(now_ms)) {
        rt.state = SourceState::TIMEOUT;
      }
    }

    int chosen = -1;

    // ===== 手动干预：Lock / Handover / 到期前的 Preempt =====

    // Preempt 到期 → 自动解除，回自动仲裁。
    // ⚠️ 判据是"now >= until"，而不是"距上次命令多久" ——
    //    临时抢占是**绝对时间窗**，与源是否在发命令无关。
    if (hasOverride() && override_until_ms_ >= 0 && now_ms >= override_until_ms_) {
      clearOverride();
    }

    bool override_active = hasOverride();

    if (override_active) {
      // --- 受干预的源：只要新鲜就一直是它，不受优先级影响 ---
      const int idx = indexOf(manual_override_);
      const bool fresh = (idx >= 0) &&
        runtime_[static_cast<std::size_t>(idx)].last_cmd_ms >= 0 &&
        !runtime_[static_cast<std::size_t>(idx)].timedOut(now_ms);

      if (fresh) {
        chosen = idx;
      } else if (override_mode_ == OverrideMode::Lock) {
        // 硬锁：源没数据/超时 → SAFE_HOLD，**不**自动让给别人。
        // 操作员显式指定的意图不应被自动推翻。
        applyChosen(-1, now_ms);
        state_ = MuxState::SAFE_HOLD;
        res.state = state_;
        res.active_index = -1;
        res.changed = (prev_index >= 0);
        res.reason = "锁定源 '" + manual_override_ + "' 无数据或超时，进入安全保持";
        return res;
      } else {
        // ★ Handover：源没数据/超时 → **放弃干预，回自动仲裁**。
        //   与 Lock 的唯一区别就在这里 —— Lock 是"它不行就停"，
        //   Handover 是"它不行就按老规矩来"。
        res.reason = "移交源 '" + manual_override_ +
          "' 无数据或超时，已回自动仲裁";
        clearOverride();     // 内部置 force_rearbitrate_
        override_active = false;
      }
    }

    if (!override_active) {
      // --- 自动仲裁 ---

      // 1) 现有活跃源是否仍新鲜？
      int cur = -1;
      if (active_index_ >= 0 && !force_rearbitrate_) {
        auto & rt = runtime_[static_cast<std::size_t>(active_index_)];
        if (rt.last_cmd_ms >= 0 && !rt.timedOut(now_ms)) { cur = active_index_; }
      }
      force_rearbitrate_ = false;

      // 2) 是否有"更高优先级 + 独占"的源在抢？
      int preemptor = -1;
      for (std::size_t i = 0; i < runtime_.size(); ++i) {
        const auto & rt = runtime_[i];
        if (rt.last_cmd_ms < 0 || rt.timedOut(now_ms)) { continue; }
        if (!rt.spec.exclusive) { continue; }
        if (static_cast<int>(i) == cur) { continue; }
        // 独占源：优先级高于当前，或当前已无活跃源
        if (cur < 0 ||
          rt.spec.priority > runtime_[static_cast<std::size_t>(cur)].spec.priority)
        {
          if (preemptor < 0 ||
            rt.spec.priority > runtime_[static_cast<std::size_t>(preemptor)].spec.priority)
          {
            preemptor = static_cast<int>(i);
          }
        }
      }

      if (preemptor >= 0) {
        chosen = preemptor;
      } else if (cur >= 0) {
        chosen = cur;
      } else {
        // 3) 无活跃源：选新鲜源中优先级最高者。
        //
        // ⚠️ 平分时按下标顺序（先注册者优先）—— 必须确定性，
        //    否则同一 tick 的两个源会随容器顺序抖动，行为不可复现。
        for (std::size_t i = 0; i < runtime_.size(); ++i) {
          const auto & rt = runtime_[i];
          if (rt.last_cmd_ms < 0 || rt.timedOut(now_ms)) { continue; }
          if (chosen < 0 ||
            rt.spec.priority > runtime_[static_cast<std::size_t>(chosen)].spec.priority)
          {
            chosen = static_cast<int>(i);
          }
        }
      }
    }

    applyChosen(chosen, now_ms);

    if (chosen < 0) {
      // 4) 没有可用源
      const bool had_active = (prev_index >= 0);
      state_ = had_active ? MuxState::SAFE_HOLD : MuxState::IDLE;
      res.reason = had_active ? "活跃源超时，进入安全保持" : "无数据源在发命令";
    } else {
      state_ = MuxState::ACTIVE;
    }

    res.state = state_;
    res.active_index = active_index_;
    res.active_source = activeSource();
    res.changed = (active_index_ != prev_index);
    if (res.changed) {
      if (res.active_source.empty()) {
        res.reason = "控制权释放（" + std::string(muxStateName(state_)) + "）";
      } else if (prev_source.empty()) {
        res.reason = "控制权授予 '" + res.active_source + "'";
      } else {
        res.reason = "控制权从 '" + prev_source + "' 移交给 '" + res.active_source + "'";
      }
    }
    return res;
  }

private:
  /// 统一设置 ACTIVE/SUSPENDED 标记，保证不变量 I1（至多一个 ACTIVE）。
  void applyChosen(int chosen, std::int64_t now_ms)
  {
    for (std::size_t i = 0; i < runtime_.size(); ++i) {
      auto & rt = runtime_[i];
      if (static_cast<int>(i) == chosen) {
        rt.state = SourceState::ACTIVE;
        ++rt.accepted;
        continue;
      }
      // 非选中者：超时的标 TIMEOUT，其余标 SUSPENDED / IDLE
      if (rt.timedOut(now_ms)) {
        rt.state = SourceState::TIMEOUT;
      } else if (rt.last_cmd_ms >= 0) {
        rt.state = SourceState::SUSPENDED;
      } else {
        rt.state = SourceState::IDLE;
      }
    }
    active_index_ = chosen;
  }

  std::vector<SourceRuntime> runtime_;
  MuxState state_{MuxState::IDLE};
  int active_index_{-1};
  std::string manual_override_;
  OverrideMode override_mode_{OverrideMode::None};
  /// 干预到期时刻（单调 ms）；-1 = 不限时。见 setOverride() 的 Preempt。
  std::int64_t override_until_ms_{-1};
  std::string last_reject_reason_;
  std::int64_t rejected_total_{0};

  /// 下次 tick() 强制重跑优先级仲裁（不优待现任者）。
  /// 在解除手动锁定时置位 —— 见 setManualOverride() 的说明。
  bool force_rearbitrate_{false};
};

}  // namespace lite_bridge

#endif  // LITE_MOTION_MUX__SOURCE_ARBITER_HPP_
