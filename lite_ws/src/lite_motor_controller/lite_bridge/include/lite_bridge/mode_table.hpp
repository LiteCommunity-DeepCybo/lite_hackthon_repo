// lite_bridge/mode_table.hpp —— 模式表与迁移守卫（**纯 C++，零 ROS 依赖**）
//
// ===========================================================================
// 为什么是纯 C++
// ===========================================================================
//
// 迁移守卫是**安全关键**逻辑（判错的表现是"机械臂意外动了"），必须能穷举
// 测试。若它内部调 rclcpp::Clock 之类，测试就得靠 sleep 造时序 —— 慢且 flaky。
// 因此这里只有纯函数，ROS 节点（bridge_node）只做接线。
// 测试：`test/test_mode_table.cpp`，可脱离 ROS 环境独立编译运行。
//
// 本文件由 `lite_controller/mode_manager` 的同类逻辑**迁移**而来
// （mode_manager 已被 lite_bridge 吸收 —— 见 bridge_node.hpp 顶部说明）。
//
// ===========================================================================
// 两根轴（别混淆）
// ===========================================================================
//
//   轴1 协议 Protocol = 驱动 run_mode
//         Mit(0) → run_mode=0，驱动编**类型 1 运控帧**
//         Csp(1) → run_mode=5，驱动写 **loc_ref(0x7016)**
//       ⚠️ 启动期固定，运行期**不可切**（手册：运行中不可切换控制方式）。
//
//   轴2 模式 Mode = 哪个控制器在跑（谁来写命令接口）
//         MIT 组  0 ZeroTorque / 1 Hold / 2 Tracking
//         CSP 组  5 CspMonitor / 6 CspHold / 7 CspTracking
//       每个 Mode ⇔ **恰好一个控制器**（1:1，见 modeControllerName）。
//
// ===========================================================================
// 切换规则（现行，必须被测试守住）
// ===========================================================================
//
//   1. **跨协议（组间）一律拒绝**（force 也绕不过）。
//      换协议 = 驱动 run_mode 变了，是协议级切换，必须停机重走进入序列。
//
//   2. **组内自由切换**：
//        MIT 组 0 ZERO_TORQUE ↔ 1 HOLD ↔ 2 TRACKING 任意互切；
//        CSP 组 5 CSP_MONITOR ↔ 6 CSP_HOLD ↔ 7 CSP_TRACKING 任意互切。
//      不再要求"TRACKING 只能从 HOLD 进入"—— 时机由操作员自行判断。
//      ⚠️ 每个控制器激活时都会自己捕获起点（CSP 锁存实测位置、MIT HOLD 走
//      激活斜坡），所以组内直切不会产生"拿 0 当目标"的猛冲。

#ifndef LITE_BRIDGE__MODE_TABLE_HPP_
#define LITE_BRIDGE__MODE_TABLE_HPP_

#include <cstdint>
#include <string>

namespace lite_bridge
{

// ---------------------------------------------------------------------------
// 枚举
// ---------------------------------------------------------------------------

/// 运行模式。取值与协议 run_mode / SetMode.srv 的常量**逐值对齐**。
enum class Mode : std::uint8_t
{
  ZeroTorque = 0,
  Hold = 1,
  Tracking = 2,
  CspMonitor = 5,
  CspHold = 6,
  CspTracking = 7,
};

/// 模式所属组。**组 = 协议**，一一对应。
enum class ModeGroup : std::uint8_t
{
  Mit = 0,
  Csp = 1,
};

/// 控制协议（驱动 run_mode）。
enum class Protocol : std::uint8_t
{
  Mit = 0,
  Csp = 1,
};

// ---------------------------------------------------------------------------
// 元数据
// ---------------------------------------------------------------------------

inline const char * modeName(Mode m) noexcept
{
  switch (m) {
    case Mode::ZeroTorque:  return "ZERO_TORQUE";
    case Mode::Hold:        return "HOLD";
    case Mode::Tracking:    return "TRACKING";
    case Mode::CspMonitor:  return "CSP_MONITOR";
    case Mode::CspHold:     return "CSP_HOLD";
    case Mode::CspTracking: return "CSP_TRACKING";
  }
  return "UNKNOWN";
}

inline const char * modeDesc(Mode m) noexcept
{
  switch (m) {
    case Mode::ZeroTorque:  return "零力矩（MIT；电机带电但不出力，有阻尼感）";
    case Mode::Hold:        return "纯阻尼安全层（MIT；Kp=0，拒绝外部指令，缓慢下沉）";
    case Mode::Tracking:    return "跟踪命令（MIT；跟随上层指令）";
    case Mode::CspMonitor:  return "只读监视（CSP；**不使能**，电机自由，仅读位置）";
    case Mode::CspHold:     return "保持位置（CSP；使能并把当前位置写 loc_ref）";
    case Mode::CspTracking: return "跟踪命令（CSP；使能并跟随上层位置指令）";
  }
  return "";
}

/// Mode → 控制器名（**1:1**，这是"每个控制器对应一种模式"的落点）。
inline const char * modeControllerName(Mode m) noexcept
{
  switch (m) {
    case Mode::ZeroTorque:  return "zero_torque_controller";
    case Mode::Hold:        return "hold_controller";
    case Mode::Tracking:    return "tracking_controller";
    case Mode::CspMonitor:  return "csp_monitor_controller";
    case Mode::CspHold:     return "csp_hold_controller";
    case Mode::CspTracking: return "csp_tracking_controller";
  }
  return "unknown_controller";
}

inline ModeGroup modeGroup(Mode m) noexcept
{
  switch (m) {
    case Mode::CspMonitor:
    case Mode::CspHold:
    case Mode::CspTracking:
      return ModeGroup::Csp;
    default:
      return ModeGroup::Mit;
  }
}

inline const char * modeGroupName(Mode m) noexcept
{
  return modeGroup(m) == ModeGroup::Csp ? "csp" : "mit";
}

inline const char * modeGroupNameOf(ModeGroup g) noexcept
{
  return g == ModeGroup::Csp ? "csp" : "mit";
}

inline const char * protocolName(Protocol p) noexcept
{
  return p == Protocol::Csp ? "csp" : "mit";
}

inline ModeGroup protocolGroup(Protocol p) noexcept
{
  return p == Protocol::Csp ? ModeGroup::Csp : ModeGroup::Mit;
}

inline Protocol groupProtocol(ModeGroup g) noexcept
{
  return g == ModeGroup::Csp ? Protocol::Csp : Protocol::Mit;
}

// ---------------------------------------------------------------------------
// 合法性
// ---------------------------------------------------------------------------

/// 原始数字是否是已知模式（0/1/2/5/6/7）。8 是预留、其余未知，都算非法。
inline bool isValidMode(std::uint8_t raw) noexcept
{
  switch (raw) {
    case 0: case 1: case 2: case 5: case 6: case 7:
      return true;
    default:
      return false;
  }
}

inline bool modeFromNumber(std::uint8_t raw, Mode & out) noexcept
{
  if (!isValidMode(raw)) {return false;}
  out = static_cast<Mode>(raw);
  return true;
}

/// 模式的组是否与该协议一致。不一致 = 自相矛盾（如 protocol=csp 配 mode=2）。
inline bool modeBelongsTo(Protocol p, Mode m) noexcept
{
  return protocolGroup(p) == modeGroup(m);
}

/// 该组的**安全档**：CSP → CspMonitor（失能、真正 0 力矩）；
/// MIT → **Hold**（纯阻尼，τ = −Kd·v）。
///
/// `standby` 服务、活跃源超时（SAFE_HOLD）、`/safety_status` 降级都用它。
///
/// ⚠️ 2026-11 变更：MIT 的安全档从 **ZeroTorque(0)** 改成 **Hold(1)**。
///    · ZeroTorque = Kp=Kd=τ=0 → 机械臂在自重下**自由落体**；
///    · Hold（已改为纯阻尼）= 按 Kd 限速**缓慢下沉**，且拒绝上层指令。
///    降级场景下"限速下沉"比"自由落体"安全，故落到 Hold。
///
///    代价：阻尼会抵抗外力，现场人工搬动机械臂前需先切 ZERO_TORQUE。
///
///    注意：**开机默认仍是 ZeroTorque**（launch 激活 zero_torque_controller），
///    本函数只决定"降级/standby 落到哪一档"。bridge 启动时用本函数猜一个
///    初值，随后 tickModeSync() 会用 controller_manager 的实际状态覆盖。
inline Mode safeModeOf(ModeGroup g) noexcept
{
  return g == ModeGroup::Csp ? Mode::CspMonitor : Mode::Hold;
}

// ---------------------------------------------------------------------------
// 迁移守卫
// ---------------------------------------------------------------------------

/// 迁移守卫：**只按协议组判断**。
///
/// 现行策略：
///   · 组内**自由切换** —— MIT 组 0/1/2 任意互切，CSP 组 5/6/7 任意互切；
///   · **跨组一律拒绝** —— 换协议要停机重启（驱动 run_mode 运行期不可切）。
///
/// ⚠️ 历史上曾限制"TRACKING 只能从 HOLD 进入"，现已按需求移除。
///    本函数保留为唯一事实来源：将来若要重新收紧，只改这一处即可。
inline bool canTransition(Mode from, Mode to) noexcept
{
  if (from == to) {return true;}
  return modeGroup(from) == modeGroup(to);
}

// ---------------------------------------------------------------------------
// 跨协议被拒时的提示（SetMode.srv 的 `required_launch_args`）
// ---------------------------------------------------------------------------

/// 切到该协议所需的启动参数（Y-A：拒绝时如实告知怎么重启）。
///
/// 只给 `control_mode` 即可 —— lite_bringup 里 `controller:=` 留空会自动跟随
/// control_mode（csp → csp 组，mit → modes 组）。早期这里还要求同时传
/// controller:=，那是自动派生上线之前的写法；显式传仍然兼容，但不是必需。
inline std::string requiredLaunchArgs(Protocol p) noexcept
{
  if (p == Protocol::Csp) {
    return "control_mode:=csp";
  }
  return "control_mode:=mit";
}

/// 该协议下"能接受上层指令"的模式（其余模式会忽略或写死值）。
/// 用于状态回读时提示上层"现在发命令没用"。
inline bool modeAcceptsCommands(Mode m) noexcept
{
  return m == Mode::Tracking || m == Mode::CspTracking;
}

}  // namespace lite_bridge

#endif  // LITE_BRIDGE__MODE_TABLE_HPP_
