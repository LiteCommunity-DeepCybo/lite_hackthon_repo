// Copyright (c) 2026
// CommandNormalizer —— 各数据源语义 → 统一内部表示
//
// ===========================================================================
// 为什么需要这一层
// ===========================================================================
//
// 各数据源的"天然输出"不一样：
//   · MoveIt / 轨迹回放 → 关节位置（位置语义）
//   · 遥操作手柄       → 增量位移 或 末端位姿（需 IK 后才有关节量）
//   · 大模型           → 可能是末端位姿、也可能是"抓取"这类符号指令
//   · 零力矩/柔顺源    → 直接给期望力矩与刚度
//
// 若让驱动或控制器去理解这些差异，每加一个源就要改驱动 —— 不可维护。
// 本层把它们统一成 JointTargetSet，**并明确标出哪些字段是有效的**。
//
// ===========================================================================
// 关键设计：has_* 标志，而不是"用 0 表示未提供"
// ===========================================================================
//
// 这是本项目踩过的坑：CSP 下未提供的速度若被当成 0，MIT 切换后会变成
// "命令速度为 0"（相当于主动刹车），而不是"不管速度"。
// 因此未提供的字段必须用 has_* 显式标记，由下游决定"缺省时该怎么办"。
//
// ===========================================================================
// 为什么是纯逻辑类
// ===========================================================================
//
// 归一化涉及"命令是否完整、单位是否合理、关节是否存在"等判断，
// 必须能脱离 ROS 单测。见 test/test_command_normalizer.cpp。

#ifndef LITE_MOTION_MUX__COMMAND_NORMALIZER_HPP_
#define LITE_MOTION_MUX__COMMAND_NORMALIZER_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace lite_bridge
{

/// 控制协议（与 robstride_msgs/SetControlMode 的取值一致）。
enum class ControlMode : std::uint8_t
{
  CSP = 0,
  MIT = 1,
};

inline const char * controlModeName(ControlMode m)
{
  return (m == ControlMode::MIT) ? "MIT" : "CSP";
}

/// 统一后的关节目标集合。
///
/// 长度与 canonical_joints 一致（由状态机在构造时确定顺序）。
/// has_* 为 false 的字段**不得**被下游当作 0 使用。
struct JointTargetSet
{
  std::vector<double> position;
  std::vector<double> velocity;
  std::vector<double> effort;
  std::vector<double> kp;
  std::vector<double> kd;

  bool has_position{false};
  bool has_velocity{false};
  bool has_effort{false};
  bool has_gain{false};

  /// 这条命令实际涉及了哪些关节（按 canonical 下标）。
  ///
  /// ⚠️ **正常路径下全是 true** —— 归一化器强制命令覆盖全部 canonical 关节
  ///    （见 normalize() 第 ④ 步）。本字段保留给下游做**防御性检查**：
  ///    真出现 false 时应当**整帧不发**，绝不能把该下标的 0 当作目标发出去。
  std::vector<bool> touched;

  void resize(std::size_t n)
  {
    position.assign(n, 0.0);
    velocity.assign(n, 0.0);
    effort.assign(n, 0.0);
    kp.assign(n, 0.0);
    kd.assign(n, 0.0);
    touched.assign(n, false);
  }

  bool empty() const { return touched.empty(); }
};

/// 归一化结果。
struct NormalizeResult
{
  bool ok{false};
  std::string error;          ///< 失败原因（人类可读）
  std::vector<std::string> warnings;
  std::size_t matched{0};     ///< 成功匹配上的关节数
  std::size_t unknown{0};     ///< 名字不在 canonical 列表里的关节数
};

/// 把一条 MotionCommand 的裸数组归一化到 canonical 关节顺序。
///
/// 之所以不直接依赖 ROS 消息类型：本包的核心逻辑要能脱离 ROS 单测。
/// ROS 节点负责把 msg 的字段拆成裸数组传进来。
struct RawCommand
{
  std::vector<std::string> joint_names;
  std::vector<double> position;
  std::vector<double> velocity;
  std::vector<double> effort;
  std::vector<double> kp;
  std::vector<double> kd;
  bool has_position_field{false};
  bool has_velocity_field{false};
  bool has_effort_field{false};
  bool has_gain_field{false};
  std::uint8_t mode{0};   ///< 请求的协议（0=CSP 1=MIT）
};

/// 归一化器：持有 canonical 关节顺序，把任意源的命令映射进去。
class CommandNormalizer
{
public:
  explicit CommandNormalizer(std::vector<std::string> canonical_joints)
  : canonical_(std::move(canonical_joints))
  {
    for (std::size_t i = 0; i < canonical_.size(); ++i) {
      index_[canonical_[i]] = i;
    }
  }

  const std::vector<std::string> & canonicalJoints() const { return canonical_; }

  std::size_t jointCount() const { return canonical_.size(); }

  /// 归一化。失败时 out 内容无意义。
  ///
  /// ⚠️⚠️ **必须覆盖全部 canonical 关节**（本版修订）：只给一部分（含"只给
  ///    一个"）会**整帧拒绝**。理由见 normalize() 里第 ④ 步的长注释 ——
  ///    未列出的关节会被下游填 0，而 CSP 下 0 是**绝对目标**（奔向零点）。
  ///
  /// 部分关节**未知**（名字不在 canonical 里）仍只算警告；但只要覆盖不全就失败。
  NormalizeResult normalize(const RawCommand & cmd, JointTargetSet & out) const
  {
    NormalizeResult res;
    out.resize(canonical_.size());

    if (cmd.joint_names.empty()) {
      res.error = "命令未指定任何关节";
      return res;
    }

    // --- ① 长度一致性校验 ---
    //
    // 数组长度不匹配是最容易犯、也最危险的错误（错位会把 A 关节的目标
    // 写到 B 关节上）。因此这里**严格校验**，宁可拒绝也不猜。
    const std::size_t n = cmd.joint_names.size();
    if (!checkLen(cmd.position, n, cmd.has_position_field, "position", res)) { return res; }
    if (!checkLen(cmd.velocity, n, cmd.has_velocity_field, "velocity", res)) { return res; }
    if (!checkLen(cmd.effort, n, cmd.has_effort_field, "effort", res)) { return res; }
    if (!checkLen(cmd.kp, n, cmd.has_gain_field, "kp", res)) { return res; }
    if (!checkLen(cmd.kd, n, cmd.has_gain_field, "kd", res)) { return res; }

    // --- ② 模式与字段的匹配性校验 ---
    //
    // CSP 只能用 position。若上层在 CSP 下给了 effort/kp/kd，那是**意图
    // 与协议不符**：驱动会静默忽略，操作员却以为生效了。必须显式告警。
    if (cmd.mode == 0) {   // CSP
      if (cmd.has_effort_field && hasAnyNonZero(cmd.effort)) {
        res.warnings.push_back("CSP 模式下 effort 不生效（协议无力矩指令入口），已忽略");
      }
      if (cmd.has_gain_field && (hasAnyNonZero(cmd.kp) || hasAnyNonZero(cmd.kd))) {
        res.warnings.push_back("CSP 模式下 kp/kd 不生效（协议无刚度概念），已忽略");
      }
      if (!cmd.has_position_field) {
        res.error = "CSP 模式必须提供 position";
        return res;
      }
    } else {               // MIT
      if (!cmd.has_position_field && !cmd.has_effort_field) {
        res.error = "MIT 模式至少要提供 position 或 effort 之一";
        return res;
      }
    }

    // --- ③ 逐关节映射 ---
    for (std::size_t i = 0; i < n; ++i) {
      const auto it = index_.find(cmd.joint_names[i]);
      if (it == index_.end()) {
        ++res.unknown;
        continue;
      }
      const std::size_t j = it->second;

      if (cmd.has_position_field) {
        const double v = cmd.position[i];
        if (!std::isfinite(v)) {
          res.error = "关节 '" + cmd.joint_names[i] + "' 的 position 非有限值";
          return res;
        }
        out.position[j] = v;
        out.has_position = true;
      }
      if (cmd.has_velocity_field) {
        const double v = cmd.velocity[i];
        if (!std::isfinite(v)) {
          res.error = "关节 '" + cmd.joint_names[i] + "' 的 velocity 非有限值";
          return res;
        }
        out.velocity[j] = v;
        out.has_velocity = true;
      }
      if (cmd.has_effort_field) {
        const double v = cmd.effort[i];
        if (!std::isfinite(v)) {
          res.error = "关节 '" + cmd.joint_names[i] + "' 的 effort 非有限值";
          return res;
        }
        // CSP 下 effort 被忽略（上面已告警），这里不再写入
        if (cmd.mode != 0) {
          out.effort[j] = v;
          out.has_effort = true;
        }
      }
      if (cmd.has_gain_field && cmd.mode != 0) {
        const double kp = cmd.kp[i];
        const double kd = cmd.kd[i];
        if (!std::isfinite(kp) || !std::isfinite(kd)) {
          res.error = "关节 '" + cmd.joint_names[i] + "' 的 kp/kd 非有限值";
          return res;
        }
        out.kp[j] = kp;
        out.kd[j] = kd;
        out.has_gain = true;
      }
      out.touched[j] = true;
      ++res.matched;
    }

    if (res.matched == 0) {
      res.error = "命令中没有任何关节能匹配到本机 URDF（全部未知）";
      return res;
    }
    if (res.unknown > 0) {
      res.warnings.push_back(
        "有 " + std::to_string(res.unknown) + " 个关节名无法匹配，已跳过");
    }

    // --- ④ 完整性校验：**必须覆盖全部 canonical 关节** ---
    //
    // ⚠️⚠️ 为什么必须禁止"只给一部分"（本版修订）：
    //
    //    `dispatchToDriver` 会把 `JointCommand.position` **整体**发给控制器，
    //    控制器/驱动对**每一个**关节都写 loc_ref。未列出的关节若被填 0：
    //      · **CSP**：position 是**绝对目标** ⇒ 0 = **命令电机奔向零点**（真的会动）
    //      · MIT  ：若该关节配了 Kp>0，则朝零位使劲
    //
    //    实测踩过：源只命令 `left_wrist_yaw`，未列出的 `left_elbow_pitch`
    //    被填 position=0 → **电机真的从 +0.1167 走到 +0.0002**。
    //
    //    以前靠"上游必须给全"的口头约定（写在 dispatchToDriver 的注释里）；
    //    现在**由本归一化器强制**：给不全就整帧拒绝，并列出缺哪些关节。
    //
    //    ⚠️ 想只动一个关节？把其余关节填成**它们当前的实测值**
    //       （从 `/joint_states` 读）—— 而不是省略它们。
    //
    //    ⚠️ 用 touched 计数而不是 res.matched：源若把同一关节列两次，
    //       matched 会被重复计入，而 touched 不会。
    std::size_t covered = 0;
    for (bool b : out.touched) { if (b) { ++covered; } }
    if (covered < canonical_.size()) {
      std::string missing;
      std::size_t cnt = 0;
      for (std::size_t j = 0; j < out.touched.size(); ++j) {
        if (out.touched[j]) { continue; }
        if (cnt++) { missing += ", "; }
        missing += canonical_[j];
      }
      res.error = "命令只覆盖 " + std::to_string(covered) + "/" +
        std::to_string(canonical_.size()) +
        " 个关节 —— **本桥禁止单关节 / 部分关节下发**。"
        "未列出的关节会被下游填 0，而 CSP 下 0 是绝对目标（命令它们奔向零点）。"
        "缺失：" + missing + "。"
        "若只想动其中几个，请把其余关节填成它们当前的实测值（从 /joint_states 读），"
        "而不是省略。";
      return res;
    }

    res.ok = true;
    return res;
  }

private:
  static bool checkLen(const std::vector<double> & v, std::size_t n,
                       bool present, const char * field, NormalizeResult & res)
  {
    if (!present) { return true; }
    if (v.size() != n) {
      res.error = std::string("字段 ") + field + " 长度 " + std::to_string(v.size()) +
        " 与 joint_names 长度 " + std::to_string(n) + " 不一致";
      return false;
    }
    return true;
  }

  static bool hasAnyNonZero(const std::vector<double> & v)
  {
    for (double x : v) {
      if (x != 0.0) { return true; }
    }
    return false;
  }

  std::vector<std::string> canonical_;
  std::unordered_map<std::string, std::size_t> index_;
};

}  // namespace lite_bridge

#endif  // LITE_MOTION_MUX__COMMAND_NORMALIZER_HPP_
