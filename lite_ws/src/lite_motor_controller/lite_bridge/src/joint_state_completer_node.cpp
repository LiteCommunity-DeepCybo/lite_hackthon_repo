// ---------------------------------------------------------------------------
// lite_joint_state_completer —— 关节状态补全器（C++ 版）
//
// 替代 ros-jazzy-joint-state-publisher（Python/rclpy）在本项目中的用法。
//
// 数据流：
//   joint_state_broadcaster ──/joint_states(100 Hz, 16 关节)──┐
//                                                            ├─→ 本节点 ──/lite_js/joint_states(30 Hz, 18 关节)──→ rsp
//   URDF <mimic> 关系（本文件用参数显式声明）──────────────────┘
//
// 为什么值得换语言（实测，同一台机器）：
//   Python 版 3.6% CPU / 67 MB / 44 线程 —— 其中 3.12% 是「把 100 Hz 的
//   JointState 反序列化成 Python 对象」，一个**空回调**的订阅者也是这个数，
//   与补全逻辑本身无关。C++ 版同等工作量 <0.2%，内存约 15 MB。
//
// 设计选择：
//   · **不解析 URDF**。mimic 映射用参数显式声明（`passive` / `joints`），
//     避免引入 urdfdom 依赖和一整条解析失败路径；映射关系一眼可见、可测。
//   · 复用尽力而为：消息缓冲和输出向量只在成员里分配一次，之后 clear() 复用。
// ---------------------------------------------------------------------------

#include <algorithm>
#include <chrono>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/serialization.hpp"
#include "rclcpp/serialized_message.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace lite_joint_state_completer
{

/// 一条被动关节的映射：passive = multiplier * active + offset
///
/// 参数写法（'passive:active' 或 'passive:active:multiplier:offset'）：
///   "left_gripper_passive_joint:left_gripper"
///   "left_gripper_passive_joint:left_gripper:1.0:0.0"
/// 关节名本身不含 ':'，故用 ':' 作分隔符是安全的。
struct PassiveSpec
{
  std::string passive;
  std::string active;
  double multiplier{1.0};
  double offset{0.0};
};

class JointStateCompleter : public rclcpp::Node
{
public:
  JointStateCompleter()
  : rclcpp::Node("lite_joint_state_completer")
  {
    // --- 话题 ---------------------------------------------------------------
    // 源话题用**绝对名**（不受命名空间影响）；
    // 输出话题默认用**相对名** 'joint_states'，由 launch 的 namespace 解析成
    // /lite_js/joint_states —— 与驱动的 /joint_states 天然不冲突。
    const auto source_topic = declare_parameter<std::string>("source_topic", "/joint_states");
    const auto output_topic = declare_parameter<std::string>("output_topic", "joint_states");

    // --- 补全规则 -----------------------------------------------------------
    // 完整输出清单（有序）。留空 = 沿用源消息顺序，被动关节追加在末尾。
    // 非空时按此顺序输出，源里缺失且非被动的关节用 default_position 填充
    // —— 这对应旧版的 publish_default_positions 行为。
    joint_order_ = declare_parameter<std::vector<std::string>>(
      "joints", std::vector<std::string>{});
    default_position_ = declare_parameter<double>("default_position", 0.0);

    const auto passive_specs = declare_parameter<std::vector<std::string>>(
      "passive", std::vector<std::string>{});
    if (!parse_passives(passive_specs)) {
      throw std::runtime_error("passive 参数格式非法（见节点源码注释）");
    }

    // --- 频率与时间戳 -------------------------------------------------------
    const double rate = declare_parameter<double>("rate", 30.0);
    use_source_stamp_ = declare_parameter<bool>("use_source_stamp", false);
    // 反序列化采样率：源话题可能是 100 Hz，但显示只需要 rate 这么多条。
    // C++ 的 GenericSubscription 拿到的是**原始 CDR 字节**，这里按
    // sample_rate 限流后才解码 —— 省掉大部分消息的反序列化开销。
    // 0 = 每条都解码（旧行为）。
    sample_rate_ = declare_parameter<double>("sample_rate", 30.0);
    if (rate <= 0.0) {
      throw std::runtime_error("rate 必须为正数");
    }

    // 校验：joints 非空时，被动关节必须出现在清单里，且其父关节也在清单里
    if (!joint_order_.empty()) {
      std::unordered_map<std::string, char> seen;
      for (const auto & n : joint_order_) {seen[n] = 1;}
      for (const auto & p : passives_) {
        if (seen.find(p.passive) == seen.end()) {
          throw std::runtime_error("joints 清单里缺少被动关节 '" + p.passive + "'");
        }
        if (seen.find(p.active) == seen.end()) {
          throw std::runtime_error(
            "joints 清单里缺少被动关节 '" + p.passive + "' 的父关节 '" + p.active + "'");
        }
      }
    }

    sub_ = create_generic_subscription(
      source_topic, "sensor_msgs/msg/JointState", rclcpp::QoS(10).reliable(),
      [this](std::shared_ptr<rclcpp::SerializedMessage> raw) {on_raw(raw);});

    pub_ = create_publisher<sensor_msgs::msg::JointState>(
      output_topic, rclcpp::QoS(10).reliable());

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate),
      [this]() {on_timer();});

    if (sample_rate_ > 0.0) {
      sample_period_ns_ = static_cast<std::int64_t>(1e9 / sample_rate_);
    }

    RCLCPP_INFO(
      get_logger(),
      "补全器已启动：%s → %s @ %.1f Hz；被动关节 %zu 个；输出清单 %s",
      source_topic.c_str(), output_topic.c_str(), rate, passives_.size(),
      joint_order_.empty() ? "（跟随源顺序）" : std::to_string(joint_order_.size()).c_str());
  }

private:
  // ----- 解析 "passive:active[:mult:offset]" --------------------------------
  bool parse_passives(const std::vector<std::string> & specs)
  {
    for (const auto & s : specs) {
      std::vector<std::string> parts;
      std::size_t begin = 0;
      while (true) {
        const auto pos = s.find(':', begin);
        if (pos == std::string::npos) {
          parts.push_back(s.substr(begin));
          break;
        }
        parts.push_back(s.substr(begin, pos - begin));
        begin = pos + 1;
      }
      if (parts.size() < 2 || parts.size() > 4) {return false;}
      PassiveSpec p;
      p.passive = parts[0];
      p.active = parts[1];
      try {
        if (parts.size() >= 3) {p.multiplier = std::stod(parts[2]);}
        if (parts.size() >= 4) {p.offset = std::stod(parts[3]);}
      } catch (const std::exception &) {
        return false;
      }
      if (p.passive.empty() || p.active.empty()) {return false;}
      passive_index_[p.passive] = passives_.size();
      passives_.push_back(std::move(p));
    }
    return true;
  }

  // ----- 源消息回调：先按 sample_rate 限流，过了才反序列化 -----------------
  void on_raw(const std::shared_ptr<rclcpp::SerializedMessage> & raw)
  {
    const rclcpp::Time t = now();
    if (sample_period_ns_ > 0 && last_decode_.nanoseconds() != 0 &&
      (t.nanoseconds() - last_decode_.nanoseconds()) < sample_period_ns_)
    {
      ++skipped_;  // 不解码，直接丢 —— 这正是省下来的开销
      return;
    }
    last_decode_ = t;

    sensor_msgs::msg::JointState msg;
    try {
      serializer_.deserialize_message(raw.get(), &msg);
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "反序列化失败，丢弃该消息: %s", e.what());
      return;
    }
    on_source(msg);
  }

  // ----- 已解码的源消息：只做取值，不做任何消息构造 ------------------------
  void on_source(const sensor_msgs::msg::JointState & msg)
  {
    const bool has_vel = !msg.velocity.empty();
    const bool has_eff = !msg.effort.empty();

    pos_.clear();
    vel_.clear();
    eff_.clear();
    for (std::size_t i = 0; i < msg.name.size(); ++i) {
      const auto & n = msg.name[i];
      if (i < msg.position.size()) {pos_[n] = msg.position[i];}
      if (has_vel && i < msg.velocity.size()) {vel_[n] = msg.velocity[i];}
      if (has_eff && i < msg.effort.size()) {eff_[n] = msg.effort[i];}
    }
    has_vel_ = has_vel;
    has_eff_ = has_eff;
    stamp_ = msg.header.stamp;

    if (!joint_order_.empty()) {
      plan_ = joint_order_;
      plan_ready_ = true;
      return;
    }

    // 跟随源顺序 + 被动关节追加（源顺序变化时重建）
    if (msg.name != last_source_names_) {
      last_source_names_ = msg.name;
      plan_ = msg.name;
      for (const auto & p : passives_) {
        if (std::find(plan_.begin(), plan_.end(), p.passive) == plan_.end()) {
          plan_.push_back(p.passive);
        }
      }
      plan_ready_ = true;
    }
  }

  // ----- 定时发布 ---------------------------------------------------------
  void on_timer()
  {
    if (!plan_ready_) {return;}

    msg_.name.clear();
    msg_.position.clear();
    msg_.velocity.clear();
    msg_.effort.clear();
    msg_.name.reserve(plan_.size());
    msg_.position.reserve(plan_.size());
    if (has_vel_) {msg_.velocity.reserve(plan_.size());}
    if (has_eff_) {msg_.effort.reserve(plan_.size());}

    for (const auto & name : plan_) {
      msg_.name.push_back(name);

      // ① 被动关节：由父关节按 mimic 关系推导
      const auto it_passive = passive_index_.find(name);
      if (it_passive != passive_index_.end()) {
        const auto & spec = passives_[it_passive->second];
        const auto it_pos = pos_.find(spec.active);
        const auto it_vel = vel_.find(spec.active);
        const auto it_eff = eff_.find(spec.active);
        msg_.position.push_back(
          it_pos == pos_.end() ? default_position_
                               : spec.multiplier * it_pos->second + spec.offset);
        if (has_vel_) {
          msg_.velocity.push_back(
            it_vel == vel_.end() ? 0.0 : spec.multiplier * it_vel->second);
        }
        if (has_eff_) {
          msg_.effort.push_back(it_eff == eff_.end() ? 0.0 : it_eff->second);
        }
        continue;
      }

      // ② 普通关节：源里有就用源值，没有就用默认值
      const auto it_pos = pos_.find(name);
      msg_.position.push_back(
        it_pos == pos_.end() ? default_position_ : it_pos->second);
      if (has_vel_) {
        const auto it_vel = vel_.find(name);
        msg_.velocity.push_back(it_vel == vel_.end() ? 0.0 : it_vel->second);
      }
      if (has_eff_) {
        const auto it_eff = eff_.find(name);
        msg_.effort.push_back(it_eff == eff_.end() ? 0.0 : it_eff->second);
      }
    }

    // 时间戳：默认用当前时钟（与旧版 joint_state_publisher 行为一致）；
    // use_source_stamp=true 时转发源消息的 stamp —— 注意 rsp 会拿 stamp 做
    // 发布节流（publish_frequency），换用源 stamp 会改变 TF 的实际输出频率。
    if (use_source_stamp_) {
      msg_.header.stamp = stamp_;
    } else {
      msg_.header.stamp = now();
    }
    pub_->publish(msg_);
  }

  // ----- 成员 -------------------------------------------------------------
  rclcpp::GenericSubscription::SharedPtr sub_;
  rclcpp::Serialization<sensor_msgs::msg::JointState> serializer_;
  rclcpp::Time last_decode_{0, 0, RCL_ROS_TIME};
  std::int64_t sample_period_ns_{0};
  double sample_rate_{30.0};
  std::size_t skipped_{0};
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::vector<PassiveSpec> passives_;
  std::unordered_map<std::string, std::size_t> passive_index_;  // 被动名 → passives_ 下标

  std::vector<std::string> joint_order_;      // 参数 joints（空 = 跟随源顺序）
  std::vector<std::string> plan_;             // 实际输出顺序
  std::vector<std::string> last_source_names_;
  bool plan_ready_{false};

  double default_position_{0.0};
  bool use_source_stamp_{false};

  // 最新快照（按关节名索引，避免依赖源消息的排列顺序）
  std::unordered_map<std::string, double> pos_, vel_, eff_;
  bool has_vel_{false};
  bool has_eff_{false};
  builtin_interfaces::msg::Time stamp_{};

  sensor_msgs::msg::JointState msg_;  // 复用，避免每帧重新分配
};

}  // namespace lite_joint_state_completer

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<lite_joint_state_completer::JointStateCompleter>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
