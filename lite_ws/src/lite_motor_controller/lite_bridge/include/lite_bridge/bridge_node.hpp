// Copyright (c) 2026
// lite_bridge —— 状态机层节点
//
// ===========================================================================
// 它在架构中的位置
// ===========================================================================
//
//   数据源（遥操/MoveIt/大模型/回放）
//        │  各自发布 MotionCommand（带 source 字段）
//        ▼
//   ┌──────────────────────────────────────────────┐
//   │ 本节点 = 状态机                               │
//   │  ① SourceArbiter  决定"当前听谁的"            │
//   │  ② CommandNormalizer 各源语义 → 统一表示      │
//   │  ③ **模式与协议（吸收 mode_manager）**         │
//   │  ④ 整机模式聚合 + CSP 直控转发                 │
//   │  ⑤ 安全降级                                    │
//   └──────────────────────────────────────────────┘
//        │  只有活跃源的命令被转发
//        ▼
//   控制器（lite_controller）→ 驱动（lite_driver）→ 电机
//
// ===========================================================================
// 为什么是**独立节点**而不是控制器插件
// ===========================================================================
//
// 本项目实测过控制器插件路线并**失败**：controller_manager 只调度
// 控制器的 update()，**不 spin** 控制器自己创建的 subscription，
// 于是订阅回调永远不被触发 —— 而"接收各类数据源消息"正是本节点的核心职责。
//
// ===========================================================================
// 对外接口：上层**只**需要这一个节点
// ===========================================================================
//
//   下发  /lite_bridge/set_mode      {protocol, mode}   ← 唯一模式入口
//   回读  /lite_bridge/get_status                        ← 全景回读
//   安全  /lite_bridge/standby                           ← 一键降到该组安全档
//   仲裁  /lite_bridge/set_active_source / clear_fault
//
// ⚠️ **本节点吸收了 mode_manager**（它是唯一的模式/协议决策入口）。
//    此前模式入口散在三处（mode_manager/set_mode、lite_bridge/set_control_mode、
//    lite_bridge/set_operating_mode），后两个是死代码 —— 它们调用的
//    robstride_msgs/{Enable,Disable,GetControlMode,SetMotionMode} 服务
//    在本工作区**没有任何节点提供**（实测调用返回 "disable 服务不可用"）。
//    三个入口还会互相谎报（历史踩过）。现已收敛为本节点一处。
//
//    执行的切换动作与 mode_manager 逐字相同：
//      · controller_manager/switch_controller（**STRICT**，不乐观上报）
//      · CSP 组经驱动 `/<arm>/set_enabled`（std_srvs/SetBool）使能/失能电机
//
//    模式表与迁移守卫是**纯 C++**（`mode_table.hpp`），可脱离 ROS 穷举测试。
//
// ===========================================================================
// 两条轴（别混淆）
// ===========================================================================
//
//   轴1 协议 protocol = 驱动 run_mode（mit=0 / csp=5）
//        ⚠️ **启动期固定，运行期不可切**。请求改协议 → 拒绝，并返回
//           `required_launch_args`（Y-A）。force 也绕不过。
//
//   轴2 模式 mode = 哪个控制器在跑；每个 mode ⇔ 恰好一个控制器。
//
// ===========================================================================
// 三条安全不变量（务必保持）
// ===========================================================================
//
//   I1. 任一时刻至多一个源能影响电机（由 SourceArbiter 保证）
//   I2. 只有活跃源的命令被转发；其余丢弃并计数（可审计）
//   I3. 活跃源超时 → 安全降级，绝不让电机停在最后的目标上

#ifndef LITE_MOTION_MUX__MOTION_MUX_NODE_HPP_
#define LITE_MOTION_MUX__MOTION_MUX_NODE_HPP_

#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <vector>

#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <robstride_msgs/msg/csp_command.hpp>
#include <robstride_msgs/msg/joint_command.hpp>
#include <robstride_msgs/msg/motion_command.hpp>
#include <robstride_msgs/msg/safety_status.hpp>
#include <robstride_msgs/msg/source_status.hpp>
#include <robstride_msgs/srv/get_bridge_status.hpp>
#include <robstride_msgs/srv/set_active_source.hpp>
#include <robstride_msgs/srv/set_mode.hpp>
#include <robstride_msgs/srv/set_source.hpp>

#include "lite_bridge/command_normalizer.hpp"
#include "lite_bridge/mode_table.hpp"
#include "lite_bridge/source_arbiter.hpp"

namespace lite_bridge
{

/// `ControlMode`（command_normalizer.hpp，与 MotionCommand.mode 取值一致）
/// 与模式表里的 `Protocol` 是同一根轴的两种写法。此处转换，避免两处分叉。
inline Protocol protocolOf(ControlMode m) noexcept
{
  return (m == ControlMode::MIT) ? Protocol::Mit : Protocol::Csp;
}

class BridgeNode : public rclcpp::Node
{
public:
  explicit BridgeNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  // --- 配置 ---
  void declareParameters();
  bool loadConfiguration(std::string & err);

  // --- 回调 ---
  void onMotionCommand(const robstride_msgs::msg::MotionCommand::SharedPtr msg);
  void onSafetyStatus(const robstride_msgs::msg::SafetyStatus::SharedPtr msg);

  // --- 对外服务 ---

  /// **唯一模式入口**（协议 + 运行模式一步到位）。见 SetMode.srv。
  void handleSetMode(
    const std::shared_ptr<robstride_msgs::srv::SetMode::Request> req,
    std::shared_ptr<robstride_msgs::srv::SetMode::Response> res);

  /// 全景回读。见 GetBridgeStatus.srv。
  void handleGetBridgeStatus(
    const std::shared_ptr<robstride_msgs::srv::GetBridgeStatus::Request> req,
    std::shared_ptr<robstride_msgs::srv::GetBridgeStatus::Response> res);

  /// 一键降到**当前协议组的安全档**：
  ///   CSP → mode5 CSP_MONITOR（失能，真正 0 力矩）
  ///   MIT → mode0 ZERO_TORQUE（松劲）
  /// 同时解除数据源锁定并撤销所有源。这是操作员的"停手"按钮。
  void handleStandby(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std_srvs::srv::Trigger::Response::SharedPtr res);

  /// **数据源控制与切换**（AUTO / LOCK / HANDOVER / PREEMPT）。
  /// 见 SetSource.srv —— HANDOVER 是"人工接管后自动还回去"的落点。
  void handleSetSource(
    const std::shared_ptr<robstride_msgs::srv::SetSource::Request> req,
    std::shared_ptr<robstride_msgs::srv::SetSource::Response> res);

  /// 兼容别名：等价于 `set_source {mode: LOCK|AUTO}`。
  /// ⚠️ 老接口没有 HANDOVER —— 想"接管后自动还回去"必须用 `~/set_source`。
  void handleSetActiveSource(
    const std::shared_ptr<robstride_msgs::srv::SetActiveSource::Request> req,
    std::shared_ptr<robstride_msgs::srv::SetActiveSource::Response> res);

  /// 清除仲裁器 FAULT，回到自动仲裁（操作员显式动作）。
  ///
  /// ⚠️ 为什么必须有这个入口：安全降级走 arbiter_->setFault()，而 FAULT
  ///    状态下 tick() 不授权任何源。若没有恢复路径，**任何一次安全降级
  ///    都会让本节点永久瘫痪**，只能重启 —— 实测踩过。
  void handleClearFault(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std_srvs::srv::Trigger::Response::SharedPtr res);

  // --- 周期任务 ---
  void onTick();

  /// 周期性刷新控制器加载状态，并在启动阶段同步"实际在跑哪个模式"。
  /// （吸收自 mode_manager::tick / refreshLoadedControllers）
  void tickModeSync();

  /// 把归一化后的目标下发给控制器（CSP/MIT 共用一条通路）。
  void dispatchToDriver(const JointTargetSet & targets);

  // --- 模式/控制器切换（吸收自 mode_manager）---

  /// 刷新 loaded_controllers_ 缓存（异步，结果在回调里落地）。
  void refreshLoadedControllers();

  bool controllerLoaded(const std::string & name) const;

  /// 目标模式的控制器此刻是否 active。
  bool controllerActive(Mode m) const;

  /// 向 controller_manager 发起 STRICT 切换；**同步等待**结果。
  /// 成功后按目标模式决定是否使能电机（见 .cpp 的顺序说明）。
  bool requestMode(Mode target, std::string & message);

  /// 经驱动 `/<arm>/set_enabled` 使能/失能全部臂。
  bool setMotorsEnabled(bool enable, std::string & message);

  /// 完整的模式切换：协议校验 → 组内合法性 → requestMode。
  /// `want_protocol` 为 nullopt 表示"沿用当前协议"。
  bool applyMode(Mode target, bool force, std::string & message);

  /// 把模式回读段填入两个 srv 的响应（SetMode / GetBridgeStatus 共用语义）。
  ///
  /// 两个 srv 的模式段**字段名不同**（SetMode 用 actual_*，GetBridgeStatus 用
  /// 裸名），故不能用一个模板；改为先取一份快照，再各自填。
  struct ModeSnapshot
  {
    Protocol protocol{Protocol::Csp};
    Mode mode{Mode::CspMonitor};
    bool controller_active{false};
    bool zero_torque_loaded{false};
    bool hold_loaded{false};
    bool tracking_loaded{false};
    bool csp_monitor_loaded{false};
    bool csp_hold_loaded{false};
    bool csp_tracking_loaded{false};
    std::string active_controller;
  };

  ModeSnapshot modeSnapshot() const;

  std::string modeStateSummary() const;

  // --- CSP 整机直控分发（吸收原 lite_bridge_orchestrator 职责）---
  //
  // 用户只面对一个整机入口，本节点按关节名把每条指令拆成"每臂一条"
  // 再发到 /<arm>/csp_command —— 用户不必知道某个关节在 can0 还是 can1。
  // 关节 → 臂 的映射由 arm_joints 参数显式给出（不靠命名前缀推断：
  // 关节名与总线的对应是部署配置，猜错会静默发到错误总线）。
  void setupCspForwarding();
  void onCspCommand(const robstride_msgs::msg::CspCommand::SharedPtr msg);

  std::int64_t nowMs() const;

  // --- 配置与状态 ---
  std::vector<std::string> canonical_joints_;
  std::vector<std::string> arm_names_;

  /// 关节名 → 臂名（小写）。空 = 未启用整机直控转发。
  std::map<std::string, std::string> joint_to_arm_;

  /// 臂名（小写）→ 该臂的 csp_command 发布者
  std::map<std::string, rclcpp::Publisher<robstride_msgs::msg::CspCommand>::SharedPtr>
  arm_csp_pubs_;

  rclcpp::Subscription<robstride_msgs::msg::CspCommand>::SharedPtr csp_cmd_sub_;

  /// 上一次转发被拒的原因（去重告警用）
  std::string fwd_last_reject_;

  std::unique_ptr<SourceArbiter> arbiter_;
  std::unique_ptr<CommandNormalizer> normalizer_;

  ControlMode control_mode_{ControlMode::CSP};

  // 每条命令的默认有效期（ms），命令未显式给 timeout_ms 时使用
  std::int64_t default_timeout_ms_{500};

  // 超时后的降级策略："hold"（保持，默认）或 "disable"
  std::string timeout_action_{"hold"};

  bool safety_degrade_enabled_{true};

  /// 每个安全来源（如 "lite_driver_safety_can0"）最近一次的 level。
  ///
  /// ⚠️ 必须**按来源分键**，不能用一个全局变量：驱动是每条 CAN 总线一个
  ///    实例，两个实例都往全局 /safety_status 发布。若共用一个变量，
  ///    can1 的 OK 会把 can0 的 FAULT 记忆清掉，导致同一故障被无限重复
  ///    告警、重复触发降级（实测踩过）。
  std::map<std::string, std::uint8_t> last_safety_level_by_source_;

  /// 最近一次非 OK 的安全状态（供 get_status 回读）。
  std::uint8_t last_safety_level_{0};
  std::uint32_t last_safety_flags_{0};
  std::string last_safety_source_;

  // 最近一次由活跃源提交的目标（用于超时保持 / 状态发布）
  JointTargetSet last_target_;
  bool has_last_target_{false};

  // --- ROS 接口 ---
  rclcpp::Subscription<robstride_msgs::msg::MotionCommand>::SharedPtr cmd_sub_;
  rclcpp::Subscription<robstride_msgs::msg::SafetyStatus>::SharedPtr safety_sub_;

  /// 两条协议的下发通路 —— 都发给控制器插件实例，只是接口集合不同。
  ///
  /// ⚠️ 话题名是**参数**（`csp_command_topic` / `mit_command_topic`），
  ///    不再硬编码 —— 因为"哪个控制器是命令接收方"取决于 launch 的
  ///    `controller:=` 选择。
  rclcpp::Publisher<robstride_msgs::msg::JointCommand>::SharedPtr csp_pub_;
  rclcpp::Publisher<robstride_msgs::msg::JointCommand>::SharedPtr mit_pub_;
  rclcpp::Publisher<robstride_msgs::msg::SourceStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr heartbeat_pub_;

  std::string csp_command_topic_;
  std::string mit_command_topic_;

  /// 本机是否装了夹爪（= URDF 的 mode:=arms_grippers）。
  ///
  /// ⚠️ 为什么桥要自己按这个开关裁剪关节：
  ///    下发的 JointCommand 的 `joint_names` 必须与**命令接收控制器**的
  ///    `joints` 参数**逐个一致**（顺序也要一致），否则控制器整帧拒绝。
  ///    而 arm_joints（用于"关节→臂"直控转发映射）默认**含夹爪**。
  bool use_grippers_{false};

  /// 数据源未给增益时的兜底值。
  /// ⚠️ 不能给 0：tracking 控制器在 Kp=0/Kd=0 时 τ=0，关节是**松的**，
  ///    看起来就像"命令没生效"。
  double default_stiffness_{20.0};
  double default_damping_{1.0};

  // ===========================================================================
  // 模式 / 控制器状态（吸收自 mode_manager）
  // ===========================================================================

  std::string cm_name_{"/controller_manager"};

  /// 各控制器名（可由参数覆盖，便于将来改名而不改代码）。
  std::string zero_torque_name_{"zero_torque_controller"};
  std::string hold_name_{"hold_controller"};
  std::string tracking_name_{"tracking_controller"};
  std::string csp_monitor_name_{"csp_monitor_controller"};
  std::string csp_hold_name_{"csp_hold_controller"};
  std::string csp_tracking_name_{"csp_tracking_controller"};

  /// 当前模式（**记账**）。开机时由 tickModeSync() 从 controller_manager
  /// 的实际状态同步，不假设初值。
  Mode current_mode_{Mode::CspMonitor};
  bool mode_synced_{false};

  /// controller_manager 报告的全部控制器名（含 inactive/unconfigured）。
  /// 用 `std::set` 便于查"目标控制器是否已加载"。受 mode_mutex_ 保护。
  std::set<std::string> loaded_controllers_;

  /// 当前**实际 active** 的控制器名（空 = 没有 active 的）。
  /// 与 current_mode_ 分开保存：两者不一致正是要暴露的情形
  /// （记账成功但控制器没跑起来）。受 mode_mutex_ 保护。
  std::string active_controller_;

  mutable std::mutex mode_mutex_;

  rclcpp::Client<controller_manager_msgs::srv::SwitchController>::SharedPtr
  switch_client_;
  rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedPtr
  list_client_;

  /// 每臂一个驱动 `/<arm>/set_enabled` 客户端（std_srvs/SetBool）。
  /// CSP 组的电机使能**不由硬件生命周期决定**（on_activate 不使能），
  /// 所以必须由本节点显式控制。
  std::vector<rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr> arm_enable_clients_;

  /// 等服务应答的超时（ms）。吸收自 mode_manager 的硬编码值。
  std::int64_t switch_timeout_ms_{10000};

  /// 启动期等待「目标控制器被 spawner 加载」的最长时间（ms）。
  ///
  /// 为什么需要：hold/tracking 由 launch 的 spawner 以 --inactive 异步加载，
  /// 实测比 zero_torque 晚 2~3 秒。Move 节点若在这之前 set_mode→TRACKING，
  /// bridge 会判定「未加载」直接失败，Move 侧随即进 FAULT。
  /// 这里在 startup_wait_ms 内轮询 loaded_controllers_ 再决定是否失败。
  std::int64_t startup_wait_ms_{3000};
  std::int64_t enable_timeout_ms_{15000};

  rclcpp::Service<robstride_msgs::srv::SetMode>::SharedPtr set_mode_srv_;
  rclcpp::Service<robstride_msgs::srv::GetBridgeStatus>::SharedPtr get_status_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr standby_srv_;
  rclcpp::Service<robstride_msgs::srv::SetSource>::SharedPtr set_source_srv_;
  rclcpp::Service<robstride_msgs::srv::SetActiveSource>::SharedPtr
  set_active_source_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_fault_srv_;

  /// service / 订阅 / 定时器共用的 Reentrant 回调组。
  ///
  /// 必须与 bridge_node_main.cpp 的 MultiThreadedExecutor 配对使用：
  /// 本节点的 service 回调会**同步等待** controller_manager 的应答，而应答的
  /// 送达需要执行器另有线程去 spin client 的响应回调。单线程 +
  /// MutuallyExclusive 组下，等待线程就是唯一线程 → 必然超时。
  rclcpp::CallbackGroup::SharedPtr cb_group_;

  // 整机降级去重：避免 100 Hz tick 反复重入同一个慢操作。
  std::atomic<bool> degrade_in_flight_{false};

  /// 最近一次成功执行的降级模式（255 = 从未降级）。
  std::atomic<std::uint8_t> last_degraded_mode_{255};

  rclcpp::TimerBase::SharedPtr tick_timer_;

  /// 模式同步定时器（低频，吸收自 mode_manager 的 tick）。
  /// 独立于 100 Hz 的仲裁 tick —— 它要发服务调用，慢。
  rclcpp::TimerBase::SharedPtr mode_sync_timer_;

  /// 成功转发给控制器的命令条数（诊断）。
  std::atomic<std::uint64_t> forwarded_count_{0};
};

}  // namespace lite_bridge

#endif  // LITE_MOTION_MUX__MOTION_MUX_NODE_HPP_
