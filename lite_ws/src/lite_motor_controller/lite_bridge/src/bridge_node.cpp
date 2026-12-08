// Copyright (c) 2026
// lite_bridge 节点实现 —— 见 bridge_node.hpp 的架构说明

#include "lite_bridge/bridge_node.hpp"
#include "lite_bridge/safety_labels.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cinttypes>
#include <thread>
#include <sstream>

namespace lite_bridge
{

// ===========================================================================
// 位值漂移守卫
// ===========================================================================
//
// safety_labels.hpp **刻意不依赖 ROS**（好让它能被脱离 ROS 的测试直接 include），
// 代价是标志位/等级的值在那里重复了一份。这里逐个 static_assert 对齐 ——
// 任何一侧改动都会**编译失败**，绝不会静默把降级原因译错
// （译错的原因比没有原因更糟）。
static_assert(safety_labels::kLevelOk == robstride_msgs::msg::SafetyStatus::OK,
  "SafetyStatus::OK 变了，同步 safety_labels.hpp");
static_assert(safety_labels::kLevelWarning == robstride_msgs::msg::SafetyStatus::WARNING,
  "SafetyStatus::WARNING 变了，同步 safety_labels.hpp");
static_assert(safety_labels::kLevelFault == robstride_msgs::msg::SafetyStatus::FAULT,
  "SafetyStatus::FAULT 变了，同步 safety_labels.hpp");
static_assert(safety_labels::kLevelCritical == robstride_msgs::msg::SafetyStatus::CRITICAL,
  "SafetyStatus::CRITICAL 变了，同步 safety_labels.hpp");

static_assert(safety_labels::kFlagBusOff == robstride_msgs::msg::SafetyStatus::FLAG_BUS_OFF,
  "FLAG_BUS_OFF 变了，同步 safety_labels.hpp");
static_assert(safety_labels::kFlagRxTimeout == robstride_msgs::msg::SafetyStatus::FLAG_RX_TIMEOUT,
  "FLAG_RX_TIMEOUT 变了，同步 safety_labels.hpp");
static_assert(safety_labels::kFlagTxQueueOverrun ==
  robstride_msgs::msg::SafetyStatus::FLAG_TX_QUEUE_OVERRUN,
  "FLAG_TX_QUEUE_OVERRUN 变了，同步 safety_labels.hpp");
static_assert(safety_labels::kFlagMotorFault == robstride_msgs::msg::SafetyStatus::FLAG_MOTOR_FAULT,
  "FLAG_MOTOR_FAULT 变了，同步 safety_labels.hpp");
static_assert(safety_labels::kFlagTemperatureLimit ==
  robstride_msgs::msg::SafetyStatus::FLAG_TEMPERATURE_LIMIT,
  "FLAG_TEMPERATURE_LIMIT 变了，同步 safety_labels.hpp");
static_assert(safety_labels::kFlagInvalidFrame ==
  robstride_msgs::msg::SafetyStatus::FLAG_INVALID_FRAME,
  "FLAG_INVALID_FRAME 变了，同步 safety_labels.hpp");
static_assert(safety_labels::kFlagServoDrop == robstride_msgs::msg::SafetyStatus::FLAG_SERVO_DROP,
  "FLAG_SERVO_DROP 变了，同步 safety_labels.hpp");
static_assert(safety_labels::kFlagPositionClamped ==
  robstride_msgs::msg::SafetyStatus::FLAG_POSITION_CLAMPED,
  "FLAG_POSITION_CLAMPED 变了，同步 safety_labels.hpp");
static_assert(safety_labels::kFlagEstop == robstride_msgs::msg::SafetyStatus::FLAG_ESTOP,
  "FLAG_ESTOP 变了，同步 safety_labels.hpp");

namespace
{
constexpr char kLogger[] = "lite_bridge";

std::string toLower(std::string s)
{
  std::transform(s.begin(), s.end(), s.begin(),
    [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return s;
}
}  // namespace

// ---------------------------------------------------------------------------
BridgeNode::BridgeNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("lite_bridge", options)
{
  declareParameters();

  std::string err;
  if (!loadConfiguration(err)) {
    RCLCPP_ERROR(get_logger(), "配置加载失败：%s", err.c_str());
    throw std::runtime_error("lite_bridge 配置失败: " + err);
  }

  // -------------------------------------------------------------------------
  // 回调组：Reentrant，且**必须**与 MultiThreadedExecutor 配对（见
  // bridge_node_main.cpp 顶部）。
  //
  // ⚠️ 为什么 service 与订阅必须用同一个 Reentrant 组：
  //    本节点的 service 回调会同步等待驱动的服务应答，而"应答送达"需要
  //    执行器另有一条线程去 spin client 的响应回调。若这些实体被放在
  //    MutuallyExclusive 组里，同组回调互斥 → 等待期间别的回调也跑不了，
  //    依然会退化成单线程行为。用 Reentrant 组让它们可以真正并发。
  //
  // ⚠️ 关于 bridge_node.cpp 历史注释里"CSP 订阅指定 Reentrant 组时回调
  //    从不执行"的实测记录：那条记录成立的前提是**单线程执行器**。
  //    单线程 + Reentrant 会出现回调饥饿；换成多线程后前提已变。
  //    该现象已随本次修改一并复测（见 commit 说明），不是靠推理断定。
  // -------------------------------------------------------------------------
  // ⚠️ 第二个参数保持默认的 true —— 它的语义是
  //    "自动把这个回调组挂到执行器上"。
  //
  //    本次修改**实测踩过这个坑**：写成 false 时，本组内的 service /
  //    订阅 / 定时器**全部不会被 spin**。现象是 `ros2 service call`
  //    发出去后永远没有应答 —— 连不碰任何驱动的 set_active_source 都不回，
  //    而节点启动日志一切正常、`ros2 service list` 也能看到服务。
  //    这种"服务在列表里但永不回应"的形态极具迷惑性，务必保持 true。
  cb_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);

  auto sub_opts = rclcpp::SubscriptionOptions();
  sub_opts.callback_group = cb_group_;

  // --- 订阅：所有数据源的统一入口 ---
  //
  // ⚠️ 用单个话题而不是"每源一个话题"：
  //    源的身份由消息里的 source 字段声明，仲裁器负责校验它是否被授权。
  //    若改成"每源一个话题"，新增源就要改节点的订阅列表 —— 而
  //    "加数据源不改状态机"正是本架构要保证的性质。
  cmd_sub_ = create_subscription<robstride_msgs::msg::MotionCommand>(
    "~/motion_command", rclcpp::QoS(10).reliable(),
    std::bind(&BridgeNode::onMotionCommand, this, std::placeholders::_1),
    sub_opts);

  // 安全状态：驱动发布，非 OK 时本节点自动降级
  rclcpp::QoS safety_qos(1);
  safety_qos.transient_local().reliable();
  safety_sub_ = create_subscription<robstride_msgs::msg::SafetyStatus>(
    "/safety_status", safety_qos,
    std::bind(&BridgeNode::onSafetyStatus, this, std::placeholders::_1),
    sub_opts);

  // --- 发布 ---
  // 两条协议各发到一个控制器实例（都是 lite_controller 插件）。
  // 话题名用绝对名 —— 它们属于控制器节点，不是本节点。
  //
  // ⚠️ 话题名来自参数（见 declareParameters 的说明）：
  //    modes（默认）下 MIT 通路指向 /tracking_controller/command，
  //    那才是三态模式里唯一会读命令的控制器。
  //    CSP 通路在 modes 下**无接收方**，仅 controller:=csp 时有用。
  csp_pub_ = create_publisher<robstride_msgs::msg::JointCommand>(
    csp_command_topic_, rclcpp::QoS(10).reliable());
  mit_pub_ = create_publisher<robstride_msgs::msg::JointCommand>(
    mit_command_topic_, rclcpp::QoS(10).reliable());
  RCLCPP_INFO(get_logger(),
    "命令下发话题：CSP → %s ；MIT → %s（当前模式：%s）",
    csp_command_topic_.c_str(), mit_command_topic_.c_str(),
    control_mode_ == ControlMode::MIT ? "MIT" : "CSP");
  status_pub_ = create_publisher<robstride_msgs::msg::SourceStatus>(
    "~/source_status", rclcpp::QoS(1).transient_local().reliable());

  // --- 服务：对外接口（上层**只**需要这几个）---
  //
  // ⚠️ 此前这里有 5 个服务，其中 set_control_mode / set_operating_mode 都
  //    依赖 robstride_msgs/{Enable,Disable,GetControlMode,SetMotionMode} ——
  //    那四个服务**没有任何节点提供**（实测调用返回 "disable 服务不可用"）。
  //    现已删除，收敛为 set_mode 一个模式入口。
  set_mode_srv_ = create_service<robstride_msgs::srv::SetMode>(
    "~/set_mode",
    std::bind(&BridgeNode::handleSetMode, this,
      std::placeholders::_1, std::placeholders::_2),
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable(), cb_group_);

  get_status_srv_ = create_service<robstride_msgs::srv::GetBridgeStatus>(
    "~/get_status",
    std::bind(&BridgeNode::handleGetBridgeStatus, this,
      std::placeholders::_1, std::placeholders::_2),
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable(), cb_group_);

  standby_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/standby",
    std::bind(&BridgeNode::handleStandby, this,
      std::placeholders::_1, std::placeholders::_2),
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable(), cb_group_);

  // 数据源控制与切换（现行入口）—— AUTO / LOCK / HANDOVER / PREEMPT
  set_source_srv_ = create_service<robstride_msgs::srv::SetSource>(
    "~/set_source",
    std::bind(&BridgeNode::handleSetSource, this,
      std::placeholders::_1, std::placeholders::_2),
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable(), cb_group_);

  // 兼容别名：老接口只等价于 LOCK / AUTO，**没有 HANDOVER**。
  set_active_source_srv_ = create_service<robstride_msgs::srv::SetActiveSource>(
    "~/set_active_source",
    std::bind(&BridgeNode::handleSetActiveSource, this,
      std::placeholders::_1, std::placeholders::_2),
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable(), cb_group_);

  // 故障恢复入口 —— 没有它，一次安全降级就会让本节点永久停在 FAULT。
  clear_fault_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/clear_fault",
    std::bind(&BridgeNode::handleClearFault, this,
      std::placeholders::_1, std::placeholders::_2),
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable(), cb_group_);

  // --- 模式切换的底层客户端（吸收自 mode_manager）---------------------------
  //
  // ⚠️ 用默认回调组（不指定 cb_group_）—— 与 mode_manager 一致。
  //    这些客户端的响应回调由执行器在别的线程 spin（MultiThreadedExecutor）。
  switch_client_ = create_client<controller_manager_msgs::srv::SwitchController>(
    cm_name_ + "/switch_controller");
  list_client_ = create_client<controller_manager_msgs::srv::ListControllers>(
    cm_name_ + "/list_controllers");

  // 每臂一个驱动的 ~/set_enabled（CSP 组使能/失能电机用）。
  // 名称由 arm_names_ 派生（ros2_control 会把组件名归一化为小写）。
  for (const auto & arm : arm_names_) {
    const std::string svc = "/" + arm + "/set_enabled";
    arm_enable_clients_.push_back(
      create_client<std_srvs::srv::SetBool>(svc));
  }
  if (arm_enable_clients_.empty()) {
    RCLCPP_WARN(get_logger(),
      "arm_names 为空 —— CSP 组将**无法使能/失能电机**"
      "（进 mode6/7 时电机会保持自由）。");
  }

  // --- CSP 整机直控转发（吸收原 lite_bridge_orchestrator 职责）---
  setupCspForwarding();

  // --- 周期 tick：仲裁 ---
  const double tick_hz = get_parameter("tick_rate_hz").as_double();
  const auto tick_period = std::chrono::duration<double>(1.0 / std::max(1.0, tick_hz));
  tick_timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(tick_period),
    std::bind(&BridgeNode::onTick, this), cb_group_);

  // --- 模式同步 tick（吸收自 mode_manager）----------------------------------
  //
  // 独立于仲裁 tick：仲裁要 100 Hz，而"刷新控制器加载状态"5 Hz 足够，
  // 且它要发服务调用（慢），不该挤在 100 Hz 的路径上。
  //
  // ⚠️ 为什么必须**周期性**同步而不是启动查一次：spawner 是异步的，
  //    控制器可能在本节点起来之后才被激活。启动阶段要"观察到就采纳"。
  const double mode_tick_hz = get_parameter("mode_tick_hz").as_double();
  const auto mode_tick_period =
    std::chrono::duration<double>(1.0 / std::max(0.1, mode_tick_hz));
  mode_sync_timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(mode_tick_period),
    std::bind(&BridgeNode::tickModeSync, this), cb_group_);

  RCLCPP_INFO(get_logger(),
    "lite_bridge 已启动：%zu 个数据源，%zu 个关节，协议=%s（当前模式待同步）",
    arbiter_->size(), canonical_joints_.size(), controlModeName(control_mode_));
  RCLCPP_INFO(get_logger(),
    "模式入口：/lite_bridge/set_mode {protocol, mode}；"
    "回读：/lite_bridge/get_status；安全：/lite_bridge/standby");
}

// ---------------------------------------------------------------------------
void BridgeNode::declareParameters()
{
  // ⚠️ 显式写出模板参数类型（如 <double>）而不是让编译器从字面量推导 ——
  //    否则 {} 与裸字面量会被当成 ParameterDescriptor 重载，产生
  //    "would use explicit constructor" 警告。
  declare_parameter<std::vector<std::string>>(
    "canonical_joints", std::vector<std::string>{});
  declare_parameter<std::vector<std::string>>(
    "arm_names", std::vector<std::string>{"LiteLeftArm", "LiteRightArm"});
  declare_parameter<double>("tick_rate_hz", 100.0);
  declare_parameter<double>("default_timeout_ms", 500.0);
  declare_parameter<std::string>("timeout_action", std::string("hold"));

  // --- 协议开关（轴 1）------------------------------------------------------
  //
  // 本节点**启动时**认为驱动处于哪种协议。必须与 launch 的 `control_mode:=`
  // 一致，否则 `dispatchToDriver` 会把指令发到无人订阅的话题
  // （症状：桥运行正常、日志正常，电机就是不动）。
  //
  // ⚠️ 运行期**不可改**：换协议 = 驱动 run_mode 变了，是协议级切换，
  //    手册要求停机重走进入序列。`/lite_bridge/set_mode` 收到跨协议的请求
  //    会拒绝，并在 `required_launch_args` 里给出重启所需参数。
  //
  // ⚠️ 源消息里的 `MotionCommand.mode` 必须与此**一致**，否则整帧被拒
  //    —— 源只能"请求"，不能"决定"。
  declare_parameter<std::string>("initial_control_mode", std::string("csp"));

  // --- 模式/控制器切换参数（吸收自 mode_manager）----------------------------
  declare_parameter<std::string>(
    "controller_manager", std::string("/controller_manager"));
  declare_parameter<std::string>(
    "zero_torque_controller", std::string("zero_torque_controller"));
  declare_parameter<std::string>("hold_controller", std::string("hold_controller"));
  declare_parameter<std::string>(
    "tracking_controller", std::string("tracking_controller"));
  declare_parameter<std::string>(
    "csp_monitor_controller", std::string("csp_monitor_controller"));
  declare_parameter<std::string>(
    "csp_hold_controller", std::string("csp_hold_controller"));
  declare_parameter<std::string>(
    "csp_tracking_controller", std::string("csp_tracking_controller"));
  // 控制器加载状态刷新频率（Hz）。它要发服务调用，不宜太高。
  declare_parameter<double>("mode_tick_hz", 5.0);
  // 等 controller_manager switch_controller 应答的超时（ms）。
  declare_parameter<std::int64_t>("switch_timeout_ms", 10000);
  // 启动期等 spawner 把 hold/tracking 加载完的最长时间（ms）。
  declare_parameter<std::int64_t>("startup_wait_ms", 3000);
  // 等驱动 ~/set_enabled 应答的超时（ms）。
  // ⚠️ 驱动的使能序列是**同步**的，两臂 14 台累计约 2.1 秒（每台 sleep 150ms
  //    避免撑爆 gs_usb TX FIFO），所以这个值不能太小。
  declare_parameter<std::int64_t>("enable_timeout_ms", 15000);

  // 关节 → 臂 的映射，用于整机 CSP 直控转发。
  // 格式："臂名:j1,j2,...;臂名2:j3,j4,..."（吸收自 lite_bridge_orchestrator）
  declare_parameter<std::string>("arm_joints", std::string(""));
  declare_parameter<bool>("safety_degrade_enabled", true);

  // 数据源列表：name / priority / exclusive / timeout_ms（长度必须一致）
  declare_parameter<std::vector<std::string>>(
    "source_names", std::vector<std::string>{});
  declare_parameter<std::vector<std::int64_t>>(
    "source_priorities", std::vector<std::int64_t>{});
  declare_parameter<std::vector<bool>>(
    "source_exclusive", std::vector<bool>{});
  declare_parameter<std::vector<std::int64_t>>(
    "source_timeouts_ms", std::vector<std::int64_t>{});

  // --- 命令下发话题 ---------------------------------------------------------
  // 默认指向三态模式（controller:=modes，本项目默认）下**唯一**的命令接收方
  // tracking_controller。
  //
  // ⚠️ 为什么是参数而不是硬编码：接收方随 launch 的 `controller:=` 而变 ——
  //    modes(默认) → /tracking_controller/command
  //    csp          → /csp_controller/command
  //    硬编码会让默认模式下指令发到**无人订阅**的话题，症状是
  //    "桥在正常运行、日志正常，但电机就是不动"（原已知问题 #2）。
  declare_parameter<std::string>(
    "mit_command_topic", std::string("/tracking_controller/command"));
  declare_parameter<std::string>(
    "csp_command_topic", std::string("/csp_controller/command"));

  // 本机是否装夹爪（= URDF 的 mode:=arms_grippers）。
  // 控制 canonical_joints 是否保留 `*_gripper`，详见头文件注释。
  declare_parameter<bool>("use_grippers", false);

  // 源未提供增益时的兜底值。
  // ⚠️ 必须 > 0：tracking_controller 在 Kp=0/Kd=0 时输出 τ=0，
  //    关节是松的，看起来就像"命令没生效"。
  declare_parameter<double>("default_stiffness", 20.0);
  declare_parameter<double>("default_damping", 1.0);
}

bool BridgeNode::loadConfiguration(std::string & err)
{
  canonical_joints_ = get_parameter("canonical_joints").as_string_array();
  if (canonical_joints_.empty()) {
    err = "参数 canonical_joints 为空；必须给出关节顺序（取自 URDF）";
    return false;
  }

  // --- 按"是否装夹爪"裁剪命令关节列表，与驱动侧保持一致 --------------------
  //
  // 下发 JointCommand 的 joint_names 必须与命令接收控制器（tracking_controller）
  // 的 `joints` **逐个一致**（含顺序），否则整帧被拒：
  //     "命令被拒绝（整帧丢弃）：关节列表不符 —— ..."
  //
  // arm_joints 的默认值是**含夹爪**的（它同时用于"关节→臂"直控转发映射，
  // 那里多几个关节无害），而 mode:=arms（默认）下驱动只有 14 个臂关节。
  // 不裁剪就会多出 left_gripper/right_gripper，从索引 7 起全部错位。
  //
  // `*_gripper_passive_joint`（夹爪从动指）没有电机、不在 ros2_control 段里，
  // 永远不会出现在 canonical_joints 中 —— 这里只处理带驱动的 `*_gripper`。
  use_grippers_ = get_parameter("use_grippers").as_bool();
  if (!use_grippers_) {
    const auto before = canonical_joints_.size();
    canonical_joints_.erase(
      std::remove_if(canonical_joints_.begin(), canonical_joints_.end(),
        [](const std::string & j) {
          return j.size() >= 8 && j.compare(j.size() - 8, 8, "_gripper") == 0;
        }),
      canonical_joints_.end());
    if (canonical_joints_.size() != before) {
      RCLCPP_INFO(get_logger(),
        "use_grippers=false：命令关节列表裁掉 %zu 个夹爪关节（%zu → %zu），"
        "与 mode:=arms 的驱动侧一致",
        before - canonical_joints_.size(), before, canonical_joints_.size());
    }
  }
  if (canonical_joints_.empty()) {
    err = "canonical_joints 裁剪后为空；检查 use_grippers 与 arm_joints 配置";
    return false;
  }
  RCLCPP_INFO(get_logger(), "命令关节列表（%zu 个，use_grippers=%s）：%s",
    canonical_joints_.size(), use_grippers_ ? "true" : "false",
    [this] {
      std::string s;
      for (std::size_t i = 0; i < canonical_joints_.size(); ++i) {
        if (i) {s += ", ";}
        s += canonical_joints_[i];
      }
      return s;
    }().c_str());

  arm_names_ = get_parameter("arm_names").as_string_array();
  default_timeout_ms_ =
    static_cast<std::int64_t>(get_parameter("default_timeout_ms").as_double());
  timeout_action_ = get_parameter("timeout_action").as_string();
  if (timeout_action_ != "hold" && timeout_action_ != "disable") {
    err = "timeout_action 必须是 'hold' 或 'disable'，得到 '" + timeout_action_ + "'";
    return false;
  }
  safety_degrade_enabled_ = get_parameter("safety_degrade_enabled").as_bool();

  // 命令下发话题 + 兜底增益
  mit_command_topic_ = get_parameter("mit_command_topic").as_string();
  csp_command_topic_ = get_parameter("csp_command_topic").as_string();
  if (mit_command_topic_.empty() || csp_command_topic_.empty()) {
    err = "命令话题参数不能为空（mit_command_topic / csp_command_topic）";
    return false;
  }
  default_stiffness_ = get_parameter("default_stiffness").as_double();
  default_damping_ = get_parameter("default_damping").as_double();
  if (default_stiffness_ < 0.0 || default_damping_ < 0.0) {
    err = "default_stiffness / default_damping 不能为负";
    return false;
  }

  const auto mode_str = toLower(get_parameter("initial_control_mode").as_string());
  control_mode_ = (mode_str == "mit") ? ControlMode::MIT : ControlMode::CSP;

  // --- 模式/控制器切换配置（吸收自 mode_manager）---------------------------
  cm_name_ = get_parameter("controller_manager").as_string();
  zero_torque_name_ = get_parameter("zero_torque_controller").as_string();
  hold_name_ = get_parameter("hold_controller").as_string();
  tracking_name_ = get_parameter("tracking_controller").as_string();
  csp_monitor_name_ = get_parameter("csp_monitor_controller").as_string();
  csp_hold_name_ = get_parameter("csp_hold_controller").as_string();
  csp_tracking_name_ = get_parameter("csp_tracking_controller").as_string();
  switch_timeout_ms_ = get_parameter("switch_timeout_ms").as_int();
  startup_wait_ms_ = get_parameter("startup_wait_ms").as_int();
  enable_timeout_ms_ = get_parameter("enable_timeout_ms").as_int();

  // 开机时的模式记账初值：按协议猜一个**安全档**，随后由 tickModeSync()
  // 用 controller_manager 的实际状态覆盖。不猜"TRACKING"这类会动的档。
  current_mode_ = safeModeOf(protocolGroup(protocolOf(control_mode_)));

  // --- 数据源 ---
  const auto names = get_parameter("source_names").as_string_array();
  const auto prios = get_parameter("source_priorities").as_integer_array();
  const auto excl = get_parameter("source_exclusive").as_bool_array();
  const auto tos = get_parameter("source_timeouts_ms").as_integer_array();

  // 允许**零数据源**启动 —— 此时本节点仍提供整机模式编排与 CSP 直控转发，
  // 只是没有源能通过仲裁（任何命令都会被判为"未知源"而丢弃）。
  //
  // 为什么不在零源时报错：lite_bringup 的场景常常只需要模式编排
  // （上电、使能、RViz 看姿态），数据源是后接的。强制要求数据源会让
  // "还没接遥操就不能启动" —— 那是把部署顺序变成了硬约束。
  if (names.empty()) {
    RCLCPP_WARN(get_logger(),
      "未配置任何数据源（source_names 为空）—— 本节点仅提供整机模式编排"
      "与 CSP 直控转发；任何 motion_command 都会被丢弃。"
      "接数据源时在 config/bridge.yaml 里配置。");
  }
  if (prios.size() != names.size() || excl.size() != names.size() ||
    tos.size() != names.size())
  {
    std::ostringstream os;
    os << "数据源参数长度不一致：names=" << names.size()
       << " priorities=" << prios.size()
       << " exclusive=" << excl.size()
       << " timeouts_ms=" << tos.size() << "（必须全部相等）";
    err = os.str();
    return false;
  }

  std::vector<SourceSpec> specs;
  specs.reserve(names.size());
  for (std::size_t i = 0; i < names.size(); ++i) {
    SourceSpec s;
    s.name = names[i];
    s.priority = static_cast<std::uint8_t>(std::clamp<std::int64_t>(prios[i], 0, 255));
    s.exclusive = excl[i];
    s.timeout_ms = (tos[i] > 0) ? tos[i] : default_timeout_ms_;
    specs.push_back(s);
  }

  arbiter_ = std::make_unique<SourceArbiter>(specs);
  normalizer_ = std::make_unique<CommandNormalizer>(canonical_joints_);
  last_target_.resize(canonical_joints_.size());
  return true;
}

// ---------------------------------------------------------------------------
std::int64_t BridgeNode::nowMs() const
{
  return std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

void BridgeNode::onMotionCommand(
  const robstride_msgs::msg::MotionCommand::SharedPtr msg)
{
  const auto now = nowMs();

  // --- ① 记账（即使最终不转发，也要记录"这个源还活着"）---
  //
  // ⚠️ 先记账再判授权：一个被抢占的源仍在持续发命令，说明它随时可以
  //    接回控制权；若只在被授权时才记账，抢占源一释放控制权，
  //    被抢占的源就会因为"看起来已超时"而无法立即接管。
  if (!arbiter_->reportCommand(msg->source, now)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
      "丢弃未知数据源 '%s' 的命令", msg->source.c_str());
    return;
  }

  // --- ② 授权校验（不变量 I2）---
  if (!arbiter_->allowsCommand(msg->source)) {
    arbiter_->noteRejected(
      "数据源 '" + msg->source + "' 当前未被授权，命令被丢弃");
    RCLCPP_DEBUG(get_logger(), "丢弃未授权源 '%s' 的命令", msg->source.c_str());
    return;
  }

  // --- ③ 归一化 ---
  RawCommand raw;
  raw.joint_names = msg->joint_names;
  raw.position = msg->position;
  raw.velocity = msg->velocity;
  raw.effort = msg->effort;
  raw.kp = msg->kp;
  raw.kd = msg->kd;
  raw.has_position_field = !msg->position.empty();
  raw.has_velocity_field = !msg->velocity.empty();
  raw.has_effort_field = !msg->effort.empty();
  raw.has_gain_field = !msg->kp.empty() || !msg->kd.empty();
  raw.mode = msg->mode;

  JointTargetSet target;
  const auto nr = normalizer_->normalize(raw, target);
  for (const auto & w : nr.warnings) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "[%s] %s",
      msg->source.c_str(), w.c_str());
  }
  if (!nr.ok) {
    arbiter_->noteRejected("源 '" + msg->source + "' 的命令归一化失败: " + nr.error);
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
      "源 '%s' 的命令被拒：%s", msg->source.c_str(), nr.error.c_str());
    return;
  }

  // --- ④ 协议一致性 ---
  //
  // 消息声明的模式若与驱动当前模式不符，**不能**在这里悄悄切换
  // （切换需要停机，是重动作）。正确处理是拒绝并要求上游先调
  // set_control_mode —— 让"协议切换"始终是个显式、可审计的动作。
  const ControlMode requested = (msg->mode == robstride_msgs::msg::MotionCommand::MODE_MIT)
    ? ControlMode::MIT : ControlMode::CSP;
  if (requested != control_mode_) {
    arbiter_->noteRejected(
      "源 '" + msg->source + "' 请求 " + controlModeName(requested) +
      "，但当前协议是 " + controlModeName(control_mode_) + "；请先调用 set_control_mode");
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
      "源 '%s' 请求 %s 模式，但当前为 %s。请先调用 ~/set_control_mode 切换"
      "（切换需要停机，不能隐式进行）",
      msg->source.c_str(), controlModeName(requested), controlModeName(control_mode_));
    return;
  }

  // --- ⑤ 记录并下发 ---
  last_target_ = target;
  has_last_target_ = true;
  dispatchToDriver(target);
}

// ---------------------------------------------------------------------------
// CSP 整机直控分发（吸收自 lite_bridge_orchestrator）
// ---------------------------------------------------------------------------

void BridgeNode::setupCspForwarding()
{
  const auto spec = get_parameter("arm_joints").as_string();
  if (spec.empty()) {
    RCLCPP_WARN(get_logger(),
      "参数 arm_joints 为空 —— 整机 CSP 直控转发**未启用**。");
    return;
  }

  auto trim = [](std::string v) {
      const auto b = v.find_first_not_of(" \t");
      const auto e = v.find_last_not_of(" \t");
      return (b == std::string::npos) ? std::string() : v.substr(b, e - b + 1);
    };

  // 解析 "Arm:j1,j2;Arm2:j3,j4"
  std::stringstream arms_ss(spec);
  std::string arm_spec;
  while (std::getline(arms_ss, arm_spec, ';')) {
    const auto colon = arm_spec.find(':');
    if (colon == std::string::npos) { continue; }
    std::string label = trim(arm_spec.substr(0, colon));
    const std::string joints = arm_spec.substr(colon + 1);
    if (label.empty()) { continue; }

    // 臂名小写：服务/话题名用（ros2_control 会把组件名归一化为小写）
    std::string low = toLower(label);
    arm_csp_pubs_[low] = create_publisher<robstride_msgs::msg::CspCommand>(
      "/" + low + "/csp_command", rclcpp::QoS(10).reliable());

    std::stringstream jss(joints);
    std::string jn;
    while (std::getline(jss, jn, ',')) {
      jn = trim(jn);
      if (jn.empty()) { continue; }
      joint_to_arm_[jn] = low;
    }
    RCLCPP_INFO(get_logger(), "直控转发：%s → /%s/csp_command", label.c_str(), low.c_str());
  }

  if (joint_to_arm_.empty()) {
    RCLCPP_WARN(get_logger(), "arm_joints 解析后没有任何关节，转发未启用");
    return;
  }

  // 整机入口订阅。
  //
  // ⚠️⚠️ **这条链路当前是死路**（见 src/README.md 已知问题 #11）：
  //    本节点把消息转发到 `/<arm>/csp_command`，但**本工作区内没有任何
  //    节点订阅它** —— 驱动重构成 SystemInterface 后没有把话题直控订阅
  //    搬过来（`lite_driver` 现在只有 1 个服务、0 个订阅）。
  //    官方的 CSP 入口只剩 `~/motion_command` → 控制器 → 硬件接口。
  //    保留此代码只为兼容外部订阅者；不要用它做新集成。
  //
  // ⚠️ 回调组：与其它实体共用 cb_group_（Reentrant），配合
  //    MultiThreadedExecutor 使用。历史注释里"指定 Reentrant 组时该订阅的
  //    回调从不执行"的实测记录，其前提是**单线程执行器**；本次已把执行器
  //    换成多线程并复测该回调确实被触发（本回调只做"分组 + 转发发布"，
  //    不阻塞、不等待任何服务，本就不需要独占线程）。
  auto csp_sub_opts = rclcpp::SubscriptionOptions();
  csp_sub_opts.callback_group = cb_group_;
  csp_cmd_sub_ = create_subscription<robstride_msgs::msg::CspCommand>(
    "/lite_bridge/csp_command", rclcpp::QoS(10).reliable(),
    std::bind(&BridgeNode::onCspCommand, this, std::placeholders::_1),
    csp_sub_opts);

  RCLCPP_WARN(get_logger(),
    "整机直控入口已就绪：/lite_bridge/csp_command（%zu 个关节，分发到 %zu 条臂）"
    " —— 但 /<arm>/csp_command **在本工作区内没有订阅者**，消息会被丢弃。"
    "请改用 /lite_bridge/motion_command（见 src/README.md 已知问题 #11）。",
    joint_to_arm_.size(), arm_csp_pubs_.size());
}

void BridgeNode::onCspCommand(const robstride_msgs::msg::CspCommand::SharedPtr msg)
{
  if (msg->joint_names.empty()) {
    if (fwd_last_reject_ != "empty") {
      fwd_last_reject_ = "empty";
      RCLCPP_WARN(get_logger(), "拒绝整机直控指令：未指定任何关节");
    }
    return;
  }
  if (msg->positions.size() != msg->joint_names.size()) {
    if (fwd_last_reject_ != "len") {
      fwd_last_reject_ = "len";
      RCLCPP_WARN(get_logger(),
        "拒绝整机直控指令：positions 长度 %zu 与 joint_names 长度 %zu 不符",
        msg->positions.size(), msg->joint_names.size());
    }
    return;
  }

  // 按臂分组
  std::map<std::string, robstride_msgs::msg::CspCommand> per_arm;
  for (std::size_t i = 0; i < msg->joint_names.size(); ++i) {
    const auto it = joint_to_arm_.find(msg->joint_names[i]);
    if (it == joint_to_arm_.end()) {
      const std::string why = "关节 '" + msg->joint_names[i] + "' 不属于任何臂";
      if (fwd_last_reject_ != why) {
        fwd_last_reject_ = why;
        RCLCPP_WARN(get_logger(), "拒绝整机直控指令：%s", why.c_str());
      }
      return;
    }
    auto & out = per_arm[it->second];
    out.header = msg->header;
    out.relative = msg->relative;
    out.joint_names.push_back(msg->joint_names[i]);
    out.positions.push_back(msg->positions[i]);
    if (i < msg->limit_spd.size()) { out.limit_spd.push_back(msg->limit_spd[i]); }
    if (i < msg->acc_rad.size()) { out.acc_rad.push_back(msg->acc_rad[i]); }
  }

  for (auto & [arm, cmd] : per_arm) {
    const auto pub = arm_csp_pubs_.find(arm);
    if (pub != arm_csp_pubs_.end()) { pub->second->publish(cmd); }
  }
  fwd_last_reject_.clear();
}

// ---------------------------------------------------------------------------
void BridgeNode::dispatchToDriver(const JointTargetSet & targets)
{
  // **两条协议共用一条下发通路**：本节点发 JointCommand 给 lite_controller，
  // 由它在 ros2_control 进程内写 command 接口。
  //
  //   MIT（control_mode=mit）→ mit_command_topic
  //         接收方 tracking_controller（只在 mode2 TRACKING 下 active），
  //         导出 5 个接口 → 驱动 encode_mit（类型 1 运控帧）      ✅ 真通路
  //
  //   CSP（control_mode=csp）→ csp_command_topic
  //         接收方 csp_tracking_controller（只在 mode7 CSP_TRACKING 下 active），
  //         只导出 position → 驱动写 loc_ref(0x7016)              ✅ 真通路
  //
  // ⚠️ 修复历史注释：此前这里写着"本工程的 CSP 是空壳、驱动没有 CSP 实现、
  //    /csp_controller/command 无人订阅"——那是 CSP 落地**之前**的状态，
  //    与现状完全相反（CSP 已实装并真机验证）。话题名由 launch 的
  //    `controller:=` 决定，`controller:=csp` 下 csp_command_topic 正确指向
  //    /csp_tracking_controller/command。
  //
  // ⚠️ 但**当前模式**决定命令是否真的生效：只有 mode2/mode7（TRACKING）
  //    会跟随上层指令；mode0/1/5/6 会忽略或写死值。用 /lite_bridge/get_status
  //    的 `mode_name` 确认。
  //
  // 为什么两条协议都走控制器（而不是像早期那样直发驱动）：
  //   ① 一条通路：协议差异只体现在发到哪个话题
  //   ② 命令校验统一：关节顺序/长度/有限性在一处把关
  //   ③ 陈旧降级统一：passive 语义按接口集合自动选择
  //
  // 代价：多了一跳 DDS（本节点 → 控制器）。对位置控制可接受。
  //   MIT 若要真正零 DDS，需让状态机本身成为控制器插件 —— 那条路本项目
  //   实测走不通（controller_manager 不 spin 插件自建的 subscription）。
  //   当前折中：状态机做决策 + 控制器做搬运。
  const bool mit = (control_mode_ == ControlMode::MIT);

  robstride_msgs::msg::JointCommand out;
  out.header.stamp = now();

  // 发**全量**关节而非"被触及的子集"：
  // 控制器的顺序校验要求 joint_names 与它的 joints 参数完全一致，
  // 裁剪子集会被整帧拒绝。
  // 注意：归一化器已保证 `targets` 覆盖全部 canonical 关节；下面的
  //      "未触及"分支只是防御性双保险，正常路径不会进入。
  out.joint_names = canonical_joints_;
  const std::size_t n = canonical_joints_.size();

  // ⚠️ **五个数组必须全部填充**，与 mit/csp 无关。
  //
  //    原因：接收方 tracking_controller（三态模式下的唯一命令入口）对
  //    JointCommand 做**整帧**校验 —— 五个数组长度都必须等于关节数，
  //    否则整帧丢弃（不是部分生效）。
  //    原实现只在 mit 时填后四个，于是 CSP 模式发出的 velocity/effort/
  //    stiffness/damping 长度为 0，被拒绝并打印
  //    "数组 'velocity' 长度 0 != 关节数 14" —— 表现为"桥在发但电机不动"。
  //
  //    ⚠️ 增益兜底**不能是 0**：tracking_controller 在 Kp=Kd=0 时输出 τ=0，
  //       关节是松的，同样看起来像"命令没生效"。
  //
  //    ⚠️⚠️ **未触及关节的 position 绝不能是 0**（本版已修）：
  //       0 在 CSP 下是**绝对目标** —— 命令电机奔向零点；MIT 下若配了
  //       Kp>0 则 τ = Kp·(0 − p_actual)，同样朝零位使劲。
  //
  //       防线有两道（本函数是第二道）：
  //         ① `CommandNormalizer::normalize()` 第 ④ 步**强制命令必须覆盖
  //            全部 canonical 关节**，覆盖不全直接整帧拒绝（入口拦截）。
  //         ② 本函数的防御性检查：真有未触及关节就先用 `last_target_`
  //            兜底；连历史值都没有（首条命令）则**整帧不发**。
  out.position.assign(n, 0.0);
  out.velocity.assign(n, 0.0);
  out.effort.assign(n, 0.0);
  out.stiffness.assign(n, default_stiffness_);
  out.damping.assign(n, default_damping_);

  for (std::size_t i = 0; i < n && i < targets.touched.size(); ++i) {
    if (!targets.touched[i]) { continue; }
    if (targets.has_position) { out.position[i] = targets.position[i]; }
    if (mit) {
      if (targets.has_velocity) { out.velocity[i] = targets.velocity[i]; }
      if (targets.has_effort) { out.effort[i] = targets.effort[i]; }
    }
    // ⚠️ 增益**不受 mit 限制**：接收方 tracking_controller 无论哪种模式
    //    都会用 stiffness/damping 合成力矩。若只在 MIT 下应用，CSP 模式下
    //    源给的增益会被静默忽略、退回到 default_stiffness_（20），
    //    表现为"源让关节软一点但机械臂还是硬的"。
    if (targets.has_gain) {
      out.stiffness[i] = targets.kp[i];
      out.damping[i] = targets.kd[i];
    }
  }

  // --- 未触及关节：兜底填充 + **防御性检查** ------------------------------
  //
  // ⚠️ 归一化器（command_normalizer.hpp 第 ④ 步）**已强制命令必须覆盖全部
  //    canonical 关节** —— 单关节 / 部分关节下发在**入口就被拒**。
  //    这里只做双保险：真出现未触及的关节时**整帧不发**。
  //
  //    为什么不能"填 0 了事"（**实测踩过**）：
  //      源只命令 `left_wrist_yaw`，未列出的 `left_elbow_pitch` 被填
  //      position=0 → CSP 下 0 是**绝对目标** → 电机真的从 +0.1167 走到
  //      +0.0002。MIT 下若该关节配了 Kp>0 也会朝零位使劲。
  //
  //    兜底值用"上一次命令的目标"；连它都没有（首条命令）就判定为不安全。
  std::size_t unsafe_joints = 0;
  for (std::size_t i = 0; i < n; ++i) {
    if (i < targets.touched.size() && targets.touched[i]) { continue; }
    if (has_last_target_ && i < last_target_.position.size()) {
      out.position[i] = last_target_.position[i];
    } else {
      ++unsafe_joints;
    }
  }
  if (unsafe_joints > 0) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
      "%zu/%zu 个关节既未被命令触及、也没有历史值 —— **整帧不发**。"
      "填 0 会让 CSP 把它们当绝对目标（奔向零点）。"
      "这属于内部不一致：归一化器本应已拒绝部分关节的命令。",
      unsafe_joints, n);
    return;
  }

  (mit ? mit_pub_ : csp_pub_)->publish(out);
  forwarded_count_.fetch_add(1, std::memory_order_relaxed);
}

// ---------------------------------------------------------------------------
void BridgeNode::onTick()
{
  const auto now_ms = nowMs();
  const auto res = arbiter_->tick(now_ms);

  if (res.changed) {
    RCLCPP_INFO(get_logger(), "控制权变更：%s（状态=%s）",
      res.reason.c_str(), muxStateName(res.state));
  }

  // 超时降级：不变量 I3
  if (res.state == MuxState::SAFE_HOLD) {
    if (timeout_action_ == "disable") {
      // ⚠️ 去重：本函数跑在 100 Hz tick 上，而降级要发服务并等待
      //    （最长两臂 × enable_timeout_ms）。若不去重，下一秒就会
      //    再起一个同样的降级，把执行器线程池整个占满，且日志刷屏。
      //
      //    判据是"是否已在安全档"+"是否已有一次降级在飞"：
      //      · 已经在安全档 → 无需重复降级（这是稳态，不是漏降）
      //      · 已有降级在飞 → 让它跑完，不要叠加
      //    只对**同一种**降级去重；降级目标本身仍会尽快生效。
      //
      // ⚠️ "安全档"随协议而变（吸收 mode_manager 之后的语义）：
      //      CSP → mode5 CSP_MONITOR（**失能电机**，真正 0 力矩）
      //      MIT → mode0 ZERO_TORQUE（松劲）
      //    此前写死"COMMS_ONLY"，那是从未实现的驱动四态机的一档。
      const Mode safe = safeModeOf(protocolGroup(protocolOf(control_mode_)));
      const auto safe_id = static_cast<std::uint8_t>(safe);
      if (last_degraded_mode_.load() == safe_id) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "活跃源超时，但整机已在安全档 %s，无需重复降级", modeName(safe));
      } else if (degrade_in_flight_.exchange(true)) {
        RCLCPP_DEBUG(get_logger(), "已有降级在进行中，跳过本次 tick 的重复请求");
      } else {
        std::string msg;
        const bool ok = applyMode(safe, /*force=*/false, msg);
        degrade_in_flight_.store(false);
        if (ok) {
          last_degraded_mode_.store(safe_id);
          RCLCPP_WARN(get_logger(), "活跃源超时：已整机降到安全档 %s（%s）",
            modeName(safe), msg.c_str());
        } else {
          RCLCPP_ERROR(get_logger(), "活跃源超时且降级失败：%s", msg.c_str());
        }
      }
    } else {
      // hold：靠驱动的保活帧把电机维持在最后目标（CSP 语义）
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "活跃源超时，进入安全保持（电机维持最后目标）");
    }
  }

  // 离开 SAFE_HOLD（例如有源恢复发命令）时清掉降级记忆，
  // 否则下一次超时会因为"记得已降级"而**不再**降级 —— 那是危险的漏降。
  if (res.state != MuxState::SAFE_HOLD) {
    last_degraded_mode_.store(255);
  }

  // 发布仲裁状态（诊断 / 可视化）
  robstride_msgs::msg::SourceStatus st;
  st.header.stamp = now();
  st.active_source = res.active_source;
  st.state = static_cast<std::uint8_t>(res.state);
  st.state_name = muxStateName(res.state);
  st.control_mode = (control_mode_ == ControlMode::MIT) ? 1 : 0;
  st.control_mode_name = controlModeName(control_mode_);
  for (const auto & rt : arbiter_->sources()) {
    st.names.push_back(rt.spec.name);
    st.priorities.push_back(rt.spec.priority);
    st.source_states.push_back(static_cast<std::uint8_t>(rt.state));
    st.source_state_names.push_back(sourceStateName(rt.state));
    st.ms_since_last.push_back(static_cast<double>(rt.msSince(now_ms)));
  }
  st.rejected_commands = static_cast<std::uint32_t>(
    std::min<std::int64_t>(arbiter_->lastRejectCount(), 0xFFFFFFFF));
  st.last_reject_reason = arbiter_->lastRejectReason();
  status_pub_->publish(st);
}

// ---------------------------------------------------------------------------
void BridgeNode::onSafetyStatus(
  const robstride_msgs::msg::SafetyStatus::SharedPtr msg)
{
  if (!safety_degrade_enabled_) { return; }

  // -------------------------------------------------------------------------
  // ⚠️ 去重必须**按来源**分别记账，不能用一个全局变量
  //
  //   驱动是**每条 CAN 总线一个实例**，两个实例都往全局 /safety_status
  //   发布（用 source 字段区分："robstride/can0" / "robstride/can1"）。
  //
  //   早期用一个 last_safety_level_ 去重，会出现：
  //     can0 报 FAULT → 记录 2；can1 报 OK → **把记录覆盖成 0**；
  //     can0 的 FAULT 重发 → 又被当成"新事件"，再告警一次、再降级一次。
  //   两条总线交替发布时，同一故障会被无限重复告警。
  //
  //   故改为按 source 分键：每个总线实例的 level 各自去重，
  //   互不干扰。
  // -------------------------------------------------------------------------
  const std::string & src = msg->source;
  const std::uint8_t prev = last_safety_level_by_source_[src];
  const bool first_seen = (last_safety_level_by_source_.find(src) ==
                           last_safety_level_by_source_.end());

  if (msg->level == robstride_msgs::msg::SafetyStatus::OK) {
    // OK 时也要记账（把该来源的 level 归零），但**只影响这一个来源**。
    if (!first_seen && prev == robstride_msgs::msg::SafetyStatus::OK) { return; }
    // ⚠️ 恢复也要说一声：故障标志是**每周期重建**的（只有 BUS_OFF 粘性），
    //    所以间歇性故障会让 level 在 FAULT↔OK 之间反复翻。只报降级不报恢复时，
    //    日志看起来像"无缘无故隔几秒降级一次"；配上恢复行才能看出是**间歇**的。
    RCLCPP_INFO(get_logger(),
      "安全状态恢复至 OK（%s）：上一等级 level=%u(%s)",
      src.c_str(), prev, safety_labels::describe_level(
        static_cast<std::uint8_t>(prev)).c_str());
    last_safety_level_by_source_[src] = msg->level;
    return;
  }

  if (!first_seen && msg->level == prev) { return; }   // 同一来源重复 → 丢弃

  last_safety_level_by_source_[src] = msg->level;

  // ⚠️⚠️ 这里**必须**打 `flags`，不能只打 `message`。
  //
  //   驱动侧刻意留空 `message`（拼字符串是非实时操作，不能放进 100 Hz 的
  //   read()，见 lite_driver_system.cpp 的 msg.message.clear()），而本行
  //   过去只打 message —— 于是降级日志是「安全状态降级至 level=2（…）：」
  //   冒号后面什么都没有。历史日志里 356 次降级**没有一条**带原因，
  //   操作员的反馈就是"为什么会无缘无故降级"。
  //
  //   而真正的原因（flags）本来就随消息发过来了，只是从来没人解它。
  //   在这里（非实时路径）解码是最合适的位置 —— 不动 RT 路径。
  //
  // ⚠️ 但 flags 是**总线级**位掩码：它答得了"是什么故障"，答不了"是哪个
  //    关节"。RX_TIMEOUT 尤甚 —— 一条 CAN 上 8 个电机共用这一个位。
  //    SafetyStatus 里没有关节字段，桥也就无从知道，**不该在这里猜**。
  //    逐关节的点名由驱动在故障发生的当拍完成（RX_TIMEOUT → read() 的
  //    超时判定处；MOTOR_FAULT → fault_bits 处，两者都按关节 latch 只报
  //    一次）。这里只指路，不复述，免得同一件事两处各说一半。
  const std::uint32_t kJointScopedFlags =
    robstride_msgs::msg::SafetyStatus::FLAG_RX_TIMEOUT |
    robstride_msgs::msg::SafetyStatus::FLAG_MOTOR_FAULT;
  const char * joint_hint =
    (msg->flags & kJointScopedFlags) != 0
    ? "；具体是哪个关节见驱动侧同刻的告警（同一条总线、相近时间戳）"
    : "";

  RCLCPP_WARN(get_logger(),
    "安全状态降级至 level=%u(%s)（%s）：flags=0x%X [%s]%s%s%s",
    msg->level, safety_labels::describe_level(msg->level).c_str(),
    src.c_str(), static_cast<unsigned>(msg->flags),
    safety_labels::describe_flags(msg->flags).c_str(),
    msg->message.empty() ? "" : " message=",
    msg->message.empty() ? "" : msg->message.c_str(),
    joint_hint);

  // 安全降级：立刻冻结数据源，并整机降到 COMMS_ONLY。
  //
  // ⚠️ 为什么冻结源而不只是停机：故障排除后若源仍在疯狂发命令，
  //    电机一恢复就会立刻跟随 —— 故必须先撤销授权，由操作员显式恢复。
  arbiter_->setFault("安全状态降级（level=" + std::to_string(msg->level) +
                     "，来源=" + src + "）");

  // 与 onTick 共用同一条降级去重路径：safety 事件与超时降级可能同时发生，
  // 两者都要发"整机 COMMS_ONLY"的服务并等待，叠加会把线程池占满。
  if (degrade_in_flight_.exchange(true)) {
    RCLCPP_WARN(get_logger(),
      "安全降级时已有另一次降级在途，跳过本次整机停机请求（源已冻结）");
    return;
  }

  // ⚠️ 已经在安全档就不必再发一次降级 —— 那会重跑停止序列、
  //    让电机反复失能，也是"降级 → FAULT → 再降级"循环的助推器。
  const Mode safe = safeModeOf(protocolGroup(protocolOf(control_mode_)));
  const auto safe_id = static_cast<std::uint8_t>(safe);
  if (last_degraded_mode_.load() == safe_id) {
    degrade_in_flight_.store(false);
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
      "安全降级：整机已在安全档 %s，无需重复停机（源已冻结）", modeName(safe));
    return;
  }

  std::string out;
  const bool ok = applyMode(safe, /*force=*/false, out);
  degrade_in_flight_.store(false);
  if (ok) {
    last_degraded_mode_.store(safe_id);
  } else {
    RCLCPP_ERROR(get_logger(), "安全降级时整机停机失败：%s", out.c_str());
  }
}

// ---------------------------------------------------------------------------
// 模式 / 控制器切换（吸收自 mode_manager）
// ---------------------------------------------------------------------------

void BridgeNode::refreshLoadedControllers()
{
  if (!list_client_->service_is_ready()) {return;}

  auto req = std::make_shared<controller_manager_msgs::srv::ListControllers::Request>();
  list_client_->async_send_request(
    req,
    [this](rclcpp::Client<
      controller_manager_msgs::srv::ListControllers>::SharedFuture future) {
      std::set<std::string> loaded;
      std::string active;
      Mode observed = current_mode_;
      bool have_active = false;

      for (const auto & c : future.get()->controller) {
        // 含 unconfigured/inactive/active —— CM 知道的全算"已加载"
        loaded.insert(c.name);
        if (c.state != "active") {continue;}
        // ⚠️ 只认**模式控制器**。controller_manager 里还有
        //    joint_state_broadcaster 等非模式控制器，它们也会 active ——
        //    若无条件取 `active`，get_status 的 active_controller 会显示成
        //    "joint_state_broadcaster[未 active]"（实测踩过）。
        for (auto m : {Mode::ZeroTorque, Mode::Hold, Mode::Tracking,
            Mode::CspMonitor, Mode::CspHold, Mode::CspTracking})
        {
          if (c.name == modeControllerName(m)) {
            observed = m;
            have_active = true;
            active = c.name;
            break;
          }
        }
      }

      bool sync_now = false;
      {
        std::lock_guard<std::mutex> lk(mode_mutex_);
        loaded_controllers_ = std::move(loaded);
        active_controller_ = active;

        if (have_active) {
          // 观察到某个模式控制器 active → 采纳为事实。
          //
          // ⚠️ 启动阶段这样"观察到就采纳"，而不是自己假设一个初始模式 ——
          //    spawner 是异步的，可能在本节点起来之后才激活。
          if (!mode_synced_) {
            current_mode_ = observed;
            mode_synced_ = true;
            sync_now = true;
          } else if (observed != current_mode_) {
            // 稳态下发现不一致 → 有外部工具直接改了控制器状态。
            // 采纳事实并告警（记账必须跟现实走，否则后续 deactivate 列表会错）。
            RCLCPP_WARN(get_logger(),
              "检测到外部改变了控制器状态：记账 %s → 实际 %s，已同步",
              modeName(current_mode_), modeName(observed));
            current_mode_ = observed;
          }
        }
      }

      if (sync_now) {
        RCLCPP_INFO(get_logger(), "已同步实际模式：%s/%s（%s）",
          modeGroupName(observed), modeName(observed), modeDesc(observed));

        // ⚠️ 启动同步若直接落在 CSP 的"使能档"（csp_hold/csp_tracking），
        //    说明不是走 mode5 默认启动的 —— 补一次使能，否则电机会一直是
        //    自由的（CSP 下驱动 **on_activate 不自动使能**）。
        if (protocolOf(control_mode_) == Protocol::Csp &&
          (observed == Mode::CspHold || observed == Mode::CspTracking))
        {
          RCLCPP_WARN(get_logger(),
            "启动即处于 %s —— 补发使能（CSP 下硬件激活默认不使能）",
            modeName(observed));
          std::string m;
          setMotorsEnabled(true, m);
        }
      }
    });
}

bool BridgeNode::controllerLoaded(const std::string & name) const
{
  // 调用方须已持锁，或接受轻微的竞态（读缓存用于"是否可切"的判断，
  // 真伪最终由 controller_manager 的 STRICT 切换裁定）。
  return loaded_controllers_.count(name) > 0;
}

bool BridgeNode::controllerActive(Mode m) const
{
  std::lock_guard<std::mutex> lk(mode_mutex_);
  return active_controller_ == modeControllerName(m);
}

// ---------------------------------------------------------------------------
// CSP 组的电机使能/失能（调驱动的 ~/set_enabled）
// ---------------------------------------------------------------------------

bool BridgeNode::setMotorsEnabled(bool enable, std::string & message)
{
  if (arm_enable_clients_.empty()) {
    message = std::string("未配置 arm_names —— 无法") +
      (enable ? "使能" : "失能") + "电机。CSP 组需要驱动提供 "
      "/<arm>/set_enabled（launch 按 arm_names 自动生成）。";
    return false;
  }

  std::vector<std::string> failed;
  std::size_t ok_count = 0;
  for (auto & c : arm_enable_clients_) {
    if (!c->service_is_ready()) {
      failed.push_back(std::string(c->get_service_name()) + "(服务不可用)");
      continue;
    }
    auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
    req->data = enable;
    auto fut = c->async_send_request(req);
    if (fut.wait_for(std::chrono::milliseconds(enable_timeout_ms_)) !=
      std::future_status::ready)
    {
      failed.push_back(std::string(c->get_service_name()) + "(超时)");
      continue;
    }
    const auto r = fut.get();
    if (r->success) {
      ++ok_count;
    } else {
      failed.push_back(std::string(c->get_service_name()) + "(" + r->message + ")");
    }
  }

  if (failed.empty()) {
    message = std::string("已") + (enable ? "使能" : "失能") + "全部 " +
      std::to_string(ok_count) + " 个硬件";
    return true;
  }

  std::ostringstream os;
  os << (enable ? "使能" : "失能") << "部分失败 " << ok_count << "/"
     << arm_enable_clients_.size() << "：";
  for (std::size_t i = 0; i < failed.size(); ++i) {
    if (i) {os << "; ";}
    os << failed[i];
  }
  message = os.str();
  return false;
}

// ---------------------------------------------------------------------------
// 向 controller_manager 发起切换（同步等结果）
// ---------------------------------------------------------------------------

bool BridgeNode::requestMode(Mode target, std::string & message)
{
  if (!switch_client_->service_is_ready()) {
    message = "controller_manager 的 switch_controller 服务不可用（" +
      cm_name_ + "）";
    return false;
  }

  const std::string target_name = modeControllerName(target);

  // 启动期竞争：hold/tracking 由 spawner 异步加载，可能晚于 Move 的第一次
  // set_mode。在 startup_wait_ms 内轮询（tickModeSync 在 MultiThreadedExecutor
  // 的另一个线程里刷新 loaded_controllers_，这里 sleep 不会饿死它）。
  {
    auto wait_until = std::chrono::steady_clock::now() +
      std::chrono::milliseconds(std::max<std::int64_t>(0, startup_wait_ms_));
    bool waited = false;
    while (true) {
      bool loaded_now = false;
      {
        std::lock_guard<std::mutex> lk(mode_mutex_);
        loaded_now = loaded_controllers_.empty() ||
          loaded_controllers_.count(target_name) > 0;
      }
      if (loaded_now) {break;}
      if (std::chrono::steady_clock::now() >= wait_until) {
        std::string have;
        {
          std::lock_guard<std::mutex> lk(mode_mutex_);
          for (const auto & n : loaded_controllers_) {
            if (!have.empty()) {have += ", ";}
            have += n;
          }
        }
        message = "目标控制器 '" + target_name + "' **未加载**，无法切换"
          + (waited ? "（已等待 " + std::to_string(startup_wait_ms_) + " ms）" : "")
          + "。已加载的有：" + have +
          "\n提示：hold/tracking 由 spawner 异步加载，通常比 zero_torque 晚 1~3 秒；"
          "可等 3 个控制器都就绪后再启动 Move（./tools/wait_stack_ready.sh）。";
        return false;
      }
      if (!waited) {
        RCLCPP_INFO(get_logger(),
          "目标控制器 '%s' 尚未加载，最多等 %" PRId64 " ms（spawner 异步加载）",
          target_name.c_str(), startup_wait_ms_);
        waited = true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }

  auto req = std::make_shared<
    controller_manager_msgs::srv::SwitchController::Request>();
  req->activate_controllers = {target_name};

  // ⚠️ 只 deactivate **实际存在**的旧控制器。
  //    记账若过期，deactivate 列表里会出现不存在的名字，
  //    而 STRICT 模式下这会让整次切换中止。
  {
    std::lock_guard<std::mutex> lk(mode_mutex_);
    const std::string current_name = modeControllerName(current_mode_);
    if (target != current_mode_ && controllerLoaded(current_name)) {
      req->deactivate_controllers = {current_name};
    }
  }

  // STRICT：任一控制器状态不符即整体失败。比 BEST_EFFORT 可预测 ——
  // 要的是"要么切成功、要么明确失败"，而不是"部分成功"。
  req->strictness =
    controller_manager_msgs::srv::SwitchController::Request::STRICT;
  req->activate_asap = true;

  auto fut = switch_client_->async_send_request(req);
  if (fut.wait_for(std::chrono::milliseconds(switch_timeout_ms_)) !=
    std::future_status::ready)
  {
    message = "等 controller_manager 应答超时（" +
      std::to_string(switch_timeout_ms_) + " ms）";
    return false;
  }

  if (!fut.get()->ok) {
    message = "切换到 '" + target_name + "' 失败。常见原因：控制器未加载 / "
      "命令接口占用冲突 / 控制器不在可激活状态。详见 controller_manager 的日志。";
    return false;
  }

  {
    std::lock_guard<std::mutex> lk(mode_mutex_);
    current_mode_ = target;
    // ⚠️ 同时更新 active_controller_ —— STRICT 切换返回 ok 就意味着目标控制器
    //    此刻**确实 active**。若不更新，只看 5 Hz 的 tickModeSync 缓存，
    //    set_mode 的响应会显示 controller_active=false，看起来像"没切成功"
    //    （实测踩过：切完立刻回读得到 controller_active=False）。
    active_controller_ = target_name;
    mode_synced_ = true;
  }

  message = std::string("已切换到 ") + modeName(target) + "（" + modeDesc(target) + "）";

  // ⚠️ 使能顺序：**切成功之后**才使能。
  //    若先使能、而新控制器还没写第一拍 loc_ref，驱动的 write() 会拿着
  //    "上一个控制器留下的 cmd_position_" 去命令电机（可能是个很远的目标）
  //    → 猛冲。csp_hold 在 on_activate 里会立刻写捕获位置，csp_tracking 会
  //    写命令/最后已知位置，所以"切完再使能"是安全的。
  if (protocolOf(control_mode_) == Protocol::Csp &&
    (target == Mode::CspHold || target == Mode::CspTracking))
  {
    std::string em;
    const bool eok = setMotorsEnabled(true, em);
    message += "\n" + em;
    if (!eok) {
      // ⚠️ 控制器切成功了但电机没使能 —— 这是**部分成功**，必须如实上报，
      //    不能因为 switch ok 就报 ok=true（那正是历史踩过的"谎报"）。
      RCLCPP_WARN(get_logger(), "控制器已切到 %s，但%s", modeName(target), em.c_str());
    }
  }
  return true;
}

// ---------------------------------------------------------------------------
// 完整的模式切换（协议校验 → 组内合法性 → requestMode）
// ---------------------------------------------------------------------------

bool BridgeNode::applyMode(Mode target, bool force, std::string & message)
{
  const Protocol cur_proto = protocolOf(control_mode_);

  // --- 1) 跨协议：一律拒绝（force 也绕不过 —— 那是物理约束，不是守卫）---
  if (modeGroup(target) != protocolGroup(cur_proto)) {
    message = std::string("跨协议切换被拒绝：当前 ") + protocolName(cur_proto) +
      "（" + modeGroupNameOf(protocolGroup(cur_proto)) + " 组），目标 " +
      modeName(target) + "（" + modeGroupName(target) + " 组）。\n"
      "换协议意味着驱动的 run_mode 变了（MIT 帧 ↔ 写 loc_ref），属协议级切换，"
      "必须停机并重新走进入序列。\n"
      "请停 bringup，用以下启动参数重启： " +
      requiredLaunchArgs(groupProtocol(modeGroup(target))) +
      "\n（force 也绕不过这一条。）";
    return false;
  }

  Mode cur{};
  {
    std::lock_guard<std::mutex> lk(mode_mutex_);
    cur = current_mode_;
  }

  // --- 2) 组内迁移守卫 ---
  //
  // 现行策略：**组内自由切换**（MIT 0/1/2 互切、CSP 5/6/7 互切），
  // canTransition 对同组目标恒为 true。这里保留判断作为唯一事实来源：
  // 将来若在 mode_table 里重新收紧规则，本处自动生效；force 仍按
  // SetMode.srv 的约定跳过组内守卫（当前已无守卫可跳）。
  if (!canTransition(cur, target) && !force) {
    message = std::string("迁移被拒绝：") + modeName(cur) + " → " +
      modeName(target) + " 不在模式表允许的组内切换范围内。\n"
      "（force: true 可跳过组内守卫；当前组内已全部放行）";
    return false;
  }

  if (cur == target) {
    message = std::string("已经是 ") + modeName(target) + "，无需切换";
    refreshLoadedControllers();
    return true;
  }

  // --- 3) 进安全档（CSP_MONITOR）要**先失能**再切控制器 ---
  //
  // 切完监视器后驱动仍可能拿旧 cmd_position_ 发 loc_ref，
  // 先失能让那个窗口无害。
  if (cur_proto == Protocol::Csp && target == Mode::CspMonitor) {
    std::string em;
    setMotorsEnabled(false, em);
  }

  // --- 4) 切控制器（进 mode6/7 的使能在 requestMode 里、切成功之后做）---
  return requestMode(target, message);
}

void BridgeNode::tickModeSync()
{
  // 启动阶段还不知道谁在跑 → 每次都查；稳态低频刷新即可
  // （刷新频率由 mode_tick_hz 决定，本身就是低频定时器）。
  refreshLoadedControllers();
}

// ---------------------------------------------------------------------------
// 模式回读
// ---------------------------------------------------------------------------

BridgeNode::ModeSnapshot BridgeNode::modeSnapshot() const
{
  ModeSnapshot s;
  std::lock_guard<std::mutex> lk(mode_mutex_);
  s.protocol = protocolOf(control_mode_);
  s.mode = current_mode_;
  s.active_controller = active_controller_;
  s.controller_active = (active_controller_ == modeControllerName(current_mode_));
  s.zero_torque_loaded = controllerLoaded(zero_torque_name_);
  s.hold_loaded = controllerLoaded(hold_name_);
  s.tracking_loaded = controllerLoaded(tracking_name_);
  s.csp_monitor_loaded = controllerLoaded(csp_monitor_name_);
  s.csp_hold_loaded = controllerLoaded(csp_hold_name_);
  s.csp_tracking_loaded = controllerLoaded(csp_tracking_name_);
  return s;
}

std::string BridgeNode::modeStateSummary() const
{
  const ModeSnapshot s = modeSnapshot();
  std::ostringstream os;
  os << modeName(s.mode) << "（组 " << modeGroupName(s.mode) << "；"
     << modeDesc(s.mode) << "）\n"
     << "活跃控制器：" << s.active_controller
     << (s.controller_active ? " [active]" : " [**未 active**]") << "\n"
     << "MIT 已加载：" << zero_torque_name_ << "=" << (s.zero_torque_loaded ? "是" : "否")
     << ", " << hold_name_ << "=" << (s.hold_loaded ? "是" : "否")
     << ", " << tracking_name_ << "=" << (s.tracking_loaded ? "是" : "否") << "\n"
     << "CSP 已加载：" << csp_monitor_name_ << "=" << (s.csp_monitor_loaded ? "是" : "否")
     << ", " << csp_hold_name_ << "=" << (s.csp_hold_loaded ? "是" : "否")
     << ", " << csp_tracking_name_ << "=" << (s.csp_tracking_loaded ? "是" : "否");
  return os.str();
}


// ---------------------------------------------------------------------------
void BridgeNode::handleSetMode(
  const std::shared_ptr<robstride_msgs::srv::SetMode::Request> req,
  std::shared_ptr<robstride_msgs::srv::SetMode::Response> res)
{
  // === 1) 解析目标模式 ===
  Mode target{};
  if (!modeFromNumber(req->mode, target)) {
    res->ok = false;
    if (req->mode == 8) {
      res->message = "mode=8（CSP_RESERVED）是**预留**档，尚无实现，请求被拒绝。";
    } else {
      res->message = "未知模式值 " + std::to_string(req->mode) +
        "（MIT 组：0=ZERO_TORQUE 1=HOLD 2=TRACKING；"
        "CSP 组：5=CSP_MONITOR 6=CSP_HOLD 7=CSP_TRACKING）";
    }
    goto fill;
  }

  // === 2) 解析协议（KEEP = 沿用当前）并在**请求内部**对齐 ===
  //
  // ⚠️ 判定顺序很关键：先判"自相矛盾"，再判"跨协议"。
  //    反过来的话，`{protocol: mit, mode: 5}`（mit 协议配 CSP 档）会先撞上
  //    跨协议检查，报"需要重启换协议"—— 但调用方其实只是**写错了 mode**，
  //    让他去重启一次纯属误导。
  {
    using Req = robstride_msgs::srv::SetMode::Request;
    const Protocol cur_proto = protocolOf(control_mode_);
    const bool proto_explicit = (req->protocol != Req::PROTOCOL_KEEP);
    const Protocol want = !proto_explicit ? cur_proto
      : ((req->protocol == Req::PROTOCOL_MIT) ? Protocol::Mit : Protocol::Csp);

    // --- 2a) 自相矛盾：请求里的 mode 不属于请求里的 protocol ---
    //     这是**格式错误**（调用方写错了），不是合法的切协议请求 ——
    //     所以**不**返回 restart_required（别让人去重启）。
    if (!modeBelongsTo(want, target)) {
      res->ok = false;
      res->message = std::string("请求自相矛盾：protocol=") + protocolName(want) +
        "（" + modeGroupNameOf(protocolGroup(want)) + " 组）配 mode=" +
        modeName(target) + "（" + modeGroupName(target) + " 组）。\n"
        "每个 mode 的所属组就是它的协议。请二选一：\n"
        "  · 想留在当前协议：用 " + modeGroupNameOf(protocolGroup(want)) +
        " 组的 mode 号，或直接传 protocol=" +
        std::to_string(static_cast<int>(Req::PROTOCOL_KEEP)) + "（KEEP）；\n"
        "  · 想换到 " + modeGroupName(target) + " 组：传 protocol=" +
        std::to_string(static_cast<int>(groupProtocol(modeGroup(target)))) +
        "，届时会告知需要重启。";
      goto fill;
    }

    // --- 2b) 跨协议：请求合法，但需要停机重启（Y-A）---
    if (want != cur_proto) {
      res->ok = false;
      res->restart_required = true;
      res->required_launch_args = requiredLaunchArgs(want);
      res->message = std::string("跨协议切换被拒绝：当前 ") +
        protocolName(cur_proto) + " → 请求 " + protocolName(want) + "。\n"
        "换协议意味着驱动的 run_mode 变了（MIT 帧 ↔ 写 loc_ref），属协议级切换，"
        "必须停机并重新走进入序列。\n"
        "请停 bringup，用以下启动参数重启：\n    " + res->required_launch_args + "\n"
        "（force 也绕不过这一条 —— 它不是守卫，是物理约束。）";
      goto fill;
    }
  }

  // === 4) 执行（组内校验 + switch_controller）===
  {
    std::string msg;
    const bool ok = applyMode(target, req->force, msg);
    if (ok) {
      RCLCPP_INFO(get_logger(), "set_mode → %s：%s", modeName(target), msg.c_str());
    } else {
      RCLCPP_WARN(get_logger(), "set_mode → %s 失败：%s", modeName(target), msg.c_str());
    }
    // ⚠️ applyMode 内部对"跨协议"的拒绝也会走到这里（modeBelongsTo 已先拦一层，
    //    这里是双保险）；统一把 restart_required 补上。
    res->ok = ok;
    res->message = msg;
    const Protocol cur_proto = protocolOf(control_mode_);
    if (!ok && (modeGroup(target) != protocolGroup(cur_proto))) {
      res->restart_required = true;
      res->required_launch_args = requiredLaunchArgs(groupProtocol(modeGroup(target)));
    }
  }

fill:
  {
    const ModeSnapshot ms = modeSnapshot();
    res->actual_protocol = static_cast<std::uint8_t>(ms.protocol);
    res->actual_protocol_name = protocolName(ms.protocol);
    res->actual_mode = static_cast<std::uint8_t>(ms.mode);
    res->actual_mode_name = modeName(ms.mode);
    res->actual_mode_desc = modeDesc(ms.mode);
    res->mode_group = modeGroupName(ms.mode);
    res->controller_active = ms.controller_active;
    res->active_controller = ms.active_controller;
    res->zero_torque_loaded = ms.zero_torque_loaded;
    res->hold_loaded = ms.hold_loaded;
    res->tracking_loaded = ms.tracking_loaded;
    res->csp_monitor_loaded = ms.csp_monitor_loaded;
    res->csp_hold_loaded = ms.csp_hold_loaded;
    res->csp_tracking_loaded = ms.csp_tracking_loaded;
  }
}

// ---------------------------------------------------------------------------
void BridgeNode::handleSetSource(
  const std::shared_ptr<robstride_msgs::srv::SetSource::Request> req,
  std::shared_ptr<robstride_msgs::srv::SetSource::Response> res)
{
  using Req = robstride_msgs::srv::SetSource::Request;
  const std::int64_t now = nowMs();

  bool ok = true;
  std::string msg;
  OverrideMode om = OverrideMode::None;
  std::int64_t until = -1;

  switch (req->mode) {
    case Req::MODE_AUTO:
      // 解除干预，回自动仲裁。`source` 被忽略。
      break;

    case Req::MODE_LOCK:
    case Req::MODE_HANDOVER:
      om = (req->mode == Req::MODE_LOCK) ? OverrideMode::Lock
                                         : OverrideMode::Handover;
      if (req->source.empty()) {
        ok = false;
        msg = "MODE_LOCK / MODE_HANDOVER 必须给 `source`（想解除干预用 MODE_AUTO）";
      } else if (arbiter_->indexOf(req->source) < 0) {
        ok = false;
        msg = "未知数据源 '" + req->source + "'。见下方 available_sources。";
      }
      break;

    case Req::MODE_PREEMPT:
      om = OverrideMode::Lock;   // 窗口内按 LOCK 语义
      if (req->hold_ms <= 0.0) {
        ok = false;
        msg = "MODE_PREEMPT 必须给正的 `hold_ms`（抢占必须有期限）";
      } else if (req->source.empty()) {
        ok = false;
        msg = "MODE_PREEMPT 必须给 `source`";
      } else if (arbiter_->indexOf(req->source) < 0) {
        ok = false;
        msg = "未知数据源 '" + req->source + "'。见下方 available_sources。";
      } else {
        // ⚠️ 窗口是**绝对时间**（请求时刻 + hold_ms），与源是否在发命令无关。
        until = now + static_cast<std::int64_t>(req->hold_ms);
      }
      break;

    default:
      ok = false;
      msg = "未知 mode=" + std::to_string(req->mode) +
        "（0=AUTO 1=LOCK 2=HANDOVER 3=PREEMPT）";
      break;
  }

  if (ok) {
    arbiter_->setOverride(req->source, om, until);
  }

  // ⚠️ 无论成功与否都重算一次仲裁 —— 让响应里的 active_source 是
  //    **切换后**的实际值。这也是 HANDOVER 语义能被立刻观察到的原因：
  //    目标源不新鲜时，这一 tick 就会回退到自动仲裁，响应里能直接看出来。
  const auto r = arbiter_->tick(now);

  if (ok) {
    switch (req->mode) {
      case Req::MODE_AUTO:
        msg = "已解除干预，回到自动仲裁（当前 active='"
          + r.active_source + "'）";
        break;
      case Req::MODE_LOCK:
        msg = "已锁定数据源 '" + req->source + "'（它超时 → SAFE_HOLD，不让给别人）";
        break;
      case Req::MODE_HANDOVER:
        msg = "已移交数据源 '" + req->source + "'（它超时 → 自动回仲裁）";
        break;
      default:
        msg = "已临时抢占给 '" + req->source + "'，"
          + std::to_string(static_cast<int>(req->hold_ms)) + " ms 后自动解除";
        break;
    }
    RCLCPP_INFO(get_logger(), "set_source: %s", msg.c_str());
  } else {
    RCLCPP_WARN(get_logger(), "set_source 被拒：%s", msg.c_str());
  }

  // --- 回读（与 SetSource.srv 的字段一一对应）---
  res->ok = ok;
  res->message = msg;
  res->active_source = arbiter_->activeSource();
  res->manual_override = arbiter_->manualOverride();
  res->override_mode = static_cast<std::uint8_t>(arbiter_->overrideMode());
  res->override_mode_name = overrideModeName(arbiter_->overrideMode());
  const std::int64_t ou = arbiter_->overrideUntilMs();
  res->override_remaining_ms = (ou < 0) ? -1.0
    : static_cast<double>(std::max<std::int64_t>(0, ou - now));
  res->arbitration_state = static_cast<std::uint8_t>(arbiter_->state());
  res->arbitration_state_name = muxStateName(arbiter_->state());

  // 目标源现在有没有新鲜命令
  res->source_online = false;
  const int tgt = arbiter_->indexOf(req->source);
  if (tgt >= 0) {
    const auto & rt = arbiter_->sources()[static_cast<std::size_t>(tgt)];
    res->source_online = (rt.last_cmd_ms >= 0) && !rt.timedOut(now);
  }

  // 枚举（拼错源名时不用再查 get_status）
  for (const auto & s : arbiter_->sources()) {
    res->available_sources.push_back(s.spec.name);
    res->source_states.push_back(static_cast<std::uint8_t>(s.state));
    res->source_state_names.push_back(sourceStateName(s.state));
  }
}

void BridgeNode::handleSetActiveSource(
  const std::shared_ptr<robstride_msgs::srv::SetActiveSource::Request> req,
  std::shared_ptr<robstride_msgs::srv::SetActiveSource::Response> res)
{
  if (!req->source.empty() && arbiter_->indexOf(req->source) < 0) {
    res->ok = false;
    res->message = "未知数据源 '" + req->source + "'";
    res->active_source = arbiter_->activeSource();
    return;
  }
  arbiter_->setManualOverride(req->source);
  // 立即重算一次，让调用方看到生效结果（而不是等下一个 tick）
  const auto r = arbiter_->tick(nowMs());
  res->ok = true;
  res->active_source = r.active_source;
  res->message = req->source.empty()
    ? "已解除锁定，回到自动仲裁（当前：" + r.active_source + "）"
    : "已锁定数据源 '" + req->source + "'（当前生效：" + r.active_source + "）";
}

void BridgeNode::handleStandby(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>,
  std_srvs::srv::Trigger::Response::SharedPtr res)
{
  // 操作员的"停手"按钮：解除源锁定 + 撤销所有源 + 切到**本协议组的安全档**。
  //
  //   CSP 组 → mode5 CSP_MONITOR（**失能电机**，真正 0 力矩，仍可读姿态）
  //   MIT 组 → mode0 ZERO_TORQUE（松劲，带电但不出力）
  //
  // ⚠️ 为什么 standby 不跨协议：CSP 与 MIT 的"安全档"是不同控制器，
  //    而换协议需要停机重启（K2/K6）。standby 只在当前组内降到最安全的一档。
  arbiter_->setManualOverride("");
  const auto r = arbiter_->tick(nowMs());

  const Mode safe = safeModeOf(protocolGroup(protocolOf(control_mode_)));
  std::string msg;
  const bool ok = applyMode(safe, /*force=*/false, msg);

  res->success = ok;
  std::ostringstream os;
  os << (ok ? "✅ 已降到安全档 " : "⚠️ 降到安全档失败：")
     << modeName(safe) << "（" << modeDesc(safe) << "）\n";
  if (!ok) { os << msg << "\n"; }
  os << "数据源：已解除锁定、撤销所有源（当前 active='"
     << r.active_source << "'）";
  res->message = os.str();

  RCLCPP_INFO(get_logger(), "standby → %s：%s", modeName(safe), ok ? "成功" : "失败");
}

void BridgeNode::handleGetBridgeStatus(
  const std::shared_ptr<robstride_msgs::srv::GetBridgeStatus::Request>,
  std::shared_ptr<robstride_msgs::srv::GetBridgeStatus::Response> res)
{
  // ⚠️ 与旧版（std_srvs/Trigger，只能打一行日志）的区别：本服务返回**结构化**
  //    字段，上层可以程序化判断，不必正则解析人类可读字符串。
  const ModeSnapshot ms = modeSnapshot();

  res->protocol = static_cast<std::uint8_t>(ms.protocol);
  res->protocol_name = protocolName(ms.protocol);
  res->mode = static_cast<std::uint8_t>(ms.mode);
  res->mode_name = modeName(ms.mode);
  res->mode_desc = modeDesc(ms.mode);
  res->mode_group = modeGroupName(ms.mode);
  res->controller_active = ms.controller_active;
  res->active_controller = ms.active_controller;
  res->zero_torque_loaded = ms.zero_torque_loaded;
  res->hold_loaded = ms.hold_loaded;
  res->tracking_loaded = ms.tracking_loaded;
  res->csp_monitor_loaded = ms.csp_monitor_loaded;
  res->csp_hold_loaded = ms.csp_hold_loaded;
  res->csp_tracking_loaded = ms.csp_tracking_loaded;

  // --- 仲裁 ---
  res->active_source = arbiter_->activeSource();
  res->manual_override = arbiter_->manualOverride();
  res->arbitration_state = static_cast<std::uint8_t>(arbiter_->state());
  res->arbitration_state_name = muxStateName(arbiter_->state());
  res->rejected_commands = arbiter_->lastRejectCount();
  res->last_reject_reason = arbiter_->lastRejectReason();

  for (const auto & s : arbiter_->sources()) {
    res->source_names.push_back(s.spec.name);
    res->source_priorities.push_back(static_cast<std::uint8_t>(s.spec.priority));
    res->source_states.push_back(static_cast<std::uint8_t>(s.state));
    res->source_state_names.push_back(sourceStateName(s.state));
    res->ms_since_last.push_back(
      s.last_cmd_ms < 0 ? -1.0 : static_cast<double>(nowMs() - s.last_cmd_ms));
  }

  // --- 转发 ---
  res->mit_command_topic = mit_command_topic_;
  res->csp_command_topic = csp_command_topic_;
  res->csp_forwarding_enabled = !joint_to_arm_.empty();
  res->csp_forwarding_entry = "/lite_bridge/csp_command";
  for (const auto & [arm, _] : arm_csp_pubs_) {
    res->csp_forwarding_arms.push_back("/" + arm + "/csp_command");
  }

  // --- 安全 ---
  res->safety_level = last_safety_level_;
  // 短名（safety_labels 只提供 describe_level 长描述）
  switch (last_safety_level_) {
    case safety_labels::kLevelOk:       res->safety_level_name = "OK"; break;
    case safety_labels::kLevelWarning:  res->safety_level_name = "WARNING"; break;
    case safety_labels::kLevelFault:    res->safety_level_name = "FAULT"; break;
    case safety_labels::kLevelCritical: res->safety_level_name = "CRITICAL"; break;
    default:                            res->safety_level_name = "UNKNOWN"; break;
  }
  res->safety_flags = last_safety_flags_;
  res->safety_source = last_safety_source_;
  res->degrade_enabled = safety_degrade_enabled_;

  // --- 关节 ---
  res->joint_names = canonical_joints_;

  res->ok = true;

  std::ostringstream os;
  os << (ms.controller_active ? "模式 " : "⚠️ 模式 ")
     << modeName(ms.mode) << "（" << modeGroupName(ms.mode) << "）"
     << " controller=" << ms.active_controller
     << (ms.controller_active ? "[active]" : "[**未 active**]")
     << "；仲裁 " << muxStateName(arbiter_->state())
     << " active='" << arbiter_->activeSource() << "'";
  if (arbiter_->state() == MuxState::FAULT) {
    os << "  ⚠️ 处于 FAULT：调用 ~/clear_fault 才能恢复仲裁。原因："
       << arbiter_->lastRejectReason();
  }
  if (!modeAcceptsCommands(ms.mode)) {
    os << "  ⚠️ 当前模式**不跟随上层指令**（要跟踪请切 TRACKING）。";
  }
  res->message = os.str();
}

void BridgeNode::handleClearFault(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  // ⚠️ 本服务是 FAULT 的**唯一**出口。安全降级走 setFault() 把仲裁钉在
  //    FAULT（tick 不再授权任何源）；若没有恢复入口，一次安全事件就会让
  //    本节点永久瘫痪、只能重启 —— 实测踩过。
  //
  // 刻意**不**自动恢复：故障排除后若数据源仍在发命令，自动恢复会让电机
  // 立刻跟随。恢复必须是操作员的显式动作（与驱动侧 clear_fault 同一原则）。
  const MuxState before = arbiter_->state();
  if (before != MuxState::FAULT) {
    res->success = true;
    res->message = std::string("当前不在 FAULT（state=") +
      muxStateName(before) + "），无需清除";
    return;
  }

  const std::string reason = arbiter_->lastRejectReason();
  arbiter_->clearFault();

  // 立即重算一次，让调用方看到生效结果（而不是等下一个 tick）。
  //
  // ⚠️ 此刻**不会**直接授权任何源：clearFault() 只把状态放回 IDLE，
  //    真正的授权要等 tick() 按优先级重新裁定。若数据源仍在发命令，
  //    下一个 tick 就会正常授予控制权 —— 这正是操作员想要的结果。
  const auto r = arbiter_->tick(nowMs());

  // 清除降级记忆：故障清除后若再次超时，必须能重新降级。
  last_degraded_mode_.store(255);

  res->success = true;
  res->message = "已清除 FAULT（原原因：" + reason + "）；当前 state=" +
    muxStateName(r.state) + " active='" + r.active_source + "'";
  RCLCPP_WARN(get_logger(), "%s", res->message.c_str());
}

}  // namespace lite_bridge
