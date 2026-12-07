# 分层安全上报（Layered safety telemetry）。
#
# 任何硬件插件或控制器都可发布本消息到 /safety_status（RELIABLE + TRANSIENT_LOCAL）。
# 桥包（lite_bridge）订阅它，在 level != OK 时强制降级。
#
# ===========================================================================
# 为什么是话题而不是 service
# ===========================================================================
#
# 故障是**事件**，不是查询。service 是请求-应答，订阅者无法被动获知故障；
# 而安全逻辑（如桥包的"非 OK 即降级"）必须在**故障发生的当拍**就动起来，
# 不能等上层想起来查。
#
# TRANSIENT_LOCAL 的意义：迟加入的工具（rqt、ros2 topic echo、后启动的
# 桥包）能拿到**最后一次**故障状态。若用 VOLATILE，按"变化时才发布"的
# 设计会让它们永远看不到已经发生的故障 —— 对安全通道不可接受。
#
# ===========================================================================
# 发布约定（驱动侧实现必须遵守）
# ===========================================================================
#
#   1. **变化时才发布**（level 或 flags 变化），避免 100 Hz 刷屏。
#   2. 每次 on_activate 重置 flags，并**强制发一次 OK**（用不可能的哨兵值
#      种 last_published，让订阅者看到新基线）。
#   3. 故障标志**每周期从当前观测重建**，不要累积历史 —— 一次 EMI 毛刺
#      不应让机器人被判 FAULT 直到下次 activate。
#      唯一例外：FLAG_BUS_OFF（无法自愈，需 configure 往返）。
#   4. on_configure 打开总线失败时**也要发**（CRITICAL + FLAG_BUS_OFF），
#      让桥包在 controller_manager 中止 transition 之前就能反应。

std_msgs/Header header

# --- 等级（严重度递增）---
uint8 OK       = 0   # 一切正常
uint8 WARNING  = 1   # 降级，但命令仍被接受
uint8 FAULT    = 2   # 命令不再保证；建议降级
uint8 CRITICAL = 3   # 需立即故障回退

uint8 level

# 发布方标识，例如 "robstride/can0"（一条总线一个实例）。
# 双臂场景下用于区分是哪条总线出的问题。
string source

# 人类可读补充说明。**允许为空**：拼字符串是非实时操作，
# 不应在 RT 路径上做。诊断细节走 level/flags + 日志。
string message

# --- 标志位 ---
#
# 低 6 位是**跨硬件插件稳定**的通用词汇表（与上游 bar_msgs/SafetyStatus 对齐），
# 使诊断工具与选择性恢复逻辑有统一语汇。
#
# ⚠️ .msg 的 IDL 只接受整数字面量，故这里写成十进制值，概念上是 `1 << N`。
#
# --- 通用位（0~5）---
uint32 FLAG_BUS_OFF           = 1      # 1<<0  CAN 链路 bus-off
uint32 FLAG_RX_TIMEOUT        = 2      # 1<<1  电机状态超过期限未更新
uint32 FLAG_TX_QUEUE_OVERRUN  = 4      # 1<<2  发送环或内核队列满
uint32 FLAG_MOTOR_FAULT       = 8      # 1<<3  电机固件报出故障
uint32 FLAG_TEMPERATURE_LIMIT = 16     # 1<<4  电机过温
uint32 FLAG_INVALID_FRAME     = 32     # 1<<5  总线上出现无法解码的帧

# --- 本项目私有位（16+）---
#
# 高 16 位留给具体驱动，添加时无需改本消息的版本。
#
# FLAG_SERVO_DROP：电机**掉出伺服态**（反馈帧 mode_state != Motor）。
#
#   这是本项目踩过的最隐蔽的一类故障，必须单独有位：
#     · 类型 17 读参数照样应答      → "能读到信息"
#     · loc_ref 被静默忽略          → "没法控制"
#     · faultSta(0x3022) == 0       → "不报任何错"
#   三个现象同时出现时，从"电机有故障"这条线完全查不出来。
#
#   ⚠️ 只在模式 2/3（ENABLED/RUNNING，电机本该带电）下才置位：
#      COMMS_ONLY/DISABLED 的设计承诺就是"不使能、电机自由"，
#      此时电机本就停在 Reset 态，mode_state 必然不是 Motor，
#      置位会把全部电机报成故障、淹没真问题。
#
#   判定带去抖（连续 20 帧 **且** 持续 300ms），避免把使能序列的
#   过渡期 Reset 误报成故障（实测：过渡期仅 1 帧 Reset，稳态 Motor）。
uint32 FLAG_SERVO_DROP        = 65536  # 1<<16 掉出伺服态（能读不能控且不报错）

# FLAG_POSITION_CLAMPED：位置指令被型号量程（p_min/p_max）钳位。
# 属 WARNING 级：电机仍在受控，但上层给的目标超出了该型号能表达的范围，
# 实际执行的位置与指令不一致 —— 静默钳位会让"为什么没走到位"极难排查。
uint32 FLAG_POSITION_CLAMPED  = 131072 # 1<<17 位置指令被量程钳位

# FLAG_ESTOP：粘性急停生效中（需显式复位）。
# 独立于 level —— 急停是**人为/上层触发**的保护动作，不是硬件故障，
# 但同样必须让桥包看见。
uint32 FLAG_ESTOP             = 262144 # 1<<18 全局急停生效

uint32 flags
