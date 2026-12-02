# 单台电机的运行状态快照。
#
# 用途：把下层 MotorInstance::state() 的关键字段暴露到 ROS 层，
# 供诊断节点/上位机观察，而不必依赖 ros2_control 的状态接口。
#
# 注意：这与 sensor_msgs/JointState 的分工不同 ——
# JointState 只描述"关节"，本消息描述"电机"，因此额外携带
# 温度、故障位、运行相位、相位专属的目标值等信息。

std_msgs/Header header

# 关节名（与 URDF 中 <joint name="..."> 一致）
string joint_name

# 电机型号字符串，如 "RS02" / "RS00" / "RS05"
string motor_model

# CAN ID（1~127）
uint8 can_id

# --- 运行相位（对应下层 robstride::hardware::Phase）---
# 0=CREATED 未初始化，1=READY 已初始化未使能，2=ENABLED 已使能待机，
# 3=RUNNING 正在执行指令，4=FAULT 故障
uint8 phase
string phase_name

# --- 电机**自身**报出的伺服态（反馈帧 bit22~23）---
#
# ⚠️ 与上面的 phase 不是一回事，务必分清：
#     phase      = 驱动**以为**电机处于什么状态（只反映驱动发过什么帧）
#     mode_state = 电机**实际**处于什么状态（来自电机的反馈帧）
#
# 两者可能不一致，而那正是「能读到信息、却没法控制、还不报错」的成因：
# 电机内部复位后 mode_state 掉成 Reset(0)，它照常应答读参数（所以"能读"），
# 但静默忽略 loc_ref（所以"不能控"），且 faultSta 常为 0（所以"不报错"）。
#
# 0=Reset 1=Cali 2=Motor（**只有 2 是正常的伺服态**）
uint8 mode_state
string mode_state_name

# 电机是否处于伺服态（mode_state == 2）。false = 该关节当前不受控。
bool in_servo_state

# 自进程启动以来累计观测到"掉出伺服态"的次数（诊断趋势用）
uint64 mode_state_drop_count

# --- 当前控制模式（对应 lite_motor_contor::ControlMode）---
# 本驱动为 CSP-only，恒为 5=CSP 位置
# （协议其他取值 0=MIT / 1=PP / 2=速度 / 3=电流 均不被本驱动使用）
uint8 control_mode
string control_mode_name

# --- 反馈量（来自电机反馈帧或读参数）---
float64 position        # rad，负载端机械角度
float64 velocity        # rad/s
float64 effort          # N·m
float64 temperature     # ℃，未获取时为 0（配合 has_temperature 判断）
bool has_temperature
bool has_feedback       # 是否曾收到过反馈（看门狗判定的前提）
bool feedback_timed_out # 是否已超过反馈超时阈值

# --- 当前目标值（下发侧，不是实测值）---
#
# ⚠️ 必须先查 has_target 再使用这三项！
#    "没有目标"与"目标恰好为 0"在数值上无法区分：COMMS_ONLY / DISABLED 下
#    从未下发过指令，target_position 仍是 0 初始值。若直接拿它算
#    "跟踪误差 = 目标 − 实际"，会得到一个看起来合理、实际毫无意义的数字。
float64 target_position
float64 target_velocity   # CSP 下不适用（无速度指令入口），恒为 0
float64 target_torque     # CSP 下不适用（无力矩指令入口），恒为 0

# 是否**真的下发过**位置指令：
#   true  = 至少成功执行过一次 command_csp_position，或控制器写过 position
#           接口 —— target_position 有意义
#   false = 从未下发（COMMS_ONLY / DISABLED），或已被失能/急停清除
# 显示层据此决定「目标位 / 跟踪误差」显示数值还是 '---'。
bool has_target

# --- 安全与限幅状态 ---
float64 max_safe_torque  # 软件层力矩保护值 N·m
bool estop_active        # 粘性急停是否生效
string estop_reason      # 首次触发原因

# --- 故障位 ---
# 位含义见 robstride 手册 3.3.7（0x3022 faultSta / 0x3023 warnSta）
uint32 fault_bits
uint32 warning_bits
uint8 fault_severity     # 0=OK 1=MINOR 2=MAJOR 3=CRITICAL
string fault_text        # 人类可读的故障描述（无故障时为空）

