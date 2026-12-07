# SourceStatus —— 数据源仲裁状态（诊断与可视化用）
#
# 状态机（lite_bridge）是多个数据源的**唯一**仲裁者。本消息如实
# 反映"当前听谁的、为什么"，便于操作员与上层理解机器人的行为来源。
#
# 为什么需要：多源系统最常见的事故是"机器人动了，但没人知道是谁在指挥"。
# 把仲裁结果显式发布出来，是让这种行为可审计的最低成本手段。

std_msgs/Header header

# 当前被授权影响电机的源名。空字符串 = 无人控制（SAFE_HOLD / 失能）。
string active_source

# 仲裁状态机所处状态。
uint8 IDLE        = 0   # 无任何源在发命令，电机保持/失能
uint8 ACTIVE      = 1   # 有唯一活跃源，命令被转发到驱动
uint8 PREEMPTING  = 2   # 正在切换源/协议，命令暂不转发
uint8 SAFE_HOLD   = 3   # 活跃源超时，进入安全保持
uint8 FAULT       = 4   # 仲裁器或驱动报故障，已降级
uint8 state
string state_name

# 驱动当前实际生效的控制协议（由驱动回读，非状态机臆测）。
uint8 MODE_CSP = 0
uint8 MODE_MIT = 1
uint8 control_mode
string control_mode_name

# --- 逐源详情（与 names 同序）---
string[] names
uint8[] priorities
# 各源当前状态：0=IDLE 1=ACTIVE 2=SUSPENDED 3=TIMEOUT
uint8[] source_states
string[] source_state_names
# 距上次收到该源命令的毫秒数；从未收到时为 -1
float64[] ms_since_last

# 累计被丢弃的命令数（源不匹配 / 超时 / 未授权）。
uint32 rejected_commands
# 最近的拒绝原因（人类可读，便于定位"为什么我的命令没生效"）。
string last_reject_reason
