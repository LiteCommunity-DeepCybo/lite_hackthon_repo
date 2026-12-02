# 碰撞检测事件。
#
# 用途：CSP 模式下，硬件每周期比较"目标位置"与"实际位置"。当偏差持续超过
#       自适应阈值时判定为碰撞/堵转，触发保护动作（默认：冻结目标），
#       并发布本消息通知上层接管。
#
# 为什么 CSP 能检测碰撞但做不了力矩控制：
#   碰撞**检测**只需要反馈（type2 帧每帧都带位置/速度/力矩，实测 100 Hz）；
#   而重力补偿需要**力矩指令**入口，CSP 协议层没有。
#
# 典型用法：
#   ros2 topic echo /robstride_three_motors/collision
#   订阅端收到后应停止发送新轨迹，或调用 ~/reset_collision 复位后重试。

std_msgs/Header header

# --- 触发源 ---
string joint_name        # 触发碰撞的关节
uint8 can_id             # 该关节的 CAN ID

# --- 触发时的量化数据（便于复盘与调参）---
float64 position_error   # |目标 - 实际| rad，触发瞬间值
float64 threshold        # 当时生效的自适应阈值 rad
float64 command_position # 目标位置 rad
float64 actual_position  # 实际位置 rad
float64 velocity         # 实际速度 rad/s（可用于区分"碰撞"与"正常跟随滞后"）
float64 effort           # 实际力矩 N·m

# 偏差超过阈值的持续时间（秒）—— 用于排除瞬时噪声
float64 duration

# --- 自适应阈值的构成（便于理解为何是这个值）---
# 阈值 = base + speed_gain * |velocity| + margin
# 速度越大，正常跟随滞后越大，阈值应相应放宽，避免误触发。
float64 base_threshold   # 基础阈值 rad（来自参数 collision_base_threshold）
float64 speed_ratio      # 触发时 |velocity| / limit_spd，用于诊断

# --- 保护动作 ---
# 0=NONE 未动作，1=FREEZE 目标已冻结（当前位置），2=ESTOP 已急停
uint8 action_taken
string action_name

# 是否为重复触发（保护已生效期间再次检测到）
# true 表示同一次碰撞的后续周期，上层通常只需处理第一次
bool repeat
