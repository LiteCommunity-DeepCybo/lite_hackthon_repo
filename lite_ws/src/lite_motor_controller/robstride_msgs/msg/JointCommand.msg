# 关节命令（单帧）。由数据源/状态机发布，lite_controller 消费。
#
# **CSP 与 MIT 共用本消息**，由控制器的 interface_names 参数决定用哪些字段：
#   CSP：只声明 [position]                    —— 只 position 字段被读取
#   MIT：声明 [position, velocity, effort,
#               stiffness, damping]           —— 五个字段全部读取
#
# MIT 下每关节的执行器侧力矩为：
#   tau = stiffness * (position - q) + damping * (velocity - qdot) + effort
# CSP 下 position 是**绝对位置目标**（写 loc_ref），其余字段被忽略。
#
# ===========================================================================
# 为什么带 joint_names（而不是纯位置展平的数组）
# ===========================================================================
#
# 纯数组必须靠"发布方与订阅方对关节顺序的默契"才能正确。一旦一侧改了
# 关节顺序（或漏改某个关节），错误是**静默的** —— 会把 A 关节的力矩写到
# B 关节上，而且没有任何报错。实测与代码审查都表明这是最难发现的一类
# 故障（表现为"某个关节行为怪异"，但每个数值看起来都合理）。
#
# 带上 joint_names 后，控制器可以：
#   · 校验长度与顺序是否与自己的接口声明一致
#   · 不一致就**整帧拒绝**（而不是按位截断）
#   · 在日志里明确说明差异，让问题立刻可见
#
# 这与上游 bar_ros2 的 bar_msgs/MITCommand 是同一设计（已验证的做法）。

std_msgs/Header header

# 关节名，按发布方发送的顺序。
# lite_controller 会校验它是否与自己的 joints 参数**完全一致**
# （元素与顺序都相同），不一致则拒绝整帧。
string[] joint_names

# 逐关节的命令分量。
#
# 长度规则：**控制器声明了哪个接口，该数组就必须与 joint_names 等长。**
# 未声明的接口可以留空（控制器不读它）。
#   CSP 配置下：只填 position 即可
#   MIT 配置下：五个数组都要填（不驱动的分量显式填 0）
#
# ⚠️ 长度不符会被整帧拒绝，这是刻意的：按位截断或补零会让"某关节的
#    力矩"落到"另一个关节的接口"上，比拒绝危险得多。
float64[] position    # 期望位置 rad（MIT 的 p_des）
float64[] velocity    # 期望速度 rad/s（MIT 的 v_des）
float64[] effort      # 前馈力矩 N·m（MIT 的 tau_ff）
float64[] stiffness   # Kp（驱动只按**型号协议量程**夹取，无更保守上限）
float64[] damping     # Kd（驱动会按 mit_kd_max 强制钳位）
