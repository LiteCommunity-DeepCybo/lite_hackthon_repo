# CSP 模式下的电机控制指令（话题直控）。
#
# ⚠️⚠️ **当前未实现（本消息是历史遗留）** —— 见 src/README.md 已知问题 #11。
#   lite_bridge 会订阅 /lite_bridge/csp_command 并把消息按关节名拆包转发到
#   /<arm>/csp_command，但**本工作区内没有任何节点订阅它**：驱动重构成
#   lite_driver SystemInterface 之后，话题直控订阅没有跟着搬过来
#   （`lite_driver` 现在只有 1 个服务、0 个订阅）。
#   官方的 CSP 入口只剩：~/motion_command → 控制器 → 硬件接口。
#   因此下面"与其它控制入口的关系 / 安全规则 / 用法"描述的是**重构前的
#   一体化驱动**行为，仅供将来若要恢复该通路时参考。
#
# 用途（设计意图）
# ----
#   不经过 ros2_control 控制器，直接通过话题给 CSP 模式下的电机下发目标位置。
#   适合：上位机/脚本/外部规划器直接控制、无控制器的轻量场景。
#
# 与其它控制入口的关系（**重构前的设计**）
# --------------------
#   三条路最终都汇聚到**同一个** cmd_position_ 命令缓冲，再由硬件 write()
#   每周期写 loc_ref(0x7016)：
#
#     · ros2_control position command_interface（控制器写）
#     · ~/command_csp_position 服务（一次性手动）—— ⚠️ 已标为"未实现"
#     · **本话题**（周期性直控）—— ⚠️ 无订阅者
#
#   ⚠️ 三者会**互相覆盖**（后写者胜）。若同时有控制器在跑轨迹，
#      本话题的指令会被控制器下一周期的写入盖掉。请二选一：
#      用控制器，或停掉控制器用本话题。
#
# 安全规则（驱动侧强制）
# --------------------
#   · 只有运行模式为 **RUNNING(3)** 才执行。ENABLED(2)/COMMS_ONLY(1)/
#     DISABLED(0) 下会被**拒绝并打 WARN**（不静默丢弃）。
#   · 运动模式必须是 **CSP**（MIT 未就绪）。
#   · 全局急停生效时拒绝执行。
#   · 目标按型号位置量程钳位；非有限值（NaN/Inf）被丢弃。
#   · 仍受碰撞/堵转保护管辖（触发后目标被冻结）。
#   · 关节名未知 → 该关节被跳过并告警（不会误动其它关节）。
#
# ⚠️ **本消息是"稀疏"语义**（只写 `joint_names` 里列出的关节），
#    与 JointCommand 的**定长全量**语义相反。因此它**不受** lite_bridge
#    的 I5 完整性校验（"必须覆盖全部 canonical 关节"）约束。
#    将来若要恢复这条通路，实现侧必须真正保证"只写列出的关节" ——
#    否则会重演"未列出的关节奔向零点"（src/README.md 已知问题 #10）。
#
# 用法（**当前无效**，仅作历史参考）
# ----
#   # 单关节到 0.3 rad（注意：命令要写在一行，.msg 注释里不能出现反斜杠续行）
#   ros2 topic pub --once /liteleftarm/csp_command robstride_msgs/msg/CspCommand "{joint_names: [left_shoulder_pitch], positions: [0.3]}"
#
#   # 多关节同时
#   ros2 topic pub --once /liteleftarm/csp_command robstride_msgs/msg/CspCommand "{joint_names: [left_shoulder_pitch, left_elbow_pitch], positions: [0.3, -0.5]}"
#
#   ⚠️ 用 --once 时首帧可能早于订阅匹配而丢失，建议连发两次或持续发布。

std_msgs/Header header

# 关节名列表（与 URDF <joint name="..."> 一致）。
# 必须与 positions 一一对应、长度相同。
string[] joint_names

# 目标位置，单位 **rad**（关节坐标系，已含 homing_offset 与 direction 换算）。
#
# 语义由 relative 决定：
#   relative=false → 绝对位置
#   relative=true  → 相对**当前实测位置**的增量
float64[] positions

# false（默认）= positions 是绝对位置
# true          = positions 是相对当前位置的增量（更安全，推荐首次调试用）
bool relative

# 可选：本次指令要使用的速度限制（rad/s），长度可为 0（不改动）或与
# joint_names 等长。<=0 的元素表示该关节不改动。
#
# ⚠️ limit_spd 是**固件持久参数**（0x7017），属模式级设置而非每点设置。
#    改变它会影响该关节后续所有运动，直到下次修改。
float64[] limit_spd

# 可选：CSP 加速度（rad/s²），同 limit_spd 的量纲约定。0 = 不改动。
float64[] acc_rad
