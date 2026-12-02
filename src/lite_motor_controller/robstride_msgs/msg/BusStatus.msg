# 一条 CAN 总线上的汇总状态。
#
# 用于整体诊断：一次拿到所有电机的相位/故障概览，无需逐个查询。
# 详细的单机数据见 MotorState。

std_msgs/Header header

string can_interface     # 接口名，如 "can0"
int32 baudrate           # 配置的波特率

# 硬件组件（ros2_control）当前生命周期状态标签：
# unconfigured / inactive / active / finalized 等
string hardware_state

# 计数
uint8 motor_count
uint8 active_motor_count   # 相位为 RUNNING 的数量
uint8 fault_motor_count    # fault_bits != 0 的数量

# 传输统计（自驱动启动累计）
uint64 rx_frames         # 收到的 CAN 帧总数
uint64 tx_frames         # 发出的 CAN 帧总数
uint64 dropped_frames    # 收到但无法归属到任何电机的帧（如未配置的电机在发言）
uint64 rx_errors
uint64 tx_errors

# 总线健康
bool bus_open            # socket 是否已打开
bool bus_off             # 是否因 ENOBUFS 等被判为不可用

# 全局急停（SafetySupervisor 的粘性标志）
bool estop_active
string estop_reason

# --- 运行模式（整机级，对应 OperatingMode）---
#
# ⚠️ 显示层判断"电机是否本该带电"必须用这个字段：
#     0=DISABLED / 1=COMMS_ONLY → **不使能**，电机本就停在 Reset 态，
#                                 此时"不在伺服态"是**正常**的，不该告警
#     2=ENABLED  / 3=RUNNING    → 电机本该带电，此时不在伺服态才是异常
#   若不加这个区分，以 comms_only 启动时会把全部电机误报为"不受控"。
uint8 operating_mode
string operating_mode_name

# 当前模式下电机是否本该带电（= operating_mode 为 2 或 3）
bool enables_motors

# 逐台电机的概览（与 MotorState 的详细字段互补，此处只给要点）
string[] joint_names
uint8[] phases
uint32[] fault_bits

# 逐台电机的伺服态（反馈帧 bit22~23）：0=Reset 1=Cali 2=Motor
# 仅当 enables_motors 为 true 时，"非 Motor"才意味着该关节不受控。
uint8[] mode_states
