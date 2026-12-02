cmake_minimum_required(VERSION 3.16)
project(robstride_msgs)

# ---------------------------------------------------------------------------
# robstride_msgs —— RobStride 驱动的接口定义包（纯 msg/srv）
#
# 设计意图：把 ROS 接口与实现彻底解耦。
#   - 本包只依赖 std_msgs 与 rosidl，**不依赖** robstride_hardware，
#     因此上层应用可以只依赖接口，不被迫拉入硬件实现。
#   - robstride_hardware 反向依赖本包来提供 service 与话题。
# ---------------------------------------------------------------------------

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

# ament_package() 依赖 catkin_pkg；本机只有系统 python3 装了该模块，
# 而 CMake 默认可能选中 ~/.local 下的解释器，故显式钉住。
if(EXISTS "/usr/bin/python3")
  set(PYTHON_EXECUTABLE "/usr/bin/python3" CACHE FILEPATH "Python interpreter for ament" FORCE)
  set(Python3_EXECUTABLE "/usr/bin/python3" CACHE FILEPATH "Python interpreter" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MotorState.msg"
  "msg/BusStatus.msg"
  "msg/CollisionEvent.msg"
  "msg/CspCommand.msg"
  "msg/SafetyStatus.msg"
  # --- 状态机层（lite_bridge）：模式入口与全景回读（现行）---
  #
  # SetMode 是**唯一**的模式入口（协议 + 运行模式一步到位）。
  # GetBridgeStatus 是配套的全景回读。
  "srv/SetMode.srv"
  "srv/GetBridgeStatus.srv"
  # --- 已被 SetMode 取代（保留定义供参考，服务已不再注册）---
  #   SetControlMode  只切协议；跨协议需停机，故并入 SetMode 一起判。
  #   SetOperatingMode 描述的是从未实现的四态驱动状态机。
  "srv/SetControlMode.srv"
  "srv/SetOperatingMode.srv"
  # --- 数据源仲裁 ---
  #
  # SetSource 是**现行**的源控制入口（AUTO/LOCK/HANDOVER/PREEMPT + 枚举回读）。
  # SetActiveSource 保留为兼容别名（只等价于 LOCK / AUTO）。
  "srv/SetSource.srv"
  "srv/SetActiveSource.srv"
  # --- ⚠️ 以下 srv 描述的是**从未实现**的 robstride_hardware 设计 ---
  #
  # 保留定义是因为其中若干份注释记录了当时的推理（尤其是安全不变量），
  # 有参考价值；但**没有任何节点提供这些服务**，调用会超时。
  # 判断依据：全工作区引用统计 —— 除本文件外零引用。
  # 详见各文件头部的"未实现"标注。
  "srv/ConfigureCsp.srv"
  "srv/CommandCspPosition.srv"
  "srv/GetMotorState.srv"
  "srv/ResetCollision.srv"
  "srv/ClearFault.srv"
  "srv/SetKeepalive.srv"
  "srv/SetPollMode.srv"
  "srv/ReadParam.srv"
  "srv/WriteParam.srv"
  "srv/SetZero.srv"
  "srv/ScanBus.srv"
  # --- 历史：mode_manager 的服务 ---
  #
  # mode_manager 已被 lite_bridge 吸收（桥成为唯一模式入口）。本定义保留
  # 供参考；新代码请用 SetMode.srv。
  "srv/SetRunMode.srv"
  # --- 状态机层的消息 ---
  "msg/JointCommand.msg"
  "msg/MotionCommand.msg"
  "msg/SourceStatus.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
