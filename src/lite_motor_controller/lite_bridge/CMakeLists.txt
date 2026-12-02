cmake_minimum_required(VERSION 3.16)
project(lite_bridge)

# ---------------------------------------------------------------------------
# lite_bridge —— 桥层（多源仲裁 + 协议选择 + 整机编排）
#
# 分层：
#   include/lite_bridge/source_arbiter.hpp     纯逻辑，无 ROS 依赖
#   include/lite_bridge/command_normalizer.hpp 纯逻辑，无 ROS 依赖
#   src/bridge_node.cpp                        ROS 节点（薄，只做接线）
#
# ⚠️ 核心决策逻辑**刻意不依赖 ROS**：仲裁是安全关键逻辑，必须能穷举测试。
#    若它内部调用 rclcpp::Clock::now()，测试就得靠 sleep 制造超时，
#    既慢又不稳定。故所有时间都是调用方传入的毫秒时间戳。
# ---------------------------------------------------------------------------

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(EXISTS "/usr/bin/python3")
  set(PYTHON_EXECUTABLE "/usr/bin/python3" CACHE FILEPATH "Python interpreter for ament" FORCE)
  set(Python3_EXECUTABLE "/usr/bin/python3" CACHE FILEPATH "Python interpreter" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
# 关节状态补全器（joint_state_completer_node）用
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(robstride_msgs REQUIRED)
# 模式/控制器切换（吸收自 mode_manager）
find_package(controller_manager_msgs REQUIRED)

# --- ROS 节点 ---
add_executable(bridge_node
  src/bridge_node.cpp
  src/bridge_node_main.cpp
)
target_include_directories(bridge_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(bridge_node
  rclcpp
  std_msgs
  std_srvs
  robstride_msgs
  controller_manager_msgs
)

install(TARGETS bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

# --- 关节状态补全器（显示链路；2026-11 从独立包并入本包）---------------
#
# 作用：URDF 的运动学始终含夹爪连杆，而 CAN 上没有被动指电机。
#   · mode:=arms_grippers → rsp 自己解析 <mimic>，本节点不启动
#   · mode:=arms          → 主动夹爪也无数据，mimic 无源 → 本节点补默认值
# 只在 start_rviz:=true 且 mode != arms_grippers 时由 launch 拉起。
#
# 为什么并到 lite_bridge 而不是单开一个包：它只有一个可执行、
# 没有对外头文件，独立成包只是多一层目录与依赖声明。
add_executable(joint_state_completer_node
  src/joint_state_completer_node.cpp
)
ament_target_dependencies(joint_state_completer_node
  rclcpp
  sensor_msgs
)
install(TARGETS joint_state_completer_node
  DESTINATION lib/${PROJECT_NAME}
)
# 诊断脚本：`ros2 run lite_bridge motor_monitor`（目标 vs 实际 + 力矩饱和判定）
# ⚠️ 必须 RENAME 去掉 .py —— `ros2 run` 按**精确文件名**查找
#    lib/<pkg>/ 下的可执行文件，带扩展名会报 "No executable found"。
install(PROGRAMS scripts/motor_monitor.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME motor_monitor
)
install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY launch config docs
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)
install(FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

# --- 单元测试（纯逻辑，不依赖 ROS）---
# 手动编译而非 ament_add_gtest：这两个测试不需要 ROS 运行时，
# 用普通可执行文件能脱离 ROS 环境独立跑（便于 CI 与快速回归）。
#
# ⚠️ 用裸 add_test() 而非 ament_add_test()：后者要求测试写出
#    xunit 结果文件，而本测试是自打印断言计数的轻量风格
#    （与 robstride_codec / transport / hardware 三个包保持一致）。
add_executable(test_source_arbiter test/test_source_arbiter.cpp)
target_include_directories(test_source_arbiter PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

add_executable(test_command_normalizer test/test_command_normalizer.cpp)
target_include_directories(test_command_normalizer PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# SafetyStatus 的 flags/level → 可读原因（把"无缘无故的 level=2"变成可查）。
add_executable(test_safety_labels test/test_safety_labels.cpp)
target_include_directories(test_safety_labels PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# 模式表与迁移守卫（**从 lite_controller 迁移**：mode_manager 已被本包吸收）。
# ⚠️ 这是"吸收"这个动作的安全保证 —— 断言语义与原 test_mode_transitions 一致。
add_executable(test_mode_table test/test_mode_table.cpp)
target_include_directories(test_mode_table PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

add_test(NAME source_arbiter COMMAND test_source_arbiter)
add_test(NAME command_normalizer COMMAND test_command_normalizer)
add_test(NAME safety_labels COMMAND test_safety_labels)
add_test(NAME mode_table COMMAND test_mode_table)

ament_export_include_directories(include)
ament_package()
