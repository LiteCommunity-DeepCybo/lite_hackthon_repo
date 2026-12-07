cmake_minimum_required(VERSION 3.16)
project(lite_description)

# ---------------------------------------------------------------------------
# lite_description —— Lite 机器人描述包
#
# 由 lite_core_controller/lite_urdf 移植而来，改动：
#   1. 包名 lite_urdf → lite_description
#   2. mesh 引用 package://lite_urdf/ → package://lite_description/
#   3. ros2_control 块改为面向本项目 CSP-only 驱动
#      （lite_driver/LiteDriverSystem，MIT 5 接口）
#
# 本包为纯描述包：只有 xacro / mesh / rviz 配置，不含任何可执行节点。
# ---------------------------------------------------------------------------

# ---------------------------------------------------------------------------
# Python 解释器钉死为系统 /usr/bin/python3。
#
# 为什么必须显式指定：环境中 PATH 上的 python3 可能解析到
# ~/.local/bin/python3.12（用户自装），而它**没有 catkin_pkg**，
# 会导致 ament_package_xml() 在解析 package.xml 时报
# ModuleNotFoundError。系统解释器才有 ROS 依赖。
# （与 lite_driver/CMakeLists.txt 的做法一致。）
# ---------------------------------------------------------------------------
if(EXISTS "/usr/bin/python3")
  set(PYTHON_EXECUTABLE "/usr/bin/python3" CACHE FILEPATH "Python interpreter for ament" FORCE)
  set(Python3_EXECUTABLE "/usr/bin/python3" CACHE FILEPATH "Python interpreter" FORCE)
endif()

find_package(ament_cmake REQUIRED)

install(DIRECTORY meshes urdf mjcf mappings launch config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/generate_mjcf.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
