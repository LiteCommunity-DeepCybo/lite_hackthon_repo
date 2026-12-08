cmake_minimum_required(VERSION 3.16)
project(lite_controller)

# 二进制分发包：只安装预编译好的控制器插件 .so 与插件描述 XML。
# 源码/头文件不随包分发。

if(EXISTS "/usr/bin/python3")
  set(PYTHON_EXECUTABLE "/usr/bin/python3" CACHE FILEPATH "Python interpreter for ament" FORCE)
  set(Python3_EXECUTABLE "/usr/bin/python3" CACHE FILEPATH "Python interpreter" FORCE)
  set(Python_EXECUTABLE "/usr/bin/python3" CACHE FILEPATH "Python interpreter" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(controller_interface REQUIRED)

install(FILES lib/liblite_controller.so DESTINATION lib)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
pluginlib_export_plugin_description_file(controller_interface lite_controller_plugin.xml)
ament_package()
