cmake_minimum_required(VERSION 3.16)
project(lite_driver)

# 二进制分发包：只安装预编译好的插件 .so、命令工具与插件描述 XML。
# 源码/头文件不随包分发。

if(EXISTS "/usr/bin/python3")
  set(PYTHON_EXECUTABLE "/usr/bin/python3" CACHE FILEPATH "Python interpreter for ament" FORCE)
  set(Python3_EXECUTABLE "/usr/bin/python3" CACHE FILEPATH "Python interpreter" FORCE)
  set(Python_EXECUTABLE "/usr/bin/python3" CACHE FILEPATH "Python interpreter" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(hardware_interface REQUIRED)

install(FILES lib/liblite_driver.so DESTINATION lib)
install(PROGRAMS
  lib/lite_driver/robstride_ping
  lib/lite_driver/robstride_discover
  lib/lite_driver/set_zero
  lib/lite_driver/robstride_param
  DESTINATION lib/lite_driver)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
pluginlib_export_plugin_description_file(hardware_interface lite_driver_plugin.xml)
ament_package()
