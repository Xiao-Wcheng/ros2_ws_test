cmake_minimum_required(VERSION 3.8)
project(cart_control)

# 编译选项
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

# ROS2 基础包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# 自定义消息（必须在 add_executable 之前）
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CartCommand.msg"
)

# ncurses（键盘捕获用）
find_package(Curses REQUIRED)

# snap7 动态库
find_library(SNAP7_LIBRARY snap7 PATHS /usr/local/lib REQUIRED)

# 头文件路径
include_directories(
  include
  ${CURSES_INCLUDE_DIRS}
)

# ===== 可执行文件 =====

# s7_plc_bridge — S7 通信节点
add_executable(s7_plc_bridge
  src/s7_plc_bridge.cpp
)
ament_target_dependencies(s7_plc_bridge rclcpp std_msgs std_srvs)
rosidl_target_interfaces(s7_plc_bridge ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(s7_plc_bridge ${SNAP7_LIBRARY})

# keyboard_control — 键盘输入节点
add_executable(keyboard_control
  src/keyboard_control.cpp
)
ament_target_dependencies(keyboard_control rclcpp)
rosidl_target_interfaces(keyboard_control ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(keyboard_control ${CURSES_LIBRARIES})

# modbus_bridge — Modbus TCP 通信节点（执行机构直接控制）
add_executable(modbus_bridge
  src/modbus_bridge.cpp
)
ament_target_dependencies(modbus_bridge rclcpp std_msgs)
rosidl_target_interfaces(modbus_bridge ${PROJECT_NAME} "rosidl_typesupport_cpp")

# plc_scanner — PLC 内存扫描诊断工具（纯 C++，不依赖 ROS）
add_executable(plc_scanner
  src/plc_scanner.cpp
)
target_link_libraries(plc_scanner ${SNAP7_LIBRARY})

# ===== 安装 =====
install(TARGETS s7_plc_bridge keyboard_control modbus_bridge plc_scanner
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
