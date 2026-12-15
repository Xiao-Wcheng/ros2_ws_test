# Copyright(c) 2020 eaibot limited.
cmake_minimum_required(VERSION 3.5)
project(ydlidar_ros2_driver C CXX)

##################ros2#############################################
# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

####################find package#####################################
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rmw REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)

############## YDLIDAR SDK START#####################################
# Find the SDK installed by build_real.sh. The pinned SDK config
# exports the bare library name but leaves YDLIDAR_SDK_LIBRARY_DIRS empty.
get_filename_component(_rebar_workspace_dir "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
find_package(ydlidar_sdk REQUIRED CONFIG
  HINTS "${_rebar_workspace_dir}/build/ydlidar_sdk_install")
get_filename_component(_rebar_sdk_lib_dir "${ydlidar_sdk_DIR}/../.." ABSOLUTE)
find_library(REBAR_YDLIDAR_SDK_LIBRARY
  NAMES ydlidar_sdk
  HINTS "${_rebar_sdk_lib_dir}" ${YDLIDAR_SDK_LIBRARY_DIRS}
  NO_DEFAULT_PATH)
if(NOT REBAR_YDLIDAR_SDK_LIBRARY OR NOT EXISTS "${REBAR_YDLIDAR_SDK_LIBRARY}")
  message(FATAL_ERROR
    "YDLidar SDK library not found next to ${ydlidar_sdk_DIR}. "
    "Build and install the SDK with bash build_real.sh first.")
endif()
set(_rebar_sdk_dependencies ${YDLIDAR_SDK_LIBRARIES})
list(REMOVE_ITEM _rebar_sdk_dependencies ydlidar_sdk)
message(STATUS "Using YDLidar SDK library: ${REBAR_YDLIDAR_SDK_LIBRARY}")
############## YDLIDAR SDK END#####################################

#Include directories
include_directories(
  ${PROJECT_SOURCE_DIR}
  ${PROJECT_SOURCE_DIR}/src
  ${YDLIDAR_SDK_INCLUDE_DIRS})

#---------------------------------------------------------------------------------------
# generate excutable and add libraries
#---------------------------------------------------------------------------------------
add_executable(${PROJECT_NAME}_node
    src/${PROJECT_NAME}_node.cpp)
#---------------------------------------------------------------------------------------
# link libraries
#--------------------------------------------------------------------------------------
ament_target_dependencies(${PROJECT_NAME}_node
    "rclcpp"
    "sensor_msgs"
    "visualization_msgs"
    "geometry_msgs"
    "std_srvs"
    )

target_link_libraries(${PROJECT_NAME}_node
    "${REBAR_YDLIDAR_SDK_LIBRARY}" ${_rebar_sdk_dependencies})

#---------------------------------------------------------------------------------------
# generate excutable and add libraries
#---------------------------------------------------------------------------------------
add_executable(${PROJECT_NAME}_client
    src/${PROJECT_NAME}_client.cpp)
#---------------------------------------------------------------------------------------
# link libraries
#--------------------------------------------------------------------------------------
ament_target_dependencies(${PROJECT_NAME}_client
    "rclcpp"
    "sensor_msgs"
    "visualization_msgs"
    "geometry_msgs"
    "std_srvs"
    )

#---------------------------------------------------------------------------------------
# Install
#---------------------------------------------------------------------------------------
install(TARGETS
    ${PROJECT_NAME}_node ${PROJECT_NAME}_client
    DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch params startup config
    DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
    find_package(ament_lint_auto REQUIRED)
    ament_lint_auto_find_test_dependencies()
endif()

ament_package()

