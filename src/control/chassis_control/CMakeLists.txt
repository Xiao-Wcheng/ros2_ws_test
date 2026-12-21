cmake_minimum_required(VERSION 3.8)
project(chassis_control)

option(CHASSIS_WITH_BINDING "Include the shared binding service in the S7 bridge" ON)
option(CHASSIS_BUILD_S7 "Build the Snap7 PLC bridge and read-only diagnostics" ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)

# The offline protocol tests use an in-memory transport and need no Snap7 SDK.
get_filename_component(snap7_root "${CMAKE_CURRENT_SOURCE_DIR}/../../../third_party/snap7" ABSOLUTE)
if(CHASSIS_BUILD_S7)
  find_package(rclcpp REQUIRED)
  find_package(robot_interfaces REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(std_srvs REQUIRED)
  set(snap7_local_lib "${snap7_root}/build/bin/linux/libsnap7.so")
  # Explicit overrides are a pair. Never mix a partial SDK with system files.
  if(NOT SNAP7_INCLUDE_DIR AND NOT SNAP7_LIBRARY)
    if(IS_DIRECTORY "${snap7_root}")
      set(SNAP7_INCLUDE_DIR "${snap7_root}/release/wrappers/c-cpp")
      set(SNAP7_LIBRARY "${snap7_local_lib}")
    else()
      find_path(SNAP7_INCLUDE_DIR NAMES snap7.h HINTS /usr/local/include)
      find_library(SNAP7_LIBRARY NAMES snap7 HINTS /usr/local/lib)
    endif()
  endif()
  if(NOT EXISTS "${SNAP7_INCLUDE_DIR}/snap7.h" OR NOT EXISTS "${SNAP7_LIBRARY}")
    message(FATAL_ERROR
      "Incomplete Snap7 SDK. Check ${SNAP7_INCLUDE_DIR}/snap7.h and ${SNAP7_LIBRARY}. "
      "Build with 'make -C ${snap7_root}/build/linux all', set both SNAP7_INCLUDE_DIR "
      "and SNAP7_LIBRARY, or disable PLC tools with -DCHASSIS_BUILD_S7=OFF.")
  endif()
  message(STATUS "Snap7: ${SNAP7_LIBRARY}")
  if(SNAP7_LIBRARY STREQUAL snap7_local_lib)
    # Upstream's Linux makefile supplies no SONAME. Link by name so the
    # executable does not retain an absolute path into the source tree.
    add_library(Snap7::snap7 SHARED IMPORTED)
    set_target_properties(Snap7::snap7 PROPERTIES
      IMPORTED_LOCATION "${SNAP7_LIBRARY}" IMPORTED_NO_SONAME TRUE)
  else()
    add_library(Snap7::snap7 UNKNOWN IMPORTED)
    set_target_properties(Snap7::snap7 PROPERTIES IMPORTED_LOCATION "${SNAP7_LIBRARY}")
  endif()
  set_target_properties(Snap7::snap7 PROPERTIES INTERFACE_INCLUDE_DIRECTORIES "${SNAP7_INCLUDE_DIR}")

  add_executable(s7_plc_bridge src/s7_plc_bridge.cpp)
  target_compile_features(s7_plc_bridge PRIVATE cxx_std_17)
  target_include_directories(s7_plc_bridge PRIVATE include)
  ament_target_dependencies(s7_plc_bridge rclcpp robot_interfaces std_msgs std_srvs)
  if(CHASSIS_WITH_BINDING)
    find_package(binding_control REQUIRED)
    ament_target_dependencies(s7_plc_bridge binding_control)
    target_compile_definitions(s7_plc_bridge PRIVATE CHASSIS_WITH_BINDING=1)
  endif()
  target_link_libraries(s7_plc_bridge Snap7::snap7)

  add_executable(plc_scanner src/plc_scanner.cpp)
  target_compile_features(plc_scanner PRIVATE cxx_std_17)
  target_link_libraries(plc_scanner Snap7::snap7)

  if(SNAP7_LIBRARY STREQUAL snap7_local_lib)
    install(FILES "${SNAP7_LIBRARY}" DESTINATION lib)
    set_target_properties(s7_plc_bridge plc_scanner PROPERTIES
      BUILD_RPATH "${snap7_root}/build/bin/linux" INSTALL_RPATH "$ORIGIN/..")
    install(FILES "${snap7_root}/lgpl-3.0.txt" "${snap7_root}/gpl.txt"
      DESTINATION share/${PROJECT_NAME}/licenses/snap7)
  endif()
  install(TARGETS s7_plc_bridge plc_scanner DESTINATION lib/${PROJECT_NAME})
  install(FILES launch/bridge_only.launch.py launch/chassis_control.launch.py
    launch/qt_modbus_control.launch.py
    DESTINATION share/${PROJECT_NAME}/launch)
endif()

if(BUILD_TESTING)
  add_executable(test_plc_session test/test_plc_session.cpp)
  target_include_directories(test_plc_session PRIVATE include)
  target_compile_features(test_plc_session PRIVATE cxx_std_17)
  add_test(NAME plc_protocol_offline COMMAND test_plc_session)
  add_executable(test_binding_io test/test_binding_io.cpp)
  target_include_directories(test_binding_io PRIVATE include)
  target_compile_features(test_binding_io PRIVATE cxx_std_17)
  # Test doubles provide every Snap7 symbol. No library or connection is needed.
  set(test_snap7_include "${snap7_root}/release/wrappers/c-cpp")
  if(CHASSIS_BUILD_S7)
    set(test_snap7_include "${SNAP7_INCLUDE_DIR}")
  endif()
  if(EXISTS "${test_snap7_include}/snap7.h")
    target_sources(test_binding_io PRIVATE test/test_trigger_bit.cpp)
    target_include_directories(test_binding_io PRIVATE "${test_snap7_include}")
    target_compile_definitions(test_binding_io PRIVATE CHECK_SNAP7_ABI)
    message(STATUS "Snap7 ABI tests enabled with stub transport")
  else()
    message(WARNING "snap7.h missing, skipping Snap7 ABI checks")
  endif()
  add_test(NAME binding_address_map COMMAND test_binding_io)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(chassis_safe_startup_sources test/test_safe_startup_sources.py)
endif()

ament_package()
