cmake_minimum_required(VERSION 3.8)
project(gazebo)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY worlds launch models
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/gazebo_motion_bridge.py
    scripts/cart_scan_guard.py
    scripts/lidar_self_filter.py
    scripts/lidar_self_filter_core.py
    scripts/generate_rebar_grid.py
  DESTINATION lib/${PROJECT_NAME}
  # Humble's symlink installer does not add executable bits to source files
  # unpacked from Windows ZIPs. Explicit permissions use normal PROGRAMS
  # installation for this block, including the sibling Python modules.
  PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE
              GROUP_READ GROUP_EXECUTE WORLD_READ WORLD_EXECUTE
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
