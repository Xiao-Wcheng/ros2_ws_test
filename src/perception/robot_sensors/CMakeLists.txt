cmake_minimum_required(VERSION 3.8)
project(robot_sensors)

find_package(ament_cmake REQUIRED)

# Keep the node and its importable helper together, including when the
# workspace uses --symlink-install and the source lost its executable bits.
install(
  PROGRAMS
    scripts/lidar_self_filter.py
    scripts/lidar_self_filter_core.py
  DESTINATION lib/${PROJECT_NAME}
  PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE
              GROUP_READ GROUP_EXECUTE WORLD_READ WORLD_EXECUTE
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(lidar_self_filter_core test/test_lidar_self_filter_core.py)
endif()

ament_package()
