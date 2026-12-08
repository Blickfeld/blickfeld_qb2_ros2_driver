cmake_minimum_required(VERSION 3.16)
project(blickfeld_qb2_ros2_driver)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Version of the Qb2 client files (https://github.com/Blickfeld/blickfeld-qb2) the driver is built against
set(BLICKFELD_QB2_GIT_TAG "v3.2.9" CACHE STRING "Git tag of the Qb2 client files")

find_package(Boost CONFIG REQUIRED)
find_package(Threads REQUIRED)

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)

# The CMake package of Protobuf, where installed, defines its targets before FindProtobuf of the client files can
find_package(Protobuf CONFIG QUIET)

include(FetchContent)
FetchContent_Declare(blickfeld-qb2
  GIT_REPOSITORY https://github.com/Blickfeld/blickfeld-qb2.git
  GIT_TAG ${BLICKFELD_QB2_GIT_TAG}
  GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(blickfeld-qb2)

add_library(qb2_lidar_ros SHARED
  src/qb2_lidar_ros.cpp
  src/qb2/point_cloud_getter.cpp
  src/qb2/point_cloud_reader.cpp
  src/qb2/point_cloud_streamer.cpp
  src/qb2/scan_pattern_watcher.cpp
  src/utility/qb2_connection_utils.cpp
  src/utility/qb2_ros2_utils.cpp)

target_include_directories(qb2_lidar_ros PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_link_libraries(qb2_lidar_ros PUBLIC
  rclcpp::rclcpp
  diagnostic_updater::diagnostic_updater
  ${diagnostic_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  Boost::headers
  Threads::Threads
  blickfeld-qb2)

# composable node for the live driver
add_library(qb2_ros2_driver SHARED src/qb2_ros2_driver.cpp)
target_link_libraries(qb2_ros2_driver PUBLIC qb2_lidar_ros rclcpp_components::component)
target_compile_definitions(qb2_ros2_driver PRIVATE "COMPOSITION_BUILDING_DLL")
rclcpp_components_register_nodes(qb2_ros2_driver "blickfeld::ros_interop::Qb2Driver")

# composable node for the snapshot driver
add_library(qb2_ros2_snapshot_driver SHARED src/qb2_ros2_snapshot_driver.cpp)
target_link_libraries(qb2_ros2_snapshot_driver PUBLIC qb2_lidar_ros rclcpp_components::component ${std_srvs_TARGETS})
target_compile_definitions(qb2_ros2_snapshot_driver PRIVATE "COMPOSITION_BUILDING_DLL")
rclcpp_components_register_nodes(qb2_ros2_snapshot_driver "blickfeld::ros_interop::Qb2SnapshotDriver")

install(
  TARGETS qb2_lidar_ros qb2_ros2_driver qb2_ros2_snapshot_driver
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  add_subdirectory(tests)
endif()

ament_package()
