find_package(ament_cmake_gtest REQUIRED)

ament_add_gtest(qb2_lidar_ros_test qb2_lidar_ros_test.cpp TIMEOUT 120)
target_link_libraries(qb2_lidar_ros_test qb2_lidar_ros)

# separate, as it shuts ROS down
ament_add_gtest(qb2_driver_shutdown_test qb2_driver_shutdown_test.cpp TIMEOUT 120)
target_link_libraries(qb2_driver_shutdown_test qb2_ros2_driver)
