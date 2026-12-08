#include "fake_qb2.h"
#include "qb2_ros2_driver.h"

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <thread>

namespace blickfeld {
namespace ros_interop {
namespace {

using namespace std::chrono_literals;
using test::FakeQb2;

class Qb2DriverShutdownTest : public ::testing::TestWithParam<grpc::Status> {};

/// A component container destroys the driver after the shutdown of ROS, which has to end all of its threads
TEST_P(Qb2DriverShutdownTest, StopsAfterTheShutdownOfRos) {
  const grpc::Status refused_watch(grpc::StatusCode::PERMISSION_DENIED, "Current access level: \"PUBLIC\"");
  FakeQb2 qb2(refused_watch, GetParam());

  rclcpp::init(0, nullptr);
  rclcpp::NodeOptions options;
  options.parameter_overrides(
      {{"system_unix_socket", qb2.system_socket}, {"core_processing_unix_socket", qb2.core_processing_socket}});
  auto driver = std::make_unique<Qb2Driver>(options);
  std::this_thread::sleep_for(3s);

  rclcpp::shutdown();
  const auto start = std::chrono::steady_clock::now();
  driver.reset();
  EXPECT_LT(std::chrono::steady_clock::now() - start, 15s);
  EXPECT_GE(qb2.point_cloud.stream_calls, 1);
}

/// A component container that unloads the driver keeps ROS running, the driver has to end all of its threads anyway
TEST_P(Qb2DriverShutdownTest, StopsWhenUnloadedWhileRosRuns) {
  const grpc::Status refused_watch(grpc::StatusCode::PERMISSION_DENIED, "Current access level: \"PUBLIC\"");
  FakeQb2 qb2(refused_watch, GetParam());

  rclcpp::init(0, nullptr);
  rclcpp::NodeOptions options;
  options.parameter_overrides(
      {{"system_unix_socket", qb2.system_socket}, {"core_processing_unix_socket", qb2.core_processing_socket}});
  auto driver = std::make_unique<Qb2Driver>(options);
  std::this_thread::sleep_for(3s);

  const auto start = std::chrono::steady_clock::now();
  driver.reset();
  EXPECT_LT(std::chrono::steady_clock::now() - start, 15s);
  rclcpp::shutdown();
  EXPECT_GE(qb2.point_cloud.stream_calls, 1);
}

INSTANTIATE_TEST_SUITE_P(PointCloudStatus, Qb2DriverShutdownTest,
                         ::testing::Values(grpc::Status::OK, grpc::Status(grpc::StatusCode::PERMISSION_DENIED,
                                                                          "Current access level: \"PUBLIC\"")));

}  // namespace
}  // namespace ros_interop
}  // namespace blickfeld
