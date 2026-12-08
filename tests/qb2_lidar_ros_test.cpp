#include "qb2_lidar_ros.h"
#include "fake_qb2.h"
#include "utility/qb2_connection_utils.h"
#include "utility/qb2_ros2_utils.h"

#include <gtest/gtest.h>
#include <rcutils/logging.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <utility>

namespace blickfeld {
namespace ros_interop {
namespace {

using namespace std::chrono_literals;
using test::FakeQb2;

class FailingScanPatternWatchTest : public ::testing::TestWithParam<grpc::Status> {
 protected:
  void SetUp() override {
    if (rclcpp::ok() == false) {
      rclcpp::init(0, nullptr);
    }
  }
};

/// The driver checks for a stalled point cloud every 10 s, so reading for longer covers that check as well
TEST_P(FailingScanPatternWatchTest, PointCloudKeepsStreaming) {
  FakeQb2 qb2(GetParam());
  auto node = std::make_shared<rclcpp::Node>("qb2_lidar_ros_test");
  diagnostic_updater::Updater diagnostic_updater(node);

  int frames = 0;
  int failed_reads = 0;
  {
    Qb2LidarRos lidar(node, qb2.info(), diagnostic_updater,
                      std::make_unique<qb2::PointCloudStreamer>(node, qb2.info()));
    const auto end = std::chrono::steady_clock::now() + 11s;
    while (std::chrono::steady_clock::now() < end) {
      if (lidar.readFrame().has_value() == true) {
        frames++;
      } else {
        failed_reads++;
      }
    }
  }

  EXPECT_GE(qb2.scan_pattern.watch_calls, 1);
  EXPECT_EQ(failed_reads, 0);
  EXPECT_EQ(qb2.point_cloud.stream_calls, 1);
  EXPECT_GT(frames, 100);
}

INSTANTIATE_TEST_SUITE_P(
    WatchStatus, FailingScanPatternWatchTest,
    ::testing::Values(grpc::Status(grpc::StatusCode::PERMISSION_DENIED,
                                   "Requested API \"/blickfeld.system.services.ScanPattern/Watch\" can be accessed by: "
                                   "\"DEVELOPER\" / Current access level: \"ADMIN\"!"),
                      grpc::Status(grpc::StatusCode::UNAVAILABLE, "settings timeout")));

TEST(DriverStatusTest, FrameIsTooOldAfterTheConnectionTimeoutWhileTheFrameRateIsUnknown) {
  DriverStatus status{Qb2Info()};
  const auto now = std::chrono::system_clock::now();
  status.updateRuntimeStatus(1, CommunicationState::SUCCESS_READ, now, now);
  EXPECT_FALSE(status.isFrameTooOld());

  status.updateRuntimeStatus(2, CommunicationState::SUCCESS_READ, now - 11s, now - 11s);
  EXPECT_TRUE(status.isFrameTooOld());
}

TEST(DriverStatusTest, FrameIsTooOldAfterFiveMissedFrames) {
  DriverStatus status{Qb2Info()};
  Qb2ScanPattern scan_pattern;
  scan_pattern.frame_rate = 10.f;
  status.updateScanPattern(scan_pattern, CommunicationState::SUCCESS_READ);

  const auto now = std::chrono::system_clock::now();
  status.updateRuntimeStatus(1, CommunicationState::SUCCESS_READ, now - 100ms, now - 100ms);
  EXPECT_FALSE(status.isFrameTooOld());

  status.updateRuntimeStatus(2, CommunicationState::SUCCESS_READ, now - 1s, now - 1s);
  EXPECT_TRUE(status.isFrameTooOld());
}

TEST(DriverStatusTest, SnapshotOnRequestIsNeverTooOld) {
  Qb2Info qb2;
  qb2.snapshot = Snapshot{true, 0.f};
  DriverStatus status{qb2};
  const auto long_ago = std::chrono::system_clock::now() - 1h;
  status.updateRuntimeStatus(1, CommunicationState::SUCCESS_READ, long_ago, long_ago);
  EXPECT_FALSE(status.isFrameTooOld());
}

std::string diagnosticValue(const diagnostic_updater::DiagnosticStatusWrapper& status, const std::string& key) {
  for (const auto& value : status.values) {
    if (value.key == key) {
      return value.value;
    }
  }
  return "";
}

TEST(DriverStatusTest, FailureIsReportedUntilTheNextAttempt) {
  DriverStatus status{Qb2Info()};
  const auto now = std::chrono::system_clock::now();
  status.updateRuntimeStatus(0, CommunicationState::FAIL_AUTHENTICATION, now, now);
  status.disconnectPointCloud();
  diagnostic_updater::DiagnosticStatusWrapper diagnostic;
  status.updateDiagnostic(diagnostic);
  EXPECT_EQ(diagnostic.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(diagnostic.message, "Authentication failed");

  status.updateRuntimeStatus(1, CommunicationState::SUCCESS_READ, now, now);
  status.disconnectPointCloud();
  diagnostic = diagnostic_updater::DiagnosticStatusWrapper();
  status.updateDiagnostic(diagnostic);
  EXPECT_EQ(diagnostic.message, "Reconnecting");
}

TEST(DriverStatusTest, FailedScanPatternWatchIsReported) {
  DriverStatus status{Qb2Info()};
  const auto now = std::chrono::system_clock::now();
  status.updateRuntimeStatus(1, CommunicationState::SUCCESS_READ, now, now);
  diagnostic_updater::DiagnosticStatusWrapper diagnostic;
  status.updateDiagnostic(diagnostic);
  EXPECT_EQ(diagnostic.level, diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_EQ(diagnosticValue(diagnostic, "scan_pattern_watch"), "NOT_DEFINED");

  status.updateScanPattern(std::nullopt, CommunicationState::FAIL_REFUSED);
  diagnostic = diagnostic_updater::DiagnosticStatusWrapper();
  status.updateDiagnostic(diagnostic);
  EXPECT_EQ(diagnostic.level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
  EXPECT_EQ(diagnostic.message, "Scan pattern watch failed");
  EXPECT_EQ(diagnosticValue(diagnostic, "scan_pattern_watch"), "FAIL_REFUSED");
}

TEST(PointCloudChecksTest, SnapshotsOnRequestAreNotChecked) {
  const auto live = Qb2LidarRos::pointCloudChecks(Snapshot{false, 0.f});
  EXPECT_TRUE(live.frequency);
  EXPECT_TRUE(live.timestamp);
  const auto snapshots_at_a_frame_rate = Qb2LidarRos::pointCloudChecks(Snapshot{true, 0.1f});
  EXPECT_TRUE(snapshots_at_a_frame_rate.frequency);
  EXPECT_FALSE(snapshots_at_a_frame_rate.timestamp);
  const auto snapshots_on_request = Qb2LidarRos::pointCloudChecks(Snapshot{true, 0.f});
  EXPECT_FALSE(snapshots_on_request.frequency);
  EXPECT_FALSE(snapshots_on_request.timestamp);
}

std::atomic<int> warnings{0};

void countWarnings(const rcutils_log_location_t*, int severity, const char*, rcutils_time_point_value_t, const char*,
                   va_list*) {
  if (severity >= RCUTILS_LOG_SEVERITY_WARN) {
    warnings++;
  }
}

TEST(PointCloudStreamerTest, StopIsNoWarning) {
  if (rclcpp::ok() == false) {
    rclcpp::init(0, nullptr);
  }
  FakeQb2 qb2(grpc::Status::OK);
  auto node = std::make_shared<rclcpp::Node>("point_cloud_streamer_test");
  qb2::PointCloudStreamer streamer(node, qb2.info());
  ASSERT_TRUE(streamer.readFrame().second.has_value());

  const rcutils_logging_output_handler_t output_handler = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler(countWarnings);
  warnings = 0;
  streamer.stop();
  const auto [state, frame] = streamer.readFrame();
  rcutils_logging_set_output_handler(output_handler);

  EXPECT_FALSE(frame.has_value());
  EXPECT_EQ(warnings, 0);
}

TEST(ExpectedFrequencyTest, AnyFrequencyWhileTheFrameRateIsUnknown) {
  EXPECT_EQ(Qb2LidarRos::expectedFrequencyRange(10.f), std::make_pair(10.0, 10.0));
  const auto [min_frequency, max_frequency] = Qb2LidarRos::expectedFrequencyRange(-1.f);
  EXPECT_EQ(min_frequency, 0.0);
  EXPECT_TRUE(std::isinf(max_frequency));
  EXPECT_EQ(Qb2LidarRos::expectedFrequencyRange(0.f), Qb2LidarRos::expectedFrequencyRange(-1.f));
}

TEST(CancellableContextTest, NoNewCallOnceStopped) {
  qb2::CancellableContext context;
  ASSERT_NE(context.renew(), nullptr);
  context.cancel();
  EXPECT_NE(context.renew(), nullptr);
  EXPECT_FALSE(context.isStopped());
  context.stop();
  EXPECT_TRUE(context.isStopped());
  EXPECT_EQ(context.renew(), nullptr);
  context.cancel();
  context.reset();
}

TEST(FailureStateTest, RefusedCallsAreToldApart) {
  EXPECT_EQ(toFailureState(grpc::Status(grpc::StatusCode::PERMISSION_DENIED, "")), CommunicationState::FAIL_REFUSED);
  EXPECT_EQ(toFailureState(grpc::Status(grpc::StatusCode::UNIMPLEMENTED, "")), CommunicationState::FAIL_REFUSED);
  EXPECT_EQ(toFailureState(grpc::Status(grpc::StatusCode::UNAVAILABLE, "")), CommunicationState::FAIL_READ);
  EXPECT_EQ(toFailureState(grpc::Status(grpc::StatusCode::UNAUTHENTICATED, "")), CommunicationState::FAIL_READ);
  EXPECT_EQ(toFailureState(grpc::Status(grpc::StatusCode::FAILED_PRECONDITION, "")), CommunicationState::FAIL_READ);
  EXPECT_EQ(toFailureState(grpc::Status(grpc::StatusCode::PERMISSION_DENIED, "Authentication failed: wrong key")),
            CommunicationState::FAIL_AUTHENTICATION);
}

TEST(ApplicationKeyHintTest, OnlyForAnonymousClientsThatAreDenied) {
  Qb2Info qb2;
  qb2.host.connection_type = ConnectionType::FQDN;
  const grpc::Status denied(grpc::StatusCode::PERMISSION_DENIED, "");
  EXPECT_NE(applicationKeyHint(denied, qb2), "");
  EXPECT_EQ(applicationKeyHint(grpc::Status(grpc::StatusCode::UNAVAILABLE, ""), qb2), "");

  qb2.host.application_key = "key";
  EXPECT_EQ(applicationKeyHint(denied, qb2), "");
}

TEST(AuthenticationParametersTest, ApplicationKeyNeedsSerialNumber) {
  Host host;
  host.connection_type = ConnectionType::FQDN;
  host.fqdn = "qb2";
  host.application_key = "key";
  EXPECT_THROW(qb2::validateAuthenticationParameters(host, rclcpp::get_logger("test")), std::invalid_argument);

  host.serial_number = "XXXXXXXXX";
  EXPECT_NO_THROW(qb2::validateAuthenticationParameters(host, rclcpp::get_logger("test")));
}

TEST(ParameterListSizesTest, ListsNeedOneEntryPerQb2) {
  const auto logger = rclcpp::get_logger("test");
  EXPECT_NO_THROW(qb2::validateParameterListSizes({{"fqdns", 2}, {"keys", 0, true}, {"frame_ids", 2}}, logger));
  EXPECT_NO_THROW(qb2::validateParameterListSizes({{"fqdns", 2}, {"keys", 2, true}, {"frame_ids", 2}}, logger));
  EXPECT_THROW(qb2::validateParameterListSizes({{"fqdns", 2}, {"keys", 1, true}, {"frame_ids", 2}}, logger),
               std::invalid_argument);
  EXPECT_THROW(qb2::validateParameterListSizes({{"fqdns", 2}, {"frame_ids", 0}}, logger), std::invalid_argument);
  EXPECT_THROW(qb2::validateParameterListSizes({{"fqdns", 1}, {"frame_ids", 3}}, logger), std::invalid_argument);
}

}  // namespace
}  // namespace ros_interop
}  // namespace blickfeld
