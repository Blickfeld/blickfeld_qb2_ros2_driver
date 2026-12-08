#include "qb2_lidar_ros.h"

#include "utility/qb2_ros2_utils.h"

#include <blickfeld/base/grpc_defs.h>

#include <grpcpp/create_channel.h>
#include <diagnostic_updater/publisher.hpp>

#include <limits>
#include <optional>
#include <utility>

namespace blickfeld {
namespace ros_interop {

Qb2LidarRos::Qb2LidarRos(rclcpp::Node::SharedPtr node, const Qb2Info& qb2,
                         diagnostic_updater::Updater& diagnostic_updater,
                         std::unique_ptr<qb2::PointCloudReader> point_cloud_reader)
    : node_(node), qb2_(qb2), driver_status_(qb2), point_cloud_reader_(std::move(point_cloud_reader)) {
  RCLCPP_INFO_STREAM(node_->get_logger(), "The 'host' is set to: " << qb2_.hostName());
  RCLCPP_INFO_STREAM(node_->get_logger(), "The 'frame_id' is set to: " << qb2_.point_cloud_info.frame_id);
  RCLCPP_INFO_STREAM(node_->get_logger(), "The 'point_cloud_topic' is set to: " << qb2_.point_cloud_info.topic);

  /// HINT: the updater runs its tasks in order, so the frequency range is set before the point cloud is checked
  diagnostic_updater.add("Diagnostic message - " + qb2_.hostName(),
                         [this](diagnostic_updater::DiagnosticStatusWrapper& status) {
                           applyExpectedFrameRate();
                           driver_status_.updateDiagnostic(status);
                         });

  scan_pattern_watcher_ = std::make_unique<qb2::ScanPatternWatcher>(node, qb2);

  expectFrameRate(driver_status_.getTargetFrameRate());
  applyExpectedFrameRate();

  /// create the ros publisher
  point_cloud_publisher_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(qb2_.point_cloud_info.topic, 1);

  const PointCloudChecks checks = pointCloudChecks(qb2_.snapshot);
  if (checks.frequency == true) {
    /// HINT: Snapshot mode: The window size contains one snapshot plus a 10 second buffer for establishing the
    /// connection with the devices. Live mode: The window size is 5 seconds
    const int window_size = qb2_.snapshot.mode == true ? static_cast<int>(1 / qb2_.snapshot.frame_rate) + 10 : 5;
    point_cloud_frequency_status_ = std::make_unique<diagnostic_updater::FrequencyStatus>(
        diagnostic_updater::FrequencyStatusParam(&min_frequency_, &max_frequency_, frequency_tolerance_, window_size));
  }
  if (checks.timestamp == true) {
    point_cloud_timestamp_status_ =
        std::make_unique<diagnostic_updater::TimeStampStatus>(diagnostic_updater::TimeStampStatusParam());
  }
  if (checks.frequency == true || checks.timestamp == true) {
    point_cloud_status_ = std::make_unique<diagnostic_updater::CompositeDiagnosticTask>(
        std::string(point_cloud_publisher_->get_topic_name()) + " topic status");
    if (point_cloud_frequency_status_ != nullptr) {
      point_cloud_status_->addTask(point_cloud_frequency_status_.get());
    }
    if (point_cloud_timestamp_status_ != nullptr) {
      point_cloud_status_->addTask(point_cloud_timestamp_status_.get());
    }
    diagnostic_updater.add(*point_cloud_status_);
  }

  is_running_ = true;
  /// thread to make sure connection is correctly established
  boost::asio::post(worker_thread_pool_, [&]() { this->checkForHangingStreams(); });
  /// thread for running the scan pattern watch
  boost::asio::post(worker_thread_pool_, [&]() { this->watchScanPattern(); });
}

Qb2LidarRos::~Qb2LidarRos() {
  shutdownThreads();

  worker_thread_pool_.stop();
  worker_thread_pool_.join();
}

void Qb2LidarRos::shutdownThreads() {
  /// Stop all streams to end the communication with Qb2
  point_cloud_reader_->stop();
  scan_pattern_watcher_->stop();
  driver_status_.disconnectPointCloud();
  {
    std::lock_guard<std::mutex> guard(is_running_mutex_);
    is_running_ = false;
  }
  is_running_condition_variable_.notify_all();
}

bool Qb2LidarRos::isRunning() const { return is_running_; }

const Qb2Info& Qb2LidarRos::getQb2Info() const { return qb2_; }

std::pair<double, double> Qb2LidarRos::expectedFrequencyRange(float frame_rate) {
  if (frame_rate > 0) {
    return {frame_rate, frame_rate};
  }
  return {0.0, std::numeric_limits<double>::infinity()};
}

Qb2LidarRos::PointCloudChecks Qb2LidarRos::pointCloudChecks(const Snapshot& snapshot) {
  if (snapshot.mode == false) {
    return {true, true};
  }
  if (snapshot.frame_rate > 0) {
    return {true, false};
  }
  return {false, false};
}

void Qb2LidarRos::expectFrameRate(float frame_rate) { expected_frame_rate_ = frame_rate; }

void Qb2LidarRos::applyExpectedFrameRate() {
  std::tie(min_frequency_, max_frequency_) = expectedFrequencyRange(expected_frame_rate_);
}

std::optional<Qb2Frame> Qb2LidarRos::readFrame() {
  std::optional<Qb2Frame> frame;
  auto request_api_timestamp = std::chrono::high_resolution_clock::now();
  CommunicationState communication_state = CommunicationState::NOT_DEFINED;
  std::tie(communication_state, frame) = point_cloud_reader_->readFrame();
  auto received_api_timestamp = std::chrono::high_resolution_clock::now();

  uint64_t frame_id = frame.has_value() ? frame.value().id() : 0;
  driver_status_.updateRuntimeStatus(frame_id, communication_state, request_api_timestamp, received_api_timestamp);

  if (qb2::hasQb2CommunicationFailed(communication_state) == true) {
    disconnectPointCloud();
    interruptableSleep(base::GRPC_DEFAULT_CONNECTION_TIMEOUT);
  }
  return frame;
}

void Qb2LidarRos::publishFrame(const Qb2Frame& frame, rclcpp::Time timestamp) {
  auto point_cloud = convertToPointCloudMsg(frame, qb2_, timestamp);
  if (point_cloud_timestamp_status_ != nullptr) {
    point_cloud_timestamp_status_->tick(rclcpp::Time(point_cloud->header.stamp));
  }
  if (point_cloud_frequency_status_ != nullptr) {
    point_cloud_frequency_status_->tick();
  }
  point_cloud_publisher_->publish(std::move(point_cloud));

  driver_status_.onPublishingFrame();
}

void Qb2LidarRos::disconnectPointCloud() {
  /// HINT: the cancel call is needed to interrupt the stream and tell the server that we are closing it
  point_cloud_reader_->cancel();
  driver_status_.disconnectPointCloud();
}

void Qb2LidarRos::checkForHangingStreams() {
  while (is_running_ == true) {
    if (driver_status_.isFrameTooOld() == true) {
      RCLCPP_WARN_STREAM(node_->get_logger(),
                         "Last frame from Qb2: " << qb2_.hostName() << " is too old, disconnecting!");
      disconnectPointCloud();
      scan_pattern_watcher_->cancel();
    }
    interruptableSleep(base::GRPC_DEFAULT_CONNECTION_TIMEOUT);
  }
}

void Qb2LidarRos::watchScanPattern() {
  while (is_running_ == true) {
    std::optional<Qb2ScanPattern> scan_pattern;
    CommunicationState communication_state = CommunicationState::NOT_DEFINED;
    std::tie(communication_state, scan_pattern) = scan_pattern_watcher_->watchScanPattern();

    driver_status_.updateScanPattern(scan_pattern, communication_state);

    /// HINT: a failed watch only affects the watch, the point cloud keeps streaming
    if (qb2::hasQb2CommunicationFailed(communication_state) == false) {
      const float target_frame_rate = driver_status_.getTargetFrameRate();
      expectFrameRate(target_frame_rate);
      RCLCPP_INFO_STREAM(node_->get_logger(), "Scan Pattern changed!");
      RCLCPP_INFO_STREAM(node_->get_logger(), "Target frame rate: " << target_frame_rate);
    } else if (communication_state == CommunicationState::FAIL_REFUSED) {
      interruptableSleep(refused_watch_retry_interval_);
    } else {
      interruptableSleep(base::GRPC_DEFAULT_CONNECTION_TIMEOUT);
    }
  }
}

void Qb2LidarRos::interruptableSleep(std::chrono::seconds duration) {
  std::unique_lock<std::mutex> lock(is_running_mutex_);
  if (is_running_ == true) {
    is_running_condition_variable_.wait_for(lock, duration);
  }
}

}  // namespace ros_interop
}  // namespace blickfeld
