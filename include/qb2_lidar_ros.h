/**
 * @file
 * @copyright Copyright (C) 2023, Blickfeld GmbH
 */

#pragma once

#include "qb2/point_cloud_getter.h"
#include "qb2/point_cloud_reader.h"
#include "qb2/point_cloud_streamer.h"
#include "qb2/scan_pattern_watcher.h"
#include "qb2_driver_status.h"
#include "qb2_ros2_type.h"

#include <grpcpp/client_context.h>
#include <boost/asio.hpp>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <diagnostic_updater/publisher.hpp>
#include <diagnostic_updater/update_functions.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <chrono>
#include <condition_variable>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

namespace blickfeld {
namespace ros_interop {
/**
 * @class blickfeld::ros_interop::Qb2LidarRos
 *
 * @brief Class wrapping the grpc communication with Qb2, providing functions to read and publish frames from Qb2
 */
class Qb2LidarRos {
 public:
  /**
   * @brief Constructor
   *
   * @param[in] node the driver node
   * @param[in] qb2 the Qb2Info object to contain info of the Qb2 to communicate with
   * @param[in, out]  diagnostic_updater the diagnostic updater for registering the diagnostic update function
   */
  Qb2LidarRos(rclcpp::Node::SharedPtr node, const Qb2Info& qb2, diagnostic_updater::Updater& diagnostic_updater,
              std::unique_ptr<qb2::PointCloudReader> point_cloud_reader);

  /**
   * @brief Destructor
   */
  ~Qb2LidarRos();

  /**
   * @brief Get the Qb2 info
   *
   * @return the Qb2 info that is used to communicate with
   */
  const Qb2Info& getQb2Info() const;

  /**
   * @brief Read one frame from Qb2
   *
   * @return optional frame from Qb2 if the read was successful
   */
  std::optional<Qb2Frame> readFrame();

  /**
   * @brief Publish the frame as a PointCloud2 msg
   * @param[in] frame the data from Qb2
   * @param[in] timestamp the timestamp to set in point cloud header
   */
  void publishFrame(const Qb2Frame& frame, rclcpp::Time timestamp);

  /**
   * @brief Stops all running threads and disconnects from the Qb2
   *
   */
  void shutdownThreads();

  /**
   * @brief Whether the threads run, until shutdownThreads
   */
  bool isRunning() const;

  /**
   * @brief The frequency range the point cloud is expected in: the frame rate, or any frequency while it is unknown
   *
   * @param[in] frame_rate the frame rate, zero or less if it is unknown
   * @return the minimum and maximum frequency
   */
  static std::pair<double, double> expectedFrequencyRange(float frame_rate);

  /// The checks the diagnostics run on the published point clouds
  struct PointCloudChecks {
    bool frequency = false;
    bool timestamp = false;
  };

  /**
   * @brief The checks for the mode: live point clouds get both, snapshots at a frame rate only the frequency and
   * snapshots on request none, as they arrive at no expected time
   *
   * @param[in] snapshot the snapshot mode of the Qb2
   * @return the checks to run
   */
  static PointCloudChecks pointCloudChecks(const Snapshot& snapshot);

 private:
  /**
   * @brief Set the frame rate the diagnostics expect the point cloud in, from any thread
   *
   * @param[in] frame_rate the frame rate, zero or less if it is unknown
   */
  void expectFrameRate(float frame_rate);

  /**
   * @brief Set the frequency range of the point cloud check to the expected frame rate, in the diagnostics thread
   */
  void applyExpectedFrameRate();

  /**
   * @brief Cancel the point cloud stream of Qb2, it is reopened on the next read
   *
   */
  void disconnectPointCloud();

  /**
   * @brief Check the connection to Qb2 if the last received frame is too old, cancel the point cloud stream and the
   * scan pattern watch
   *
   */
  void checkForHangingStreams();

  /**
   * @brief Function to run on a separate thread to monitor the change to the scan pattern on the Qb2
   *
   */
  void watchScanPattern();

  /**
   * @brief Sleep in case the threads are running with a conditional variable that could interrupt the sleep
   *
   * @param[in] duration the time to sleep
   */
  void interruptableSleep(std::chrono::seconds duration);

  rclcpp::Node::SharedPtr node_;

  /// Qb2 info that we want to connect to
  Qb2Info qb2_;

  /// Collection of data that represent the status of the driver
  DriverStatus driver_status_;

  std::unique_ptr<qb2::PointCloudReader> point_cloud_reader_;
  std::unique_ptr<qb2::ScanPatternWatcher> scan_pattern_watcher_;

  /// ROS publisher for point cloud
  std::shared_ptr<rclcpp::Publisher<sensor_msgs::msg::PointCloud2>> point_cloud_publisher_;
  /// Diagnostics of the published point clouds, each is nullptr if the mode does not check it
  std::unique_ptr<diagnostic_updater::FrequencyStatus> point_cloud_frequency_status_;
  std::unique_ptr<diagnostic_updater::TimeStampStatus> point_cloud_timestamp_status_;
  std::unique_ptr<diagnostic_updater::CompositeDiagnosticTask> point_cloud_status_;

  /// Threads used to watch the scan pattern and connection to Qb2
  boost::asio::thread_pool worker_thread_pool_{2};
  /// Variables for handling threads
  std::atomic<bool> is_running_{false};
  std::mutex is_running_mutex_;
  std::condition_variable is_running_condition_variable_;

  /// Retry interval for a scan pattern watch the device refused
  const std::chrono::seconds refused_watch_retry_interval_{60};

  /// Parameters for frequency monitor
  std::atomic<float> expected_frame_rate_{0.f};
  double min_frequency_ = 0.0;
  double max_frequency_ = std::numeric_limits<double>::infinity();
  const float frequency_tolerance_ = 0.1;
};

}  // namespace ros_interop
}  // namespace blickfeld
