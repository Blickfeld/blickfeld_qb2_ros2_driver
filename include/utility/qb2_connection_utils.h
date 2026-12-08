/**
 * @file
 * @copyright Copyright (C) 2024, Blickfeld GmbH
 */

#pragma once

#include "qb2_ros2_type.h"

#include <blickfeld/base/grpc_defs.h>

#include <grpcpp/client_context.h>
#include <grpcpp/create_channel.h>
#include <rclcpp/rclcpp.hpp>

#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

namespace blickfeld {
namespace ros_interop {
namespace qb2 {

/**
 * @brief Establishes a grpc channel to a unix socket
 * NOTE: The method throws a runtime error if the connection cannot be established
 * @param[in] unix_socket_name the path to the unix socket
 * @param[in] timeout longest duration to wait for a valid connection
 * @return the established grpc channel
 */
std::shared_ptr<grpc::Channel> connectToUnixSocket(
    const std::string& unix_socket_name,
    std::chrono::duration<unsigned int> timeout = base::GRPC_DEFAULT_CONNECTION_TIMEOUT);

/**
 * @brief Checks that an application key comes with the serial number of the device
 * NOTE: The method throws an invalid argument error if the serial number is missing
 * @param host the connection details of the device
 * @param logger ROS2 logger to log the error
 */
void validateAuthenticationParameters(const Host& host, const rclcpp::Logger& logger);

/// A list parameter of the snapshot driver which holds one entry per Qb2
struct ParameterList {
  std::string name;
  size_t size;
  bool may_be_empty = false;
};

/**
 * @brief Checks that each list has one entry per Qb2, as many as the first list; lists that may be empty may also
 * have no entry at all
 * NOTE: The method throws an invalid argument error if a size does not match
 * @param lists the list parameters, the first one names the Qb2s
 * @param logger ROS2 logger to log the error
 */
void validateParameterListSizes(const std::vector<ParameterList>& lists, const rclcpp::Logger& logger);

/**
 * @brief Attempts to create a new grpc channel
 *
 * @param qb2 Qb2Info object containing the info regarding the device
 * @param connection_target The target that we want to connect to in case of unix socket we can connect to system or
 * core_processing
 * @param logger ROS2 logger to log the state of the function
 * @return Qb2ChannelPtr if connection was successful it will return the grpc channel otherwise a nullptr
 */
Qb2ChannelPtr connect(const Qb2Info& qb2, const ConnectionTarget& connection_target, const rclcpp::Logger& logger);

/**
 * @brief Sets the qb2_channel pointer to nullptr
 *
 * @param qb2_channel The gRPC channel connection to Qb2
 * @param qb2 Qb2Info object containing the info regarding the device
 * @param logger ROS2 logger to log the state of the function
 */
void disconnect(Qb2ChannelPtr& qb2_channel, const Qb2Info& qb2, const rclcpp::Logger& logger);

/**
 * @brief Checks the status of the gRPC connection channel to Qb2
 *
 * @param qb2_channel The gRPC connection channel
 * @return true
 * @return false
 */
bool isConnected(const Qb2ChannelPtr& qb2_channel);

/**
 * @brief Check if there is a failure with communication with Qb2
 *
 * @return true
 * @return false
 */
bool hasQb2CommunicationFailed(CommunicationState communication_state);

/**
 * @brief The gRPC client context of the running call, which another thread can cancel. Once stopped, no new call can
 * be started with it.
 */
class CancellableContext {
 public:
  /**
   * @brief Replaces the context with a new one for the next call
   *
   * @return the new context, or nullptr once stopped
   */
  grpc::ClientContext* renew();

  /**
   * @brief Releases the context after its call has ended
   */
  void reset();

  /**
   * @brief Cancels the running call, a new call can be started afterwards
   */
  void cancel();

  /**
   * @brief Cancels the running call and refuses every new one
   */
  void stop();

  /**
   * @brief Whether stop was called, e.g. to tell a failure from a shutdown
   */
  bool isStopped();

 private:
  std::mutex mutex_;
  std::unique_ptr<grpc::ClientContext> context_;
  bool stopped_ = false;
};

}  // namespace qb2
}  // namespace ros_interop
}  // namespace blickfeld
