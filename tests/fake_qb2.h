/**
 * @file
 * @copyright Copyright (C) 2026, Blickfeld GmbH
 */

#pragma once

#include "qb2_ros2_type.h"

#include <grpcpp/server.h>
#include <grpcpp/server_builder.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <memory>
#include <string>
#include <thread>

namespace blickfeld {
namespace ros_interop {
namespace test {

using namespace std::chrono_literals;

/// Streams a frame every 50 ms until the client cancels, or refuses the stream with the given status
class FakePointCloud final : public core_processing::services::PointCloud::Service {
 public:
  explicit FakePointCloud(grpc::Status status) : status_(std::move(status)) {}

  grpc::Status Stream(grpc::ServerContext* context, const Qb2PointCloudStreamRequest*,
                      grpc::ServerWriter<Qb2PointCloudStreamResponse>* writer) override {
    stream_calls++;
    if (status_.ok() == false) {
      return status_;
    }
    Qb2PointCloudStreamResponse response;
    while (context->IsCancelled() == false) {
      response.mutable_frame()->set_id(++last_frame_id_);
      if (writer->Write(response) == false) {
        break;
      }
      std::this_thread::sleep_for(50ms);
    }
    return grpc::Status::OK;
  }

  std::atomic<int> stream_calls{0};

 private:
  grpc::Status status_;
  std::atomic<uint64_t> last_frame_id_{0};
};

/// Answers every scan pattern watch with the given status
class FailingScanPattern final : public system::services::ScanPattern::Service {
 public:
  explicit FailingScanPattern(grpc::Status status) : status_(std::move(status)) {}

  grpc::Status Watch(grpc::ServerContext*, const google::protobuf::Empty*,
                     grpc::ServerWriter<Qb2ScanPatternWatchResponse>*) override {
    watch_calls++;
    return status_;
  }

  std::atomic<int> watch_calls{0};

 private:
  grpc::Status status_;
};

/// A Qb2 with the point cloud and a failing scan pattern watch, reachable through the two unix sockets of a Qb2's local
/// services
class FakeQb2 {
 public:
  explicit FakeQb2(grpc::Status watch_status, grpc::Status point_cloud_status = grpc::Status::OK)
      : point_cloud(std::move(point_cloud_status)), scan_pattern(std::move(watch_status)) {
    const std::string prefix = std::filesystem::temp_directory_path() / ("qb2_test_" + std::to_string(getpid()));
    system_socket = prefix + "_system.sock";
    core_processing_socket = prefix + "_core_processing.sock";
    std::filesystem::remove(system_socket);
    std::filesystem::remove(core_processing_socket);

    grpc::ServerBuilder builder;
    builder.AddListeningPort("unix://" + system_socket, grpc::InsecureServerCredentials());
    builder.AddListeningPort("unix://" + core_processing_socket, grpc::InsecureServerCredentials());
    builder.RegisterService(&point_cloud);
    builder.RegisterService(&scan_pattern);
    server_ = builder.BuildAndStart();
  }

  ~FakeQb2() {
    server_->Shutdown(std::chrono::system_clock::now() + 1s);
    std::filesystem::remove(system_socket);
    std::filesystem::remove(core_processing_socket);
  }

  Qb2Info info() const {
    Qb2Info qb2;
    qb2.host.connection_type = ConnectionType::UNIX_SOCKET;
    qb2.host.system_socket = system_socket;
    qb2.host.core_processing_socket = core_processing_socket;
    return qb2;
  }

  FakePointCloud point_cloud;
  FailingScanPattern scan_pattern;
  std::string system_socket;
  std::string core_processing_socket;

 private:
  std::unique_ptr<grpc::Server> server_;
};

}  // namespace test
}  // namespace ros_interop
}  // namespace blickfeld
