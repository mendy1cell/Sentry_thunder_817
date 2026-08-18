// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#ifndef FAKE_VEL_TRANSFORM__TEST__EXTERNAL_TRANSFORM_PROCESS_HPP_
#define FAKE_VEL_TRANSFORM__TEST__EXTERNAL_TRANSFORM_PROCESS_HPP_

#include <chrono>
#include <csignal>
#include <string>
#include <sys/resource.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>

#include <rclcpp/rclcpp.hpp>

namespace fake_vel_transform::test {

struct ProcessMetrics {
  const std::chrono::microseconds cpu_time;
  const std::chrono::steady_clock::duration wall_time;
};

class ExternalTransformProcess {
public:
  ExternalTransformProcess() : started_at_(std::chrono::steady_clock::now()) {
    process_ = ::fork();
    if (process_ == 0) {
      ::execl(FAKE_VEL_NODE_EXECUTABLE, FAKE_VEL_NODE_EXECUTABLE, "--ros-args",
              "-p", "mode:=bench_loopback", "-p", "map_frame:=map", "-p",
              "base_frame:=base_link", "-p", "max_linear:=1.0", "-p",
              "max_angular:=2.0", "-p", "command_timeout:=0.05", "-p",
              "reference_timeout:=0.08", static_cast<char *>(nullptr));
      ::_exit(127);
    }
  }

  ~ExternalTransformProcess() {
    if (process_ > 0) {
      static_cast<void>(stop());
    }
  }

  ExternalTransformProcess(const ExternalTransformProcess &) = delete;
  ExternalTransformProcess &
  operator=(const ExternalTransformProcess &) = delete;

  bool running() const {
    int status = 0;
    return process_ > 0 && ::waitpid(process_, &status, WNOHANG) == 0;
  }

  ProcessMetrics stop() {
    ::kill(process_, SIGTERM);
    rusage usage{};
    static_cast<void>(::wait4(process_, nullptr, 0, &usage));
    process_ = -1;
    const auto user = std::chrono::seconds(usage.ru_utime.tv_sec) +
                      std::chrono::microseconds(usage.ru_utime.tv_usec);
    const auto system = std::chrono::seconds(usage.ru_stime.tv_sec) +
                        std::chrono::microseconds(usage.ru_stime.tv_usec);
    return {
        std::chrono::duration_cast<std::chrono::microseconds>(user + system),
        std::chrono::steady_clock::now() - started_at_};
  }

private:
  pid_t process_{-1};
  const std::chrono::steady_clock::time_point started_at_;
};

template <typename Predicate>
bool spin_until(rclcpp::executors::SingleThreadedExecutor &executor,
                Predicate predicate, const std::chrono::milliseconds timeout) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    if (predicate()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::microseconds(500));
  }
  return false;
}

} // namespace fake_vel_transform::test

#endif
