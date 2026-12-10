// Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
#pragma once

#include <algorithm>
#include <cstdint>

namespace nav_interfaces {
// nav_core assigns increasing opaque task identities. This gate is independent
// of simulation time and of callback ordering between different ROS topics.
class TaskGate {
public:
  bool accept(std::uint64_t id) {
    if (id == 0 || id < current_ || id <= cancelled_through_)
      return false;
    current_ = id;
    return true;
  }

  bool cancel(std::uint64_t id) {
    if (id == 0)
      return false;
    cancelled_through_ = std::max(cancelled_through_, id);
    return current_ <= id;
  }

  std::uint64_t id() const {
    return current_;
  }

private:
  std::uint64_t current_{0};
  std::uint64_t cancelled_through_{0};
};
} // namespace nav_interfaces
