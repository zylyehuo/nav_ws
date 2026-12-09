#pragma once
#include <cmath>
#include <rclcpp/time.hpp>
namespace ct_lio {
inline double stampSeconds(const builtin_interfaces::msg::Time &stamp) {
    // Convert seconds and nanoseconds separately to preserve numerical precision.
    return static_cast<double>(stamp.sec) + 1e-9 * static_cast<double>(stamp.nanosec);
}
inline builtin_interfaces::msg::Time stampFromSeconds(double seconds) {
    // Round the fractional part separately to avoid losing epoch precision.
    const auto sec = static_cast<int64_t>(std::floor(seconds));
    const auto nsec = static_cast<int64_t>(std::llround((seconds - sec) * 1e9));
    return rclcpp::Time(sec * 1000000000LL + nsec);
}
}
