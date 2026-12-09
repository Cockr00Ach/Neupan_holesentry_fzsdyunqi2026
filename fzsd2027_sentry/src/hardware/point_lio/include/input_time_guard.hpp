#pragma once
#include <array>
#include <cmath>
#include <string>

// A discontinuous sensor timeline cannot be repaired by continuing an EKF
// with the previous acceleration. This latch never changes a pose or map zero.
class InputTimeGuard {
 public:
  bool observe(unsigned stream, double stamp, double max_gap) {
    if (!fault.empty()) return false;
    if (stream > 1 || !std::isfinite(stamp) || stamp <= 0) return false;
    const double previous = last_[stream];
    if (previous > 0 && stamp - previous > max_gap)
      fault = stream ? "imu_source_gap" : "lidar_source_gap";
    else if (previous > 0 && stamp - previous < -.001)
      fault = stream ? "imu_clock_regression" : "lidar_clock_regression";
    if (!fault.empty()) return false;
    if (stamp <= previous) return false;
    last_[stream] = stamp;
    return true;
  }
  void invalid_scan() { if (fault.empty()) fault = "invalid_lidar_point_time_span"; }
  std::string fault;
 private:
  std::array<double, 2> last_{{0., 0.}};
};
