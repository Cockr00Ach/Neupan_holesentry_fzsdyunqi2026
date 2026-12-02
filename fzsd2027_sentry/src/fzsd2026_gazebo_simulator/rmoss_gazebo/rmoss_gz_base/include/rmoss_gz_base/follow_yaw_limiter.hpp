// Copyright 2026
// Licensed under the Apache License, Version 2.0.

#ifndef RMOSS_GZ_BASE__FOLLOW_YAW_LIMITER_HPP_
#define RMOSS_GZ_BASE__FOLLOW_YAW_LIMITER_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace rmoss_gz_base
{

// Independent of ROS/wall timers so simulation pauses and clock jumps can be
// tested against the exact limiter used by the chassis controller.
class FollowYawLimiter
{
public:
  struct Step
  {
    double dt;
    bool reset_pid;
  };

  Step advance(std::int64_t now_ns)
  {
    if (!has_stamp_) {
      has_stamp_ = true;
      stamp_ns_ = now_ns;
      output_ = 0.;
      return {0., true};
    }
    const double dt = static_cast<double>(now_ns - stamp_ns_) * 1e-9;
    stamp_ns_ = now_ns;
    // A discontinuous clock must not become an arbitrarily large slew step.
    if (dt < 0. || dt > .25) {
      output_ = 0.;
      return {0., true};
    }
    return {dt, false};
  }

  double apply(double requested, double max_speed, double max_accel, double dt)
  {
    if (!std::isfinite(requested) || !std::isfinite(max_speed) ||
      !std::isfinite(max_accel) || !std::isfinite(dt) ||
      max_speed <= 0. || max_accel <= 0. || dt < 0.)
    {
      output_ = 0.;
      return output_;
    }
    if (dt == 0.) {
      return output_;
    }
    const double target = std::max(-max_speed, std::min(max_speed, requested));
    const double step = max_accel * dt;
    output_ = std::max(output_ - step, std::min(output_ + step, target));
    output_ = std::max(-max_speed, std::min(max_speed, output_));
    return output_;
  }

  double output() const {return output_;}

  void reset()
  {
    output_ = 0.;
    has_stamp_ = false;
  }

private:
  bool has_stamp_{false};
  std::int64_t stamp_ns_{0};
  double output_{0.};
};

}  // namespace rmoss_gz_base

#endif  // RMOSS_GZ_BASE__FOLLOW_YAW_LIMITER_HPP_
