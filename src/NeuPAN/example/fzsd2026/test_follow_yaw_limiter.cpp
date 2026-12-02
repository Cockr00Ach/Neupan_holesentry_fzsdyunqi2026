// Standalone tests of the production limiter; no ROS/node/simulator is used.
#include "rmoss_gz_base/follow_yaw_limiter.hpp"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

using rmoss_gz_base::FollowYawLimiter;

static double tick(FollowYawLimiter & limiter, std::int64_t ns, double target)
{
  auto step = limiter.advance(ns);
  if (step.dt > 0.) {
    return limiter.apply(target, 2., 4., step.dt);
  }
  return limiter.output();
}

int main(int argc, char ** argv)
{
  assert(argc == 2);
  const std::string scenario(argv[1]);
  FollowYawLimiter limiter;
  assert(limiter.advance(0).reset_pid);
  if (scenario == "speed_and_slew") {
    double previous = 0.;
    for (std::int64_t i = 1; i <= 300; ++i) {
      const double target = i <= 100 ? 1000. : -1000.;
      const double value = tick(limiter, i * 10000000LL, target);
      assert(std::abs(value) <= 2. + 1e-12);
      assert(std::abs(value - previous) <= .04 + 1e-12);
      previous = value;
    }
    assert(std::abs(previous + 2.) < 1e-12);
  } else if (scenario == "paused_clock") {
    const double before = tick(limiter, 10000000LL, 1000.);
    assert(std::abs(before - .04) < 1e-12);
    for (int i = 0; i < 10000; ++i) {
      auto step = limiter.advance(10000000LL);
      assert(step.dt == 0. && !step.reset_pid);
      assert(limiter.output() == before);
    }
    assert(std::abs(tick(limiter, 20000000LL, 1000.) - .08) < 1e-12);
  } else if (scenario == "clock_jumps") {
    tick(limiter, 10000000LL, 1000.);
    auto step = limiter.advance(1000000000LL);
    assert(step.reset_pid && step.dt == 0. && limiter.output() == 0.);
    assert(std::abs(tick(limiter, 1010000000LL, 1000.) - .04) < 1e-12);
    step = limiter.advance(0);
    assert(step.reset_pid && step.dt == 0. && limiter.output() == 0.);
    assert(std::abs(tick(limiter, 10000000LL, 1000.) - .04) < 1e-12);
  } else if (scenario == "mode_reentry") {
    tick(limiter, 10000000LL, 1000.);
    limiter.reset();
    assert(limiter.output() == 0.);
    auto step = limiter.advance(1000000000LL);
    assert(step.reset_pid && step.dt == 0. && limiter.output() == 0.);
    assert(std::abs(tick(limiter, 1010000000LL, 1000.) - .04) < 1e-12);
  } else if (scenario == "invalid_pid_output") {
    tick(limiter, 10000000LL, 1000.);
    const double value = limiter.apply(std::numeric_limits<double>::quiet_NaN(), 2., 4., .01);
    assert(value == 0. && std::isfinite(value));
    assert(limiter.apply(1., 0., 4., .01) == 0.);
    assert(limiter.apply(1., 2., -1., .01) == 0.);
  } else {
    return 2;
  }
  return 0;
}
