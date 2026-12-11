// Copyright 2026 RoboMaster-OSS contributors
// Licensed under the Apache License, Version 2.0.
#ifndef RMOSS_GZ_PLUGINS_PLANAR_INTEGRAL_HH_
#define RMOSS_GZ_PLUGINS_PLANAR_INTEGRAL_HH_

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace rmoss_gazebo
{
// Force-valued integral correction, with world-frame memory. The production
// proportional controller and its original force limits remain unchanged.
class PlanarIntegral
{
public:
  using Pair = std::array<double, 2>;
  struct Config
  {
    Pair gain{{0., 0.}};  // N / ((m/s) s); zero preserves the legacy P controller
    Pair integralLimit{{45., 55.}};  // N in current chassis axes
    Pair forceLimit{{100., 200.}};  // existing total force limits, N
    double stopEpsilon{1e-3};
    double maximumStep{.25};
  };

  PlanarIntegral() = default;
  explicit PlanarIntegral(const Config &_config) : config(_config)
  {
    for (unsigned i = 0; i < 2; ++i)
    {
      if (!std::isfinite(config.gain[i]) || config.gain[i] < 0. ||
          !std::isfinite(config.integralLimit[i]) || config.integralLimit[i] < 0. ||
          !std::isfinite(config.forceLimit[i]) || config.forceLimit[i] <= 0.)
        throw std::invalid_argument("invalid planar integral gain or force limit");
    }
    if (!std::isfinite(config.stopEpsilon) || config.stopEpsilon < 0. ||
        !std::isfinite(config.maximumStep) || config.maximumStep <= 0.)
      throw std::invalid_argument("invalid planar integral timing/stop limit");
  }

  void Reset()
  {
    integralWorld = {{0., 0.}};
    previousTargetWorld = {{0., 0.}};
    previousTarget = false;
    clockInitialized = false;
  }

  // Inputs and the returned total force are chassis-fixed. The memory is not:
  // rebasing it prevents a rotating chassis from rotating an old compensation
  // force into an unintended world direction.
  Pair Step(const Pair &_target, const Pair &_measured, const Pair &_proportional,
            double _yaw, double _dt, double _time, bool _paused = false)
  {
    if (!Finite(_target) || !Finite(_measured) || !Finite(_proportional) ||
        !std::isfinite(_yaw) || !std::isfinite(_dt) || !std::isfinite(_time))
    {
      Reset();
      return {{0., 0.}};
    }
    const bool clockJump = clockInitialized &&
      (_time < lastTime || _time-lastTime > config.maximumStep);
    if (_paused || _dt <= 0. || _dt > config.maximumStep || clockJump)
    {
      Reset();
      lastTime = _time;
      clockInitialized = true;
      return _paused ? Pair{{0., 0.}} : Limit(_proportional);
    }
    clockInitialized = true;
    lastTime = _time;
    Pair integral = Rotate(integralWorld, -_yaw);
    const Pair oldTarget = Rotate(previousTargetWorld, -_yaw);
    Pair force;
    for (unsigned i = 0; i < 2; ++i)
    {
      // Do not carry a learned rolling force into a stopped or reversed axis.
      if (std::abs(_target[i]) <= config.stopEpsilon || config.gain[i] == 0. ||
          (previousTarget && oldTarget[i]*_target[i] < 0.))
        integral[i] = 0.;
      // A slowing setpoint must release the compensation learned at the old
      // speed; otherwise it can keep pushing after the planner starts braking.
      if (previousTarget && oldTarget[i]*_target[i] > 0. &&
          std::abs(_target[i])+config.stopEpsilon < std::abs(oldTarget[i]))
        integral[i] *= std::abs(_target[i]/oldTarget[i]);
      integral[i] = Clamp(integral[i], config.integralLimit[i]);
      if (std::abs(_target[i]) > config.stopEpsilon && config.gain[i] > 0.)
      {
        const double error = _target[i]-_measured[i];
        const double candidate = Clamp(integral[i]+config.gain[i]*error*_dt,
                                       config.integralLimit[i]);
        const double total = _proportional[i]+candidate;
        // Conditional integration: a saturated actuator must not wind up a
        // hidden force. Integration back towards the available range is valid.
        if (!((total > config.forceLimit[i] && error > 0.) ||
              (total < -config.forceLimit[i] && error < 0.)))
          integral[i] = candidate;
      }
      force[i] = Clamp(_proportional[i]+integral[i], config.forceLimit[i]);
    }
    integralWorld = Rotate(integral, _yaw);
    previousTargetWorld = Rotate(_target, _yaw);
    previousTarget = true;
    if (std::hypot(_target[0], _target[1]) <= config.stopEpsilon)
    {
      integralWorld = {{0., 0.}};
      previousTarget = false;
    }
    return force;
  }

  Pair IntegralWorld() const { return integralWorld; }

private:
  static bool Finite(const Pair &_v)
  { return std::isfinite(_v[0]) && std::isfinite(_v[1]); }
  static double Clamp(double _value, double _limit)
  { return std::max(-_limit, std::min(_limit, _value)); }
  static Pair Rotate(const Pair &_v, double _yaw)
  {
    const double c = std::cos(_yaw), s = std::sin(_yaw);
    return {{c*_v[0]-s*_v[1], s*_v[0]+c*_v[1]}};
  }
  Pair Limit(const Pair &_force) const
  { return {{Clamp(_force[0],config.forceLimit[0]), Clamp(_force[1],config.forceLimit[1])}}; }

  Config config;
  Pair integralWorld{{0., 0.}};
  Pair previousTargetWorld{{0., 0.}};
  bool previousTarget{false};
  bool clockInitialized{false};
  double lastTime{0.};
};
}  // namespace rmoss_gazebo
#endif
