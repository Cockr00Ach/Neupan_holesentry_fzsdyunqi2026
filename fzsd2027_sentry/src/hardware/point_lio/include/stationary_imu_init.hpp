#pragma once
#include <Eigen/Core>
#include <deque>
#include <cmath>

// A unique source-time window; no gravity/bias calibration while moving.
class StationaryImuInit {
 public:
  struct Sample { double t; Eigen::Vector3d acc, gyro; };
  std::deque<Sample> samples;
  Eigen::Vector3d mean_acc=Eigen::Vector3d::Zero(), mean_gyro=Eigen::Vector3d::Zero();
  const char *waiting_reason = "collecting continuous IMU samples";
  void clear() {
    samples.clear();
    waiting_reason = "collecting continuous IMU samples";
  }
  bool observe(double t, const Eigen::Vector3d &acc, const Eigen::Vector3d &gyro, double seconds) {
    if (!std::isfinite(t) || !acc.allFinite() || !gyro.allFinite()) { clear(); return false; }
    if (!samples.empty() && t<=samples.back().t) return false;
    if (!samples.empty() && t-samples.back().t>.05) clear();
    samples.push_back({t,acc,gyro});
    while (samples.size()>1 && t-samples[1].t>=seconds) samples.pop_front();
    if (samples.size()<100 || t-samples.front().t<seconds) return false;
    mean_acc.setZero(); mean_gyro.setZero();
    for (const auto &s:samples) { mean_acc+=s.acc; mean_gyro+=s.gyro; }
    mean_acc/=samples.size(); mean_gyro/=samples.size();
    double av=0.,gv=0.;
    for (const auto &s:samples) { av+=(s.acc-mean_acc).squaredNorm(); gv+=(s.gyro-mean_gyro).squaredNorm(); }
    // MID360 acceleration is in g, angular velocity in rad/s.
    if (!(mean_gyro.norm() < .02)) {
      waiting_reason = "angular velocity too high; hold the chassis and gimbal still";
      return false;
    }
    const double acc_norm = mean_acc.norm();
    if (!(acc_norm > .85 && acc_norm < 1.15 &&
          std::sqrt(av/samples.size()) < .03 && std::sqrt(gv/samples.size()) < .03)) {
      waiting_reason = "acceleration or vibration too high; hold the chassis and gimbal still";
      return false;
    }
    return true;
  }
};
