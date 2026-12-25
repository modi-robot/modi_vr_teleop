#include "control/one_euro_pose_filter.hpp"

#include <cmath>

namespace modi_vr_teleop {
void OneEuroPoseFilter::Reset(
    const Eigen::Isometry3d& pose,
    const std::chrono::steady_clock::time_point& stamp) {
  raw_ = pose;
  filtered_ = pose;
  velocity_.setZero();
  angular_.setZero();
  stamp_ = stamp;
}

bool OneEuroPoseFilter::Apply(
    Eigen::Isometry3d& pose, const std::chrono::steady_clock::time_point& stamp,
    const ControlConfig& config, double sample_period_s) {
  if (stamp < stamp_ || !pose.matrix().allFinite() ||
      !std::isfinite(sample_period_s) || sample_period_s < 0.)
    return false;
  const Eigen::Vector3d step = pose.translation() - raw_.translation();
  const Eigen::AngleAxisd turn(pose.linear() * raw_.linear().transpose());
  // 连续握持期间出现大幅跳变时立即交回控制器处理，避免把跟踪重定位当作运动。
  const double pi = std::acos(-1.);
  if (step.norm() > .20 || turn.angle() > pi / 2.) return false;
  if (stamp == stamp_ && sample_period_s == 0.) {
    pose = filtered_;
    return true;
  }
  if (config.min_cutoff_hz == 0.) {
    Reset(pose, stamp);
    return true;
  }
  // 成批抵达的帧可能有相同的本机时间，滤波优先使用有效的 XR 采样间隔。
  const double dt = sample_period_s > 0.
                        ? sample_period_s
                        : std::chrono::duration<double>(stamp - stamp_).count();
  const double scale = 2. * pi * dt;
  const double alpha = 1. / (1. + 1. / (scale * config.derivative_cutoff_hz));
  velocity_ += alpha * (step / dt - velocity_);
  angular_ += alpha * (turn.axis() * (turn.angle() / dt) - angular_);
  const double linear_cutoff =
      config.min_cutoff_hz + config.position_beta * velocity_.norm();
  const double angular_cutoff =
      config.min_cutoff_hz + config.rotation_beta * angular_.norm();
  const double linear_gain = 1. / (1. + 1. / (scale * linear_cutoff));
  const double angular_gain = 1. / (1. + 1. / (scale * angular_cutoff));
  filtered_.translation() +=
      linear_gain * (pose.translation() - filtered_.translation());
  const Eigen::Quaterniond from(filtered_.linear()), to(pose.linear());
  filtered_.linear() =
      from.slerp(angular_gain, to).normalized().toRotationMatrix();
  raw_ = pose;
  pose = filtered_;
  stamp_ = stamp;
  return true;
}
}  // namespace modi_vr_teleop
