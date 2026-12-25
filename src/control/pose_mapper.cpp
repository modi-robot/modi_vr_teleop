// SPDX-License-Identifier: Apache-2.0
// 改编自 vr-teleop-kit 的 core/pose_mapping.py。modi_vr_teleop
// 贡献者将增量映射移植到 C++ 和 Eigen。

#include "control/pose_mapper.hpp"

namespace modi_vr_teleop {
void PoseMapper::Engage(const ControllerSample& sample, const double& yaw,
                        const ControlConfig& config) {
  Eigen::Matrix3d base;
  base << 0, 0, -1, -1, 0, 0, 0, 1, 0;
  axes_ = base * Eigen::AngleAxisd(-yaw, Eigen::Vector3d::UnitY());
  previous_ = sample.pose;
  target_.setIdentity();
  const double scale = sample.precision ? config.precision_scale : 1.;
  translation_gain_ = config.position_scale * scale;
  rotation_gain_ = config.rotation_scale * scale;
}

Eigen::Isometry3d PoseMapper::Advance(const ControllerSample& sample) {
  target_.translation() +=
      translation_gain_ * axes_ *
      (sample.pose.translation() - previous_.translation());
  const Eigen::AngleAxisd step(sample.pose.linear() *
                               previous_.linear().transpose());
  const Eigen::AngleAxisd delta(step.angle() * rotation_gain_,
                                axes_ * step.axis());
  const Eigen::Quaterniond rotation =
      Eigen::Quaterniond(delta) * Eigen::Quaterniond(target_.linear());
  target_.linear() = rotation.normalized().toRotationMatrix();
  previous_ = sample.pose;
  return target_;
}
}  // namespace modi_vr_teleop
