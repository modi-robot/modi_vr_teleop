// SPDX-License-Identifier: Apache-2.0
#ifndef MODI_VR_TELEOP_ROBOT_SERVO_LINE_TARGET_HPP_
#define MODI_VR_TELEOP_ROBOT_SERVO_LINE_TARGET_HPP_

#include <Eigen/Geometry>

namespace modi_vr_teleop {
/// SDK ServoLine 接收世界系绝对位姿。ROS 2 相对位姿话题不经过此转换。
class ServoLineTarget {
 public:
  void Reset(const Eigen::Isometry3d& measured) {
    base_ = measured;
    last_.setIdentity();
  }

  // 仅移动世界系基准。保持手柄的累计量不变，反向时第一帧就能退出边界。
  void Align(const Eigen::Isometry3d& goal) {
    base_.translation() = goal.translation() - last_.translation();
    base_.linear() = last_.linear().transpose() * goal.linear();
  }

  Eigen::Isometry3d Resolve(const Eigen::Isometry3d& relative,
                            const Eigen::Isometry3d& measured) {
    last_ = relative;
    Eigen::Isometry3d goal = Eigen::Isometry3d::Identity();
    // 增量已经沿世界轴表示。转腕绕末端自身，不能旋转基准的平移向量。
    goal.translation() = base_.translation() + relative.translation();
    goal.linear() = relative.linear() * base_.linear();

    // 沿用原 ServoLine 接口的领先保护，超出的增量不在后续帧补发。
    const Eigen::Vector3d ahead = goal.translation() - measured.translation();
    const Eigen::AngleAxisd error(goal.linear() * measured.linear().transpose());
    if (ahead.norm() > .09)
      goal.translation() = measured.translation() + .09 * ahead.normalized();
    if (error.angle() > .40)
      goal.linear() = Eigen::AngleAxisd(.40, error.axis()) * measured.linear();
    if (ahead.norm() > .09 || error.angle() > .40) Align(goal);
    return goal;
  }

 private:
  Eigen::Isometry3d base_{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d last_{Eigen::Isometry3d::Identity()};
};
}  // namespace modi_vr_teleop
#endif
