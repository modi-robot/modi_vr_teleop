#include "robot/robot_types.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace modi_vr_teleop {
void GripperConfig::Validate() const {
  if (!(frequency_hz >= 10. && frequency_hz <= 200.))
    throw std::invalid_argument(
        "robot.gripper.frequency_hz 须在 10~200 Hz 之间");
  if (mode != "position" && mode != "force")
    throw std::invalid_argument("robot.gripper.mode 仅支持 position 或 force");
  if (min_opening < 1 || min_opening >= max_opening || max_opening > 100)
    throw std::invalid_argument("夹爪开度须满足 1 ≤ 最小开度 < 最大开度 ≤ 100");
  if ((position_speed || position_force) &&
      (position_speed < 1 || position_speed > 100 || position_force < 100 ||
       position_force > 1000))
    throw std::invalid_argument(
        "开度模式速度 1~100 和力度 100~1000 须成对设置或均为 0");
  if (catch_speed < 1 || catch_speed > 100 || release_speed < 1 ||
      release_speed > 100 || force_gf < 50 || force_gf > 1000)
    throw std::invalid_argument(
        "夹取和张开速度须为 1~100，夹取力须为 50~1000 gf");
  if (!(release_threshold >= 0. && release_threshold < press_threshold &&
        press_threshold >= .01 && press_threshold <= 1.))
    throw std::invalid_argument(
        "扳机须满足 0 ≤ 松开阈值 < 按下阈值 ≤ 1，按下阈值至少为 0.01");
}

void RobotDescription::BindArms(
    const std::vector<std::string>& names, const std::vector<std::string>& tips,
    const std::vector<std::string>& owners, const std::vector<double>& lower,
    const std::vector<double>& upper,
    const std::vector<std::vector<double>>& home_deg) {
  if (names.empty() || names.size() > 2 || tips.size() != names.size() ||
      owners.size() != joints.size() || lower.size() != joints.size() ||
      upper.size() != joints.size())
    throw std::invalid_argument("机械臂、末端、关节和限位维度不匹配");
  const auto& joint_names = joints;
  for (const auto* labels : {&names, &tips, &joint_names}) {
    const std::set<std::string> unique(labels->begin(), labels->end());
    if (unique.size() != labels->size() || unique.count(""))
      throw std::invalid_argument("SDK 模型存在空名称或重复名称");
  }
  std::vector<ArmDescription> layout(names.size());
  for (std::size_t j = 0; j < joints.size(); ++j) {
    const auto it = std::find(names.begin(), names.end(), owners[j]);
    if (it == names.end() || !std::isfinite(lower[j]) ||
        !std::isfinite(upper[j]) || lower[j] > upper[j])
      throw std::invalid_argument("关节归属或位置限位无效 " + joints[j]);
    layout[it - names.begin()].joint_indices.push_back(j);
  }
  for (std::size_t i = 0; i < names.size(); ++i) {
    auto& arm = layout[i];
    if (arm.joint_indices.empty())
      throw std::invalid_argument("机械臂缺少关节 " + names[i]);
    const std::size_t side = names.size() == 1 ? 1 : i;
    arm.name = names[i];
    arm.end_effector = tips[i];
    arm.hand = side ? "right" : "left";
    if (side >= home_deg.size() ||
        home_deg[side].size() != arm.joint_indices.size())
      continue;
    for (std::size_t k = 0; k < arm.joint_indices.size(); ++k) {
      const auto j = arm.joint_indices[k];
      const double angle = home_deg[side][k] * std::acos(-1.) / 180.;
      if (!std::isfinite(angle) || angle < lower[j] || angle > upper[j]) {
        arm.home.clear();
        break;
      }
      arm.home.push_back(angle);
    }
  }
  arms.swap(layout);
}
}  // namespace modi_vr_teleop
