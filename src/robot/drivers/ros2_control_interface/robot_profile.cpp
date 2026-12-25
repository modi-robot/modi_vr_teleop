#include "robot_profile.hpp"

#include <yaml-cpp/yaml.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cmath>
#include <filesystem>
#include <set>
#include <stdexcept>

namespace modi_vr_teleop {
namespace {
std::string resolve(const std::string &location) {
  if (std::filesystem::path(location).is_absolute())
    return location;
  const std::string prefix = "package://";
  const auto slash = location.find('/', prefix.size());
  if (location.compare(0, prefix.size(), prefix) ||
      slash == std::string::npos || slash == prefix.size() ||
      slash + 1 == location.size())
    throw std::invalid_argument(
        "robot.ros2.profile requires package://pkg/path or an absolute path");
  return ament_index_cpp::get_package_share_directory(
             location.substr(prefix.size(), slash - prefix.size())) +
         location.substr(slash);
}
std::string field(const YAML::Node &obj, const char *key,
                  bool absolute = false) {
  const auto value = obj[key];
  if (!value.IsScalar())
    throw std::invalid_argument(std::string("Missing profile field ") + key);
  auto name = value.as<std::string>();
  if (name.empty() || (absolute && (name.front() != '/' || name.size() < 2)) ||
      name.find_first_of(" \t\n") != std::string::npos)
    throw std::invalid_argument(std::string("Invalid profile field ") + key);
  return name;
}
} // namespace

RobotProfile RobotProfile::Load(const std::string &location,
                                const Ros2Access &access,
                                bool grippers_enabled) {
  const auto cfg = YAML::LoadFile(resolve(location));
  const char *mode = access.real ? "real" : "fake";
  const auto selected = cfg[mode];
  if (!selected.IsMap() ||
      (access.real && grippers_enabled != access.board_grippers))
    throw std::invalid_argument("Invalid or missing ROS control mode");
  RobotProfile p;
  p.frame = field(cfg, "frame");
  p.manager = field(cfg, "controller_manager", true);
  p.frequency = cfg["frequency_hz"].as<double>();
  if (!std::isfinite(p.frequency) || p.frequency <= 0.)
    throw std::invalid_argument("Invalid profile rate");
  p.hardware = field(selected, "hardware");
  p.target = field(selected, "target", true);
  p.state = field(selected, "state", true);
  std::set<std::string> topics{p.target, p.state};
  if (topics.size() != 2)
    throw std::invalid_argument("Duplicate target / state topic");
  const auto other = cfg[access.real ? "fake" : "real"];
  if (other && (field(other, "hardware") == p.hardware ||
                !topics.insert(field(other, "target", true)).second ||
                !topics.insert(field(other, "state", true)).second))
    throw std::invalid_argument(
        "Fake and real hardware and topics must be distinct");
  auto &model = p.model;
  model.model = field(cfg, "model") + "_" + mode;
  model.real_control = access.real;
  model.relative_hand_pose = true;
  model.servo_topic = model.independent_arms = true;
  model.gripper_enabled = grippers_enabled;
  const auto arms = cfg["arms"];
  if (!arms.IsSequence() || arms.size() < 1 || arms.size() > 2)
    throw std::invalid_argument("Expected one or two arms in profile");
  std::set<std::string> joints, names, tips, hands, actions;
  bool any_enabled = false;
  for (const auto &item : arms) {
    const auto i = model.arms.size();
    ArmDescription arm;
    arm.name = field(item, "name");
    arm.hand = field(item, "hand");
    arm.end_effector =
        field(item["tcp"], access.board_grippers ? "real_gripper" : mode);
    if ((arm.hand != "left" && arm.hand != "right") ||
        !hands.insert(arm.hand).second || !names.insert(arm.name).second ||
        !tips.insert(arm.end_effector).second)
      throw std::invalid_argument("Invalid hand or duplicate arm, hand or TCP");
    const auto slot = p.slots[i] = arm.hand == "right" ? 1 : 0;
    arm.input_enabled = access.enabled[slot];
    any_enabled |= arm.input_enabled;
    const auto axes = item["joints"];
    if (!axes.IsSequence() || !axes.size())
      throw std::invalid_argument("Missing joints");
    for (const auto &j : axes) {
      const auto name = j.as<std::string>();
      if (j.IsNull() || name.empty() || !joints.insert(name).second)
        throw std::invalid_argument("Empty or duplicate joint " + name);
      arm.joint_indices.push_back(model.joints.size());
      model.joints.push_back(name);
    }
    if (item["home_deg"]) {
      const auto home = item["home_deg"].as<std::vector<double>>();
      if (home.size() != axes.size())
        throw std::invalid_argument("Wrong home dimension");
      for (double q : home) {
        if (!std::isfinite(q))
          throw std::invalid_argument("Invalid home angle");
        if (arm.input_enabled)
          arm.home.push_back(q * std::acos(-1.) / 180.);
      }
    }
    if (grippers_enabled) {
      auto &g = p.grippers[i];
      const auto cfg_grip = item["gripper"];
      g.action = field(cfg_grip, "action", true);
      g.open = cfg_grip["open"].as<double>();
      g.closed = cfg_grip["closed"].as<double>();
      if (!actions.insert(g.action).second || !std::isfinite(g.open) ||
          !std::isfinite(g.closed) || g.open == g.closed)
        throw std::invalid_argument("Invalid gripper calibration");
    }
    model.arms.push_back(std::move(arm));
  }
  if (!any_enabled)
    throw std::invalid_argument("No authorized hand in ROS profile");
  return p;
}
} // namespace modi_vr_teleop
