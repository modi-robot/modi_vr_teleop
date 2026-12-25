#pragma once
#include <array>
#include <string>

#include "robot/robot_types.hpp"
#include "ros2_access.hpp"

namespace modi_vr_teleop {

// One immutable layout per session. Arm indices are dense. Wire slots always
// represent hands (left=0, right=1), even when the robot has only one arm.
struct RobotProfile {
  struct Gripper {
    std::string action;
    double open{}, closed{};
    double position(double opening) const {
      return open + (closed - open) * (1. - opening / 100.);
    }
  };
  std::string frame, hardware, manager, target, state;
  double frequency{};
  RobotDescription model;
  std::array<std::size_t, 2> slots{};
  std::array<Gripper, 2> grippers{};

  static RobotProfile Load(const std::string& location,
                           const Ros2Access& access, bool grippers);
  template <typename Components>
  bool matches(const Components& hw) const {
    return hw.size() == 1 && hw.front().state.label == "active" &&
           hw.front().name == hardware;
  }
};
}  // namespace modi_vr_teleop
