#pragma once

#include <array>
#include <cstddef>
#include <stdexcept>
#include <string_view>

namespace modi_vr_teleop {

// One immutable choice for a driver's lifetime. Missing both flags preserves
// the offline driver. Partial or malformed real configurations must fail.
struct Ros2Access {
  bool real{false};
  std::array<bool, 2> enabled{true, true};

  bool board_grippers{false};

  static Ros2Access Parse(const char *flag, const char *arm,
                          const char *clock_file, const char *pose,
                          bool gripper, const char *tools = nullptr,
                          const char *local = nullptr, const char *localhost = nullptr) {
    if (pose && std::string_view(pose) != "1")
      throw std::invalid_argument("Expected VR_TELEOP_POSE=1");
    if (!flag && !arm && !tools && !local)
      return {};
    const bool board = tools && std::string_view(tools) == "1";
    if ((tools && !board) || gripper != board ||
        (board && (!arm || std::string_view(arm) != "both")))
      throw std::invalid_argument(
          "Real grippers require explicit dual-arm board authorization");
    const bool clock_ok = local
        ? (std::string_view(local) == "1" && localhost &&
           std::string_view(localhost) == "1" && !clock_file)
        : (clock_file && clock_file[0] == '/' && clock_file[1]);
    if (!flag || std::string_view(flag) != "1" || !arm || !clock_ok || !pose)
      throw std::invalid_argument(
          "Real ROS control requires VR_TELEOP_REAL=1, VR_TELEOP_ARM, an "
          "absolute "
          "VR_TELEOP_TIME_FILE or explicit localhost mode, VR_TELEOP_POSE=1");
    const std::string_view hand(arm);
    if (hand != "left" && hand != "right" && hand != "both")
      throw std::invalid_argument("VR_TELEOP_ARM must be left, right or both");
    return {true, {hand != "right", hand != "left"}, board};
  }
};
} // namespace modi_vr_teleop
