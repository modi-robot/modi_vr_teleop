#include "mock_robot.hpp"
namespace modi_vr_teleop {
MockRobot::MockRobot(const int& count, const int& dof) {
  model.model = "mock";
  for (int i = 0; i < count; ++i) {
    const std::string side = (count == 1 || i) ? "right" : "left";
    model.arms.push_back(
        {side, side, {}, side + "_tip", std::vector<double>(dof, .25)});
    for (int j = 0; j < dof; j++) {
      model.arms.back().joint_indices.push_back(model.joints.size());
      model.joints.push_back(side + std::to_string(j));
    }
    state.poses.push_back(Eigen::Isometry3d::Identity());
    state.poses.back().translation().y() = i;
  }
  state.joints.resize(model.joints.size());
  state.velocities.resize(state.joints.size());
  state.ready = state.can_home = true;
}
bool MockRobot::Initialize(const RobotConfig&) { return true; }
void MockRobot::Shutdown() {}
const RobotDescription& MockRobot::GetDescription() const { return model; }
int MockRobot::ReadState(RobotState& out) {
  out = state;
  return feedback_error;
}
int MockRobot::ServoLine(const CartesianTarget& target, const double& period,
                         const std::chrono::steady_clock::time_point& expires,
                         const ArmSelection& reanchor, const ArmSelection& active) {
  active_arms.push_back(active);
  reanchors.push_back(reanchor);
  deadlines.push_back(expires);
  periods.push_back(period);
  goals.push_back(target);
  return follow_error;
}
int MockRobot::MoveHome(const ArmSelection& arms) {
  homes.push_back(arms);
  return 0;
}
int MockRobot::StopMotion() {
  ++stops;
  if (during_stop) during_stop();
  return stop_error;
}
int MockRobot::SetGripper(const GripperCommand& command) {
  gripper_commands.push_back(command);
  return 0;
}
int MockRobot::StopGripper(const std::string& arm_name) {
  gripper_stops.push_back(arm_name);
  return 0;
}
}  // namespace modi_vr_teleop
