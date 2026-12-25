#pragma once

#include <array>
#include <control_msgs/action/gripper_command.hpp>
#include <controller_manager_msgs/srv/list_hardware_components.hpp>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <string>
#include <vr_teleop_msgs/msg/state.hpp>
#include <vr_teleop_msgs/msg/recovery_status.hpp>
#include <vr_teleop_msgs/msg/target.hpp>

#include "control/stream_timing.hpp"
#include "robot/robot_interface.hpp"
#include "robot_profile.hpp"

namespace modi_vr_teleop {

// The ROS node owns this driver. Only the control worker publishes motion,
// while the node's executor supplies the most recent measured snapshot.
class Ros2ControlRobot final : public RobotInterface {
 public:
  explicit Ros2ControlRobot(rclcpp::Node& node) : node_(node) {}
  bool Initialize(const RobotConfig& config) override;
  void Shutdown() override;
  const RobotDescription& GetDescription() const override { return model_; }
  int ReadState(RobotState& state) override;
  void SetClientTimeMs(double ms) override { next_client_time_ms_ = ms; }
  int ServoLine(const CartesianTarget& target, const double& period,
                const std::chrono::steady_clock::time_point& expires,
                const ArmSelection& reanchor,
                const ArmSelection& active) override;
  int MoveHome(const ArmSelection&) override;
  int RefreshHome(std::chrono::steady_clock::time_point input) override;
  int StopMotion() override;
  int SetGripper(const GripperCommand& command) override;
  int StopGripper(const std::string& name) override;

 private:
  using Clock = std::chrono::steady_clock;
  using State = vr_teleop_msgs::msg::State;
  using Target = vr_teleop_msgs::msg::Target;
  rclcpp::Node& node_;
  Ros2Access access_;
  // Bounded mapping for split control. Never set either OS clock.
  int64_t offset_ns_ = 0, epoch_ns_ = 0, drift_ppb_ = 0;
  int64_t time_limit_ns_ = 0;
  struct LiveClock {
    int64_t epoch_ns{}, monotonic_ns{}, offset_ns{}, uncertainty_ns{};
    bool Valid(int64_t wall_ns) const;
  };
  std::string clock_file_;
  mutable std::mutex clock_mutex_;
  LiveClock live_clock_;
  rclcpp::TimerBase::SharedPtr clock_timer_;
  bool RefreshClock();
  bool RemoteTime(bool publishing, rclcpp::Time& value) const;
  RobotProfile profile_;
  const RobotDescription& model_ = profile_.model;
  std::array<bool, 2> seen_tracking_{}, commanded_{};
  // Optional local recording. The control worker and executor own separate buffers.
  struct Session;
  std::shared_ptr<Session> session_;
  void Publish(Target& target);
  rclcpp::Publisher<Target>::SharedPtr publisher_;
  rclcpp::Subscription<State>::SharedPtr subscriber_;
  std::mutex mutex_;
  State::ConstSharedPtr latest_;
  using Recovery = vr_teleop_msgs::msg::RecoveryStatus;
  rclcpp::Subscription<Recovery>::SharedPtr recovery_subscription_;
  Recovery::ConstSharedPtr recovery_;
  int64_t anchor_ns_{}, last_target_ns_{}, stop_ns_{};
  Clock::time_point received_{};
  std::chrono::milliseconds input_timeout_{100};
  std::chrono::milliseconds feedback_timeout_{50};
  StreamTiming timing_;
  uint64_t samples_{};
  double input_age_ms_{-1.};
  double next_client_time_ms_{0.};
  // Diagnostic only. Never extend an input's lifetime from a client clock.
  struct InputTiming {
    Clock::time_point input{}, peak_stamp{};
    double client_ms{}, peak_ms{}, xr_ms{-1.}, age_ms{};
  };
  std::array<InputTiming, 2> gaps_{};
  bool sending_{false};
  Target home_request_{};
  Clock::time_point last_home_input_{};

  using ListHardware = controller_manager_msgs::srv::ListHardwareComponents;
  using Grip = control_msgs::action::GripperCommand;
  using Handle = rclcpp_action::ClientGoalHandle<Grip>;
  // The worker only replaces the newest input under mutex_. All action
  // state and hardware checks belong to the node's serial callback group.
  struct Input {
    double position{};
    Clock::time_point expires{};
    uint64_t generation{};
  };
  struct Endpoint {
    rclcpp_action::Client<Grip>::SharedPtr client;
    Handle::SharedPtr goal;
    bool pending{false}, cancelling{false};
    double position{-1.};
    uint64_t generation{};
    Clock::time_point next{};
  };
  std::array<Input, 2> inputs_{};
  std::array<Endpoint, 2> endpoints_{};
  GripperConfig grip_;
  rclcpp::Client<ListHardware>::SharedPtr manager_;
  rclcpp::TimerBase::SharedPtr check_timer_, grip_timer_;
  // Only the executor updates this lease. The control worker reads it under
  // mutex_.
  Clock::time_point hardware_until_{};
  void CheckHardware();
  bool MayPublish();
  void UpdateGrippers();
  void UpdateEndpoint(Endpoint& endpoint, const Input& input);
};
}  // namespace modi_vr_teleop
