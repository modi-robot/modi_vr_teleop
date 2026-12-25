#include "ros2_control_robot.hpp"

#include "communication/teleop_trace.hpp"
#include <rclcpp/serialization.hpp>

#include <algorithm>
#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <utility>

namespace modi_vr_teleop {
using namespace std::chrono_literals;
namespace {
int64_t ClockParameter(const char *name, int64_t fallback, int64_t limit) {
  const auto *s = std::getenv(name);
  if (!s)
    return fallback;
  const auto *end = s + std::strlen(s);
  int64_t v{};
  const auto parsed = std::from_chars(s, end, v);
  if (parsed.ec != std::errc{} || parsed.ptr != end || v < -limit || v > limit)
    throw std::invalid_argument(name);
  return v;
}
bool ToEigen(const geometry_msgs::msg::Pose &msg, Eigen::Isometry3d &pose) {
  const auto &q = msg.orientation;
  Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
  pose.translation() =
      Eigen::Vector3d(msg.position.x, msg.position.y, msg.position.z);
  if (!pose.translation().allFinite() ||
      !(std::abs(rotation.squaredNorm() - 1.) < 1e-4))
    return false;
  pose.linear() = rotation.normalized().toRotationMatrix();
  return true;
}

geometry_msgs::msg::Pose ToPose(const Eigen::Isometry3d &pose) {
  geometry_msgs::msg::Pose msg;
  msg.position.x = pose.translation().x();
  msg.position.y = pose.translation().y();
  msg.position.z = pose.translation().z();
  const auto q = Eigen::Quaterniond(pose.linear()).normalized();
  msg.orientation.w = q.w();
  msg.orientation.x = q.x();
  msg.orientation.y = q.y();
  msg.orientation.z = q.z();
  return msg;
}
} // namespace

// The worker publishes targets and the executor receives states. Neither
// waits for the local recorder or shares a serializer with the other.
struct Ros2ControlRobot::Session {
  TeleopTrace stream{TeleopTrace::Source::ros};
  template<class T> struct Channel {
    rclcpp::Serialization<T> codec;
    rclcpp::SerializedMessage packet{4096};

    void Write(const TeleopTrace &stream, std::uint64_t kind, const T &message) noexcept {
      try {
        codec.serialize_message(&message, &packet);
        const auto &cdr = packet.get_rcl_serialized_message();
        stream.WriteSession(kind, cdr.buffer, cdr.buffer_length);
      } catch (...) {
        stream.Missed();
      }
    }
  };
  Channel<Target> targets;
  Channel<State> states;
};

void Ros2ControlRobot::Publish(Target &target) {
  // ServoLine, stop and home all share the same wire format and recording.
  target.pose_format = Target::POSE_V1;
  // Inactive hands have no grip reference. Keep those slots at identity
  // even on home/stop packets, which carry no Cartesian targets.
  for (std::size_t i = 0; i < target.active.size(); ++i)
    if (!target.active[i])
      target.tcp[i].orientation.w = 1.;
  {
    ControlStats::Span elapsed(ControlStats::publish);
    publisher_->publish(target);
  }
  if (session_) {
    ControlStats::Span elapsed(ControlStats::record);
    session_->targets.Write(session_->stream, 3, target);
  }
}

bool Ros2ControlRobot::LiveClock::Valid(int64_t wall_ns) const {
  // Same Linux CLOCK_MONOTONIC epoch as the VM's vr_split_clock.py.
  if (epoch_ns <= 0 || monotonic_ns <= 0 || wall_ns < epoch_ns ||
      offset_ns < -10000000000LL || offset_ns > 10000000000LL ||
      uncertainty_ns < 0 || uncertainty_ns > 2000000LL)
    return false;
  const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(
                           Clock::now().time_since_epoch())
                           .count() -
                       monotonic_ns;
  const auto age = wall_ns - epoch_ns;
  if (age >= 6000000000LL || elapsed < 0 || elapsed >= 6000000000LL)
    return false;
  const auto step = std::abs(age - elapsed);
  // Allow 300 ppm relative drift. Preserve the 4 ms conservative margin
  // even when a probe is delayed or the probe process stops entirely.
  return step <= 1000000LL &&
         uncertainty_ns + (age * 300 + 999999) / 1000000 + step < 4000000LL;
}

bool Ros2ControlRobot::RefreshClock() {
  // File I/O belongs only to initialization and the ROS wall timer.
  std::ifstream file(clock_file_);
  std::string version;
  LiveClock next;
  char extra{};
  const bool ok = (file >> version >> next.epoch_ns >> next.monotonic_ns >>
                   next.offset_ns >> next.uncertainty_ns) &&
                  version == "v1" && !(file >> extra) && file.eof() &&
                  next.Valid(node_.now().nanoseconds());
  {
    std::lock_guard<std::mutex> lock(clock_mutex_);
    live_clock_ = ok ? next : LiveClock{};
  }
  if (!ok)
    RCLCPP_WARN_THROTTLE(
        node_.get_logger(), *node_.get_clock(), 5000, "%s",
        access_.real ? "Split Real clock invalid or expired. VR inhibited."
                     : "Split Fake clock invalid or expired. VR inhibited.");
  return ok;
}

bool Ros2ControlRobot::RemoteTime(bool publishing, rclcpp::Time &value) const {
  int64_t correction;
  if (!clock_file_.empty()) {
    LiveClock sample;
    {
      std::lock_guard<std::mutex> lock(clock_mutex_);
      sample = live_clock_;
    }
    if (!sample.Valid(value.nanoseconds()))
      return false;
    correction = sample.offset_ns;
  } else {
    if (!epoch_ns_)
      return true;
    const auto elapsed = value.nanoseconds() - epoch_ns_;
    if (elapsed < 0 || elapsed >= time_limit_ns_)
      return false;
    correction = offset_ns_ + elapsed * drift_ppb_ / 1000000000LL;
  }
  // Bound the two directions independently. Send a slightly older command
  // and treat incoming feedback as slightly older, never re-stamp on receipt.
  value = value + rclcpp::Duration::from_nanoseconds(
                      correction + (publishing ? -4000000LL : 4000000LL));
  return true;
}

bool Ros2ControlRobot::Initialize(const RobotConfig &config) {
  const auto *path = std::getenv("VR_TELEOP_TIME_FILE");
  access_ = Ros2Access::Parse(
      std::getenv("VR_TELEOP_REAL"), std::getenv("VR_TELEOP_ARM"), path,
      std::getenv("VR_TELEOP_POSE"), config.enable_gripper,
      std::getenv("VR_TELEOP_GRIPPERS"), std::getenv("VR_TELEOP_LOCAL"),
      std::getenv("ROS_LOCALHOST_ONLY"));
  if (std::getenv("VR_TELEOP_LOCAL") &&
      (std::getenv("VR_TELEOP_TIME_OFFSET_NS") || std::getenv("VR_TELEOP_TIME_EPOCH_NS") ||
       std::getenv("VR_TELEOP_TIME_DRIFT_PPB") || std::getenv("VR_TELEOP_TIME_LIMIT_S")))
    throw std::invalid_argument("Standalone mode cannot use remote clock offsets");
  profile_ = RobotProfile::Load(config.profile, access_, config.enable_gripper);
  if (path) {
    if (path[0] != '/' || std::getenv("VR_TELEOP_TIME_OFFSET_NS") ||
        std::getenv("VR_TELEOP_TIME_EPOCH_NS") ||
        std::getenv("VR_TELEOP_TIME_DRIFT_PPB") ||
        std::getenv("VR_TELEOP_TIME_LIMIT_S"))
      throw std::invalid_argument(
          access_.real ? "Expected one absolute split Real clock file"
                       : "Expected one absolute split Fake clock file");
    clock_file_ = path;
    if (!RefreshClock())
      throw std::invalid_argument(
          access_.real ? "Missing or expired split Real clock calibration"
                       : "Missing or expired split Fake clock calibration");
    clock_timer_ = node_.create_wall_timer(200ms, [this] { RefreshClock(); });
    RCLCPP_INFO(node_.get_logger(), "%s (6 s maximum age)",
                access_.real ? "Split Real clock mapping active"
                             : "Split Fake clock mapping active");
  } else if (std::getenv("VR_TELEOP_TIME_OFFSET_NS")) {
    offset_ns_ = ClockParameter("VR_TELEOP_TIME_OFFSET_NS", 0, 10000000000LL);
    epoch_ns_ = ClockParameter("VR_TELEOP_TIME_EPOCH_NS", 0, INT64_MAX);
    drift_ppb_ = ClockParameter("VR_TELEOP_TIME_DRIFT_PPB", 0, 1000000);
    time_limit_ns_ =
        ClockParameter("VR_TELEOP_TIME_LIMIT_S", 75, 75) * 1000000000LL;
    auto stamp = node_.now();
    if (epoch_ns_ <= 0 || !RemoteTime(true, stamp))
      throw std::invalid_argument(
          "Missing or expired remote Fake clock calibration");
    RCLCPP_INFO(node_.get_logger(),
                "Remote Fake clock mapping active (%.0f s maximum)",
                time_limit_ns_ / 1e9);
  }
  if (config.frequency_hz != profile_.frequency ||
      config.feedback_timeout_ms <= 0 || config.feedback_timeout_ms > 100 ||
      config.input_timeout_ms <= 0)
    throw std::invalid_argument(
        "ROS 控制频率须与型号文件一致，反馈超时须为 1~100 ms");
  if (config.enable_gripper) {
    grip_ = config.gripper;
    grip_.Validate();
    if (grip_.mode != "position" || grip_.position_speed ||
        grip_.position_force)
      throw std::invalid_argument("ROS 夹爪仅支持位置目标");
    if (access_.board_grippers && grip_.frequency_hz != 20.)
      throw std::invalid_argument("Board gripper endpoints require 20 Hz");
    if (!access_.board_grippers) {
      for (std::size_t i = 0; i < model_.arms.size(); ++i) {
        endpoints_[i].client = rclcpp_action::create_client<Grip>(
            &node_, profile_.grippers[i].action);
        if (node_.get_node_topics_interface()->resolve_topic_name(
                profile_.grippers[i].action) != profile_.grippers[i].action)
          throw std::invalid_argument("Gripper action remapping is forbidden");
      }
      grip_timer_ = node_.create_wall_timer(5ms, [this] { UpdateGrippers(); });
    }
  }
  if (access_.real || model_.gripper_enabled) {
    manager_ = node_.create_client<ListHardware>(profile_.manager +
                                                 "/list_hardware_components");
    if (manager_->get_service_name() !=
        profile_.manager + "/list_hardware_components")
      throw std::invalid_argument("Controller manager remapping is forbidden");
    // The executor starts after Initialize. Never synchronously wait for a
    // service from the control worker or while creating the ROS node.
    check_timer_ = node_.create_wall_timer(access_.real ? 100ms : 250ms,
                                           [this] { CheckHardware(); });
  }
  input_timeout_ = std::chrono::milliseconds(config.input_timeout_ms);
  feedback_timeout_ = std::chrono::milliseconds(config.feedback_timeout_ms);
  if (std::getenv("VR_TELEOP_SESSION_SOCKET")) {
    try {
      auto session = std::make_shared<Session>();
      if (session->stream.enabled()) session_ = std::move(session);
    } catch (...) {
      // Recording is optional. Its setup must not block robot initialization.
    }
  }
  publisher_ = node_.create_publisher<Target>(
      profile_.target, rclcpp::QoS(1).reliable().durability_volatile());
  recovery_subscription_ = node_.create_subscription<Recovery>(
      profile_.state + "/recovery", rclcpp::QoS(1).best_effort().durability_volatile(),
      [this](Recovery::ConstSharedPtr event) {
        std::lock_guard<std::mutex> lock(mutex_);
        recovery_ = std::move(event);
      });
  if (recovery_subscription_->get_topic_name() != profile_.state + "/recovery")
    throw std::invalid_argument("Recovery topic remapping is forbidden");
  subscriber_ = node_.create_subscription<State>(
      profile_.state, rclcpp::QoS(1).best_effort().durability_volatile(),
      [this](State::ConstSharedPtr msg) {
        {
          std::lock_guard<std::mutex> lock(mutex_);
          latest_ = msg;
          received_ = Clock::now();
        }
        if (session_) session_->states.Write(session_->stream, 4, *msg);
      });
  // A stale launch remap cannot turn a Fake session into a real publisher.
  const std::string_view target = publisher_->get_topic_name();
  const std::string_view state = subscriber_->get_topic_name();
  if (target != profile_.target || state != profile_.state)
    throw std::invalid_argument("ROS control topic remapping is forbidden");
  if (access_.real)
    RCLCPP_WARN(node_.get_logger(),
                "%s 真机模式，允许 %s。摇杆请求回位，再按或侧握取消。%s",
                model_.model.c_str(), std::getenv("VR_TELEOP_ARM"),
                access_.board_grippers ? "侧握时扳机控制同侧夹爪。"
                                       : "夹爪已禁用。");
  else
    RCLCPP_INFO(node_.get_logger(), "%s 等待模拟控制器反馈",
                model_.model.c_str());
  return true;
}

int Ros2ControlRobot::ReadState(RobotState &state) {
  ControlStats::Span elapsed(ControlStats::feedback);
  State::ConstSharedPtr msg;
  Recovery::ConstSharedPtr event;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (access_.real && Clock::now() >= hardware_until_)
      return -EACCES;
    if (!latest_ || Clock::now() - received_ >= feedback_timeout_)
      return -ETIMEDOUT;
    msg = latest_;
    event = recovery_;
  }
  // Check the sample timestamp as well as the local arrival time so delayed
  // feedback cannot rearm the controller after an executor stall.
  const auto stamp =
      rclcpp::Time(msg->header.stamp, node_.get_clock()->get_clock_type());
  auto feedback_now = node_.now();
  if (!RemoteTime(false, feedback_now))
    return -ESTALE;
  const auto age = (feedback_now - stamp).to_chrono<std::chrono::nanoseconds>();
  if (msg->header.frame_id != profile_.frame || stamp.nanoseconds() <= 0 ||
      age < 0ns || age >= feedback_timeout_)
    return -ESTALE;
  if (msg->fault)
    return -EIO;
  if (msg->real_control != access_.real || msg->joint_names != model_.joints ||
      msg->position.size() != model_.joints.size() ||
      msg->velocity.size() != model_.joints.size())
    return -EPROTO;
  const auto finite = [](double value) { return std::isfinite(value); };
  if (!std::all_of(msg->position.begin(), msg->position.end(), finite) ||
      !std::all_of(msg->velocity.begin(), msg->velocity.end(), finite))
    return -EINVAL;
  state.poses.resize(model_.arms.size(), Eigen::Isometry3d::Identity());
  for (std::size_t i = 0; i < model_.arms.size(); ++i)
    if (!ToEigen(msg->tcp[profile_.slots[i]], state.poses[i]))
      return -EINVAL;
  state.feedback_stamp = std::chrono::nanoseconds(stamp.nanoseconds());
  state.joints.assign(msg->position.begin(), msg->position.end());
  state.velocities.assign(msg->velocity.begin(), msg->velocity.end());
  for (std::size_t slot = 0; slot < commanded_.size(); ++slot) {
    if (!commanded_[slot])
      continue;
    if (msg->tracking[slot]) {
      seen_tracking_[slot] = true;
    } else if (seen_tracking_[slot]) {
      seen_tracking_[slot] = false;
      const auto &gap = gaps_[slot];
      const double quiet =
          std::chrono::duration<double, std::milli>(Clock::now() - gap.input)
              .count();
      RCLCPP_WARN(node_.get_logger(),
                  "%s 控制器已停止跟随。距上次输入 %.1f ms，"
                  "近期最长输入间隔 %.1f ms，对应 XR 间隔 %.1f ms，"
                  "输入至发布 %.1f ms。短时抖动待停稳后重新对齐",
                  slot ? "right" : "left", quiet, gap.peak_ms, gap.xr_ms,
                  gap.age_ms);
    }
  }
  state.ready = true;
  state.busy = msg->tracking[0] || msg->tracking[1];
  // This auxiliary channel can only request a stop/re-anchor or confirm
  // settling. It never substitutes for valid measured feedback above.
  state.servo_expired = state.stop_settled = false;
  if (!state.busy && event && event->header.frame_id == profile_.frame &&
      event->real_control == access_.real && event->header.stamp.sec > 0 &&
      event->header.stamp.nanosec < 1000000000) {
    const int64_t event_ns = int64_t(event->header.stamp.sec) * 1000000000LL +
                             event->header.stamp.nanosec;
    const auto dt = std::chrono::nanoseconds(feedback_now.nanoseconds() - event_ns);
    if (dt >= 0ns && dt < feedback_timeout_ &&
        std::abs(event_ns - stamp.nanoseconds()) <= 10000000LL) {
      state.servo_expired = sending_ && anchor_ns_ > 0 &&
          event->expired_target_ns >= anchor_ns_ &&
          event->expired_target_ns <= last_target_ns_ &&
          event_ns >= event->expired_target_ns &&
          event_ns - event->expired_target_ns <= 150000000LL;
      state.stop_settled = !sending_ && event->settled && stop_ns_ > 0 &&
          event->stop_ns == stop_ns_ && event_ns >= stop_ns_ &&
          stamp.nanoseconds() >= stop_ns_;
    }
  }
  state.can_home = !state.busy &&
                   std::all_of(msg->velocity.begin(), msg->velocity.end(),
                               [](double v) { return std::abs(v) < .002; });
  state.servo_samples = samples_;
  timing_.Read(Clock::now(), state.servo_hz, state.servo_jitter_ms);
  state.servo_input_age_ms = input_age_ms_;
  return 0;
}

int Ros2ControlRobot::ServoLine(const CartesianTarget &target,
                                const double &period,
                                const Clock::time_point &expires,
                                const ArmSelection &reanchor,
                                const ArmSelection &active) {
  // 一次性消费元数据，即使本帧被拒绝也不能沿用至下一帧。
  const double client_ms = std::exchange(next_client_time_ms_, 0.);
  if (target.size() != model_.arms.size() || !std::isfinite(period) ||
      std::abs(period * profile_.frequency - 1.) > 1.e-8)
    return -EINVAL;
  if (access_.real && (home_request_.home[0] || home_request_.home[1]))
    return -EBUSY;
  Target msg;
  if (std::isfinite(client_ms) && client_ms > 0.)
    msg.client_time_ms = client_ms;
  for (const auto i : active) {
    if (i >= model_.arms.size() || !model_.arms[i].input_enabled)
      return -EINVAL;
    msg.active[profile_.slots[i]] = true;
  }
  for (const auto i : reanchor) {
    if (i >= model_.arms.size() || !model_.arms[i].input_enabled)
      return -EINVAL;
    msg.reanchor[profile_.slots[i]] = msg.active[profile_.slots[i]];
  }
  for (std::size_t i = 0; i < model_.arms.size(); ++i) {
    if (!target[i].matrix().allFinite())
      return -EINVAL;
    const auto slot = profile_.slots[i];
    if (msg.active[slot])
      msg.tcp[slot] = ToPose(target[i]);
  }
  // Original steady-clock receipt drives the lease. Only transport the
  // remaining lifetime in ROS time. Never renew it on interpolation ticks.
  auto stamp = node_.now();
  if (!RemoteTime(true, stamp))
    return -ESTALE;
  const auto now = Clock::now();
  const auto input = expires - input_timeout_;
  const auto lifetime = std::min(input_timeout_, kInputBrakeDelay);
  if (now < input || now - input >= lifetime)
    return -ESTALE;
  msg.header.frame_id = profile_.frame;
  msg.header.stamp = stamp;
  msg.expires = stamp + rclcpp::Duration(input + lifetime - now);
  if (access_.board_grippers) {
    // A repeated 200 Hz pose never extends the life of an older trigger.
    std::lock_guard<std::mutex> lock(mutex_);
    for (std::size_t i = 0; i < model_.arms.size(); ++i) {
      const auto slot = profile_.slots[i];
      const auto until = std::min(input + lifetime, inputs_[i].expires);
      if (!msg.active[slot] || msg.reanchor[slot] || until <= now)
        continue;
      msg.gripper_position[slot] = inputs_[i].position;
      msg.gripper_expires[slot] = stamp + rclcpp::Duration(until - now);
    }
  }
  if (!MayPublish())
    return -EACCES;
  msg.real_control = access_.real;
  Publish(msg);
  last_target_ns_ = stamp.nanoseconds();
  if (msg.reanchor[0] || msg.reanchor[1] || !sending_)
    anchor_ns_ = last_target_ns_;
  stop_ns_ = 0;
  for (std::size_t i = 0; i < msg.active.size(); ++i) {
    commanded_[i] = msg.active[i];
    auto &gap = gaps_[i];
    if (!msg.active[i] || msg.reanchor[i]) {
      seen_tracking_[i] = false;
      gap = {};
    }
    if (!msg.active[i])
      continue;
    if (gap.input != Clock::time_point{} && input > gap.input) {
      using Ms = std::chrono::duration<double, std::milli>;
      const double elapsed = Ms(input - gap.input).count();
      if (elapsed > gap.peak_ms || now - gap.peak_stamp > 150ms) {
        gap.peak_stamp = now;
        gap.peak_ms = elapsed;
        gap.xr_ms = gap.client_ms > 0. && msg.client_time_ms > gap.client_ms
                        ? msg.client_time_ms - gap.client_ms
                        : -1.;
        gap.age_ms = Ms(now - input).count();
      }
    }
    gap.input = input;
    gap.client_ms = msg.client_time_ms;
  }
  sending_ = !active.empty();
  ++samples_;
  timing_.Observe(now);
  input_age_ms_ =
      std::chrono::duration<double, std::milli>(now - input).count();
  return 0;
}

int Ros2ControlRobot::StopMotion() {
  commanded_ = seen_tracking_ = {};
  anchor_ns_ = last_target_ns_ = stop_ns_ = 0;
  gaps_ = {};
  home_request_ = Target{};
  last_home_input_ = {};
  next_client_time_ms_ = 0.;
  if (sending_ && rclcpp::ok()) {
    Target msg;
    auto now = node_.now();
    if (!RemoteTime(true, now) || !MayPublish()) {
      sending_ = false; // No valid time mapping. Let the original lease expire.
      return -ESTALE;
    }
    msg.header.frame_id = profile_.frame;
    msg.header.stamp = now;
    msg.expires = now + rclcpp::Duration(kInputBrakeDelay);
    msg.real_control = access_.real;
    Publish(msg); // Both active flags are false.
    stop_ns_ = now.nanoseconds();
  }
  sending_ = false;
  input_age_ms_ = -1.;
  return 0;
}

void Ros2ControlRobot::Shutdown() {
  StopMotion();
  clock_timer_.reset();
  grip_timer_.reset();
  check_timer_.reset();
  subscriber_.reset();
  publisher_.reset();
}

int Ros2ControlRobot::MoveHome(const ArmSelection &arms) {
  if (access_.real &&
      (sending_ || home_request_.home[0] || home_request_.home[1]))
    return -EBUSY;
  RobotState current;
  if (arms.empty() || ReadState(current) || !current.can_home)
    return -EAGAIN;
  Target req;
  req.home_position.resize(model_.joints.size());
  for (const auto arm : arms) {
    if (arm >= model_.arms.size() || !model_.arms[arm].input_enabled ||
        req.home[profile_.slots[arm]] ||
        model_.arms[arm].home.size() != model_.arms[arm].joint_indices.size())
      return -EINVAL;
    req.home[profile_.slots[arm]] = true;
    const auto &pose = model_.arms[arm].home;
    for (std::size_t j = 0; j < pose.size(); ++j)
      req.home_position[model_.arms[arm].joint_indices[j]] = pose[j];
  }
  home_request_ = std::move(req);
  last_home_input_ = {};
  return 0;
}

int Ros2ControlRobot::RefreshHome(Clock::time_point input) {
  if (!home_request_.home[0] && !home_request_.home[1])
    return -EINVAL;
  auto stamp = node_.now();
  if (!RemoteTime(true, stamp))
    return -ESTALE;
  const auto now = Clock::now();
  const auto life = std::min(input_timeout_, kInputBrakeDelay);
  if (input > now || now - input >= life ||
      (last_home_input_ != Clock::time_point{} &&
       (input < last_home_input_ || input - last_home_input_ >= life)))
    return -ESTALE;
  if (last_home_input_ == input)
    return 0;
  if (!MayPublish())
    return -EACCES;
  last_home_input_ = input;
  // Publish the joint goal once. Only a fresh hand sample can renew its
  // permission; an ID alone cannot select an arm or start a trajectory.
  const bool first = home_request_.home_id == 0;
  if (first)
    home_request_.home_id = stamp.nanoseconds();
  Target frame;
  frame.header.frame_id = profile_.frame;
  frame.header.stamp = stamp;
  frame.expires = stamp + rclcpp::Duration(input + life - now);
  frame.home_id = home_request_.home_id;
  if (first) {
    frame.home = home_request_.home;
    frame.home_position = home_request_.home_position;
  }
  frame.real_control = access_.real;
  Publish(frame);
  sending_ = true;
  return 0;
}
int Ros2ControlRobot::SetGripper(const GripperCommand &command) {
  if (!model_.gripper_enabled || (access_.real && !access_.board_grippers))
    return -ENOTSUP;
  const auto now = Clock::now();
  if (!(command.closure >= 0. && command.closure <= 1.) ||
      command.expires <= now || command.expires - now > kInputBrakeDelay)
    return -EINVAL;
  for (std::size_t i = 0; i < model_.arms.size(); ++i) {
    if (command.arm_name != model_.arms[i].name ||
        !model_.arms[i].input_enabled)
      continue;
    const double opening =
        grip_.max_opening -
        (grip_.max_opening - grip_.min_opening) * command.closure;
    std::lock_guard<std::mutex> lock(mutex_);
    auto &input = inputs_[i];
    if (now >= input.expires)
      ++input.generation;
    input.position = profile_.grippers[i].position(opening);
    input.expires = command.expires;
    return 0;
  }
  return -EINVAL;
}

int Ros2ControlRobot::StopGripper(const std::string &name) {
  if (access_.real && !access_.board_grippers)
    return -ENOTSUP;
  for (std::size_t i = 0; i < model_.arms.size(); ++i) {
    if (name != model_.arms[i].name)
      continue;
    std::lock_guard<std::mutex> lock(mutex_);
    inputs_[i].expires = {};
    ++inputs_[i].generation;
    return 0;
  }
  return -EINVAL;
}

bool Ros2ControlRobot::MayPublish() {
  if (!access_.real)
    return true;
  std::lock_guard<std::mutex> lock(mutex_);
  return Clock::now() < hardware_until_;
}

void Ros2ControlRobot::CheckHardware() {
  // Bound the authorization from the request time. A delayed response must
  // never extend the validity of an old hardware observation.
  manager_->prune_pending_requests();
  const auto names = node_.get_node_names();
  if (!manager_->service_is_ready() ||
      std::count(names.begin(), names.end(), profile_.manager) != 1) {
    std::lock_guard<std::mutex> lock(mutex_);
    hardware_until_ = {};
    return;
  }
  const auto until = Clock::now() + (access_.real ? 200ms : 500ms);
  manager_->async_send_request(
      std::make_shared<ListHardware::Request>(),
      [this, until](rclcpp::Client<ListHardware>::SharedFuture future) {
        const auto result = future.get();
        const bool valid = result && profile_.matches(result->component);
        std::lock_guard<std::mutex> lock(mutex_);
        hardware_until_ = valid ? until : Clock::time_point{};
      });
}

void Ros2ControlRobot::UpdateGrippers() {
  auto stamp = node_.now();
  const bool clock_valid = clock_file_.empty() || RemoteTime(false, stamp);
  std::array<Input, 2> inputs;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = Clock::now();
    if (clock_valid && now < hardware_until_ && latest_ && !latest_->fault &&
        now - received_ < feedback_timeout_) {
      inputs = inputs_;
    } else if (std::any_of(inputs_.begin(), inputs_.end(),
                           [now](const auto &x) { return x.expires > now; })) {
      RCLCPP_WARN_THROTTLE(
          node_.get_logger(), *node_.get_clock(), 1000,
          "Gripper inhibited, offline confirmation=%d, fresh feedback=%d",
          now < hardware_until_,
          latest_ && !latest_->fault && now - received_ < feedback_timeout_);
    }
  }
  for (std::size_t i = 0; i < model_.arms.size(); ++i)
    UpdateEndpoint(endpoints_[i], inputs[i]);
}

void Ros2ControlRobot::UpdateEndpoint(Endpoint &endpoint, const Input &input) {
  const auto now = Clock::now();
  const bool expired = now >= input.expires;
  const bool replaced = input.generation != endpoint.generation;
  const double delta = std::abs(input.position - endpoint.position);
  if (endpoint.pending)
    return;
  if (endpoint.goal) {
    if (!endpoint.cancelling && (expired || replaced || delta > .04)) {
      RCLCPP_INFO(
          node_.get_logger(),
          "Cancel gripper target %.4f rad, expired=%d replaced=%d change=%.4f",
          endpoint.position, expired, replaced, delta);
      endpoint.cancelling = true;
      endpoint.client->async_cancel_goal(endpoint.goal);
    }
    return;
  }
  if (expired || now < endpoint.next || (!replaced && delta <= .01) ||
      !endpoint.client->action_server_is_ready())
    return;
  // This action server permits one goal at a time. A release invalidates
  // pending goals even when the next press arrives before acceptance.
  Grip::Goal goal;
  goal.command.position = input.position;
  goal.command.max_effort = 0.;
  rclcpp_action::Client<Grip>::SendGoalOptions opts;
  opts.goal_response_callback = [this, &endpoint](Handle::SharedPtr handle) {
    endpoint.pending = false;
    endpoint.goal = std::move(handle);
    if (!endpoint.goal)
      RCLCPP_WARN(node_.get_logger(), "ROS 夹爪未接受目标");
  };
  opts.result_callback = [this,
                          &endpoint](const Handle::WrappedResult &result) {
    endpoint.goal.reset();
    endpoint.cancelling = false;
    if (result.code == rclcpp_action::ResultCode::CANCELED)
      endpoint.position = -1.;
    else if (result.code != rclcpp_action::ResultCode::SUCCEEDED)
      RCLCPP_WARN(node_.get_logger(), "ROS 夹爪执行失败");
  };
  endpoint.next =
      now + std::chrono::duration_cast<Clock::duration>(
                std::chrono::duration<double>(1. / grip_.frequency_hz));
  endpoint.pending = true;
  endpoint.position = input.position;
  endpoint.generation = input.generation;
  endpoint.client->async_send_goal(goal, opts);
}
} // namespace modi_vr_teleop
