#include "robot/drivers/modi_sdk/modi_robot.hpp"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <stdexcept>

#include "modi_error_codes/robot/wbc.hpp"
#include "modi_sdk/robot_client.hpp"
#include "modi_type_def.h"

namespace modi_vr_teleop {
ModiRobot::ModiRobot() = default;
ModiRobot::~ModiRobot() { Shutdown(); }

bool ModiRobot::Initialize(const RobotConfig& config) {
  if (client_) throw std::logic_error("驱动已连接");
  if (config.feedback_timeout_ms <= 0)
    throw std::invalid_argument("反馈超时设置无效");
  if (!(config.frequency_hz > 0. && config.frequency_hz <= 200.))
    throw std::invalid_argument("ServoLine 发布频率须在 (0, 200] Hz 内");
  if (config.robot_id.empty() || config.robot_id == "none" ||
      config.robot_id.size() > 64 ||
      !std::all_of(config.robot_id.begin(), config.robot_id.end(),
                   [](unsigned char c) { return std::isalnum(c) || c == '_'; }))
    throw std::invalid_argument("robot.robot_id 需要有效的机器人 ID");
  if (config.domain_id < 0 || config.domain_id > 232)
    throw std::invalid_argument("robot.domain_id 必须在 0 到 232 之间");
  if (config.enable_gripper) {
    config.gripper.Validate();
    if (config.gripper.frequency_hz > config.frequency_hz)
      throw std::invalid_argument("夹爪发布频率不能超过 control.frequency_hz");
  }
  modi_sdk::RobotClient::Config sdk;
  sdk.target_robot_id = config.robot_id;
  sdk.domain_id = static_cast<int>(config.domain_id);
  sdk.spin_frequency_hz = config.frequency_hz;
  input_timeout_ = std::chrono::milliseconds(config.input_timeout_ms);
  stream_ =
      ServoLineStream(config.interpolation_delay_ms, config.input_timeout_ms);
  servo_period_ = 1. / config.frequency_hz;
  description_.servo_topic = true;

  timeout_ms_ = config.feedback_timeout_ms;
  client_ = std::make_unique<modi_sdk::RobotClient>(sdk);
  const std::vector<std::string> topics = {
      "/Robot/State/JointPositions",  "/Robot/State/EndEffectorPoses",
      "/Robot/State/ControlMode",     "/Robot/Motion/PlannerStatus",
      "/Robot/Manager/RobotState",    "/Robot/Manager/SafetyState",
      "/Robot/State/JointVelocities", "/Robot/State/CollisionStatus"};
  const int result = client_->RegisterSubscriber(
      topics, [this, topics](const modi_sdk::Parser& parser) {
        RobotState snapshot;
        snapshot.joints =
            parser.Value<JointPositions>(topics[0]).joint_positions();
        snapshot.velocities =
            parser.Value<JointVelocities>(topics[6]).joint_velocities();
        const auto tips = parser.Value<PoseArray>(topics[1]);
        const auto modes = parser.Value<ControlModeArray>(topics[2]);
        const auto planner = parser.Value<PlannerStatus>(topics[3]);
        const auto status =
            static_cast<modi_sdk::PlannerStatus>(planner.status());
        const auto state = static_cast<modi_sdk::RobotState>(
            parser.Value<::RobotState>(topics[4]).state());
        const auto safety = static_cast<modi_sdk::SafetyState>(
            parser.Value<SafetyState>(topics[5]).state());
        const auto& layout = parser.Value<::CollisionStatus>(topics[7]);
        bool valid = !snapshot.joints.empty() &&
                     snapshot.velocities.size() == snapshot.joints.size() &&
                     !tips.poses().empty() &&
                     modes.arm_names() == layout.arm_names();
        for (double x : snapshot.joints) valid = valid && std::isfinite(x);
        bool stationary = true;
        for (double x : snapshot.velocities) {
          valid = valid && std::isfinite(x);
          stationary = stationary && std::abs(x) <= .01;
        }
        for (const auto& tip : tips.poses()) {
          const auto& a = tip.data();
          if (a.size() != 6 || !std::all_of(a.begin(), a.end(), [](double x) {
                return std::isfinite(x);
              })) {
            valid = false;
            break;
          }
          Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
          pose.translation() = Eigen::Vector3d(a[0], a[1], a[2]);
          pose.linear() = (Eigen::AngleAxisd(a[5], Eigen::Vector3d::UnitZ()) *
                           Eigen::AngleAxisd(a[4], Eigen::Vector3d::UnitY()) *
                           Eigen::AngleAxisd(a[3], Eigen::Vector3d::UnitX()))
                              .toRotationMatrix();
          snapshot.poses.push_back(pose);
        }
        const bool enabled =
            state == modi_sdk::RobotState::kRunning &&
            safety == modi_sdk::SafetyState::kNormal &&
            modes.modes().size() == tips.poses().size() &&
            std::all_of(modes.modes().begin(), modes.modes().end(),
                        [](auto value) {
                          return static_cast<modi_sdk::ControlMode>(value) ==
                                 modi_sdk::ControlMode::kPositionControl;
                        });
        snapshot.busy = status == modi_sdk::PlannerStatus::kPlanning;
        snapshot.finished = status == modi_sdk::PlannerStatus::kFinished;
        snapshot.error = planner.error_code();
        snapshot.ready =
            enabled &&
            (status == modi_sdk::PlannerStatus::kIdle ||
             snapshot.finished || snapshot.busy);
        snapshot.can_home = enabled && stationary && !snapshot.busy &&
                            (snapshot.ready || snapshot.error == -303002);
        auto oldest = parser.ReceivedAtMs(topics.front());
        for (const auto& topic : topics)
          oldest = std::min(oldest, parser.ReceivedAtMs(topic));
        std::lock_guard<std::mutex> lock(mutex_);
        if (!layout_ready_ && !layout.joint_names().empty()) {
          layout_joints_ = layout.joint_names();
          layout_arms_ = layout.arm_names();
          layout_owners_ = layout.joint_arm_names();
          layout_received_.notify_one();
        }
        valid = valid && layout.joint_names() == layout_joints_ &&
                layout.arm_names() == layout_arms_ &&
                layout.joint_arm_names() == layout_owners_ &&
                tips.poses().size() == layout_arms_.size() &&
                snapshot.joints.size() == layout_joints_.size();
        // SDK 先执行话题出队，随后才进入订阅回调。
        if (publishing_) {
          publishing_ = false;
          published_.notify_one();
        }
        if (!valid || !snapshot.ready) stream_.Reset();
        snapshot.servo_samples = servo_samples_;
        timing_.Read(std::chrono::steady_clock::now(), snapshot.servo_hz,
                     snapshot.servo_jitter_ms);
        snapshot.servo_input_age_ms = input_age_ms_;
        if (trace_.enabled() && layout_ready_ && valid) {
          const auto stamp =
              std::chrono::duration_cast<std::chrono::nanoseconds>(
                  std::chrono::steady_clock::now().time_since_epoch())
                  .count();
          // 一次回调只写一个非阻塞报文，录制开始或结束时也不会拆开各臂数据。
          // 各话题独立更新，保留实际接收时间以识别重复反馈。
          auto& values = trace_feedback_;
          values.clear();
          values.insert(
              values.end(),
              {8., static_cast<double>(stamp),
               static_cast<double>(parser.ReceivedAtMs(topics[0])),
               static_cast<double>(parser.ReceivedAtMs(topics[6])),
               static_cast<double>(parser.ReceivedAtMs(topics[1])),
               static_cast<double>(status),
               static_cast<double>(planner.error_code()),
               static_cast<double>(state), static_cast<double>(safety)});
          values.insert(values.end(), snapshot.joints.begin(),
                        snapshot.joints.end());
          values.insert(values.end(), snapshot.velocities.begin(),
                        snapshot.velocities.end());
          for (const auto& pose : snapshot.poses) {
            const auto pos = pose.translation();
            const Eigen::Quaterniond q(pose.linear());
            values.insert(values.end(), {pos.x(), pos.y(), pos.z(), q.x(),
                                         q.y(), q.z(), q.w()});
          }
          trace_.Write(values);
        }
        feedback_ = std::move(snapshot);
        received_ms_ = valid ? oldest : 0;
        // 由 SDK 周期统一驱动控制线程。服务调用均在 SDK 回调之外执行。
        cycle_ready_ = true;
        cycle_.notify_one();
      });
  if (result != 0) throw std::runtime_error("MODI SDK 状态订阅失败");
  const std::string topic = "/Robot/Motion/ServoLine";
  const int publisher = client_->RegisterPublisher(
      {topic}, [this, topic, command = ServoLineCommand{}](
                   modi_sdk::Publisher& pub) mutable {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now = std::chrono::steady_clock::now();
        const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                            now.time_since_epoch())
                            .count();
        if (publish_error_ || !layout_ready_ || !feedback_.ready ||
            !received_ms_ ||
            ms - static_cast<std::int64_t>(received_ms_) >= timeout_ms_)
          stream_.Reset();

        const auto& targets = stream_.Sample(now);
        if (!targets.empty()) {
          command.period(servo_period_);
          auto& poses = command.target_poses();
          poses.resize(targets.size());
          for (std::size_t i = 0; i < targets.size(); ++i) {
            const auto r = targets[i].linear();
            const auto p = targets[i].translation();
            auto& values = poses[i].data();
            values.resize(6);
            values[0] = p.x();
            values[1] = p.y();
            values[2] = p.z();
            values[3] = std::atan2(r(2, 1), r(2, 2));
            values[4] = std::atan2(-r(2, 0), std::hypot(r(2, 1), r(2, 2)));
            values[5] = std::atan2(r(1, 0), r(0, 0));
          }
          publish_error_ = pub.Mutable(topic, command);
          if (publish_error_) {
            stream_.Reset();
          } else {
            publishing_ = true;
            ++servo_samples_;
            timing_.Observe(now);
            input_age_ms_ =
                std::chrono::duration<double, std::milli>(now - input_stamp_)
                    .count();
            if (trace_.enabled()) {
              const auto stamp =
                  std::chrono::duration_cast<std::chrono::nanoseconds>(
                      now.time_since_epoch())
                      .count();
              for (std::size_t i = 0; i < targets.size(); ++i) {
                const auto pos = targets[i].translation();
                const Eigen::Quaterniond q(targets[i].linear());
                trace_.Write(
                    {3., static_cast<double>(stamp), static_cast<double>(i),
                     static_cast<double>(servo_samples_), input_age_ms_,
                     pos.x(), pos.y(), pos.z(), q.x(), q.y(), q.z(), q.w()});
              }
            }
          }
          return;
        }
        if (input_age_ms_ >= 0.) timing_ = StreamTiming{};
        input_age_ms_ = -1.;
        // 兼容保留上一次发布槽内容的旧 SDK，停发时显式撤销有效位姿。
        if (!command.target_poses().empty()) {
          command.target_poses().clear();
          command.period(0.);
          const int error = pub.Mutable(topic, command);
          if (error) publish_error_ = error;
        }
      });
  if (publisher != 0)
    throw std::runtime_error("MODI SDK ServoLine Topic 注册失败 " +
                             std::to_string(publisher));
  gripper_shutdown_ = false;
  if (config.enable_gripper) {
    const std::string path = "/Robot/Eef/ToolGripperCommand";
    const auto period =
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(1. / config.gripper.frequency_hz));
    const int code = client_->RegisterPublisher(
        {path},
        [this, path, cfg = config.gripper, period,
         next = std::chrono::steady_clock::time_point{},
         frame = ToolGripperCommandArray{}](modi_sdk::Publisher& pub) mutable {
          std::lock_guard<std::mutex> lock(mutex_);
          if (!layout_ready_) return;
          const auto now = std::chrono::steady_clock::now();
          const auto deadline = std::chrono::steady_clock::time_point(
                                    std::chrono::milliseconds(received_ms_)) +
                                std::chrono::milliseconds(timeout_ms_);
          const bool ready = !gripper_shutdown_ && !publish_error_ &&
                             feedback_.ready && received_ms_ && now < deadline;
          auto& commands = frame.commands();
          commands.clear();
          bool moving = false;
          for (std::size_t i = 0; i < grippers_.size(); ++i) {
            auto& g = grippers_[i];
            if (!ready || now >= g.expires) {
              g.expires = {};
              g.closing = false;
              if (g.sent) g.stops = kStopFrames;
            }
            // 同一只手快速松开再握住，先发完停止帧。新样本仍按自己的期限过期。
            if (g.stops) {
              --g.stops;
              g.sent = false;
              g.closing = false;
              auto& stop = commands.emplace_back();
              stop.arm_name(description_.arms[i].name);
              stop.mode("stop");
              continue;
            }
            if (now >= g.expires) continue;
            if (cfg.mode == "force") {
              if (g.closure >= cfg.press_threshold)
                g.closing = true;
              else if (g.closure <= cfg.release_threshold)
                g.closing = false;
              // 单独握持或轻触扳机不会主动张开已有夹持物的夹爪。
              if (!g.sent && !g.closing) continue;
            }
            if (now < next) continue;
            moving = true;
            auto& command = commands.emplace_back();
            command.arm_name(description_.arms[i].name);
            if (cfg.mode == "position") {
              command.mode("position");
              command.opening(
                  std::clamp<std::int64_t>(std::lround((1. - g.closure) * 100.),
                                           cfg.min_opening, cfg.max_opening));
              command.speed(cfg.position_speed);
              command.force(cfg.position_force);
            } else if (g.closing) {
              command.mode("force");
              command.speed(cfg.catch_speed);
              command.force(cfg.force_gf);
              command.continuous(cfg.continuous);
            } else {
              command.mode("release");
              command.speed(cfg.release_speed);
            }
            g.sent = true;
          }
          if (moving) {
            // 使用绝对周期避免 SDK 调度抖动累积，长时间停顿后不追发。
            next += period;
            if (next <= now) next = now + period;
          }
          if (!commands.empty()) {
            const int error = pub.Mutable(path, frame);
            if (error) publish_error_ = error;
          } else if (gripper_shutdown_) {
            gripper_stopped_.notify_one();
          }
        });
    if (code)
      throw std::runtime_error("SDK 夹爪 Topic 注册失败 " +
                               std::to_string(code));
  }
  if (!client_->Start()) throw std::runtime_error("MODI SDK 启动失败");
  const auto model = client_->Robot()->Model();
  description_.model = model->GetRobotName();
  const auto names = model->GetArmNames();
  const auto tips = model->GetEndEffectorNames();
  description_.joints = model->GetActuatorJointNames();
  const auto n = description_.joints.size();
  std::vector<double> lower, upper, velocity, acceleration, linear, angular;
  if (!n || model->GetActuatorJointDOF() != static_cast<int>(n) ||
      model->GetActuatorJointLimits(lower, upper) ||
      model->GetActuatorJointVelocityLimits(velocity) ||
      model->GetActuatorJointAccelerationLimits(acceleration) ||
      model->GetEndEffectorVelocityLimits(linear, angular) ||
      velocity.size() != n || acceleration.size() != n ||
      linear.size() != names.size() || angular.size() != names.size())
    throw std::runtime_error("SDK 模型或限位缺失，请核对机器人 ID 和 DDS 域");
  for (const auto* limits : {&velocity, &acceleration, &linear, &angular})
    for (double value : *limits)
      if (!std::isfinite(value) || value <= 0.)
        throw std::runtime_error("SDK 运动限位无效");
  {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!layout_received_.wait_for(
            lock, std::chrono::seconds(2),
            [this] { return !layout_joints_.empty(); }) ||
        layout_arms_ != names || layout_joints_ != description_.joints)
      throw std::runtime_error("SDK 关节归属缺失或与模型顺序不符");
    description_.BindArms(names, tips, layout_owners_, lower, upper,
                          config.home_deg);
    if (trace_.enabled())
      trace_feedback_.reserve(9 + 2 * layout_joints_.size() +
                              7 * layout_arms_.size());
    if (config.enable_gripper) grippers_.resize(description_.arms.size());
    layout_ready_ = true;
  }
  description_.velocity = *std::min_element(velocity.begin(), velocity.end());
  description_.acceleration =
      *std::min_element(acceleration.begin(), acceleration.end());
  // Topic 没有逐帧服务响应。以下错误仅用于识别规划器反馈并提示手柄。
  description_.target_rejection_codes = {
      modi_wbc_controller::ToInt(
          modi_wbc_controller::AlgorithmError::kIkFailed),
      modi_wbc_controller::ToInt(
          modi_wbc_controller::PlannerError::kTargetOutOfRange),
      modi_wbc_controller::ToInt(
          modi_wbc_controller::PlannerError::kPlanningFailed)};
  description_.gripper_enabled = config.enable_gripper;
  return true;
}

void ModiRobot::Shutdown() {
  {
    std::unique_lock<std::mutex> lock(mutex_);
    stream_.Reset();
    gripper_shutdown_ = true;
    if (std::any_of(grippers_.begin(), grippers_.end(),
                    [](const auto& g) { return g.sent || g.stops; })) {
      gripper_stopped_.wait_for(lock, std::chrono::milliseconds(50));
    }
  }
  if (client_) {
    client_->Stop();
    client_.reset();
  }
  grippers_.clear();
  publish_error_ = 0;
  publishing_ = false;
  servo_samples_ = 0;
  input_age_ms_ = -1.;
  timing_ = StreamTiming{};
  cycle_ready_ = false;
  layout_ready_ = false;
  layout_arms_.clear();
  layout_joints_.clear();
  layout_owners_.clear();
  received_ms_ = 0;
  homing_ = false;
}

void ModiRobot::WaitForControlCycle() {
  std::unique_lock<std::mutex> lock(mutex_);
  cycle_.wait_for(
      lock, std::chrono::duration<double>(std::min(.05, 2. * servo_period_)),
      [this] { return cycle_ready_; });
  cycle_ready_ = false;
}

const RobotDescription& ModiRobot::GetDescription() const {
  return description_;
}

int ModiRobot::ReadState(RobotState& state) {
  if (!client_) return -ENOTCONN;
  std::lock_guard<std::mutex> lock(mutex_);
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  const auto ms =
      std::chrono::duration_cast<std::chrono::milliseconds>(now).count();
  if (publish_error_) return publish_error_;
  if (!received_ms_ ||
      ms - static_cast<std::int64_t>(received_ms_) >= timeout_ms_)
    return -ETIMEDOUT;
  state = feedback_;
  return 0;
}

int ModiRobot::ServoLine(const CartesianTarget& target, const double& period,
                         const std::chrono::steady_clock::time_point& expires,
                         const ArmSelection& reanchor, const ArmSelection&) {
  if (!client_) return -ENOTCONN;
  std::lock_guard<std::mutex> lock(mutex_);
  if (publish_error_) return publish_error_;
  const auto now = std::chrono::steady_clock::now();
  const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                      now.time_since_epoch())
                      .count();
  if (!feedback_.ready || !received_ms_ || expires <= now ||
      ms - static_cast<std::int64_t>(received_ms_) >= timeout_ms_ ||
      period != servo_period_ || target.size() != description_.arms.size() ||
      !stream_.Update(target, feedback_.poses, period, expires, reanchor)) {
    stream_.Reset();
    return -EINVAL;
  }
  input_stamp_ = expires - input_timeout_;
  if (trace_.enabled()) {
    const auto stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(
                           now.time_since_epoch())
                           .count();
    for (std::size_t i = 0; i < target.size(); ++i) {
      const auto pos = target[i].translation();
      const Eigen::Quaterniond q(target[i].linear());
      trace_.Write(
          {5., static_cast<double>(stamp), static_cast<double>(i),
           std::find(reanchor.begin(), reanchor.end(), i) != reanchor.end()
               ? 1.
               : 0.,
           pos.x(), pos.y(), pos.z(), q.x(), q.y(), q.z(), q.w()});
    }
  }
  homing_ = false;
  return 0;
}

int ModiRobot::MoveHome(const ArmSelection& arms) {
  RobotState state;
  if (ReadState(state) || !state.can_home || arms.empty()) return -EINVAL;
  for (auto index : arms) {
    if (index >= description_.arms.size()) return -EINVAL;
    const auto& arm = description_.arms[index];
    if (arm.home.empty()) return -EINVAL;
    for (std::size_t j = 0; j < arm.home.size(); ++j)
      state.joints[arm.joint_indices[j]] = arm.home[j];
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stream_.Reset();
  }
  const auto code =
      client_->Robot()->Motion()->MoveJoint(state.joints, .8, 1.5);
  homing_ = code == 0;
  return code;
}

int ModiRobot::StopMotion() {
  if (!client_) return -ENOTCONN;
  {
    std::unique_lock<std::mutex> lock(mutex_);
    stream_.Reset();
    publish_error_ = 0;
    // 不让已经填入的最后一帧在停止请求之后出队。线程异常时仍要尽快请求停止。
    published_.wait_for(lock, std::chrono::milliseconds(5),
                        [this] { return !publishing_; });
  }
  const auto motion = client_->Robot()->Motion();
  return homing_ ? motion->StopMotion()
                 : motion->StopMotion(description_.acceleration);
}

int ModiRobot::SetGripper(const GripperCommand& command) {
  if (!description_.gripper_enabled) return -ENOTSUP;
  if (!std::isfinite(command.closure) || command.closure < 0. ||
      command.closure > 1.)
    return -EINVAL;
  std::lock_guard<std::mutex> lock(mutex_);
  if (gripper_shutdown_) return -ENOTCONN;
  for (std::size_t i = 0; i < grippers_.size(); ++i) {
    if (description_.arms[i].name != command.arm_name) continue;
    auto& g = grippers_[i];
    if (!feedback_.ready || !received_ms_ ||
        command.expires <= std::chrono::steady_clock::now())
      return -ETIMEDOUT;
    g.closure = command.closure;
    g.expires = command.expires;
    return 0;
  }
  return -EINVAL;
}

int ModiRobot::StopGripper(const std::string& arm_name) {
  if (!description_.gripper_enabled) return -ENOTSUP;
  std::lock_guard<std::mutex> lock(mutex_);
  if (gripper_shutdown_) return -ENOTCONN;
  for (std::size_t i = 0; i < grippers_.size(); ++i) {
    if (description_.arms[i].name != arm_name) continue;
    auto& g = grippers_[i];
    g.expires = {};
    g.closing = false;
    if (g.sent) g.stops = kStopFrames;
    return 0;
  }
  return -EINVAL;
}
}  // namespace modi_vr_teleop
