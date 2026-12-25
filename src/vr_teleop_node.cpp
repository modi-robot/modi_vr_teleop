#include "vr_teleop_node.hpp"

#include <cstdlib>
#include <map>

#include "communication/websocket_server.hpp"
#ifdef BUILD_ROS2_CONTROL_INTERFACE
#include "robot/drivers/ros2_control_interface/ros2_control_robot.hpp"
#endif
namespace modi_vr_teleop {
using namespace std::chrono_literals;
VrTeleopNode::VrTeleopNode(RobotFactory factory,
                           const std::string& web_root)
    : Node("modi_vr_teleop"), trace_(TeleopTrace::Source::node) {
  const auto driver = declare_parameter<std::string>("robot.driver", "modi_sdk");
#ifdef BUILD_ROS2_CONTROL_INTERFACE
  factory.RegisterRobot("ros2_control_interface", [this] {
    return std::make_unique<Ros2ControlRobot>(*this);
  });
#endif
  robot_ = factory.CreateRobot(driver);
  const auto host =
      declare_parameter<std::string>("communication.host", "127.0.0.1");
  const int port = declare_parameter<int>("communication.port", 8443);
  const auto lan_directory =
      declare_parameter<std::string>("communication.lan_directory", "");
  if ((std::getenv("VR_TELEOP_REAL") || std::getenv("VR_TELEOP_ARM")) &&
      (driver != "ros2_control_interface" || lan_directory.empty()))
    throw std::invalid_argument("Real ROS control requires the paired LAN backend");
  ControlConfig control;
  control.timeout_ms = declare_parameter<int>("communication.timeout_ms", 100);
  control.position_scale =
      declare_parameter<double>("control.position_scale", 1.);
  control.rotation_scale = declare_parameter<double>("control.rotation_scale",
                                                     control.rotation_scale);
  control.precision_scale =
      declare_parameter<double>("control.precision_scale", .25);
  control.frequency_hz =
      declare_parameter<double>("control.frequency_hz", control.frequency_hz);
  control.min_cutoff_hz = declare_parameter<double>(
      "control.filter.min_cutoff_hz", control.min_cutoff_hz);
  control.position_beta = declare_parameter<double>(
      "control.filter.position_beta", control.position_beta);
  control.rotation_beta = declare_parameter<double>(
      "control.filter.rotation_beta", control.rotation_beta);
  control.derivative_cutoff_hz = declare_parameter<double>(
      "control.filter.derivative_cutoff_hz", control.derivative_cutoff_hz);
  RobotConfig config;
  config.input_timeout_ms = control.timeout_ms;
  config.interpolation_delay_ms = declare_parameter<int>(
      "control.interpolation_delay_ms", config.interpolation_delay_ms);
  config.frequency_hz = control.frequency_hz;
  const bool use_ros = driver == "ros2_control_interface";
  const std::string scope = use_ros ? "robot.ros2." : "robot.";
  if (use_ros) {
    config.profile = declare_parameter<std::string>(scope + "profile", "");
  } else {
    config.robot_id = declare_parameter<std::string>("robot.robot_id", "");
    config.domain_id = declare_parameter<std::int64_t>("robot.domain_id", -1);
  }
  config.feedback_timeout_ms =
      declare_parameter<int>(scope + "feedback_timeout_ms", use_ros ? 50 : 200);
  config.enable_gripper =
      declare_parameter<bool>(scope + "enable_gripper", false);
  auto& grip = config.gripper;
  const auto prefix = scope + "gripper.";
  grip.frequency_hz =
      declare_parameter<double>(prefix + "frequency_hz", grip.frequency_hz);
  grip.mode = declare_parameter<std::string>(prefix + "mode", grip.mode);
  grip.min_opening = declare_parameter<std::int64_t>(
      prefix + "position.min_opening_percent", grip.min_opening);
  grip.max_opening = declare_parameter<std::int64_t>(
      prefix + "position.max_opening_percent", grip.max_opening);
  grip.position_speed = declare_parameter<std::int64_t>(
      prefix + "position.speed_percent", grip.position_speed);
  grip.position_force = declare_parameter<std::int64_t>(
      prefix + "position.force_raw", grip.position_force);
  grip.catch_speed = declare_parameter<std::int64_t>(
      prefix + "force.speed_percent", grip.catch_speed);
  grip.force_gf =
      declare_parameter<std::int64_t>(prefix + "force.force_gf", grip.force_gf);
  grip.release_speed = declare_parameter<std::int64_t>(
      prefix + "force.release_speed_percent", grip.release_speed);
  grip.continuous =
      declare_parameter<bool>(prefix + "force.continuous", grip.continuous);
  grip.press_threshold = declare_parameter<double>(
      prefix + "force.press_threshold", grip.press_threshold);
  grip.release_threshold = declare_parameter<double>(
      prefix + "force.release_threshold", grip.release_threshold);
  for (const std::string side : {"left", "right"}) {
    if (!use_ros)
      config.home_deg.push_back(declare_parameter<std::vector<double>>(
          "robot.home." + side + "_deg", std::vector<double>{}));
    poses_[side] = create_publisher<geometry_msgs::msg::PoseStamped>(
        "~/" + side + "_controller/pose", 1);
  }
  if (!robot_->Initialize(config)) throw std::runtime_error("机器人初始化失败");
  control_ = std::make_unique<TeleopController>(*robot_, control);
  RCLCPP_INFO(get_logger(),
              "%s 相对位姿映射，滤波 %.1f Hz，位置 beta %.1f，旋转 beta %.1f，输入超时 %d ms",
              driver.c_str(), control.min_cutoff_hz, control.position_beta,
              control.rotation_beta, control.timeout_ms);
  if (!use_ros)
    RCLCPP_INFO(get_logger(), "ServoLine 插值延时 %d ms", config.interpolation_delay_ms);
  joints_ = create_publisher<sensor_msgs::msg::JointState>("~/joint_states", 1);
  diagnostics_ =
      create_publisher<diagnostic_msgs::msg::DiagnosticArray>("~/status", 1);
  server_ = std::make_unique<WebSocketServer>(
      host, port, web_root,
      [this](const QuestFrame& frame) {
        control_->Submit(frame);
        if (!trace_.enabled()) return;
        // 连接关闭时服务提交默认空帧，使用回调时刻记录断连。
        const bool disconnected =
            frame.stamp == std::chrono::steady_clock::time_point{};
        const auto received =
            disconnected ? std::chrono::steady_clock::now() : frame.stamp;
        const auto stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(
                               received.time_since_epoch())
                               .count();
        for (const auto& arm : robot_->GetDescription().arms) {
          const auto it = frame.hands.find(arm.hand);
          const bool valid = it != frame.hands.end();
          const ControllerSample empty;
          const auto& hand = valid ? it->second : empty;
          const auto pos = hand.pose.translation();
          const Eigen::Quaterniond q(hand.pose.linear());
          // 会话附加字段依次为 XR 时间、推算位姿、摇杆掩码、任一侧握、
          // 回位标记、跟踪错误码。保留按键边沿而不把无效位姿送入控制器。
          const auto issue = frame.tracking_errors.find(arm.hand);
          const double error =
              disconnected || valid ? 0.
              : issue == frame.tracking_errors.end() ? 4.
              : issue->second == "WebXR 未上报该侧手柄" ? 1.
              : issue->second == "WebXR 没有返回位姿" ? 2.
              : issue->second == "WebXR 推算位姿" ? 3.
              : 4.;
          trace_.WriteHand({
              2., static_cast<double>(stamp), arm.hand == "left" ? 0. : 1.,
              frame.yaw, disconnected ? -1. : valid ? 1. : 0.,
              frame.released.count(arm.hand) ? 1. : 0., hand.grip ? 1. : 0.,
              hand.trigger, hand.precision ? 1. : 0., hand.stick ? 1. : 0.,
              pos.x(), pos.y(), pos.z(), q.x(), q.y(), q.z(), q.w(),
              frame.client_time_ms, error == 3. ? 1. : 0.,
              static_cast<double>(frame.raw_sticks), frame.grip_pressed ? 1. : 0.,
              frame.stick_home ? 1. : 0., error});
        }
      },
      lan_directory);
  const auto& model = robot_->GetDescription();
  if (model.gripper_enabled)
    RCLCPP_WARN(get_logger(),
                "已启用夹爪控制，模式=%s，频率=%.1f "
                "Hz。握持侧键时扳机将控制对应夹爪。连接实机时也会执行。",
                grip.mode.c_str(), grip.frequency_hz);
  if (trace_.enabled()) {
    try {
      Json::Value layout;
      layout["gripper_enabled"] = model.gripper_enabled;
      layout["model"] = model.model;
      layout["frequency_hz"] = config.frequency_hz;
      layout["interpolation_delay_ms"] = config.interpolation_delay_ms;
      for (const auto& name : model.joints) layout["joint_names"].append(name);
      for (const auto& arm : model.arms) {
        Json::Value binding;
        binding["name"] = arm.name;
        binding["hand"] = arm.hand;
        binding["tip"] = arm.end_effector;
        for (const auto index : arm.joint_indices)
          binding["joint_indices"].append(static_cast<Json::UInt64>(index));
        layout["arms"].append(binding);
      }
      trace_.WriteLayout(Json::writeString(Json::StreamWriterBuilder{}, layout));
    } catch (...) {
      trace_.Missed();
    }
  }
  for (const auto& arm : model.arms) {
    RCLCPP_INFO(get_logger(), "手柄 %s -> %s (%s, %zu 轴)", arm.hand.c_str(),
                arm.name.c_str(), arm.end_effector.c_str(),
                arm.joint_indices.size());
    if (arm.input_enabled && arm.home.empty())
      RCLCPP_WARN(get_logger(),
                  "%s 回位角度缺失、数量不符或超限，仅禁用该臂手动回位",
                  arm.name.c_str());
  }
  if (use_ros) {
    RCLCPP_INFO(get_logger(),
                "%s ROS 2 Target 相对位姿，控制器 %.1f Hz，关节限值由控制器和驱动执行，"
                "头显服务 %s://%s:%d/",
                model.model.c_str(), control.frequency_hz,
                lan_directory.empty() ? "http" : "https", host.c_str(), port);
  } else {
    RCLCPP_INFO(get_logger(),
                "%s ServoLine Topic %.1f Hz，最小关节限值 %.4f rad/s %.4f "
                "rad/s²，头显服务 %s://%s:%d/",
                model.model.c_str(), control.frequency_hz, model.velocity,
                model.acceleration, lan_directory.empty() ? "http" : "https",
                host.c_str(), port);
  }
  timer_ = create_wall_timer(20ms, [this]() {
    const auto tick = std::chrono::steady_clock::now();
    TeleopStatus status;
    {
      std::lock_guard<std::mutex> lock(snapshot_mutex_);
      status = snapshot_;
    }
    const auto& description = robot_->GetDescription();
    const auto state = QuestProtocol::Encode(status, description);
    server_->Publish(state);
    const auto stamp = now();
    if (last_frame_ != status.frame.stamp) {
      last_frame_ = status.frame.stamp;
      for (const auto& [side, hand] : status.frame.hands) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header.stamp = stamp;
        pose.header.frame_id = "webxr";
        pose.pose.position.x = hand.pose.translation().x();
        pose.pose.position.y = hand.pose.translation().y();
        pose.pose.position.z = hand.pose.translation().z();
        const Eigen::Quaterniond q(hand.pose.linear());
        pose.pose.orientation.w = q.w();
        pose.pose.orientation.x = q.x();
        pose.pose.orientation.y = q.y();
        pose.pose.orientation.z = q.z();
        poses_.at(side)->publish(pose);
      }
    }
    if (!status.robot.joints.empty()) {
      sensor_msgs::msg::JointState msg;
      msg.header.stamp = stamp;
      msg.name = description.joints;
      msg.position = status.robot.joints;
      msg.velocity = status.robot.velocities;
      joints_->publish(msg);
    }
    if (tick >= diag_) {
      diag_ = tick + 200ms;
      diagnostic_msgs::msg::DiagnosticArray msg;
      msg.header.stamp = stamp;
      auto& entry = msg.status.emplace_back();
      entry.name = get_name();
      entry.hardware_id = description.model;
      entry.level =
          status.ready && !status.target_rejected ? entry.OK : entry.WARN;
      entry.message =
          status.ready
              ? (state["engaged"].asBool() ? "跟随中" : "等待握持")
              : (status.returning.empty() ? "等待有效机器人状态" : "回位中");
      for (const auto& [side, loss] : status.tracking) {
        if (loss.active) {
          entry.level = entry.WARN;
          entry.message = side + " 手柄跟踪暂缺，已冻结该侧目标";
        }
        for (const auto* field : {"_tracking_lost", "_lost_frames", "_lost_ms",
                                  "_lost_reason", "_tracking_timeout"}) {
          auto& item = entry.values.emplace_back();
          item.key = side + field;
          item.value = state[item.key].asString();
        }
      }
      if (status.braking) {
        entry.level = entry.WARN;
        entry.message = "已请求停止，等待停稳和新手柄输入";
      }
      if (status.target_rejected)
        entry.message = "目标未受理，保持握持并回移或调整姿态";
      for (const auto* key :
           {"ready", "engaged", "returning", "error", "target_rejected",
            "transport", "accepted_commands", "servo_samples", "input_hz",
            "input_jitter_ms", "input_age_ms", "servo_hz", "servo_jitter_ms",
            "servo_input_age_ms", "braking", "joint_velocity_limit",
            "joint_acceleration_limit"}) {
        auto& item = entry.values.emplace_back();
        item.key = key;
        item.value = state[key].asString();
      }
      diagnostics_->publish(msg);
    }
  });
  worker_ = std::thread([this] {
    try {
      std::map<std::string, bool> tracking_lost;
      while (!stopping_.load() && rclcpp::ok()) {
        cycle_stats_.Begin();
        control_->WaitForControlCycle();
        cycle_stats_.Awake();
        if (stopping_.load() || !rclcpp::ok()) break;
        const auto& status = control_->Tick();
        cycle_stats_.Ticked();
        if (!status.home_event.empty())
          RCLCPP_INFO(get_logger(), "VR 回位 %s", status.home_event.c_str());
        if (status.interruption)
          RCLCPP_WARN(
              get_logger(),
              "VR 跟随中断，原因=%s，驱动码=%d，规划器码=%d，已提交目标=%llu",
              status.interruption, status.error, status.robot.error,
              static_cast<unsigned long long>(status.accepted));
        // 按控制周期记录事件，不能依赖可能跳过的 UI 快照。
        for (const auto& [side, loss] : status.tracking) {
          const bool was_lost = tracking_lost[side];
          tracking_lost[side] = loss.active;
          if (loss.active && !was_lost) {
            RCLCPP_DEBUG(get_logger(), "%s 手柄跟踪暂缺，冻结该侧目标，原因=%s",
                         side.c_str(), loss.reason.c_str());
          } else if (was_lost && !loss.active) {
            if (loss.timed_out)
              RCLCPP_WARN(get_logger(),
                          "%s 手柄跟踪超时，需松开重握，缺失=%llu "
                          "帧，时长=%lld ms，原因=%s",
                          side.c_str(),
                          static_cast<unsigned long long>(loss.frames),
                          static_cast<long long>(loss.duration_ms),
                          loss.reason.c_str());
            else
              RCLCPP_INFO(
                  get_logger(),
                  "%s 手柄跟踪缺失结束，缺失=%llu 帧，时长=%lld ms，原因=%s",
                  side.c_str(), static_cast<unsigned long long>(loss.frames),
                  static_cast<long long>(loss.duration_ms),
                  loss.reason.c_str());
          }
        }
        // 50 Hz 状态回传可能正复制容器。只跳过本次展示更新，控制、
        // 按键和累计振动事件不依赖 UI，下一周期仍会尝试交付最新快照。
        bool skipped;
        {
          std::unique_lock<std::mutex> lock(snapshot_mutex_, std::try_to_lock);
          skipped = !lock.owns_lock();
          if (!skipped) snapshot_ = status;
        }
        cycle_stats_.Finish(status.frame.stamp, status.braking,
                            !status.returning.empty(), status.error, skipped);
      }
    } catch (const std::exception& error) {
      RCLCPP_ERROR(get_logger(), "遥操控制线程退出，%s", error.what());
      rclcpp::shutdown();
    }
  });
}
VrTeleopNode::~VrTeleopNode() {
  stopping_.store(true);
  timer_.reset();
  if (worker_.joinable()) worker_.join();
  control_->Reset();
  server_.reset();
  robot_->Shutdown();
}
}  // namespace modi_vr_teleop
