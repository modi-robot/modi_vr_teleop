#include "communication/quest_protocol.hpp"

#include <cmath>
#include <memory>
namespace modi_vr_teleop {
bool QuestProtocol::Decode(const std::string& message, QuestFrame& frame,
                           double& timestamp) {
  frame = QuestFrame{};
  frame.stamp = std::chrono::steady_clock::now();
  timestamp = 0;
  Json::CharReaderBuilder builder;
  builder["failIfExtra"] = true;
  builder["rejectDupKeys"] = true;
  builder["stackLimit"] = 20;
  std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
  Json::Value data;
  std::string error;
  try {
    if (!reader->parse(message.data(), message.data() + message.size(), &data,
                       &error) ||
        !data.isObject())
      return true;
    if (data["t_client"].isNumeric()) timestamp = data["t_client"].asDouble();
    if (data["type"] == "ping") return false;
    if (data["type"] != "xr_frame" || !data["controllers"].isObject())
      return true;
    frame.real_control = data["real_control"] == true;
    frame.gripper_control = frame.real_control && data["gripper_control"] == true;
    frame.selected_robot = data["robot"].isString() ? data["robot"].asString() : "";
    frame.stick_home = frame.real_control && data["stick_home"] == true;
    if (std::isfinite(timestamp) && timestamp > 0.)
      frame.client_time_ms = timestamp;
    for (const std::string side : {"viewer", "left", "right"}) {
      const auto& pose =
          side == "viewer" ? data["viewer"] : data["controllers"][side];
      if (side != "viewer") {
        if (!pose.isObject()) {
          frame.tracking_errors[side] = "WebXR 未上报该侧手柄";
          continue;
        }
        const auto& keys = pose["buttons"];
        if (keys.isArray() && keys.size() >= 2 && keys[1].isObject() &&
            keys[1]["p"].isBool()) {
          if (keys[1]["p"].asBool()) frame.grip_pressed = true;
          else frame.released.insert(side);
        }
        if (keys.isArray() && keys.size() >= 4 && keys[3].isObject() &&
            keys[3]["p"].isBool() && keys[3]["p"].asBool())
          frame.raw_sticks |= side == "left" ? 1u : 2u;
        if (pose["emulated"] == true &&
            (pose["tracked"].isNull() || pose["tracked"] == true) &&
            keys.isArray() && keys.size() >= 5 && keys[1].isObject() &&
            keys[1]["p"] == true && keys[3].isObject() &&
            keys[3]["p"] == false && keys[4].isObject() &&
            keys[4]["p"].isBool()) {
          const unsigned bit = side == "left" ? 1u : 2u;
          frame.emulated_grips |= bit;
          if (keys[4]["p"].asBool()) frame.emulated_precision |= bit;
        }
        if (pose["tracked"] == false) {
          frame.tracking_errors[side] = "WebXR 没有返回位姿";
          continue;
        }
      }
      if (!pose.isObject() ||
          (!pose["emulated"].isNull() && pose["emulated"] != false)) {
        if (side == "viewer") return true;
        frame.tracking_errors[side] = "WebXR 推算位姿";
        continue;
      }
      const auto& q = pose["orientation"];
      if (!q.isArray() || q.size() != 4 || !q[0].isNumeric() ||
          !q[1].isNumeric() || !q[2].isNumeric() || !q[3].isNumeric()) {
        if (side == "viewer") return true;
        frame.tracking_errors[side] = "手柄四元数无效";
        continue;
      }
      Eigen::Quaterniond rot(q[3].asDouble(), q[0].asDouble(), q[1].asDouble(),
                             q[2].asDouble());
      if (!rot.coeffs().allFinite() || std::abs(rot.norm() - 1.) > .01) {
        if (side == "viewer") return true;
        frame.tracking_errors[side] = "手柄四元数无效";
        continue;
      }
      rot.normalize();
      if (side == "viewer") {
        const auto r = rot.toRotationMatrix();
        frame.yaw = std::atan2(r(0, 2), r(2, 2));
        continue;
      }
      const auto& pos = pose["position"];
      const auto& buttons = pose["buttons"];
      if (!pos.isArray() || pos.size() != 3 || !pos[0].isNumeric() ||
          !pos[1].isNumeric() || !pos[2].isNumeric()) {
        frame.tracking_errors[side] = "手柄位置缺失";
        continue;
      }
      if (!pose["axes"].isArray() || pose["axes"].size() != 4 ||
          !buttons.isArray() || buttons.size() < 5 || !buttons[0].isObject() ||
          !buttons[1].isObject() || !buttons[3].isObject() ||
          !buttons[4].isObject() || !buttons[0]["v"].isNumeric() ||
          !buttons[1]["p"].isBool() || !buttons[3]["p"].isBool() ||
          !buttons[4]["p"].isBool()) {
        frame.tracking_errors[side] = "手柄按键或轴数据无效";
        continue;
      }
      ControllerSample sample;
      const Eigen::Vector3d p(pos[0].asDouble(), pos[1].asDouble(),
                              pos[2].asDouble());
      if (!p.allFinite() ||
          (std::abs(std::abs(p.x()) - .05) < 1e-5 && std::abs(p.z()) < 1e-5 &&
           (rot.coeffs().array().abs() - .5).abs().maxCoeff() < 1e-5)) {
        frame.tracking_errors[side] = "手柄位置无效或占位位姿";
        continue;
      }
      sample.pose.translation() = p;
      sample.pose.linear() = rot.toRotationMatrix();
      sample.grip = buttons[1]["p"].asBool();
      sample.stick = buttons[3]["p"].asBool();
      sample.precision = buttons[4]["p"].asBool();
      sample.trigger = buttons[0]["v"].asDouble();
      if (sample.trigger >= 0 && sample.trigger <= 1)
        frame.hands.emplace(side, sample);
      else
        frame.tracking_errors[side] = "扳机数据越界";
    }
  } catch (const Json::Exception&) {
    frame.hands.clear();
  }
  return true;
}

Json::Value QuestProtocol::Encode(const TeleopStatus& status,
                                  const RobotDescription& model) {
  Json::Value data(Json::objectValue);
  data["type"] = "ik_state";
  data["robot"] = model.model;
  data["real_control"] = model.real_control;
  data["gripper_enabled"] = model.gripper_enabled;
  for (const std::string hand : {"left", "right"}) {
    data[hand + "_enabled"] = false;
    data[hand + "_home_enabled"] = false;
  }
  data["motion"] = "servoline";
  data["transport"] = model.servo_topic ? "topic" : "service";
  data["input_hz"] = status.input_hz;
  data["input_jitter_ms"] = status.input_jitter_ms;
  data["input_age_ms"] = status.input_age_ms;
  data["servo_hz"] = status.robot.servo_hz;
  data["servo_jitter_ms"] = status.robot.servo_jitter_ms;
  data["servo_input_age_ms"] = status.robot.servo_input_age_ms;
  data["braking"] = status.braking;
  for (const auto& [side, loss] : status.tracking) {
    data[side + "_tracking_lost"] = loss.active;
    data[side + "_lost_frames"] = Json::UInt64(loss.frames);
    data[side + "_lost_ms"] = Json::Int64(loss.duration_ms);
    data[side + "_lost_reason"] = loss.reason;
    data[side + "_tracking_timeout"] = loss.timed_out;
  }
  data["servo_samples"] = Json::UInt64(status.robot.servo_samples);
  data["accepted_commands"] = Json::UInt64(status.accepted);
  data["target_rejected"] = status.target_rejected;
  for (const auto& [side, sequence] : status.haptic_events)
    data[side + "_haptic_seq"] = Json::UInt64(sequence);
  data["joint_velocity_limit"] = model.velocity;
  data["joint_acceleration_limit"] = model.acceleration;
  data["error"] = status.error ? status.error : status.robot.error;
  data["ready"] = status.ready;
  bool engaged = false;
  unsigned returning = 0;
  for (const auto& arm : model.arms) {
    const auto& key = arm.hand;
    const auto active = status.engaged.count(key) && status.engaged.at(key);
    data[key + "_enabled"] = arm.input_enabled;
    data[key + "_home_enabled"] = arm.input_enabled && !arm.home.empty();
    data[key + "_engaged"] = active;
    engaged |= active;
    data[key + "_gripper"] =
        status.closure.count(key) ? status.closure.at(key) : 0.;
    auto& joints = data[key + "_qpos"];
    joints = Json::arrayValue;
    for (const auto j : arm.joint_indices)
      if (j < status.robot.joints.size()) joints.append(status.robot.joints[j]);
  }
  for (const auto arm : status.returning)
    if (arm < model.arms.size())
      returning |= model.arms[arm].hand == "left" ? 1U : 2U;
  data["returning"] = returning;
  data["engaged"] = engaged;
  return data;
}
}  // namespace modi_vr_teleop
