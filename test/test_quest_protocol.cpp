#include <gtest/gtest.h>

#include <sstream>

#include "communication/quest_protocol.hpp"
#include "mock_robot.hpp"
namespace modi_vr_teleop {
class Protocol : public testing::Test {
 protected:
  Json::Value data;
  QuestFrame frame;
  double timestamp = 0;
  void SetUp() override {
    std::istringstream input(
        R"({"type":"xr_frame","t_client":10,"viewer":{"emulated":false,"orientation":[0,0,0,1]},"controllers":{"left":{"emulated":false,"position":[0.1,0.2,0.3],"orientation":[0,0,0,1],"axes":[0,0,0,0],"buttons":[{"v":0.4},{"p":true},{},{"p":false},{"p":true}]}}})");
    input >> data;
  }
  bool Parse() {
    return QuestProtocol::Decode(data.toStyledString(), frame, timestamp);
  }
};
TEST_F(Protocol, DecodesHand) {
  EXPECT_TRUE(Parse());
  ASSERT_EQ(frame.hands.size(), 1u);
  const auto& hand = frame.hands.at("left");
  EXPECT_TRUE(hand.grip);
  EXPECT_TRUE(hand.precision);
  EXPECT_FALSE(hand.stick);
  EXPECT_DOUBLE_EQ(hand.trigger, .4);
  EXPECT_NEAR(hand.pose.translation().z(), .3, 1e-8);
  EXPECT_EQ(timestamp, 10);
}
TEST_F(Protocol, EmulatedGripEvidenceIsPerSideAndNeverGrantsAPose) {
  auto& left = data["controllers"]["left"];
  data["controllers"]["right"] = left;
  left["emulated"] = true;
  ASSERT_TRUE(Parse());
  EXPECT_EQ(frame.emulated_grips, 1u);
  EXPECT_EQ(frame.emulated_precision, 1u);
  EXPECT_EQ(frame.hands.count("left"), 0u);
  left["buttons"][1].removeMember("p");
  ASSERT_TRUE(Parse());
  EXPECT_TRUE(frame.grip_pressed);  // from right only
  EXPECT_EQ(frame.emulated_grips, 0u);
  left["buttons"][1]["p"] = true;
  left["tracked"] = false;
  ASSERT_TRUE(Parse());
  EXPECT_EQ(frame.emulated_grips, 0u);
}

TEST_F(Protocol, LostHandStillReportsGripForRealHomeCancellation) {
  auto& left = data["controllers"]["left"];
  left["tracked"] = false;
  ASSERT_TRUE(Parse());
  EXPECT_TRUE(frame.hands.empty());
  EXPECT_TRUE(frame.grip_pressed);
  left["buttons"][1]["p"] = false;
  ASSERT_TRUE(Parse());
  EXPECT_FALSE(frame.grip_pressed);
  EXPECT_EQ(frame.released.count("left"), 1u);
}
TEST_F(Protocol, OptionalClientTimeIsPerMotionFrame) {
  data["t_client"] = 1024.125;
  ASSERT_TRUE(Parse());
  EXPECT_DOUBLE_EQ(frame.client_time_ms, 1024.125);
  data.removeMember("t_client");
  ASSERT_TRUE(Parse());
  EXPECT_DOUBLE_EQ(frame.client_time_ms, 0.);
  data["t_client"] = "12";
  ASSERT_TRUE(Parse());
  EXPECT_DOUBLE_EQ(frame.client_time_ms, 0.);
  data["t_client"] = -10;
  ASSERT_TRUE(Parse());
  EXPECT_DOUBLE_EQ(frame.client_time_ms, 0.);
  EXPECT_DOUBLE_EQ(timestamp, -10.);
  EXPECT_EQ(frame.hands.size(), 1u);
  data["type"] = "ping";
  data["t_client"] = 123;
  EXPECT_FALSE(Parse());
  EXPECT_DOUBLE_EQ(timestamp, 123.);
  EXPECT_DOUBLE_EQ(frame.client_time_ms, 0.);
}

TEST_F(Protocol, NoFakeHands) {
  auto& hand = data["controllers"]["left"];
  hand["emulated"] = true;
  Parse();
  EXPECT_TRUE(frame.hands.empty());
  hand["emulated"] = false;
  hand["position"][0] = .05;
  hand["position"][2] = 0;
  for (int i = 0; i < 4; i++) hand["orientation"][i] = .5;
  Parse();
  EXPECT_TRUE(frame.hands.empty());
}
TEST_F(Protocol, BadViewerAndQuaternion) {
  data["viewer"]["orientation"][3] = 0;
  Parse();
  EXPECT_TRUE(frame.hands.empty());
  data["viewer"]["orientation"][3] = 1;
  data["viewer"]["emulated"] = true;
  Parse();
  EXPECT_TRUE(frame.hands.empty());
}
TEST_F(Protocol, MalformedInputDisengages) {
  ASSERT_TRUE(Parse());
  ASSERT_FALSE(frame.hands.empty());
  EXPECT_TRUE(QuestProtocol::Decode("{", frame, timestamp));
  EXPECT_TRUE(frame.hands.empty());
  data["controllers"]["left"]["buttons"][0] = 7;
  Parse();
  EXPECT_TRUE(frame.hands.empty());
}
TEST_F(Protocol, MissingPoseReportsCauseAndPreservesExplicitRelease) {
  auto& left = data["controllers"]["left"];
  left["tracked"] = false;
  left["buttons"][1]["p"] = false;
  data["controllers"]["right"] = left;
  data["controllers"]["right"]["tracked"] = true;
  ASSERT_TRUE(Parse());
  EXPECT_EQ(frame.hands.count("left"), 0u);
  EXPECT_EQ(frame.hands.count("right"), 1u);
  EXPECT_EQ(frame.released.count("left"), 1u);
  EXPECT_EQ(frame.tracking_errors.at("left"), "WebXR 没有返回位姿");
  left["tracked"] = true;
  left["emulated"] = true;
  left["buttons"][1]["p"] = true;
  left["buttons"][3]["p"] = true;
  ASSERT_TRUE(Parse());
  EXPECT_EQ(frame.raw_sticks, 1u);
  EXPECT_EQ(frame.hands.count("left"), 0u);
  EXPECT_EQ(frame.released.count("left"), 0u);
  EXPECT_EQ(frame.tracking_errors.at("left"), "WebXR 推算位姿");
  left["emulated"] = false;
  left["buttons"][3]["p"] = 2;
  ASSERT_TRUE(Parse());
  EXPECT_EQ(frame.tracking_errors.at("left"), "手柄按键或轴数据无效");
}

TEST_F(Protocol, HeartbeatIsNotMotion) {
  data["type"] = "ping";
  EXPECT_FALSE(Parse());
  EXPECT_EQ(timestamp, 10);
}
TEST_F(Protocol, FeedbackUsesActualJointCount) {
  MockRobot r(1, 6);
  TeleopStatus status;
  status.robot = r.state;
  status.returning = {0};
  r.model.servo_topic = true;
  status.robot.servo_samples = 42;
  status.input_hz = 90.;
  status.input_age_ms = 3.;
  status.input_jitter_ms = 1.1;
  status.robot.servo_hz = 200.;
  status.robot.servo_input_age_ms = 8.;
  status.robot.servo_jitter_ms = .24;
  status.braking = true;
  auto out = QuestProtocol::Encode(status, r.model);
  EXPECT_EQ(out["returning"].asUInt(), 2u);
  EXPECT_EQ(out["right_qpos"].size(), 6u);
  EXPECT_FALSE(out.isMember("left_qpos"));
  EXPECT_EQ(out["motion"], "servoline");
  EXPECT_EQ(out["transport"], "topic");
  EXPECT_EQ(out["servo_samples"].asUInt64(), 42u);
  EXPECT_DOUBLE_EQ(out["input_hz"].asDouble(), 90.);
  EXPECT_DOUBLE_EQ(out["input_age_ms"].asDouble(), 3.);
  EXPECT_DOUBLE_EQ(out["input_jitter_ms"].asDouble(), 1.1);
  EXPECT_DOUBLE_EQ(out["servo_hz"].asDouble(), 200.);
  EXPECT_DOUBLE_EQ(out["servo_jitter_ms"].asDouble(), .24);
  EXPECT_DOUBLE_EQ(out["servo_input_age_ms"].asDouble(), 8.);
  EXPECT_TRUE(out["braking"].asBool());
}
TEST_F(Protocol, HapticEventsRemainStableAcrossRepeatedReplies) {
  MockRobot robot;
  TeleopStatus status;
  status.haptic_events = {{"left", 4}, {"right", 1}};
  status.target_rejected = true;
  status.error = -305002;
  const auto data = QuestProtocol::Encode(status, robot.model);
  EXPECT_TRUE(data["target_rejected"].asBool());
  EXPECT_EQ(data["error"].asInt(), -305002);
  EXPECT_EQ(data["left_haptic_seq"].asUInt64(), 4u);
  EXPECT_EQ(data["right_haptic_seq"].asUInt64(), 1u);
  EXPECT_EQ(data, QuestProtocol::Encode(status, robot.model));
}
}  // namespace modi_vr_teleop
