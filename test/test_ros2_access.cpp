#include <gtest/gtest.h>

#include "communication/quest_protocol.hpp"
#include "mock_robot.hpp"
#include "robot/drivers/ros2_control_interface/ros2_access.hpp"

namespace modi_vr_teleop {
namespace {
using namespace std::chrono_literals;

TEST(Ros2AccessTest, LocalClockRequiresIsolatedExplicitSession) {
  auto parse = [](const char *clock, const char *local, const char *loop) {
    return Ros2Access::Parse("1", "both", clock, "1", false, nullptr, local, loop);
  };
  EXPECT_TRUE(parse(nullptr, "1", "1").real);
  EXPECT_THROW(parse("/tmp/offset", "1", "1"), std::invalid_argument);
  EXPECT_THROW(parse(nullptr, "1", "0"), std::invalid_argument);
  EXPECT_THROW(parse(nullptr, "0", "1"), std::invalid_argument);
  EXPECT_THROW(parse(nullptr, "1", nullptr), std::invalid_argument);
}

TEST(Ros2AccessTest, OfflineIsDefaultAndInvalidRealSettingsAreRejected) {
  const auto fake = Ros2Access::Parse(nullptr, nullptr, nullptr, nullptr, true);
  EXPECT_FALSE(fake.real);
  const char *clock = "/tmp/test-clock";
  auto invalid = [](const char *flag, const char *side, const char *file,
                    const char *pose = "1", bool grip = false) {
    EXPECT_THROW(Ros2Access::Parse(flag, side, file, pose, grip),
                 std::invalid_argument);
  };
  invalid(nullptr, "left", clock);
  invalid("0", "left", clock);
  invalid("1", nullptr, clock);
  invalid("1", "LEFT", clock);
  invalid("1", "both ", clock);
  invalid("1", "right", nullptr);
  invalid("1", "right", "relative");
  invalid(nullptr, nullptr, nullptr, "0");
  invalid("1", "right", clock, nullptr);
  invalid("1", "right", clock, "0");
  invalid("1", "right", clock, "1 ");
  EXPECT_FALSE(Ros2Access::Parse(nullptr, nullptr, nullptr, "1", true).real);
  invalid("1", "right", clock, "1", true);
  invalid("1", "both", clock, "1", true);
  EXPECT_TRUE(
      Ros2Access::Parse("1", "both", clock, "1", true, "1").board_grippers);
  EXPECT_THROW(Ros2Access::Parse("1", "right", clock, "1", true, "1"),
               std::invalid_argument);
  EXPECT_THROW(Ros2Access::Parse("1", "both", clock, "1", false, "1"),
               std::invalid_argument);
  EXPECT_THROW(Ros2Access::Parse(nullptr, nullptr, nullptr, "1", true, "1"),
               std::invalid_argument);
}

TEST(Ros2AccessTest, ExplicitRealMarkerIsPerFrame) {
  Json::Value message(Json::objectValue);
  message["type"] = "xr_frame";
  message["controllers"] = Json::objectValue;
  QuestFrame frame;
  double timestamp;
  for (const char *kind : {"sample_fake", "sample_real", "other", ""}) {
    message["real_control"] = std::string_view(kind) == "sample_real";
    if (*kind)
      message["robot"] = kind;
    else
      message.removeMember("robot");
    ASSERT_TRUE(
        QuestProtocol::Decode(message.toStyledString(), frame, timestamp));
    EXPECT_EQ(frame.real_control, std::string_view(kind) == "sample_real");
    EXPECT_FALSE(frame.stick_home);
    message["stick_home"] = true;
    ASSERT_TRUE(
        QuestProtocol::Decode(message.toStyledString(), frame, timestamp));
    EXPECT_EQ(frame.stick_home, frame.real_control);
    message.removeMember("stick_home");
  }
}

TEST(Ros2AccessTest, DisabledArmNeverClutchesAndUntaggedFramesDisarm) {
  for (const auto side : {"left", "right", "both"}) {
    const auto access = Ros2Access::Parse("1", side, "/file", "1", false);
    MockRobot robot;
    auto &model = robot.model;
    model.real_control = true;
    model.model = "sample_real";
    model.relative_hand_pose = true;
    model.independent_arms = model.servo_topic = true;
    for (std::size_t i = 0; i < 2; ++i) {
      model.arms[i].input_enabled = access.enabled[i];
      model.arms[i].home.clear();
    }
    robot.state.can_home = false;
    TeleopController controller(robot, {});
    QuestFrame frame{std::chrono::steady_clock::time_point(10s),
                     0,
                     {{"left", {}}, {"right", {}}}};
    auto step = [&](bool tagged, bool grip, bool stick = false) {
      frame.stamp += 10ms;
      frame.selected_robot = model.model;
      frame.real_control = tagged;
      for (auto &[hand, sample] : frame.hands) {
        sample.grip = grip;
        sample.trigger = 1.;
        sample.stick = stick;
      }
      controller.Submit(frame);
      return controller.Tick(frame.stamp);
    };
    step(false, false);
    step(false, true);
    EXPECT_TRUE(robot.goals.empty());
    step(true, false);
    step(true, false, true);
    EXPECT_TRUE(robot.homes.empty());
    step(true, false);
    const auto feedback = QuestProtocol::Encode(step(true, true), model);
    EXPECT_EQ(feedback["robot"].asString(), "sample_real");
    ArmSelection expected;
    for (std::size_t i = 0; i < 2; ++i) {
      const auto &key = model.arms[i].hand;
      const bool selected = key == side || std::string_view(side) == "both";
      if (selected)
        expected.push_back(i);
      EXPECT_EQ(feedback[key + "_enabled"].asBool(), selected);
      EXPECT_EQ(feedback[key + "_engaged"].asBool(), selected);
      EXPECT_EQ(feedback[key + "_qpos"].size(), 7u);
    }
    ASSERT_FALSE(robot.active_arms.empty());
    EXPECT_EQ(robot.active_arms.back(), expected);
    EXPECT_EQ(robot.reanchors.back(), expected);
    const auto sent = robot.goals.size();
    step(false, true);
    EXPECT_EQ(robot.stops, 1);
    step(true, true);
    EXPECT_EQ(robot.goals.size(), sent);
    EXPECT_TRUE(robot.gripper_commands.empty());
    EXPECT_TRUE(robot.gripper_stops.empty());
  }
}

class RealHomeTest : public testing::Test {
protected:
  MockRobot robot;
  QuestFrame frame{std::chrono::steady_clock::time_point(10s),
                   0,
                   {{"left", {}}, {"right", {}}}};
  TeleopController controller{robot, {}};

  void SetUp() override {
    auto &model = robot.model;
    model.model = "sample_real";
    model.relative_hand_pose = true;
    model.independent_arms = model.servo_topic = true;
    frame.selected_robot = model.model;
    model.real_control = true;
    frame.real_control = frame.stick_home = true;
    frame.client_time_ms = 100;
  }

  void Queue(int ms = 10) {
    frame.stamp += std::chrono::milliseconds(ms);
    frame.client_time_ms += ms;
    robot.state.feedback_stamp = frame.stamp.time_since_epoch();
    controller.Submit(frame);
  }

  const TeleopStatus &Step(int ms = 10) {
    Queue(ms);
    return controller.Tick(frame.stamp);
  }

  void Start() {
    Step();
    frame.hands["left"].stick = true;
    ASSERT_EQ(Step().returning, ArmSelection{0});
    robot.state.busy = true;
    frame.hands["left"].stick = false;
  }
};

TEST_F(RealHomeTest, ClickOnceAndRenewOnlyOnNewFramesThenClickAgainToStop) {
  Start();
  EXPECT_FALSE(controller.Tick(frame.stamp + 5ms).returning.empty());
  ASSERT_EQ(robot.home_updates.size(), 1u);
  EXPECT_EQ(robot.home_updates.back(), frame.stamp);
  EXPECT_FALSE(Step().returning.empty());
  ASSERT_EQ(robot.home_updates.size(), 2u);
  EXPECT_EQ(robot.home_updates.back(), frame.stamp);
  frame.hands["left"].stick = true;
  EXPECT_TRUE(Step().returning.empty());
  EXPECT_EQ(robot.stops, 1);
  EXPECT_EQ(robot.home_updates.size(), 2u);
  EXPECT_EQ(robot.homes.size(), 1u);
  EXPECT_TRUE(robot.goals.empty());
}

TEST_F(RealHomeTest, BothPressedInOneFrameAndSelectedTrackingLossCancels) {
  Step();
  frame.hands["left"].stick = frame.hands["right"].stick = true;
  EXPECT_EQ(Step().returning, (ArmSelection{0, 1}));
  frame.hands.erase("right");
  EXPECT_TRUE(Step().returning.empty());
  EXPECT_EQ(robot.stops, 1);
}

TEST_F(RealHomeTest, DisabledSideCannotReturnButItsGripAlwaysCancels) {
  robot.model.arms[0].input_enabled = false;
  auto status = QuestProtocol::Encode(Step(), robot.model);
  EXPECT_FALSE(status["left_home_enabled"].asBool());
  EXPECT_TRUE(status["right_home_enabled"].asBool());
  frame.hands["left"].stick = true;
  EXPECT_TRUE(Step().returning.empty());
  frame.hands["right"].stick = true;
  EXPECT_EQ(Step().returning, ArmSelection{1});
  frame.hands["left"].grip = true;
  EXPECT_TRUE(Step().returning.empty());
  EXPECT_EQ(robot.stops, 1);
  EXPECT_TRUE(robot.goals.empty());
}

TEST_F(RealHomeTest, GripFromUntrackedOtherHandAlsoCancels) {
  Start();
  frame.hands.erase("right");
  frame.grip_pressed = true;
  EXPECT_TRUE(Step().returning.empty());
  EXPECT_EQ(robot.stops, 1);
  EXPECT_TRUE(robot.goals.empty());
}

TEST_F(RealHomeTest, LegacyBrowserAndHeldStickCannotStartHome) {
  frame.stick_home = false;
  Step();
  frame.hands["left"].stick = true;
  Step();
  frame.stick_home = true;
  Step();
  Step();
  EXPECT_TRUE(robot.homes.empty());
}

TEST_F(RealHomeTest, QueuedSecondClickPreventsPublishingTheFirst) {
  Step();
  frame.hands["right"].stick = true;
  Queue();
  frame.hands["right"].stick = false;
  Queue();
  frame.hands["right"].stick = true;
  Step();
  EXPECT_TRUE(robot.homes.empty());
  EXPECT_TRUE(robot.home_updates.empty());
}

TEST_F(RealHomeTest, DuplicateClientTimeCannotRenew) {
  Start();
  frame.client_time_ms -= 10;
  EXPECT_TRUE(Step().returning.empty());
  EXPECT_EQ(robot.home_updates.size(), 1u);
  EXPECT_EQ(robot.stops, 1);
}

TEST_F(RealHomeTest, NoInputBrakesAtFiftyMilliseconds) {
  Start();
  EXPECT_FALSE(controller.Tick(frame.stamp + 49ms).returning.empty());
  EXPECT_TRUE(controller.Tick(frame.stamp + 50ms).returning.empty());
  EXPECT_EQ(robot.home_updates.size(), 1u);
  EXPECT_EQ(robot.stops, 1);
}

// XR continues at 72 Hz while delivery stalls, then queued packets catch up.
TEST_F(RealHomeTest, ExpiredBoardLeaseWithFreshLocalInputNeedsNewOrigin) {
  Step(14);
  frame.hands["left"].grip = true;
  Step(14);
  robot.state.busy = true;
  Step(14);
  robot.state.busy = false;
  robot.state.servo_expired = true;
  EXPECT_TRUE(Step(14).braking);
  EXPECT_EQ(robot.stops, 1);
  const auto sent = robot.goals.size();
  robot.state.servo_expired = false;
  robot.state.velocities[3] = .075;
  frame.hands["left"].pose.translation().x() = .06;
  for (int i = 0; i < 4; ++i) EXPECT_TRUE(Step(14).braking);
  EXPECT_EQ(robot.goals.size(), sent);
  robot.state.stop_settled = true;
  robot.state.velocities[3] = .101;
  EXPECT_TRUE(Step(14).braking);
  robot.state.velocities[3] = .075;
  EXPECT_FALSE(Step(14).braking);
  ASSERT_EQ(robot.goals.size(), sent + 1);
  EXPECT_EQ(robot.reanchors.back(), ArmSelection{0});
  EXPECT_TRUE(robot.goals.back()[0].matrix().isIdentity());
}

TEST_F(RealHomeTest, IdleAloneDoesNotAuthorizeReanchor) {
  Step(14);
  frame.hands["right"].grip = true;
  Step(14);
  robot.state.busy = true;
  Step(14);
  robot.state.busy = false;
  for (int i = 0; i < 6; ++i) EXPECT_FALSE(Step(14).braking);
  EXPECT_EQ(robot.stops, 0);
  EXPECT_TRUE(robot.reanchors.back().empty());
}

TEST_F(RealHomeTest, ReleaseCancelsBoardExpiryRejoin) {
  Step(14);
  frame.hands["right"].grip = true;
  Step(14);
  robot.state.servo_expired = true;
  EXPECT_TRUE(Step(14).braking);
  frame.hands["right"].grip = false;
  robot.state.servo_expired = false;
  robot.state.stop_settled = true;
  for (int i = 0; i < 5; ++i) EXPECT_FALSE(Step(14).engaged.at("right"));
  EXPECT_EQ(robot.goals.size(), 1u);
}

TEST_F(RealHomeTest, EmulatedHandCannotInterruptTheTrackingPeer) {
  Step(14);
  frame.hands["left"].grip = frame.hands["right"].grip = true;
  Step(14);
  robot.state.busy = true;
  frame.hands.erase("left");
  frame.tracking_errors["left"] = "WebXR 推算位姿";
  for (int i = 0; i < 12; ++i) {
    const auto prev = robot.goals.size();
    frame.hands["right"].pose.translation().y() += .002;
    const auto& step = Step(14);
    EXPECT_FALSE(step.braking);
    EXPECT_TRUE(step.engaged.at("right"));
    EXPECT_EQ(robot.goals.size(), prev + 1);
    EXPECT_EQ(robot.active_arms.back(), ArmSelection{1});
  }
  EXPECT_EQ(robot.stops, 0);
  frame.tracking_errors.clear();
  frame.hands["left"].grip = true;
  EXPECT_FALSE(Step(14).engaged.at("left"));
  EXPECT_EQ(robot.active_arms.back(), ArmSelection{1});
}

TEST_F(RealHomeTest, AShortHomePreflightCanWaitForNewMeasuredFeedback) {
  Start();
  robot.state.busy = false;
  for (int i = 0; i < 12; ++i) EXPECT_FALSE(Step().returning.empty());
  robot.state.busy = true;
  EXPECT_FALSE(Step().returning.empty());
  EXPECT_EQ(robot.homes.size(), 1u);
  EXPECT_EQ(robot.stops, 0);
}

TEST_F(RealHomeTest, VerifiedOcclusionDoesNotReplayHiddenDisplacement) {
  Step(14);
  frame.hands["left"].grip = true;
  Step(14);
  frame.hands.erase("left");
  frame.emulated_grips = 1;
  frame.tracking_errors["left"] = "WebXR 推算位姿";
  for (int i = 0; i < 33; ++i) {
    const auto& state = Step(14);
    ASSERT_TRUE(state.tracking.at("left").active);
    ASSERT_TRUE(robot.active_arms.back().empty());
  }
  const auto goals = robot.goals.size();
  frame.tracking_errors.clear();
  frame.emulated_grips = 0;
  frame.hands["left"].grip = true;
  frame.hands["left"].pose.translation().x() = .32;
  EXPECT_TRUE(Step(14).braking);
  EXPECT_EQ(robot.goals.size(), goals);
  EXPECT_FALSE(Step(14).braking);
  ASSERT_EQ(robot.goals.size(), goals + 1);
  EXPECT_EQ(robot.reanchors.back(), ArmSelection{0});
  EXPECT_TRUE(robot.goals.back()[0].matrix().isIdentity());
}

TEST_F(RealHomeTest, FailedGripEvidenceCannotBeRestoredByTheOtherHand) {
  Step(14);
  frame.hands["left"].grip = frame.hands["right"].grip = true;
  Step(14);
  frame.hands.erase("left");
  frame.grip_pressed = true;
  for (int i = 0; i < 16; ++i) {
    frame.emulated_grips = i == 8 ? 2u : 1u;
    Step(14);
  }
  frame.hands["left"].grip = true;
  frame.emulated_grips = 0;
  for (int i = 0; i < 4; ++i) {
    EXPECT_FALSE(Step(14).engaged.at("left"));
    EXPECT_EQ(robot.active_arms.back(), ArmSelection{1});
  }
  EXPECT_EQ(robot.stops, 0);
}

TEST_F(RealHomeTest, VerifiedClutchNeverSurvivesExtendedOcclusion) {
  Step(14);
  frame.hands["right"].grip = true;
  Step(14);
  frame.hands.erase("right");
  frame.emulated_grips = 2;
  for (int i = 0; i < 52; ++i) Step(14);
  frame.hands["right"].grip = true;
  frame.emulated_grips = 0;
  for (int i = 0; i < 3; ++i) EXPECT_FALSE(Step(14).engaged.at("right"));
}

TEST_F(RealHomeTest, GripReleaseDuringOcclusionAndPoseJumpCannotResume) {
  for (const bool release : {false, true}) {
    frame.hands["left"].grip = false;
    Step(14);
    frame.hands["left"].grip = true;
    ASSERT_TRUE(Step(14).engaged.at("left"));
    frame.hands.erase("left");
    frame.emulated_grips = 1;
    for (int i = 0; i < 11; ++i) Step(14);
    if (release) {
      frame.emulated_grips = 0;
      frame.released.insert("left");
      Step(14);
      frame.released.clear();
    }
    frame.emulated_grips = 0;
    frame.hands["left"].grip = true;
    Step(14);
    if (!release) frame.hands["left"].pose.translation().x() += .16;
    for (int i = 0; i < 3; ++i) EXPECT_FALSE(Step(14).engaged.at("left"));
  }
}

TEST_F(RealHomeTest, TimedGapDrainsBurstAndReanchorsAtRest) {
  Step(14);
  frame.hands["left"].grip = true;
  Step(14);
  ASSERT_EQ(robot.goals.size(), 1u);
  ASSERT_TRUE(controller.Tick(frame.stamp + 50ms).braking);
  EXPECT_EQ(robot.stops, 1);
  robot.state.velocities[1] = .1;
  frame.hands["left"].pose.translation().x() = .21;
  frame.client_time_ms -= 56;
  EXPECT_TRUE(Step(70).braking);
  for (int i = 0; i < 4; ++i) {
    frame.client_time_ms += 13;
    EXPECT_TRUE(Step(1).braking);
  }
  EXPECT_TRUE(Step(10).braking);
  EXPECT_TRUE(Step(14).braking);
  ASSERT_EQ(robot.goals.size(), 1u);
  robot.state.velocities[1] = 0.;
  const auto &back = Step(14);
  EXPECT_FALSE(back.braking);
  EXPECT_TRUE(back.engaged.at("left"));
  ASSERT_EQ(robot.goals.size(), 2u);
  EXPECT_EQ(robot.reanchors.back(), ArmSelection{0});
  EXPECT_TRUE(robot.goals.back()[0].matrix().isIdentity());
}

TEST_F(RealHomeTest, TimedGripGapCannotPassAReleaseOrDisconnect) {
  Step();
  frame.hands["left"].grip = true;
  Step();
  controller.Tick(frame.stamp + 50ms);
  frame.client_time_ms -= 45;
  frame.hands["left"].grip = false;
  EXPECT_FALSE(Step(59).engaged.at("left"));
  Step();
  EXPECT_EQ(robot.goals.size(), 1u);
  frame.hands["left"].grip = true;
  Step();
  controller.Tick(frame.stamp + 50ms);
  controller.Submit(QuestFrame{});
  EXPECT_FALSE(controller.Tick(frame.stamp + 55ms).engaged.at("left"));
  for (int i = 0; i < 10; ++i) EXPECT_FALSE(Step().engaged.at("left"));
}

TEST_F(RealHomeTest, ContinuousRecordedGripAfterDelayedBurstOnlySetsANewOrigin) {
  Step(14);
  frame.hands["left"].grip = frame.hands["right"].grip = true;
  Step(14);
  controller.Tick(frame.stamp + 50ms);
  robot.state.feedback_stamp += 50ms;
  EXPECT_TRUE(controller.Tick(frame.stamp + 105ms).braking);
  ASSERT_EQ(robot.stops, 1);
  frame.hands["left"].pose.translation().x() = .025;
  frame.client_time_ms -= 147;
  ASSERT_TRUE(Step(161).braking);
  for (int i = 0; i < 10; ++i) {
    frame.hands["left"].pose.translation().x() += .025;
    frame.client_time_ms += 13;
    Queue(1);
  }
  EXPECT_EQ(robot.goals.size(), 1u);
  frame.client_time_ms += 13;
  const auto &out = Step(1);
  ASSERT_FALSE(out.braking);
  ASSERT_EQ(robot.goals.size(), 2u);
  EXPECT_TRUE(robot.goals.back()[0].matrix().isIdentity());
  EXPECT_TRUE(robot.goals.back()[1].matrix().isIdentity());
  EXPECT_EQ(robot.reanchors.back(), (ArmSelection{0, 1}));
}

TEST_F(RealHomeTest, BurstCanCatchUpBeforeEncodersReachRest) {
  Step(14);
  frame.hands["left"].grip = true;
  Step(14);
  controller.Tick(frame.stamp + 50ms);
  robot.state.velocities[2] = .047;
  frame.client_time_ms -= 108;
  ASSERT_TRUE(Step(122).braking);
  for (int i = 0; i < 8; ++i) {
    frame.client_time_ms += 13;
    Queue(1);
  }
  for (int i = 0; i < 27; ++i) ASSERT_TRUE(Step(14).braking);
  EXPECT_EQ(robot.goals.size(), 1u);
  robot.state.velocities[2] = .009;
  EXPECT_FALSE(Step(14).braking);
  ASSERT_EQ(robot.goals.size(), 2u);
  EXPECT_EQ(robot.reanchors.back(), ArmSelection{0});
  EXPECT_TRUE(robot.goals.back()[0].matrix().isIdentity());
}

TEST_F(RealHomeTest, NoContinuedGripAcrossSourceStallOrHardDrop) {
  for (int gap : {145, 200}) {
    Step(14);
    frame.hands["left"].grip = true;
    Step(14);
    ASSERT_TRUE(controller.Tick(frame.stamp + 50ms).braking);
    if (gap == 200) frame.client_time_ms -= 186;
    EXPECT_FALSE(Step(gap).engaged.at("left"));
    EXPECT_FALSE(Step().engaged.at("left"));
    frame.hands["left"].grip = false;
  }
}

TEST_F(RealHomeTest, QueuedReleaseOrLostPoseDuringLongGapDisarmsBoth) {
  for (int reason : {0, 1, 2, 3, 4, 5}) {
    frame.hands["left"].grip = frame.hands["right"].grip = false;
    Step(14);
    frame.hands["left"].grip = frame.hands["right"].grip = true;
    Step(14);
    ASSERT_TRUE(controller.Tick(frame.stamp + 50ms).braking);
    const auto old_count = robot.goals.size();
    frame.client_time_ms -= 122;
    Queue(136);
    if (reason == 0) frame.hands["right"].grip = false;
    if (reason == 1) frame.hands.erase("right");
    if (reason == 2) frame.hands["right"].stick = true;
    if (reason == 3) controller.Submit(QuestFrame{});
    if (reason == 4) frame.hands["right"].pose.translation().y() = .3;
    if (reason == 5) frame.hands["right"].pose.translation().x() = NAN;
    frame.client_time_ms += 13;
    Queue(1);
    frame.hands["right"].grip = true;
    frame.hands["right"].stick = false;
    frame.hands["right"].pose.setIdentity();
    frame.client_time_ms += 13;
    ASSERT_FALSE(Step(1).engaged.at("left"));
    for (int i = 0; i < 10; ++i) Step();
    EXPECT_EQ(robot.goals.size(), old_count);
    EXPECT_TRUE(robot.homes.empty());
  }
}

TEST_F(RealHomeTest, GrippersHaveNoExtendedClutchRetention) {
  robot.model.gripper_enabled = frame.gripper_control = true;
  Step();
  frame.hands["left"].grip = true;
  Step();
  ASSERT_TRUE(controller.Tick(frame.stamp + 50ms).braking);
  EXPECT_FALSE(controller.Tick(frame.stamp + 100ms).engaged.at("left"));
}

TEST_F(RealHomeTest, OnlyLocalHomePauseCanContinueSameArmFromFreshRest) {
  Start();
  Step(14);
  const auto &pause = controller.Tick(frame.stamp + 42ms);
  ASSERT_NE(pause.home_event.find("短暂停车"), std::string::npos);
  EXPECT_EQ(robot.stops, 1);
  EXPECT_EQ(robot.home_updates.size(), 2u);
  robot.state.busy = false;
  frame.client_time_ms -= 42;
  EXPECT_FALSE(Step(56).returning.empty());
  for (int i = 0; i < 3; ++i) {
    frame.client_time_ms += 13;
    Step(1);
  }
  Step(11);
  Step(14);
  ASSERT_EQ(robot.homes.size(), 1u);
  EXPECT_EQ(robot.home_updates.size(), 2u);
  ASSERT_NE(Step(14).home_event.find("继续回位"), std::string::npos);
  ASSERT_EQ(robot.homes.size(), 2u);
  EXPECT_EQ(robot.homes.back(), ArmSelection{0});
  EXPECT_EQ(robot.home_updates.size(), 3u);
  robot.state.busy = true;
  Step();
  frame.hands["left"].stick = true;
  EXPECT_TRUE(Step().returning.empty());
  EXPECT_EQ(robot.stops, 2);
}

TEST_F(RealHomeTest, HomePauseRequiresFreshFeedbackNoRestartFromCache) {
  Start();
  Step(14);
  controller.Tick(frame.stamp + 42ms);
  robot.state.busy = false;
  const auto stale = robot.state.feedback_stamp;
  for (int i = 0; i < 10; ++i) {
    frame.stamp += i ? 14ms : 44ms;
    frame.client_time_ms += 14.;
    controller.Submit(frame);
    controller.Tick(frame.stamp);
  }
  EXPECT_EQ(robot.homes.size(), 1u);
  robot.state.feedback_stamp = stale - 1ms;
  EXPECT_TRUE(controller.Tick(frame.stamp + 2ms).returning.empty());
  EXPECT_EQ(robot.homes.size(), 1u);
}

TEST_F(RealHomeTest, NewBusyFeedbackAfterPauseCancelsTheOriginalIntent) {
  Start();
  Step(14);
  controller.Tick(frame.stamp + 42ms);
  robot.state.busy = false;
  frame.client_time_ms -= 42;
  ASSERT_FALSE(Step(56).returning.empty());
  robot.state.busy = true;
  EXPECT_TRUE(Step(10).returning.empty());
  EXPECT_EQ(robot.homes.size(), 1u);
}

TEST_F(RealHomeTest, BusyFeedbackBlocksDelayedGripVerification) {
  Step();
  frame.hands["left"].grip = true;
  Step();
  controller.Tick(frame.stamp + 50ms);
  frame.client_time_ms -= 110;
  robot.state.busy = true;
  EXPECT_FALSE(Step(124).engaged.at("left"));
  EXPECT_EQ(robot.goals.size(), 1u);
}

TEST_F(RealHomeTest, PausedHomeGripOnEitherSideCancels) {
  Start();
  Step(14);
  controller.Tick(frame.stamp + 42ms);
  robot.state.busy = false;
  frame.client_time_ms -= 42;
  frame.hands["right"].grip = true;
  EXPECT_TRUE(Step(56).returning.empty());
  frame.hands["right"].grip = false;
  for (int i = 0; i < 12; ++i) Step();
  EXPECT_EQ(robot.homes.size(), 1u);
}

TEST_F(RealHomeTest, PausedHomeRawClickAlsoCancelsWhenTrackingMissing) {
  Start();
  Step(14);
  controller.Tick(frame.stamp + 42ms);
  frame.hands.erase("right");
  frame.raw_sticks = 2;
  frame.client_time_ms -= 42;
  EXPECT_TRUE(Step(56).returning.empty());
  EXPECT_EQ(robot.homes.size(), 1u);
}

TEST_F(RealHomeTest, PausedHomeNeverRestartsAfterHardTimeout) {
  Start();
  Step(14);
  controller.Tick(frame.stamp + 42ms);
  robot.state.busy = false;
  EXPECT_TRUE(controller.Tick(frame.stamp + 100ms).returning.empty());
  frame.client_time_ms -= 90;
  Step(104);
  for (int i = 0; i < 12; ++i) Step();
  EXPECT_EQ(robot.homes.size(), 1u);
  EXPECT_EQ(robot.home_updates.size(), 2u);
}

TEST_F(RealHomeTest, PausedHomeRequiresContinuousXr) {
  Start();
  Step(14);
  controller.Tick(frame.stamp + 42ms);
  robot.state.busy = false;
  EXPECT_TRUE(Step(60).returning.empty());
  EXPECT_EQ(robot.homes.size(), 1u);
}

TEST_F(RealHomeTest, PausedHomeNeverResumesAfterDriverFault) {
  Start();
  Step(14);
  controller.Tick(frame.stamp + 42ms);
  robot.state.busy = false;
  robot.feedback_error = -EIO;
  EXPECT_TRUE(controller.Tick(frame.stamp + 45ms).returning.empty());
  robot.feedback_error = 0;
  frame.client_time_ms -= 42;
  Step(56);
  for (int i = 0; i < 12; ++i) Step();
  EXPECT_EQ(robot.homes.size(), 1u);
}

TEST_F(RealHomeTest, MeasuredGoalSettlesAcrossInputGapWithoutLease) {
  Start();
  Step(14);
  robot.state.busy = false;
  std::fill_n(robot.state.joints.begin(), 7, .25);
  Step(14);
  const auto updates = robot.home_updates.size();
  robot.state.feedback_stamp += 10ms;
  EXPECT_FALSE(controller.Tick(frame.stamp + 10ms).returning.empty());
  robot.state.feedback_stamp += 50ms;
  EXPECT_EQ(controller.Tick(frame.stamp + 60ms).home_event, "left 已到位");
  EXPECT_EQ(robot.home_updates.size(), updates);
  EXPECT_EQ(robot.homes.size(), 1u);
}

TEST_F(RealHomeTest, LostModeAndFeedbackFaultCancel) {
  Start();
  frame.real_control = false;
  EXPECT_TRUE(Step().returning.empty());
  EXPECT_EQ(robot.stops, 1);
  frame.real_control = true;
  robot.state.busy = false;
  Start();
  robot.feedback_error = -EIO;
  EXPECT_TRUE(Step().returning.empty());
  EXPECT_EQ(robot.stops, 2);
}

TEST_F(RealHomeTest, FailedLeaseAndLongReturnCancelWithoutRearming) {
  Start();
  for (int i = 0; i < 1150; ++i)
    ASSERT_FALSE(Step(40).returning.empty());
  EXPECT_TRUE(Step().returning.empty());
  EXPECT_EQ(robot.stops, 1);
  robot.state.busy = false;
  Start();
  robot.home_error = -ESTALE;
  EXPECT_TRUE(Step().returning.empty());
  EXPECT_EQ(robot.stops, 2);
  EXPECT_EQ(robot.homes.size(), 2u);
}

TEST_F(RealHomeTest, EmulatedClickIsReportedOnceAndNeverQueued) {
  Step();
  frame.hands.erase("left");
  frame.tracking_errors["left"] = "WebXR 推算位姿";
  frame.raw_sticks = 1;
  EXPECT_EQ(Step().home_event, "left 未启动，WebXR 推算位姿");
  EXPECT_TRUE(Step().home_event.empty());
  frame.tracking_errors.clear();
  frame.hands["left"].stick = true;
  EXPECT_TRUE(Step().returning.empty());
  EXPECT_TRUE(robot.homes.empty());
  frame.hands["left"].stick = false;
  frame.raw_sticks = 0;
  Step();
  frame.hands["left"].stick = true;
  frame.raw_sticks = 1;
  EXPECT_EQ(Step().home_event, "left 请求已发送");
  ASSERT_EQ(robot.homes.size(), 1u);
}

TEST_F(RealHomeTest, OneEmulatedFrameOnSelectedHandCancelsWithoutRestart) {
  Start();
  frame.hands.erase("left");
  frame.tracking_errors["left"] = "WebXR 推算位姿";
  const auto &state = Step(14);
  EXPECT_TRUE(state.returning.empty());
  EXPECT_NE(state.home_event.find("left WebXR 推算位姿"), std::string::npos);
  EXPECT_EQ(robot.stops, 1);
  frame.tracking_errors.clear();
  frame.hands["left"].stick = false;
  robot.state.busy = false;
  Step(14);
  EXPECT_EQ(robot.homes.size(), 1u);
  EXPECT_EQ(robot.home_updates.size(), 1u);
}

TEST_F(RealHomeTest, LeftPoseLossDoesNotCancelRightHome) {
  Step();
  frame.hands["right"].stick = true;
  EXPECT_EQ(Step().returning, ArmSelection{1});
  robot.state.busy = true;
  frame.hands["right"].stick = false;
  frame.hands.erase("left");
  frame.tracking_errors["left"] = "WebXR 推算位姿";
  for (int i = 0; i < 9; ++i) {
    const auto &state = Step(14);
    EXPECT_EQ(state.returning, ArmSelection{1});
    EXPECT_TRUE(state.home_event.empty());
  }
  EXPECT_EQ(robot.stops, 0);
  frame.grip_pressed = true;
  EXPECT_NE(Step().home_event.find("侧握键"), std::string::npos);
  EXPECT_EQ(robot.stops, 1);
}

TEST_F(RealHomeTest, SevenEmulatedLeftFramesRequireReleaseBeforeRegrip) {
  Step(14);
  frame.hands["left"].grip = true;
  ASSERT_TRUE(Step(14).engaged.at("left"));
  frame.hands.erase("left");
  frame.tracking_errors["left"] = "WebXR 推算位姿";
  for (int i = 0; i < 7; ++i)
    Step(14);
  const auto &timeout = controller.Tick(frame.stamp + 4ms);
  const auto &loss = timeout.tracking.at("left");
  EXPECT_EQ(loss.frames, 7u);
  EXPECT_EQ(loss.duration_ms, 102);
  EXPECT_TRUE(loss.timed_out);
  EXPECT_FALSE(timeout.engaged.at("left"));
  EXPECT_FALSE(timeout.tracking.at("right").timed_out);
  frame.tracking_errors.clear();
  frame.hands["left"].grip = true;
  EXPECT_FALSE(Step(14).engaged.at("left"));
  frame.hands["left"].grip = false;
  Step(14);
  frame.hands["left"].grip = true;
  EXPECT_TRUE(Step(14).engaged.at("left"));
}

TEST_F(RealHomeTest, TimeGapAndEarlyStopGiveDifferentReasons) {
  Start();
  const auto &expired = controller.Tick(frame.stamp + 50ms);
  EXPECT_NE(expired.home_event.find("50 ms"), std::string::npos);
  robot.state.busy = false;
  Start();
  for (int i = 0; i < 10; ++i)
    Step();
  robot.state.busy = false;
  EXPECT_NE(Step().home_event.find("等待关节停稳"), std::string::npos);
  const auto updates = robot.home_updates.size();
  for (int i = 0; i < 19; ++i)
    ASSERT_FALSE(Step().returning.empty());
  const auto &end = Step();
  EXPECT_NE(end.home_event.find("尚未到位"), std::string::npos);
  EXPECT_TRUE(end.returning.empty());
  EXPECT_EQ(end.error, -EIO);
  EXPECT_EQ(robot.home_updates.size(), updates);
  EXPECT_EQ(robot.stops, 2);
}

TEST_F(RealHomeTest, ConfirmedCompletionClearsTheRealRequest) {
  Start();
  for (int i = 0; i < 10; ++i)
    Step();
  robot.state.busy = false;
  std::fill_n(robot.state.joints.begin(), 7, .25);
  EXPECT_NE(Step().home_event.find("等待关节停稳"), std::string::npos);
  for (int i = 0; i < 3; ++i)
    ASSERT_FALSE(Step().returning.empty());
  const auto &status = Step();
  EXPECT_EQ(status.home_event, "left 已到位");
  EXPECT_TRUE(status.returning.empty());
  EXPECT_EQ(status.error, 0);
  EXPECT_EQ(robot.stops, 1);
  EXPECT_EQ(robot.homes.size(), 1u);
}

TEST_F(RealHomeTest, NoStartResponseNeverResendsTheJointGoal) {
  Start();
  robot.state.busy = false;
  for (int i = 0; i < 18; ++i)
    ASSERT_FALSE(Step().returning.empty());
  const auto &end = Step();
  EXPECT_NE(end.home_event.find("未确认启动"), std::string::npos);
  EXPECT_TRUE(end.returning.empty());
  EXPECT_EQ(end.error, -ETIMEDOUT);
  EXPECT_EQ(robot.stops, 1);
  Step();
  EXPECT_EQ(robot.homes.size(), 1u);
  EXPECT_TRUE(robot.goals.empty());
}

TEST_F(RealHomeTest, IdleBeforeMeasuredGoalWaitsWithoutRenewing) {
  Start();
  for (int i = 0; i < 12; ++i)
    Step();
  robot.state.busy = false;
  robot.state.can_home = false;
  std::fill_n(robot.state.joints.begin(), 7, .24);
  const auto updates = robot.home_updates.size();
  EXPECT_NE(Step().home_event.find("等待关节停稳"), std::string::npos);
  EXPECT_EQ(robot.stops, 1);
  for (int i = 0; i < 10; ++i)
    ASSERT_FALSE(Step().returning.empty());
  std::fill_n(robot.state.joints.begin(), 7, .25);
  // 即使位置已进入容差，速度未停稳也不能报成功。
  for (int i = 0; i < 10; ++i)
    ASSERT_FALSE(Step().returning.empty());
  robot.state.can_home = true;
  ASSERT_FALSE(Step().returning.empty());
  ASSERT_FALSE(Step(20).returning.empty());
  const auto &end = Step(20);
  EXPECT_EQ(end.home_event, "left 已到位");
  EXPECT_EQ(end.error, 0);
  EXPECT_TRUE(end.returning.empty());
  EXPECT_EQ(robot.homes.size(), 1u);
  EXPECT_EQ(robot.home_updates.size(), updates);
  EXPECT_EQ(robot.stops, 1);
  EXPECT_TRUE(robot.goals.empty());
}

TEST_F(RealHomeTest, RepeatedAndOutOfOrderFeedbackCannotConfirmShortHome) {
  Start();
  robot.state.busy = false;
  std::fill_n(robot.state.joints.begin(), 7, .25);
  ASSERT_FALSE(Step().returning.empty());
  const auto stamp = robot.state.feedback_stamp;
  for (int i = 0; i < 6; ++i) {
    Queue();
    robot.state.feedback_stamp = stamp;
    ASSERT_FALSE(controller.Tick(frame.stamp).returning.empty());
  }
  // 单个跳到 70 ms 后的反馈也不能单独满足最小实测样本数。
  ASSERT_FALSE(Step().returning.empty());
  Queue();
  robot.state.feedback_stamp = stamp;
  const auto &end = controller.Tick(frame.stamp);
  EXPECT_TRUE(end.returning.empty());
  EXPECT_EQ(end.error, -ESTALE);
  EXPECT_NE(end.home_event.find("倒退"), std::string::npos);
  EXPECT_EQ(robot.stops, 1);
}

TEST_F(RealHomeTest, ShortHomeBetweenFeedbackFramesStillNeedsStablePosition) {
  Start();
  robot.state.busy = false;
  std::fill_n(robot.state.joints.begin(), 7, .25);
  ASSERT_FALSE(Step().returning.empty());
  ASSERT_FALSE(Step(20).returning.empty());
  robot.state.joints[3] = .24;
  ASSERT_FALSE(Step(20).returning.empty());
  robot.state.joints[3] = .25;
  ASSERT_FALSE(Step().returning.empty());
  ASSERT_FALSE(Step(20).returning.empty());
  EXPECT_EQ(Step(20).home_event, "left 已到位");
  EXPECT_EQ(robot.home_updates.size(), 1u);
  EXPECT_EQ(robot.stops, 1);
}

TEST_F(RealHomeTest, SecondClickWinsOverSameFrameCompletion) {
  Start();
  Step();
  robot.state.busy = false;
  std::fill_n(robot.state.joints.begin(), 7, .25);
  ASSERT_FALSE(Step().returning.empty());
  ASSERT_FALSE(Step(20).returning.empty());
  frame.hands["left"].stick = true;
  const auto &end = Step(20);
  EXPECT_TRUE(end.returning.empty());
  EXPECT_NE(end.home_event.find("再次按下摇杆"), std::string::npos);
  EXPECT_EQ(robot.homes.size(), 1u);
  EXPECT_EQ(robot.stops, 1);
}

TEST_F(RealHomeTest, MotionDuringSettlingTimesOutWithoutRearming) {
  Start();
  Step();
  robot.state.busy = false;
  robot.state.can_home = false;
  ASSERT_FALSE(Step().returning.empty());
  for (int i = 0; i < 24; ++i)
    ASSERT_FALSE(Step(40).returning.empty());
  const auto &end = Step(40);
  EXPECT_TRUE(end.returning.empty());
  EXPECT_NE(end.home_event.find("等待停稳超时"), std::string::npos);
  EXPECT_EQ(end.error, -ETIMEDOUT);
  EXPECT_EQ(robot.homes.size(), 1u);
  EXPECT_EQ(robot.stops, 1);
}

TEST_F(RealHomeTest, SettlingStillCancelsOnFeedbackFault) {
  Start();
  Step();
  robot.state.busy = false;
  std::fill_n(robot.state.joints.begin(), 7, .25);
  ASSERT_FALSE(Step().returning.empty());
  robot.feedback_error = -EIO;
  const auto &end = Step();
  EXPECT_TRUE(end.returning.empty());
  EXPECT_NE(end.home_event.find("故障"), std::string::npos);
  EXPECT_EQ(end.error, -EIO);
  EXPECT_EQ(robot.stops, 1);
}

TEST_F(RealHomeTest, FakeBothArmsMustReachTheGoal) {
  frame.real_control = robot.model.real_control = false;
  Step();
  frame.hands["left"].stick = frame.hands["right"].stick = true;
  ASSERT_EQ(Step().returning, (ArmSelection{0, 1}));
  robot.state.busy = true;
  Step();
  robot.state.busy = false;
  std::fill_n(robot.state.joints.begin(), 7, .25);
  for (int i = 0; i < 8; ++i)
    ASSERT_FALSE(Step().returning.empty());
  std::fill_n(robot.state.joints.begin() + 7, 7, .25);
  ASSERT_FALSE(Step().returning.empty());
  ASSERT_FALSE(Step(20).returning.empty());
  EXPECT_EQ(Step(20).home_event, "双臂 已到位");
  EXPECT_EQ(robot.homes.size(), 1u);
  EXPECT_EQ(robot.stops, 1);
}

} // namespace
} // namespace modi_vr_teleop
