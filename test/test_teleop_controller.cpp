#include <gtest/gtest.h>

#include <cerrno>

#include "control/teleop_controller.hpp"
#include "mock_robot.hpp"
namespace modi_vr_teleop {
using namespace std::chrono_literals;
class Control : public testing::Test {
 protected:
  MockRobot robot;
  // 保留同步驱动的 25 Hz 限频与拒绝回归用例。
  TeleopController control{robot, {1., 1.3, .25, 25., 200}};
  QuestFrame frame{std::chrono::steady_clock::time_point(10s),
                   0,
                   {{"left", {}}, {"right", {}}}};
  const TeleopStatus& Step(std::chrono::milliseconds interval = 10ms) {
    frame.stamp += interval;
    control.Submit(frame);
    return control.Tick(frame.stamp);
  }
  void Start() {
    Step();
    frame.hands["left"].grip = true;
    Step();
    frame.hands["left"].pose.translation().z() = -.05;
    Step();
    ASSERT_EQ(robot.goals.size(), 1u);
  }
};
/** @brief 实时取帧后才读时钟，仍拒绝越过本批采样时刻的无效输入。 */
TEST_F(Control, SamplesClockAfterTakingPendingFrames) {
  frame.stamp = std::chrono::steady_clock::now();
  control.Submit(frame);
  control.Tick();
  auto& left = frame.hands.at("left");
  left.grip = true;
  frame.stamp = std::chrono::steady_clock::now();
  control.Submit(frame);
  const auto& state = control.Tick();
  ASSERT_TRUE(state.engaged.at("left"));
  EXPECT_GE(state.input_age_ms, 0.);
  EXPECT_EQ(state.interruption, nullptr);

  const auto sampled = frame.stamp;
  frame.stamp += 1ms;
  control.Submit(frame);
  const auto& invalid = control.Tick(sampled);
  EXPECT_FALSE(invalid.engaged.at("left"));
  EXPECT_STREQ(invalid.interruption, "手柄帧时间晚于本次取帧");
}

TEST_F(Control, NoMotionOnStartupOrInitialGrip) {
  frame.hands["left"].grip = true;
  Step();
  Step();
  EXPECT_TRUE(robot.goals.empty());
  EXPECT_TRUE(robot.homes.empty());
}
/** @brief 禁用夹爪时仍反馈扳机值，启动时已握持也不能接管。 */
TEST_F(Control, GripperNeedsEnableAndFreshGrip) {
  auto& left = frame.hands.at("left");
  left.trigger = .7;
  left.grip = true;
  robot.model.gripper_enabled = true;
  Step();
  Step();
  left.grip = false;
  Step();
  robot.model.gripper_enabled = false;
  left.grip = true;
  EXPECT_DOUBLE_EQ(Step().closure.at("left"), .7);
  control.Reset();
  EXPECT_TRUE(robot.gripper_commands.empty());
  EXPECT_TRUE(robot.gripper_stops.empty());
}

/** @brief 空扳机握持不改变开度，接管后松食指张开，松侧键只停对应侧。 */
TEST_F(Control, GrippersFollowIndependently) {
  robot.model.gripper_enabled = true;
  robot.model.servo_topic = true;
  Step();
  auto& left = frame.hands.at("left");
  auto& right = frame.hands.at("right");
  left.grip = right.grip = true;
  Step();
  EXPECT_TRUE(robot.gripper_commands.empty());
  left.trigger = .5;
  right.trigger = 1.;
  Step();
  ASSERT_EQ(robot.gripper_commands.size(), 2u);
  EXPECT_EQ(robot.gripper_commands[0].arm_name, "left");
  EXPECT_DOUBLE_EQ(robot.gripper_commands[0].closure, .5);
  EXPECT_EQ(robot.gripper_commands[0].expires, frame.stamp + 50ms);
  EXPECT_EQ(robot.gripper_commands[1].arm_name, "right");
  EXPECT_DOUBLE_EQ(robot.gripper_commands[1].closure, 1.);
  left.trigger = 0.;
  Step();
  ASSERT_EQ(robot.gripper_commands.size(), 4u);
  EXPECT_DOUBLE_EQ(robot.gripper_commands[2].closure, 0.);
  left.grip = false;
  Step();
  Step();
  ASSERT_EQ(robot.gripper_stops.size(), 1u);
  EXPECT_EQ(robot.gripper_stops.front(), "left");
  EXPECT_EQ(robot.gripper_commands.back().arm_name, "right");
  control.Reset();
  ASSERT_EQ(robot.gripper_stops.size(), 2u);
  EXPECT_EQ(robot.gripper_stops.back(), "right");
}

/** @brief 一侧松手导致双臂制动，另一侧夹爪仍处理新扳机值。 */
TEST_F(Control, ActiveGripperReceivesFreshInputWhileArmsBrake) {
  robot.model.gripper_enabled = true;
  robot.model.servo_topic = true;
  Step();
  auto& left = frame.hands.at("left");
  auto& right = frame.hands.at("right");
  left.grip = right.grip = true;
  left.trigger = right.trigger = .8;
  Step();
  left.pose.translation().z() = -.02;
  Step();
  ASSERT_FALSE(robot.goals.empty());
  const auto goals = robot.goals.size();
  robot.state.busy = true;
  left.grip = false;
  for (int i = 0; i < 8; ++i) {
    right.trigger = i == 7 ? 0. : .9;
    ASSERT_TRUE(Step().braking);
    ASSERT_EQ(robot.gripper_commands.back().arm_name, "right");
    EXPECT_EQ(robot.gripper_commands.back().expires, frame.stamp + 50ms);
  }
  EXPECT_DOUBLE_EQ(robot.gripper_commands.back().closure, 0.);
  EXPECT_EQ(robot.goals.size(), goals);
  EXPECT_EQ(robot.gripper_stops, (std::vector<std::string>{"left"}));
  right.grip = false;
  Step();
  EXPECT_EQ(robot.gripper_stops.back(), "right");
}

/** @brief 等待停止应答时仍握住的夹爪响应新帧，松开后不会被下一帧重新接管。 */
TEST_F(Control, OnlyHeldGripperCanUpdateWhileStopWaits) {
  robot.model.gripper_enabled = true;
  robot.model.servo_topic = true;
  Step();
  for (auto& pair : frame.hands) {
    pair.second.grip = true;
    pair.second.trigger = .8;
  }
  Step();
  frame.hands.at("left").pose.translation().z() = -.02;
  Step();
  frame.hands.at("left").grip = false;
  robot.during_stop = [&] {
    auto incoming = frame;
    const auto count = robot.gripper_commands.size();
    for (int i = 0; i < 8; ++i) {
      incoming.stamp += 10ms;
      incoming.hands.at("right").trigger = .3;
      control.Submit(incoming);
    }
    ASSERT_EQ(robot.gripper_commands.size(), count + 8);
    EXPECT_EQ(robot.gripper_commands.back().arm_name, "right");
    EXPECT_EQ(robot.gripper_commands.back().expires, incoming.stamp + 50ms);
    incoming.stamp += 10ms;
    incoming.hands.at("right").grip = false;
    control.Submit(incoming);
    EXPECT_EQ(robot.gripper_stops.back(), "right");
    incoming.stamp += 10ms;
    incoming.hands.at("right").grip = true;
    control.Submit(incoming);
    EXPECT_EQ(robot.gripper_commands.size(), count + 8);
  };
  Step();
  EXPECT_EQ(robot.stops, 1);
}

/** @brief 首次缺帧就停止缺失侧，整组断流再停止另一侧。 */
TEST_F(Control, GripperStopsOnTrackingLossAndInputTimeout) {
  robot.model.gripper_enabled = true;
  robot.model.servo_topic = true;
  Step();
  for (auto& pair : frame.hands) {
    pair.second.grip = true;
    pair.second.trigger = .4;
  }
  Step();
  frame.hands.erase("right");
  Step();
  ASSERT_EQ(robot.gripper_stops.size(), 1u);
  EXPECT_EQ(robot.gripper_stops.front(), "right");
  EXPECT_EQ(robot.gripper_commands.back().arm_name, "left");
  control.Tick(frame.stamp + 51ms);
  ASSERT_EQ(robot.gripper_stops.size(), 2u);
  EXPECT_EQ(robot.gripper_stops.back(), "left");
}

/** @brief 批内已释放的按键不触发夹爪，反馈超时取消已下发的目标。 */
TEST_F(Control, GripperDropsReleasedInputAndStopsOnFeedbackLoss) {
  robot.model.gripper_enabled = true;
  Step();
  auto& left = frame.hands.at("left");
  left.grip = true;
  left.trigger = .6;
  frame.stamp += 5ms;
  control.Submit(frame);
  left.grip = false;
  Step();
  EXPECT_TRUE(robot.gripper_commands.empty());
  left.grip = true;
  Step();
  ASSERT_EQ(robot.gripper_commands.size(), 1u);
  robot.feedback_error = -ETIMEDOUT;
  Step();
  ASSERT_EQ(robot.gripper_stops.size(), 1u);
  EXPECT_EQ(robot.gripper_stops.front(), "left");
  EXPECT_EQ(robot.gripper_commands.size(), 1u);
}

TEST_F(Control, KeepUnheldPose) {
  Start();
  EXPECT_NEAR(robot.goals.back()[0].translation().x(), .05, 1e-9);
  EXPECT_TRUE(robot.goals.back()[1].isApprox(robot.state.poses[1]));
}
/** @brief 到达工作空间边界后只清除受阻侧积累，持续握持反向立即响应。 */
TEST_F(Control, ServoAtBoundaryReversesWithoutRelease) {
  Start();
  robot.state.busy = true;
  for (int i = 0; i < 6; ++i) {
    robot.state.poses[1].translation().x() += .001;
    ASSERT_TRUE(Step(41ms).engaged.at("left"));
    ASSERT_EQ(robot.goals.size(), static_cast<std::size_t>(i + 2));
    EXPECT_DOUBLE_EQ(robot.periods.back(), .04);
    EXPECT_DOUBLE_EQ(robot.goals.back()[1].translation().x(), 0.);
  }
  frame.hands["left"].pose.translation().z() -= .02;
  Step(10ms);
  frame.hands["left"].pose.translation().z() += .01;
  const auto& status = Step(31ms);
  EXPECT_EQ(status.haptic_events.at("left"), 1u);
  EXPECT_NEAR(robot.goals.back()[0].translation().x(), -.01, 1.e-9);
  EXPECT_EQ(robot.stops, 0);
}

/** @brief 投影后仍能侧向移动和转腕，持续向外受限时只振动对应手柄。 */
TEST_F(Control, TopicProjectionPulsesOnlyForTheUnreachableDirection) {
  robot.model.servo_topic = true;
  Step();
  auto& left = frame.hands.at("left");
  auto& right = frame.hands.at("right");
  left.grip = right.grip = true;
  Step();
  for (int i = 0; i < 105; ++i) {
    robot.state.busy = i > 0;
    left.pose.translation().z() = -.03;
    left.pose.translation().x() -= .0004;
    right.pose.translation().z() -= .0004;
    left.pose.rotate(Eigen::AngleAxisd(.001, Eigen::Vector3d::UnitY()));
    if (i > 0) {
      ASSERT_FALSE(robot.goals.empty());
      robot.state.poses = robot.goals.back();
      robot.state.poses[0].translation().x() = 0.;
    }
    const auto& status = Step();
    EXPECT_FALSE(status.target_rejected);
    EXPECT_EQ(status.haptic_events.at("right"), 0u);
    if (i < 12) EXPECT_EQ(status.haptic_events.at("left"), 0u);
  }
  ASSERT_FALSE(robot.goals.empty());
  EXPECT_EQ(control.Tick(frame.stamp).haptic_events.at("left"), 3u);
  // 回拉后即使沿边界继续运动，也不再重复提醒。
  left.pose.translation().z() = 0.;
  for (int i = 0; i < 55; ++i) {
    left.pose.translation().x() -= .0004;
    robot.state.poses = robot.goals.back();
    robot.state.poses[0].translation().x() = 0.;
    EXPECT_EQ(Step().haptic_events.at("left"), 3u);
  }
  EXPECT_EQ(robot.stops, 0);
}

/** @brief 抵达可行边界后重对齐目标，仍须保留越界提示，松手即取消。 */
TEST_F(Control, TopicProjectionSurvivesCompletionAndClearsOnRelease) {
  robot.model.servo_topic = true;
  Start();
  robot.state.busy = true;
  Step();
  robot.state.busy = false;
  robot.state.finished = true;
  for (int i = 0; i < 65; ++i) Step();
  ASSERT_EQ(control.Tick(frame.stamp).haptic_events.at("left"), 2u);
  frame.hands["left"].grip = false;
  Step();
  frame.hands["left"].grip = true;
  for (int i = 0; i < 55; ++i) EXPECT_EQ(Step().haptic_events.at("left"), 2u);
}

/** @brief 伸直后静止、目标被清除时仍重复短振，跟踪丢失即撤销。 */
TEST_F(Control, TopicBoundaryRepeatsAfterClippingUntilTrackingLoss) {
  robot.model.servo_topic = true;
  Start();
  robot.state.busy = true;
  for (int i = 0; i < 96; ++i) Step();
  ASSERT_EQ(control.Tick(frame.stamp).haptic_events.at("left"), 3u);
  EXPECT_LT(robot.goals.back()[0].translation().norm(), 1.e-5);
  auto left = frame.hands.at("left");
  frame.hands.erase("left");
  Step();
  frame.hands["left"] = left;
  for (int i = 0; i < 60; ++i) EXPECT_EQ(Step().haptic_events.at("left"), 3u);
}

/** @brief 正常跟随的持续滞后、短暂停顿和微小静差不应误报为越界。 */
TEST_F(Control, TopicProgressAndSmallResidualDoNotPulse) {
  robot.model.servo_topic = true;
  Start();
  robot.state.busy = true;
  for (int i = 0; i < 100; ++i) {
    if (i > 7 && i < 90) robot.state.poses[0].translation().x() += .0006;
    EXPECT_EQ(Step().haptic_events.at("left"), 0u);
  }
  for (int i = 0; i < 50; ++i) EXPECT_EQ(Step().haptic_events.at("left"), 0u);
}

/** @brief 回位角度无效的手臂仍可参与遥操。 */
TEST_F(Control, InvalidHomeOnlyDisablesThatReturn) {
  robot.model.arms[0].home.clear();
  Step();
  frame.hands["left"].stick = true;
  Step();
  EXPECT_TRUE(robot.homes.empty());
  frame.hands["left"].stick = false;
  Start();
  EXPECT_EQ(robot.goals.size(), 1u);
}
TEST_F(Control, UnchangedGoalNotResent) {
  Start();
  robot.state.poses[1].translation().x() = .1;
  Step(41ms);
  Step(41ms);
  EXPECT_EQ(robot.goals.size(), 1u);
}
/** @brief 一直握住时，完成后停留不重发，继续移动以实测终点为基准。 */
TEST_F(Control, HoldAcrossCompletionResumesWithoutRelease) {
  Start();
  robot.state.busy = true;
  Step();
  robot.state.busy = false;
  robot.state.poses[0].translation().x() = .044;
  ASSERT_TRUE(Step(45ms).engaged.at("left"));
  for (int i = 0; i < 20; ++i) Step(50ms);
  ASSERT_EQ(robot.goals.size(), 1u);
  frame.hands["left"].pose.translation().z() -= .001;
  const auto& status = Step();
  ASSERT_EQ(status.accepted, 2u);
  EXPECT_NEAR(robot.goals.back()[0].translation().x(), .045, 1e-9);
  EXPECT_EQ(robot.stops, 0);
}

/** @brief 拒绝后旧指令完成，不能重放被拒的目标或吞掉等待发送的增量。 */
TEST_F(Control, CompletionAfterRejectionPreservesPendingDelta) {
  for (int code : {-305002, -303003}) {
    robot.model.target_rejection_codes = {code};
    Start();
    robot.state.busy = true;
    robot.follow_error = code;
    auto& hand = frame.hands.at("left");
    hand.pose.translation().z() -= .01;
    ASSERT_TRUE(Step(41ms).target_rejected);
    hand.pose.translation().z() += .002;
    hand.pose.rotate(Eigen::AngleAxisd(.01, Eigen::Vector3d::UnitY()));
    Step();
    robot.state.busy = false;
    robot.follow_error = 0;
    robot.state.poses[0].translation().x() = .047;
    robot.state.poses[0].linear() =
        Eigen::AngleAxisd(.05, Eigen::Vector3d::UnitX()).toRotationMatrix();
    const auto& status = Step(31ms);
    ASSERT_FALSE(status.target_rejected);
    ASSERT_TRUE(status.engaged.at("left"));
    ASSERT_EQ(robot.goals.size(), 3u);
    EXPECT_NEAR(robot.goals.back()[0].translation().x(), .045, 1e-9);
    const auto expected = Eigen::AngleAxisd(.013, Eigen::Vector3d::UnitZ()) *
                          robot.state.poses[0].linear();
    EXPECT_TRUE(robot.goals.back()[0].linear().isApprox(expected));
    Step(50ms);
    EXPECT_EQ(robot.goals.size(), 3u);
    hand.grip = false;
    Step(50ms);
    robot.goals.clear();
    robot.state.poses[0].setIdentity();
    hand.pose.setIdentity();
    Step(50ms);  // 松手停止后的限频窗口。
  }
}

/** @brief 短指令完成后继续累计尚未达到到位容差的手柄位移。 */
TEST_F(Control, SubmillimeterInputAccumulatesAcrossCompletions) {
  Start();
  robot.state.poses[0] = robot.goals.back()[0];
  for (int i = 0; i < 3; ++i) {
    robot.state.busy = true;
    Step();
    robot.state.busy = false;
    frame.hands["left"].pose.translation().z() -= .0002;
    Step(41ms);
  }
  ASSERT_EQ(robot.goals.size(), 4u);
  EXPECT_NEAR(robot.goals.back()[0].translation().x(), .0506, 1e-9);
}

/** @brief 短指令跳过忙碌反馈时，仍能从实测停点反向移动。 */
TEST_F(Control, ShortCommandFinishedBeforeBusyFeedback) {
  Start();
  robot.state.finished = true;
  robot.state.poses[0].translation().x() = .046;
  EXPECT_EQ(Step(41ms).interruption, nullptr);
  robot.model.target_rejection_codes = {-305002};
  robot.follow_error = -305002;
  robot.state.poses[0].translation().x() = .045;
  frame.hands["left"].pose.translation().z() -= .003;
  ASSERT_TRUE(Step(41ms).target_rejected);
  robot.follow_error = 0;
  frame.hands["left"].pose.translation().z() += .001;
  const auto& status = Step(41ms);
  EXPECT_EQ(status.interruption, nullptr);
  EXPECT_EQ(status.accepted, 2u);
  EXPECT_NEAR(robot.goals.back()[0].translation().x(), .044, 1e-9);
  EXPECT_EQ(robot.stops, 0);
}

TEST_F(Control, LatestGoalAndRateLimit) {
  Start();
  for (int i = 0; i < 3; i++) {
    frame.hands["left"].pose.translation().z() -= .01;
    Step();
  }
  EXPECT_EQ(robot.goals.size(), 1u);
  Step();
  ASSERT_EQ(robot.goals.size(), 2u);
  EXPECT_NEAR(robot.goals.back()[0].translation().x(), .08, 1e-9);
}
TEST_F(Control, ReleaseStopsImmediately) {
  Start();
  frame.hands["left"].grip = false;
  Step(1ms);
  EXPECT_EQ(robot.stops, 1);
  Step(80ms);
  EXPECT_EQ(robot.stops, 1);
}
TEST_F(Control, RotationScalePreservesTranslationAndHoldsWhenStill) {
  Start();
  auto& hand = frame.hands.at("left");
  for (int i = 1; i <= 12; ++i) {
    hand.pose.rotate(Eigen::AngleAxisd(.01, Eigen::Vector3d::UnitY()));
    hand.pose.translation().z() -= .001;
    Step();
    if (i % 4) continue;
    const auto& tip = robot.goals.back()[0];
    EXPECT_NEAR(Eigen::AngleAxisd(tip.linear()).angle(), i * .013, 1e-9);
    EXPECT_NEAR(tip.translation().x(), .05 + i * .001, 1e-9);
    EXPECT_TRUE(robot.goals.back()[1].isApprox(robot.state.poses[1]));
  }
  ASSERT_EQ(robot.goals.size(), 4u);
  Step(40ms);
  Step(40ms);
  EXPECT_EQ(robot.goals.size(), 4u);
  EXPECT_NEAR(Eigen::AngleAxisd(robot.goals.back()[0].linear()).angle(), .156,
              1e-9);
}
TEST_F(Control, DirectionReversalUsesSameScale) {
  Start();
  auto& hand = frame.hands.at("left");
  for (int i = 0; i < 4; ++i) {
    hand.pose.rotate(
        Eigen::AngleAxisd(i == 3 ? -.005 : .01, Eigen::Vector3d::UnitY()));
    Step();
  }
  EXPECT_NEAR(Eigen::AngleAxisd(robot.goals.back()[0].linear()).angle(), .0325,
              1e-9);
}
TEST_F(Control, RejectionDuringTurnRestoresLastAcceptedTarget) {
  robot.model.target_rejection_codes = {-305002};
  Start();
  auto& hand = frame.hands.at("left");
  for (int i = 0; i < 8; ++i) {
    if (i == 4) robot.follow_error = -305002;
    hand.pose.rotate(Eigen::AngleAxisd(.01, Eigen::Vector3d::UnitY()));
    Step();
  }
  EXPECT_TRUE(Step().target_rejected);
  robot.follow_error = 0;
  hand.pose.rotate(Eigen::AngleAxisd(-.01, Eigen::Vector3d::UnitY()));
  EXPECT_FALSE(Step(30ms).target_rejected);
  EXPECT_NEAR(Eigen::AngleAxisd(robot.goals.back()[0].linear()).angle(), .039,
              1e-9);
  EXPECT_EQ(robot.stops, 0);
}
TEST_F(Control, DisconnectMustRearm) {
  Start();
  control.Submit({});
  control.Tick(frame.stamp);
  Step();
  Step(50ms);
  EXPECT_EQ(robot.stops, 1);
  EXPECT_EQ(robot.goals.size(), 1u);
  frame.hands["left"].grip = false;
  Step();
  frame.hands["left"].grip = true;
  Step();
  Step();
  EXPECT_EQ(robot.goals.size(), 2u);
}
TEST_F(Control, TimeoutWithoutNewFrames) {
  Start();
  EXPECT_STREQ(control.Tick(frame.stamp + 201ms).interruption, "手柄输入超时");
  EXPECT_EQ(robot.stops, 1);
  EXPECT_EQ(Step(240ms).interruption, nullptr);
  Step();
  EXPECT_EQ(robot.goals.size(), 1u);
}
TEST_F(Control, FeedbackFailureStops) {
  Start();
  robot.feedback_error = -1;
  Step();
  EXPECT_EQ(robot.stops, 1);
  robot.feedback_error = 0;
  Step(50ms);
  Step();
  EXPECT_EQ(robot.goals.size(), 1u);
}
TEST_F(Control, LostHandStops) {
  Start();
  frame.hands.erase("left");
  EXPECT_STREQ(Step().interruption, "握持中的手柄跟踪丢失");
  EXPECT_EQ(robot.stops, 1);
}
TEST_F(Control, RejectedGoalStopsPreviousPlan) {
  Start();
  robot.follow_error = -8;
  frame.hands["left"].pose.translation().x() = .01;
  EXPECT_EQ(Step(50ms).error, -8);
  EXPECT_EQ(robot.stops, 1);
  Step(50ms);
  EXPECT_EQ(robot.goals.size(), 2u);
}
TEST_F(Control, RejectedPoseRollsBackAndReversesWithoutRegrip) {
  robot.model.target_rejection_codes = {-305002, -303002, -303003};
  Start();
  auto& hand = frame.hands.at("left");
  for (const int error : {-305002, -303002, -303003}) {
    hand.pose.translation().z() -= .03;
    robot.follow_error = error;
    const auto& status = Step(41ms);
    EXPECT_EQ(status.error, error);
    EXPECT_TRUE(status.target_rejected);
    EXPECT_TRUE(status.ready);
    EXPECT_TRUE(status.engaged.at("left"));
    EXPECT_EQ(status.accepted, 1u);
    EXPECT_EQ(status.haptic_events.at("left"), 1u);
    EXPECT_EQ(status.haptic_events.at("right"), 0u);
    EXPECT_EQ(robot.stops, 0);
    const auto attempts = robot.goals.size();
    Step(50ms);
    EXPECT_EQ(robot.goals.size(), attempts);
  }
  robot.follow_error = 0;
  hand.pose.translation().z() += .002;
  const auto& resumed = Step(41ms);
  EXPECT_EQ(resumed.accepted, 2u);
  EXPECT_FALSE(resumed.target_rejected);
  EXPECT_EQ(resumed.error, 0);
  EXPECT_NEAR(robot.goals.back()[0].translation().x(), .048, 1e-9);
  robot.follow_error = -303002;
  hand.pose.translation().z() -= .01;
  EXPECT_EQ(Step(41ms).haptic_events.at("left"), 2u);
  hand.grip = false;
  EXPECT_FALSE(Step().target_rejected);
  EXPECT_EQ(robot.stops, 1);
}
TEST_F(Control, FirstRejectionUsesMeasuredPoseAndPreservesRotationAxes) {
  robot.model.target_rejection_codes = {-305002};
  robot.state.poses[0].translation().x() = .4;
  Step();
  auto& hand = frame.hands.at("left");
  hand.grip = true;
  Step();
  frame.yaw = 1.;
  hand.pose.rotate(Eigen::AngleAxisd(.30, Eigen::Vector3d::UnitY()));
  robot.follow_error = -305002;
  EXPECT_TRUE(Step().target_rejected);
  Step(41ms);
  ASSERT_EQ(robot.goals.size(), 1u);
  robot.follow_error = 0;
  hand.pose.rotate(Eigen::AngleAxisd(-.02, Eigen::Vector3d::UnitY()));
  hand.pose.translation().z() += .002;
  EXPECT_EQ(Step(41ms).accepted, 1u);
  ASSERT_EQ(robot.goals.size(), 2u);
  const auto& target = robot.goals.back().at(0);
  EXPECT_NEAR(target.translation().x(), .398, 1e-9);
  EXPECT_TRUE(target.linear().isApprox(
      Eigen::AngleAxisd(-.026, Eigen::Vector3d::UnitZ()).toRotationMatrix()));
  EXPECT_EQ(robot.stops, 0);
}
TEST_F(Control, HeldOutsideRepeatsWithoutResendingAndStopsOnRecovery) {
  robot.model.target_rejection_codes = {-303002};
  Start();
  auto& hand = frame.hands.at("left");
  robot.follow_error = -303002;
  hand.pose.translation().z() -= .02;
  ASSERT_EQ(Step(41ms).haptic_events.at("left"), 1u);
  for (int i = 1; i <= 11; ++i) {
    const auto& status = Step(100ms);
    EXPECT_EQ(status.haptic_events.at("left"), 1u + i / 4);
    EXPECT_EQ(status.haptic_events.at("right"), 0u);
    EXPECT_TRUE(status.engaged.at("left"));
    EXPECT_EQ(robot.goals.size(), 2u);
  }
  // 在下一次振动到期的同一帧回到可达范围，不能再多振一次。
  hand.pose.translation().z() += .002;
  robot.follow_error = 0;
  EXPECT_FALSE(Step(100ms).target_rejected);
  EXPECT_NEAR(robot.goals.back()[0].translation().x(), .048, 1e-9);
  for (int i = 0; i < 6; ++i)
    EXPECT_EQ(Step(100ms).haptic_events.at("left"), 3u);
  EXPECT_EQ(robot.stops, 0);
}
TEST_F(Control, RepeatedRejectionsDoNotPostponePulseOrContinueAfterRelease) {
  robot.model.target_rejection_codes = {-305002};
  Start();
  auto& hand = frame.hands.at("left");
  robot.follow_error = -305002;
  for (int i = 0; i <= 16; ++i) {
    hand.pose.translation().z() -= .002;
    EXPECT_EQ(Step(50ms).haptic_events.at("left"), 1u + i / 8);
  }
  hand.grip = false;
  for (int i = 0; i < 6; ++i)
    EXPECT_EQ(Step(100ms).haptic_events.at("left"), 3u);
  EXPECT_EQ(robot.stops, 1);
}
TEST_F(Control, EachHandRepeatsOnItsOwnScheduleUntilTrackingIsLost) {
  robot.model.target_rejection_codes = {-303002};
  Step();
  for (auto& item : frame.hands) item.second.grip = true;
  Step();
  robot.follow_error = -303002;
  frame.hands.at("right").pose.translation().z() -= .02;
  Step();
  frame.hands.at("left").pose.translation().z() -= .02;
  Step(100ms);
  Step(150ms);
  const auto& right_due = Step(150ms);
  EXPECT_EQ(right_due.haptic_events.at("left"), 1u);
  EXPECT_EQ(right_due.haptic_events.at("right"), 2u);
  EXPECT_EQ(Step(100ms).haptic_events.at("left"), 2u);
  frame.hands.clear();
  for (int i = 0; i < 6; ++i) {
    const auto& lost = Step(100ms);
    EXPECT_EQ(lost.haptic_events.at("right"), 2u);
    EXPECT_EQ(lost.haptic_events.at("left"), 2u);
  }
}
TEST_F(Control, BimanualRejectionDoesNotReplayEitherTarget) {
  robot.model.target_rejection_codes = {-303002};
  Step();
  for (auto& item : frame.hands) item.second.grip = true;
  Step();
  for (auto& item : frame.hands) item.second.pose.translation().z() = -.02;
  robot.follow_error = -303002;
  const auto& status = Step();
  EXPECT_EQ(status.haptic_events.at("left"), 1u);
  EXPECT_EQ(status.haptic_events.at("right"), 1u);
  robot.follow_error = 0;
  frame.hands.at("right").pose.translation().z() += .001;
  EXPECT_EQ(Step(41ms).accepted, 1u);
  ASSERT_EQ(robot.goals.size(), 2u);
  EXPECT_TRUE(robot.goals.back()[0].isApprox(robot.state.poses[0]));
  EXPECT_NEAR(robot.goals.back()[1].translation().x(), -.001, 1e-9);
}
TEST_F(Control, RejectionRetainsTimeoutAndStopProtection) {
  robot.model.target_rejection_codes = {-305002};
  Start();
  robot.follow_error = -305002;
  frame.hands.at("left").pose.translation().z() -= .01;
  EXPECT_TRUE(Step(41ms).target_rejected);
  EXPECT_FALSE(control.Tick(frame.stamp + 201ms).ready);
  EXPECT_EQ(robot.stops, 1);
  robot.follow_error = 0;
  Step(220ms);
  Step(50ms);
  EXPECT_EQ(robot.goals.size(), 2u);
}
TEST_F(Control, OnlyMovingHandPulsesWhenBothGripsHeld) {
  robot.model.target_rejection_codes = {-303002};
  Step();
  for (auto& item : frame.hands) item.second.grip = true;
  Step();
  robot.follow_error = -303002;
  frame.hands.at("right").pose.translation().z() -= .02;
  const auto& first = Step();
  EXPECT_EQ(first.haptic_events.at("left"), 0u);
  EXPECT_EQ(first.haptic_events.at("right"), 1u);
  frame.hands.at("left").pose.translation().z() -= .02;
  const auto& second = Step(41ms);
  EXPECT_EQ(second.haptic_events.at("left"), 1u);
  EXPECT_EQ(second.haptic_events.at("right"), 1u);
  control.Reset();
  EXPECT_EQ(robot.stops, 0);
}
TEST_F(Control, ANewCommunicationFailureStillDisarmsAfterRejection) {
  robot.model.target_rejection_codes = {-305002};
  Start();
  robot.follow_error = -305002;
  frame.hands.at("left").pose.translation().z() -= .01;
  EXPECT_TRUE(Step(41ms).target_rejected);
  robot.feedback_error = -ETIMEDOUT;
  EXPECT_EQ(Step().error, -ETIMEDOUT);
  EXPECT_EQ(robot.stops, 1);
  robot.feedback_error = robot.follow_error = 0;
  frame.hands.at("left").pose.translation().z() += .02;
  EXPECT_FALSE(Step(41ms).engaged.at("left"));
  EXPECT_EQ(robot.goals.size(), 2u);
}
TEST_F(Control, PlannerFaultPulsesOnceAndStillStops) {
  robot.model.target_rejection_codes = {-303002};
  Start();
  robot.state.ready = false;
  robot.state.error = -303002;
  const auto& status = Step();
  EXPECT_EQ(status.haptic_events.at("left"), 1u);
  EXPECT_FALSE(status.engaged.at("left"));
  EXPECT_FALSE(status.target_rejected);
  EXPECT_EQ(robot.stops, 1);
  EXPECT_EQ(Step().haptic_events.at("left"), 1u);
  robot.state.ready = true;
  robot.state.error = 0;
  Step(50ms);
  EXPECT_EQ(robot.goals.size(), 1u);
}
TEST_F(Control, BusyNeverStopsSomeoneElse) {
  robot.state.busy = true;
  robot.state.can_home = false;
  Step();
  frame.hands["left"].grip = true;
  Step();
  Step();
  control.Reset();
  EXPECT_EQ(robot.stops, 0);
  EXPECT_TRUE(robot.goals.empty());
}
TEST_F(Control, HomeOnlyOnStickEdge) {
  frame.hands["right"].stick = true;
  Step();
  EXPECT_TRUE(robot.homes.empty());
  frame.hands["right"].stick = false;
  Step();
  frame.hands["right"].stick = true;
  Step();
  Step();
  ASSERT_EQ(robot.homes.size(), 1u);
  EXPECT_EQ(robot.homes[0], ArmSelection{1});
  frame.hands["left"].grip = true;
  Step();
  EXPECT_EQ(robot.stops, 1);
}
TEST_F(Control, HomeBothCancelLostHand) {
  Step();
  frame.hands["left"].stick = frame.hands["right"].stick = true;
  Step();
  ASSERT_EQ(robot.homes.size(), 1u);
  EXPECT_EQ(robot.homes[0], (ArmSelection{0, 1}));
  frame.hands.erase("right");
  Step();
  EXPECT_EQ(robot.stops, 1);
}
TEST_F(Control, NoHomeWhenGripping) {
  Step();
  frame.hands["left"].grip = frame.hands["right"].stick = true;
  Step();
  EXPECT_TRUE(robot.homes.empty());
}
TEST_F(Control, ExplicitRecoveryOnly) {
  robot.state.ready = false;
  robot.state.error = -303002;
  Step();
  Step();
  EXPECT_TRUE(robot.homes.empty());
  frame.hands["left"].stick = true;
  Step();
  EXPECT_EQ(robot.homes.size(), 1u);
}
TEST_F(Control, QueueOverflowStops) {
  Start();
  for (int i = 0; i < 35; i++) control.Submit(frame);
  control.Tick(frame.stamp);
  EXPECT_EQ(robot.stops, 1);
}
TEST_F(Control, PrecisionReanchors) {
  Start();
  auto& hand = frame.hands["left"];
  hand.precision = true;
  Step(50ms);
  hand.pose.translation().z() -= .04;
  Step();
  ASSERT_EQ(robot.goals.size(), 2u);
  EXPECT_NEAR(robot.goals.back()[0].translation().x(), .01, 1e-8);
}
TEST_F(Control, SingleArmSixAxes) {
  MockRobot r(1, 6);
  TeleopController single(r, {});
  single.Submit(frame);
  single.Tick(frame.stamp);
  frame.hands["right"].grip = true;
  for (int i = 0; i < 2; i++) {
    frame.stamp += 10ms;
    single.Submit(frame);
    single.Tick(frame.stamp);
  }
  ASSERT_EQ(r.goals.size(), 1u);
  EXPECT_EQ(r.goals[0].size(), 1u);
}
/** @brief 话题新帧按输入时间更新，停更不续租，松手和规划器故障都撤销目标。 */
TEST_F(Control, TopicUsesFrameDeadlineAndStopsOnReleaseAndFault) {
  robot.model.servo_topic = true;
  TeleopController topic(robot, {});
  for (int i = 0; i < 4; ++i) {
    frame.stamp += 4ms;
    frame.hands["right"].grip = i > 0;
    frame.hands["right"].pose.translation().z() = -.001 * i;
    topic.Submit(frame);
    topic.Tick(frame.stamp + 1ms);
  }
  ASSERT_EQ(robot.goals.size(), 2u);
  EXPECT_DOUBLE_EQ(robot.periods.back(), .005);
  EXPECT_EQ(robot.deadlines.back(), frame.stamp + 100ms);
  topic.Tick(frame.stamp + 20ms);
  EXPECT_EQ(robot.goals.size(), 2u);
  frame.hands["right"].grip = false;
  frame.stamp += 21ms;
  topic.Submit(frame);
  topic.Tick(frame.stamp);
  ASSERT_EQ(robot.stops, 1);
  frame.hands["right"].grip = true;
  for (int i = 0; i < 2; ++i) {
    frame.stamp += 12ms;
    topic.Submit(frame);
    topic.Tick(frame.stamp);
  }
  ASSERT_EQ(robot.goals.size(), 3u);
  robot.state.ready = false;
  robot.state.error = -305002;
  EXPECT_FALSE(topic.Tick(frame.stamp + 5ms).ready);
  EXPECT_EQ(robot.stops, 2);
}

/** @brief 一侧松手停止整组，另一侧只有收到新采样才会恢复。 */
TEST_F(Control, TopicReleaseWaitsForNextFrameOfHeldHand) {
  robot.model.servo_topic = true;
  ControlConfig cfg;
  cfg.min_cutoff_hz = 0.;
  TeleopController topic(robot, cfg);
  for (int i = 0; i < 4; ++i) {
    frame.stamp += 11ms;
    frame.hands["left"].grip = i > 0 && i < 3;
    frame.hands["right"].grip = i > 0;
    frame.hands["right"].pose.translation().z() -= .001;
    topic.Submit(frame);
    topic.Tick(frame.stamp);
  }
  ASSERT_EQ(robot.stops, 1);
  ASSERT_EQ(robot.goals.size(), 1u);
  EXPECT_TRUE(topic.Tick(frame.stamp + 5ms).engaged.at("right"));
  EXPECT_EQ(robot.goals.size(), 1u);
  robot.state.busy = true;
  frame.stamp += 11ms;
  topic.Submit(frame);
  const auto& stopping = topic.Tick(frame.stamp);
  EXPECT_EQ(stopping.interruption, nullptr);
  EXPECT_TRUE(stopping.engaged.at("right"));
  EXPECT_TRUE(stopping.braking);
  robot.state.busy = false;
  frame.stamp += 11ms;
  topic.Submit(frame);
  EXPECT_FALSE(topic.Tick(frame.stamp).braking);
  EXPECT_EQ(robot.goals.size(), 1u);
  frame.hands["right"].pose.translation().z() -= .001;
  frame.stamp += 11ms;
  topic.Submit(frame);
  topic.Tick(frame.stamp);
  ASSERT_EQ(robot.goals.size(), 2u);
  EXPECT_TRUE(robot.goals.back()[0].isApprox(robot.state.poses[0]));
  EXPECT_NEAR(robot.goals.back()[1].translation().x(), .001, 1e-9);
  EXPECT_EQ(robot.stops, 1);
}

/** @brief 重现左手掉一帧、右手仍握持且规划器处于忙状态。 */
TEST_F(Control, TopicOneHandGapFreezesOnlyThatArmAndReanchors) {
  robot.model.servo_topic = true;
  ControlConfig cfg;
  cfg.min_cutoff_hz = 0.;
  cfg.frequency_hz = 100.;
  TeleopController topic(robot, cfg);
  for (int i = 0; i < 3; ++i) {
    for (auto& item : frame.hands) {
      item.second.grip = i > 0;
      item.second.pose.translation().z() -= .01;
    }
    frame.stamp += 10ms;
    topic.Submit(frame);
    topic.Tick(frame.stamp);
  }
  ASSERT_EQ(robot.goals.size(), 1u);
  EXPECT_DOUBLE_EQ(robot.periods.back(), .01);
  robot.state.busy = true;
  robot.state.poses[0].translation().x() = .003;
  frame.hands.erase("left");
  frame.tracking_errors["left"] = "WebXR 推算位姿";
  frame.hands["right"].pose.translation().z() -= .01;
  frame.stamp += 10ms;
  topic.Submit(frame);
  const auto& lost = topic.Tick(frame.stamp);
  EXPECT_EQ(lost.interruption, nullptr);
  EXPECT_TRUE(lost.engaged.at("left"));
  EXPECT_TRUE(lost.engaged.at("right"));
  EXPECT_TRUE(lost.tracking.at("left").active);
  EXPECT_EQ(lost.tracking.at("left").frames, 1u);
  EXPECT_EQ(lost.tracking.at("left").reason, "WebXR 推算位姿");
  EXPECT_EQ(lost.tracking.at("right").frames, 0u);
  EXPECT_EQ(robot.stops, 0);
  EXPECT_EQ(topic.Tick(frame.stamp + 195us).interruption, nullptr);
  ASSERT_EQ(robot.goals.size(), 2u);
  EXPECT_EQ(robot.reanchors.back(), ArmSelection{0});
  EXPECT_TRUE(robot.goals.back()[0].isApprox(robot.state.poses[0]));
  EXPECT_NEAR(robot.goals.back()[1].translation().x(), .02, 1.e-9);
  frame.hands["left"].grip = true;
  frame.hands["left"].pose.translation().z() = -.35;
  frame.stamp += 10ms;
  topic.Submit(frame);
  const auto& recovered = topic.Tick(frame.stamp);
  EXPECT_FALSE(recovered.tracking.at("left").active);
  EXPECT_EQ(recovered.tracking.at("left").duration_ms, 20);
  EXPECT_EQ(recovered.interruption, nullptr);
  EXPECT_EQ(robot.reanchors.back(), ArmSelection{0});
  EXPECT_NEAR(robot.goals.back()[0].translation().x(), .003, 1.e-9);
  frame.hands["left"].pose.translation().z() -= .002;
  frame.stamp += 10ms;
  topic.Submit(frame);
  topic.Tick(frame.stamp);
  EXPECT_NEAR(robot.goals.back()[0].translation().x(), .005, 1.e-9);
  EXPECT_EQ(robot.stops, 0);
}

TEST_F(Control,
       IndependentTrackingDeadlineStopsOnceAndRequiresOnlyLostHandToRegrip) {
  robot.model.servo_topic = true;
  TeleopController topic(robot, {});
  for (int i = 0; i < 3; ++i) {
    for (auto& item : frame.hands) item.second.grip = i > 0;
    frame.stamp += 10ms;
    topic.Submit(frame);
    topic.Tick(frame.stamp);
  }
  robot.state.busy = true;
  frame.hands.erase("right");
  for (int index = 1; index <= 10; ++index) {
    frame.stamp += 10ms;
    frame.hands["left"].pose.translation().z() -= .001;
    topic.Submit(frame);
    const auto& status = topic.Tick(frame.stamp);
    EXPECT_EQ(status.interruption, nullptr);
    EXPECT_EQ(robot.stops, index < 5 ? 0 : 1);
    EXPECT_EQ(status.braking, index >= 5);
    EXPECT_EQ(status.engaged.at("right"), index < 10);
    EXPECT_TRUE(status.engaged.at("left"));
    if (index >= 5) EXPECT_EQ(robot.goals.size(), 5u);
  }
  robot.state.busy = false;
  frame.hands["right"].grip = true;
  for (int i = 0; i < 2; ++i) {
    frame.stamp += 10ms;
    topic.Submit(frame);
    const auto& status = topic.Tick(frame.stamp);
    EXPECT_TRUE(status.tracking.at("right").timed_out);
    EXPECT_FALSE(status.engaged.at("right"));
    EXPECT_FALSE(status.braking);
    EXPECT_TRUE(status.engaged.at("left"));
  }
  EXPECT_EQ(robot.goals.size(), 6u);
  EXPECT_EQ(robot.stops, 1);
  frame.hands["right"].grip = false;
  frame.stamp += 10ms;
  topic.Submit(frame);
  topic.Tick(frame.stamp);
  frame.hands["right"].grip = true;
  frame.stamp += 10ms;
  topic.Submit(frame);
  EXPECT_TRUE(topic.Tick(frame.stamp).engaged.at("right"));
}

TEST_F(Control, BatchedReleaseWaitsForFeedbackAfterStop) {
  robot.model.servo_topic = true;
  TeleopController topic(robot, {});
  for (int i = 0; i < 3; ++i) {
    frame.hands["left"].grip = frame.hands["right"].grip = i > 0;
    frame.stamp += 10ms;
    topic.Submit(frame);
    topic.Tick(frame.stamp);
  }
  frame.hands["left"].grip = false;
  frame.stamp += 10ms;
  topic.Submit(frame);
  frame.stamp += 5ms;
  topic.Submit(frame);
  ASSERT_TRUE(topic.Tick(frame.stamp).braking);
  robot.state.busy = true;
  frame.stamp += 10ms;
  topic.Submit(frame);
  const auto& waiting = topic.Tick(frame.stamp);
  EXPECT_TRUE(waiting.engaged.at("right"));
  EXPECT_EQ(waiting.interruption, nullptr);
  EXPECT_EQ(robot.stops, 1);
  EXPECT_EQ(robot.goals.size(), 1u);
}

TEST_F(Control, ExplicitReleaseWithoutPoseStopsImmediately) {
  robot.model.servo_topic = true;
  TeleopController topic(robot, {});
  for (int i = 0; i < 3; ++i) {
    frame.hands["left"].grip = i > 0;
    frame.stamp += 10ms;
    topic.Submit(frame);
    topic.Tick(frame.stamp);
  }
  frame.hands.erase("left");
  frame.released.insert("left");
  frame.stamp += 1ms;
  topic.Submit(frame);
  const auto& status = topic.Tick(frame.stamp);
  EXPECT_FALSE(status.engaged.at("left"));
  EXPECT_FALSE(status.tracking.at("left").active);
  EXPECT_EQ(status.interruption, nullptr);
  EXPECT_EQ(robot.stops, 1);
}

TEST_F(Control, MissingOnlyHeldHandFreezesBeforeBrakeAndDisconnectStops) {
  robot.model.servo_topic = true;
  TeleopController topic(robot, {});
  for (int i = 0; i < 3; ++i) {
    frame.hands["left"].grip = i > 0;
    frame.hands["left"].pose.translation().z() -= .01;
    frame.stamp += 10ms;
    topic.Submit(frame);
    topic.Tick(frame.stamp);
  }
  frame.hands.erase("left");
  frame.stamp += 10ms;
  topic.Submit(frame);
  topic.Tick(frame.stamp);
  EXPECT_EQ(robot.stops, 0);
  ASSERT_EQ(robot.goals.size(), 2u);
  EXPECT_TRUE(robot.goals.back()[0].isApprox(robot.state.poses[0]));
  topic.Submit(QuestFrame{});
  EXPECT_FALSE(topic.Tick(frame.stamp + 1ms).ready);
  EXPECT_EQ(robot.stops, 1);
}

TEST_F(Control, TopicTimeoutRequiresNewGrip) {
  robot.model.servo_topic = true;
  TeleopController topic(robot, {});
  for (int i = 0; i < 3; ++i) {
    frame.hands["left"].grip = i > 0;
    frame.stamp += 11ms;
    topic.Submit(frame);
    topic.Tick(frame.stamp);
  }
  ASSERT_EQ(robot.goals.size(), 1u);
  EXPECT_FALSE(topic.Tick(frame.stamp + 100ms).ready);
  ASSERT_EQ(robot.stops, 1);
  frame.stamp += 105ms;
  topic.Submit(frame);
  EXPECT_FALSE(topic.Tick(frame.stamp).engaged.at("left"));
  EXPECT_EQ(robot.goals.size(), 1u);
}

TEST_F(Control, ShortGapBrakesOnceAndReanchorsWithoutReplayingOffset) {
  robot.model.servo_topic = true;
  TeleopController topic(robot, {});
  auto& hand = frame.hands["left"];
  for (int i = 0; i < 4; ++i) {
    hand.grip = i > 0;
    frame.stamp += 10ms;
    hand.pose.translation().z() -= .01;
    topic.Submit(frame);
    topic.Tick(frame.stamp);
  }
  ASSERT_EQ(robot.goals.size(), 2u);
  EXPECT_FALSE(topic.Tick(frame.stamp + 49ms).braking);
  EXPECT_EQ(robot.stops, 0);
  EXPECT_TRUE(topic.Tick(frame.stamp + 50ms).braking);
  EXPECT_TRUE(topic.Tick(frame.stamp + 54ms).engaged.at("left"));
  EXPECT_EQ(robot.stops, 1);
  robot.state.busy = true;
  frame.stamp += 60ms;
  hand.pose.translation().z() -= .15;
  topic.Submit(frame);
  EXPECT_TRUE(topic.Tick(frame.stamp).braking);
  robot.state.busy = false;
  robot.state.velocities[0] = .05;
  frame.stamp += 10ms;
  topic.Submit(frame);
  EXPECT_TRUE(topic.Tick(frame.stamp).braking);
  robot.state.velocities[0] = 0.;
  robot.state.poses[0].translation().x() = .012;
  frame.stamp += 10ms;
  topic.Submit(frame);
  EXPECT_FALSE(topic.Tick(frame.stamp).braking);
  ASSERT_EQ(robot.goals.size(), 2u);
  hand.pose.translation().z() += .005;
  frame.stamp += 10ms;
  topic.Submit(frame);
  EXPECT_TRUE(topic.Tick(frame.stamp).engaged.at("left"));
  ASSERT_EQ(robot.goals.size(), 3u);
  EXPECT_LT(robot.goals.back()[0].translation().x(), .012);
  EXPECT_GT(robot.goals.back()[0].translation().x(), .007);
  EXPECT_EQ(robot.stops, 1);
}

TEST_F(Control, SchedulerPauseDiscardsQueuedTargetsButKeepsReleaseEdges) {
  robot.model.servo_topic = true;
  TeleopController topic(robot, {});
  auto& hand = frame.hands["left"];
  for (int i = 0; i < 3; ++i) {
    frame.stamp += 10ms;
    hand.grip = i > 0;
    topic.Submit(frame);
    topic.Tick(frame.stamp);
  }
  for (int i = 0; i < 7; ++i) {
    hand.pose.translation().z() -= .01;
    frame.stamp += 10ms;
    topic.Submit(frame);
  }
  EXPECT_TRUE(topic.Tick(frame.stamp).engaged.at("left"));
  ASSERT_EQ(robot.stops, 1);
  ASSERT_EQ(robot.goals.size(), 1u);
  hand.pose.translation().z() += .001;
  frame.stamp += 10ms;
  topic.Submit(frame);
  topic.Tick(frame.stamp);
  ASSERT_EQ(robot.goals.size(), 2u);
  EXPECT_LT(robot.goals.back()[0].translation().x(), 0.);
  hand.grip = false;
  frame.stamp += 10ms;
  topic.Submit(frame);
  hand.grip = true;
  frame.stamp += 45ms;
  topic.Submit(frame);
  topic.Tick(frame.stamp);
  EXPECT_EQ(robot.stops, 2);
  EXPECT_EQ(robot.goals.size(), 2u);
}

TEST_F(Control, TopicPrecisionDiscardsPendingMotionAndJumpStops) {
  robot.model.servo_topic = true;
  TeleopController topic(robot, {});
  auto& hand = frame.hands["left"];
  for (int i = 0; i < 4; ++i) {
    hand.grip = i > 0;
    hand.precision = i == 3;
    frame.stamp += 10ms;
    hand.pose.translation().z() -= .012;
    topic.Submit(frame);
    topic.Tick(frame.stamp);
  }
  ASSERT_EQ(robot.goals.size(), 2u);
  EXPECT_EQ(robot.reanchors.back(), ArmSelection{0});
  EXPECT_TRUE(robot.goals.back()[0].isApprox(robot.state.poses[0]));
  frame.stamp += 10ms;
  hand.pose.translation().z() += .30;
  topic.Submit(frame);
  EXPECT_FALSE(topic.Tick(frame.stamp).ready);
  EXPECT_EQ(robot.stops, 1);
  EXPECT_EQ(robot.goals.size(), 2u);
}

TEST_F(Control, BrakingUsesArrivalTimeAndOnlyResumesFromLatestFrame) {
  robot.model.servo_topic = true;
  TeleopController topic(robot, {});
  for (int i = 0; i < 3; ++i) {
    frame.hands["left"].grip = i > 0;
    frame.stamp += 10ms;
    topic.Submit(frame);
    topic.Tick(frame.stamp);
  }
  ASSERT_TRUE(topic.Tick(frame.stamp + 50ms).braking);
  // 模拟停止服务阻塞控制线程 100 ms，输入在 70 ms 时已经恢复。
  frame.stamp += 60ms;
  for (int i = 0; i < 9; ++i) {
    frame.stamp += 10ms;
    frame.hands["left"].pose.translation().z() -= .02;
    topic.Submit(frame);
  }
  const auto& resumed = topic.Tick(frame.stamp);
  EXPECT_TRUE(resumed.engaged.at("left"));
  EXPECT_FALSE(resumed.braking);
  EXPECT_EQ(resumed.interruption, nullptr);
  ASSERT_EQ(robot.goals.size(), 1u);
  frame.stamp += 10ms;
  topic.Submit(frame);
  topic.Tick(frame.stamp);
  ASSERT_EQ(robot.goals.size(), 2u);
  EXPECT_TRUE(robot.goals.back()[0].isApprox(robot.state.poses[0]));
  ASSERT_TRUE(topic.Tick(frame.stamp + 50ms).braking);
  // 第一帧若确实迟到，后续刷新也不能跳过重新握持。
  frame.stamp += 100ms;
  topic.Submit(frame);
  frame.stamp += 10ms;
  topic.Submit(frame);
  EXPECT_FALSE(topic.Tick(frame.stamp).engaged.at("left"));
  EXPECT_EQ(robot.stops, 2);
}

/** @brief 单侧松手等待停止服务超过 100 ms 时，不回放积压的夹爪目标。 */
TEST_F(Control, GripperAfterSlowStopUsesOnlyFreshInput) {
  robot.model.servo_topic = true;
  robot.model.gripper_enabled = true;
  TeleopController topic(robot, {});
  for (int i = 0; i < 4; ++i) {
    frame.hands["left"].grip = i == 1 || i == 2;
    frame.hands["right"].grip = i > 0;
    frame.hands["right"].trigger = .3;
    frame.stamp += 10ms;
    topic.Submit(frame);
    topic.Tick(frame.stamp);
  }
  ASSERT_EQ(robot.stops, 1);
  const auto count = robot.gripper_commands.size();
  for (int i = 0; i < 14; ++i) {
    frame.stamp += 10ms;
    frame.hands["right"].trigger = i == 13 ? .4 : .9;
    topic.Submit(frame);
  }
  const auto& resumed = topic.Tick(frame.stamp);
  EXPECT_EQ(resumed.interruption, nullptr);
  EXPECT_TRUE(resumed.engaged.at("right"));
  ASSERT_EQ(robot.gripper_commands.size(), count + 1);
  EXPECT_DOUBLE_EQ(robot.gripper_commands.back().closure, .4);
  EXPECT_EQ(robot.gripper_commands.back().expires, frame.stamp + 50ms);
  ASSERT_TRUE(topic.Tick(frame.stamp + 50ms).braking);
  frame.stamp += 60ms;
  topic.Submit(frame);
  // 首帧及时抵达，但批内仍有真实的长间隔，必须解除握持。
  frame.stamp += 110ms;
  topic.Submit(frame);
  EXPECT_FALSE(topic.Tick(frame.stamp).engaged.at("right"));
  EXPECT_EQ(robot.gripper_commands.size(), count + 1);
}

TEST_F(Control, TopicTimeoutWhileBrakingRequiresRelease) {
  robot.model.servo_topic = true;
  TeleopController topic(robot, {});
  for (int i = 0; i < 3; ++i) {
    frame.hands["right"].grip = i > 0;
    frame.stamp += 10ms;
    topic.Submit(frame);
    topic.Tick(frame.stamp);
  }
  ASSERT_TRUE(topic.Tick(frame.stamp + 50ms).braking);
  EXPECT_FALSE(topic.Tick(frame.stamp + 100ms).ready);
  EXPECT_EQ(robot.stops, 1);
  frame.stamp += 120ms;
  topic.Submit(frame);
  EXPECT_FALSE(topic.Tick(frame.stamp).engaged.at("right"));
  EXPECT_EQ(robot.goals.size(), 1u);
}

TEST_F(Control, IndependentHandsPublishGripLossAndRecovery) {
  robot.model.servo_topic = true;
  robot.model.independent_arms = true;
  Step();
  frame.hands["left"].grip = true;
  Step();
  ASSERT_EQ(robot.active_arms.size(), 1u);
  EXPECT_EQ(robot.active_arms.back(), ArmSelection{0});
  EXPECT_EQ(robot.reanchors.back(), ArmSelection{0});
  frame.hands["right"].grip = true;
  Step();
  EXPECT_EQ(robot.active_arms.back(), (ArmSelection{0, 1}));
  EXPECT_EQ(robot.reanchors.back(), ArmSelection{1});
  frame.hands["left"].grip = false;
  Step();
  EXPECT_EQ(robot.stops, 0);
  EXPECT_EQ(robot.active_arms.back(), ArmSelection{1});
  frame.hands.erase("right");
  Step();
  EXPECT_TRUE(robot.active_arms.back().empty());
  frame.hands["right"].grip = true;
  Step();
  EXPECT_EQ(robot.active_arms.back(), ArmSelection{1});
  EXPECT_EQ(robot.reanchors.back(), ArmSelection{1});
  Step();
  EXPECT_TRUE(robot.reanchors.back().empty());
  EXPECT_EQ(robot.deadlines.back(), frame.stamp + 200ms);
  frame.hands["right"].grip = false;
  Step();
  EXPECT_EQ(robot.stops, 1);
}

TEST_F(Control, IndependentHandsNeverRenewThroughFeedbackOrTimeout) {
  robot.model.servo_topic = true;
  robot.model.independent_arms = true;
  Step();
  frame.hands["left"].grip = true;
  Step();
  ASSERT_EQ(robot.goals.size(), 1u);
  control.Tick(frame.stamp + 10ms);
  control.Tick(frame.stamp + 49ms);
  EXPECT_EQ(robot.goals.size(), 1u);
  EXPECT_EQ(robot.stops, 0);
  control.Tick(frame.stamp + 50ms);
  EXPECT_EQ(robot.stops, 1);
  robot.feedback_error = -ESTALE;
  EXPECT_FALSE(Step(55ms).ready);
  robot.feedback_error = 0;
  EXPECT_FALSE(Step().engaged.at("left"));
  EXPECT_EQ(robot.goals.size(), 1u);
}

TEST_F(Control, RelativeHandPoseIgnoresFeedbackAndNeverPulsesForPositionLag) {
  robot.model.servo_topic = true;
  robot.model.independent_arms = true;
  robot.model.relative_hand_pose = true;
  // 关闭平滑以直接核对坐标、倍率和每一帧的增量。原始跳变检查仍有效。
  TeleopController topic(robot, {1., 1.3, .25, 200., 200, 0.});
  const auto tick = [&]() -> const TeleopStatus& {
    frame.stamp += 10ms;
    topic.Submit(frame);
    return topic.Tick(frame.stamp);
  };
  auto& hand = frame.hands.at("left");
  robot.state.poses[0].translation().x() = -.4;
  tick();
  hand.grip = true;
  tick();
  ASSERT_EQ(robot.goals.size(), 1u);
  EXPECT_EQ(robot.reanchors.back(), ArmSelection{0});
  EXPECT_TRUE(robot.goals.back()[0].isApprox(Eigen::Isometry3d::Identity()));
  robot.state.busy = true;
  for (int i = 1; i <= 16; ++i) {
    hand.pose.translation().z() -= .009;
    hand.pose.rotate(Eigen::AngleAxisd(.04, Eigen::Vector3d::UnitY()));
    EXPECT_EQ(tick().haptic_events.at("left"), 0u);
    ASSERT_EQ(robot.goals.size(), static_cast<std::size_t>(i + 1));
    EXPECT_TRUE(robot.reanchors.back().empty());
    const auto& mapped = robot.goals.back()[0];
    EXPECT_NEAR(mapped.translation().x(), .009 * i, 1e-10);
    EXPECT_TRUE(mapped.linear().isApprox(
        Eigen::AngleAxisd(.04 * 1.3 * i, Eigen::Vector3d::UnitZ())
            .toRotationMatrix()));
  }
  // 实测位姿突变、完成边沿、静止新帧均不能改写手柄基准或造成误振。
  const auto last = robot.goals.back()[0];
  robot.state.busy = false;
  robot.state.finished = true;
  robot.state.poses[0].translation().x() = .7;
  for (int i = 0; i < 60; ++i) {
    EXPECT_EQ(tick().haptic_events.at("left"), 0u);
    EXPECT_TRUE(robot.goals.back()[0].isApprox(last));
  }
  ASSERT_EQ(robot.goals.size(), 77u);
  hand.pose.translation().z() += .004;
  tick();
  EXPECT_NEAR(robot.goals.back()[0].translation().x(), .14, 1e-10);
  hand.precision = true;
  tick();
  EXPECT_EQ(robot.reanchors.back(), ArmSelection{0});
  EXPECT_TRUE(robot.goals.back()[0].isApprox(Eigen::Isometry3d::Identity()));
  hand.pose.translation().z() += .004;
  tick();
  EXPECT_TRUE(robot.reanchors.back().empty());
  EXPECT_NEAR(robot.goals.back()[0].translation().x(), -.001, 1e-10);
  hand.pose.translation().z() += .30;
  EXPECT_FALSE(tick().ready);
  EXPECT_EQ(robot.stops, 1);
}

TEST_F(Control, RelativeHandPoseReanchorsOnlyChangedHandAndKeepsWatchdogs) {
  robot.model.servo_topic = true;
  robot.model.independent_arms = true;
  robot.model.relative_hand_pose = true;
  Step();
  frame.hands.at("left").grip = frame.hands.at("right").grip = true;
  Step();
  ASSERT_EQ(robot.goals.size(), 1u);
  EXPECT_EQ(robot.reanchors.back(), (ArmSelection{0, 1}));
  frame.hands.at("left").grip = false;
  frame.hands.at("right").pose.translation().z() -= .02;
  Step();
  EXPECT_EQ(robot.active_arms.back(), ArmSelection{1});
  EXPECT_TRUE(robot.reanchors.back().empty());
  EXPECT_GT(robot.goals.back()[1].translation().x(), 0.);
  frame.hands.at("left").grip = true;
  Step();
  EXPECT_EQ(robot.reanchors.back(), ArmSelection{0});
  EXPECT_EQ(robot.active_arms.back(), (ArmSelection{0, 1}));
  EXPECT_EQ(robot.stops, 0);
  control.Tick(frame.stamp + 50ms);
  EXPECT_EQ(robot.stops, 1);
  Step(60ms);
  EXPECT_EQ(robot.reanchors.back(), (ArmSelection{0, 1}));
  robot.feedback_error = -ESTALE;
  EXPECT_FALSE(Step().ready);
  EXPECT_EQ(robot.stops, 2);
}

TEST_F(Control, RelativeHandPoseFaultPulsesHeldHandOnceAfterStop) {
  robot.model.servo_topic = true;
  robot.model.independent_arms = true;
  robot.model.relative_hand_pose = true;
  Step();
  frame.hands.at("left").grip = true;
  const auto& status = Step();
  ASSERT_TRUE(status.engaged.at("left"));
  robot.during_stop = [&status] {
    EXPECT_EQ(status.haptic_events.at("left"), 0u);
  };
  robot.feedback_error = -EIO;
  EXPECT_FALSE(Step().ready);
  EXPECT_EQ(robot.stops, 1);
  EXPECT_EQ(status.haptic_events.at("left"), 1u);
  EXPECT_EQ(status.haptic_events.at("right"), 0u);
  EXPECT_EQ(Step().haptic_events.at("left"), 1u);
  robot.feedback_error = 0;
  EXPECT_FALSE(Step().engaged.at("left"));
  robot.during_stop = nullptr;
  frame.hands.at("left").grip = false;
  Step();
  frame.hands.at("left").grip = true;
  ASSERT_TRUE(Step().engaged.at("left"));
  robot.feedback_error = -ETIMEDOUT;
  EXPECT_EQ(Step().haptic_events.at("left"), 1u);
  EXPECT_EQ(robot.stops, 2);
}

TEST_F(Control, RelativeHandPoseBoundsBurstAndPreservesReleaseAndDisconnect) {
  using Clock = std::chrono::steady_clock;
  robot.model.servo_topic = true;
  robot.model.independent_arms = true;
  robot.model.relative_hand_pose = true;
  frame.stamp = Clock::now();
  control.Submit(frame);
  control.Tick(frame.stamp);
  // 已有输入的周期保留 5 ms 限频窗口，排队的握持和松开不能被合并跳过。
  const auto deadline = frame.stamp + 5ms;
  frame.hands.at("left").grip = true;
  frame.stamp += 1ms;
  control.Submit(frame);
  control.WaitForControlCycle();
  EXPECT_GE(Clock::now(), deadline);
  ASSERT_TRUE(control.Tick(deadline).engaged.at("left"));
  frame.stamp = deadline + 1ms;
  frame.hands.at("left").grip = false;
  control.Submit(frame);
  frame.stamp += 1ms;
  frame.hands.at("left").grip = true;
  control.Submit(frame);
  control.WaitForControlCycle();
  EXPECT_GE(Clock::now(), deadline + 5ms);
  ASSERT_TRUE(control.Tick(deadline + 5ms).engaged.at("left"));
  EXPECT_EQ(robot.stops, 1);
  // 同批重握不覆盖停车，下一拍再发布新基准。
  ASSERT_EQ(robot.reanchors.size(), 1u);
  control.WaitForControlCycle();
  control.Tick(deadline + 10ms);
  ASSERT_EQ(robot.reanchors.size(), 2u);
  EXPECT_EQ(robot.reanchors.back(), ArmSelection{0});
  // 空心跳后若断开已入队，条件变量应直接返回，空帧触发安全停止。
  control.Submit(QuestFrame{});
  control.WaitForControlCycle();
  EXPECT_FALSE(control.Tick(deadline + 11ms).ready);
  EXPECT_EQ(robot.stops, 2);
}

TEST_F(Control, RelativeHandPoseUsesLatestClientTimeWithoutRenewingDeadline) {
  robot.model.servo_topic = true;
  robot.model.independent_arms = true;
  robot.model.relative_hand_pose = true;
  Step();
  frame.hands.at("left").grip = true;
  frame.stamp += 1ms;
  frame.client_time_ms = 700.;
  control.Submit(frame);
  frame.client_time_ms = 711.25;
  Step(1ms);
  ASSERT_EQ(robot.client_times_ms.size(), 1u);
  EXPECT_DOUBLE_EQ(robot.client_times_ms.back(), 711.25);
  EXPECT_EQ(robot.deadlines.back(), frame.stamp + 200ms);
  frame.client_time_ms = 0.;
  Step();
  ASSERT_EQ(robot.client_times_ms.size(), 2u);
  EXPECT_DOUBLE_EQ(robot.client_times_ms.back(), 0.);
  EXPECT_EQ(robot.deadlines.back(), frame.stamp + 200ms);
}

// 两个驱动收到同一批帧，只有输出坐标和底层执行语义不同。
TEST_F(Control, BothDriversUseTheSameRelativeHandTrajectory) {
  MockRobot sdk, ros;
  sdk.model.servo_topic = ros.model.servo_topic = true;
  ros.model.independent_arms = ros.model.relative_hand_pose = true;
  auto& base = sdk.state.poses[0];
  base.translation() << .45, -.24, .67;
  base.rotate(Eigen::AngleAxisd(.78, Eigen::Vector3d::UnitX()));
  ros.state.poses = sdk.state.poses;
  TeleopController world(sdk, {}), relative(ros, {});
  auto& hand = frame.hands.at("left");
  frame.yaw = .27;
  auto send = [&](int delay, double client) {
    frame.stamp += std::chrono::milliseconds(delay);
    frame.client_time_ms = client;
    for (auto* controller : {&world, &relative}) {
      controller->Submit(frame);
      EXPECT_EQ(controller->Tick(frame.stamp).error, 0);
    }
  };
  send(14, 200.);
  hand.grip = true;
  send(14, 214.);
  for (int k = 1; k <= 12; ++k) {
    hand.pose.translation().z() = -.003 * k;
    hand.pose.linear() =
        Eigen::AngleAxisd(.02 * k, Eigen::Vector3d::UnitY()).toRotationMatrix();
    send(k % 2 ? 26 : 2, 214. + 14. * k);
    ASSERT_EQ(sdk.goals.size(), static_cast<size_t>(k));
    ASSERT_EQ(ros.goals.size(), static_cast<size_t>(k + 1));
    const auto& goal = sdk.goals.back().at(0);
    const auto& delta = ros.goals.back().at(0);
    EXPECT_TRUE(goal.translation().isApprox(base.translation() + delta.translation()));
    EXPECT_TRUE(goal.linear().isApprox(delta.linear() * base.linear()));
    EXPECT_TRUE(sdk.goals.back().at(1).isApprox(sdk.state.poses.at(1)));
    EXPECT_EQ(sdk.deadlines.back(), frame.stamp + 100ms);
    EXPECT_EQ(ros.deadlines.back(), sdk.deadlines.back());
  }
  // XR 时钟回退时从当前实测位姿重新建立基准，不重放旧目标。
  hand.pose.translation().z() -= .04;
  send(14, 1.);
  EXPECT_TRUE(sdk.goals.back()[0].isApprox(base));
  EXPECT_TRUE(ros.goals.back()[0].isApprox(Eigen::Isometry3d::Identity()));
  EXPECT_EQ(sdk.reanchors.back(), ArmSelection{0});
}

TEST_F(Control, RelativePoseFilterUsesClientIntervalsAcrossBatchedArrivals) {
  robot.model.servo_topic = robot.model.independent_arms = true;
  robot.model.relative_hand_pose = true;
  auto& hand = frame.hands.at("left");
  ControlConfig cfg;
  cfg.rotation_scale = 1.;
  TeleopController controller(robot, cfg);
  auto send = [&](int delay, double client) {
    frame.stamp += std::chrono::milliseconds(delay);
    frame.client_time_ms = client;
    controller.Submit(frame);
    controller.Tick(frame.stamp);
  };
  send(14, 200.);
  hand.grip = true;
  send(14, 214.);
  for (int k = 1; k <= 60; ++k) {
    hand.pose.translation().z() = -.003 * k;
    hand.pose.linear() =
        Eigen::AngleAxisd(.04 * k, Eigen::Vector3d::UnitY()).toRotationMatrix();
    const auto prior = robot.goals.back()[0];
    send(k % 2 ? 26 : 2, 214. + k * 14.);
    ASSERT_EQ(robot.goals.size(), static_cast<size_t>(k + 1));
    const auto& p = robot.goals.back()[0];
    EXPECT_EQ(robot.deadlines.back(), frame.stamp + std::chrono::milliseconds(cfg.timeout_ms));
    if (k >= 30) {
      EXPECT_NEAR((p.translation() - prior.translation()).norm(), .003, 1.e-6);
      EXPECT_NEAR(Eigen::AngleAxisd(p.linear() * prior.linear().transpose()).angle(),
                  .04, 1.e-5);
    }
  }
  // A new client clock epoch must realign the pose before resuming.
  for (double t : {1., 1., 4., 60., 0.}) {
    hand.pose.translation().z() -= .01;
    send(14, t);
    ASSERT_EQ(robot.reanchors.back(), ArmSelection{0});
    EXPECT_TRUE(robot.goals.back()[0].isApprox(Eigen::Isometry3d::Identity()));
  }
}

TEST_F(Control, InvalidParameters) {
  ControlConfig bad_filter;
  bad_filter.derivative_cutoff_hz = 0.;
  EXPECT_THROW((TeleopController{robot, bad_filter}), std::invalid_argument);
  bad_filter.derivative_cutoff_hz = 5.;
  bad_filter.rotation_beta = -1.;
  EXPECT_THROW((TeleopController{robot, bad_filter}), std::invalid_argument);
  ControlConfig cfg;
  cfg.frequency_hz = 201;
  EXPECT_THROW((TeleopController{robot, cfg}), std::invalid_argument);
  cfg.frequency_hz = 25;
  for (double scale : {0., -1.}) {
    cfg.rotation_scale = scale;
    EXPECT_THROW((TeleopController{robot, cfg}), std::invalid_argument);
  }
}
}  // namespace modi_vr_teleop
